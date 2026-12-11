//! Реальный USB-бэкенд через FTDI D2XX (feature `usb`, crate `libftd2xx`).
//!
//! ФИНАЛЬНАЯ модель протокола (эталонная трасса-трасса холодного запуска
//! `трассы управляющих функций вендорского ПО` ,
//! 11.12.2026): PROM-конфигурация FPGA — только «загрузчик» (бесконечный
//! поток-заполнитель `31 60`+ff, на управляющие слова не реагирует);
//! настоящая осциллографная машина = образ st_m.bit, загруженный в SRAM.
//! После перетыка USB питание сбрасывается → загрузка обязательна при
//! КАЖДОМ открытии; DONE на Linux-клоне нерелевантен (GBM врёт), ждём его
//! только информационно.
//!
//! open() повторяет вендора байт-в-байт:
//! 1. `FT_OpenEx(BY_SERIAL "YEL952TL")` → `FT_ResetDevice`;
//! 2. `SetBitMode(0x07,en=1)` и одиночные записи `FF FF FD F7` с `GetBitMode`
//!    между ними (информационно: после `FD` DONE=0, после `F7` DONE=1);
//! 3. в том же бит-бэнге — загрузка CONVERTED-образа ([`protocol::gen_cw_image`],
//!    54 910 байт × 16 = 878 560 байт шины) чанками по 0x8000 шинных байт без
//!    пауз (вендор ехал естественным темпом FT_Write ~62 мс/чанк; наш быстрее —
//!    ок); ПОСЛЕ последнего чанка пауза `len/1000 + 50 мс` — известная грабля:
//!    FT_Write буферизован, байты стекают на шину с тиками latency timer, —
//!    затем `SetBitMode(0x07,en=0)`;
//! 4. пост-настройки точно по трассе (см. [`run_post_setup`]): Purge(mask=2) →
//!    `FT_ResetDevice` → `FT_SetResetPipeRetryCount(1000)` → `SetLatencyTimer(44)`
//!    → `SetUSBParameters(8512,256)`;
//! 5. ПОСЛЕ этого прибор НАВСЕГДА в FIFO-режиме FTDI (бит-бэнг выключен до
//!    перезагрузки прибора): команды — обычные bulk-записи кадров 25/66 Б,
//!    в RUN-цикле никакого SetBitMode. После инициализации шина МОЛЧИТ; если
//!    прибор шлёт данные без запроса или QS не растёт — пишем в лог явно.
//! 6. RUN-цикл (трасса, кадр ~62 мс при rate 0x78): `CW(b13=0)` → поллинг
//!    `queue_status` ≥ 8192 (шаг 5 мс, таймаут 2 с) → `FT_Read(8192)` →
//!    `FT_Read(1)` = ID → `CW(b13=1)` (вооружение следующего кадра).
//!
//! Путь прошивки: по умолчанию образ генерится из встроенного st_m.bit
//! (формула вскрыта побайтово, [`protocol::gen_cw_image`]); env
//! `PCSU_FIRMWARE_CW` переопределяет путь готовым .cw из дампа RAM
//! (например st_m_golden.cw рядом с бинарником).

use std::time::{Duration, Instant};

use libftd2xx::{BitMode, Ftdi, FtdiCommon};

use crate::config::Settings;
use crate::config::{TrgSource, TIME_T_PER_DIV_S, VDIV_MV_PER_DIV};
use crate::device::{DeviceInfo, Device, RunState};
use crate::frame::{Frame, FrameMeta, SAMPLES_PER_CHANNEL, TRIGGER_SAMPLE_INDEX};
use crate::protocol::{self, ProtocolSpec, WireFrame};
use crate::{Error, Result};

/// Размер пакета захвата: ровно 8192 байта ([0]=ID + пары каналов).
const CAPTURE_PACKET: usize = 8192;
/// Готовность к чтению: весь пакет в RX (ПРОВЕРЕНО ЖИВЬЁМ).
const READY_BYTES: usize = CAPTURE_PACKET;
/// Шаг поллинга queue_status (вендор крутил ~200/с; мы — 5 мс по заданию).
const POLL_STEP: Duration = Duration::from_millis(5);
/// Таймаут ожидания кадра в capture_once точно по трассе — 2 с.
const FRAME_TIMEOUT: Duration = Duration::from_secs(2);
/// Env с путём к готовому CONVERTED-образу (.cw из дампа RAM).
const FIRMWARE_CW_ENV: &str = "PCSU_FIRMWARE_CW";
/// Максимальный чанк шины в фазе загрузки (трасса: 26×32768 + 26592).
const LOAD_CHUNK_BUS: usize = 0x8000;
/// Бит-бэнг маска инициализации (spec.bitbang_mask, константа трассы).
const BB_MASK: u8 = 0x07;

extern "C" {
    /// `FT_SetResetPipeRetryCount`: обёртки в libftd2xx 0.33 нет, символ есть
    /// в статической библиотеке D2XX (сигнатура bindings_*: FT_HANDLE =
    /// *mut c_void, DWORD = u32, FT_STATUS = u32 на linux-x64 и windows-x64).
    fn FT_SetResetPipeRetryCount(ft_handle: *mut core::ffi::c_void, count: u32) -> u32;
    /// `FT_SetUSBParameters(in,out)`: обёртка crate вынуждена ставить OUT=IN,
    /// а трасса зовёт (8460→у нас 8512, 256) — поэтому здесь тоже FFI.
    fn FT_SetUSBParameters(
        ft_handle: *mut core::ffi::c_void,
        in_transfer_size: u32,
        out_transfer_size: u32,
    ) -> u32;
}

fn map_err(e: impl std::fmt::Display) -> Error {
    Error::Usb(e.to_string())
}

fn log(msg: impl std::fmt::Display) {
    eprintln!("pcsu-core: {msg}");
}

/// Порядок пост-настроек после загрузки образа — ТОЧНО по трассе 11.12:
/// `SetBitMode(0x07,en=0)` → `Purge(mask=2)` → `FT_ResetDevice` →
/// `SetResetPipeRetryCount(1000)` → `SetLatencyTimer(44)` →
/// `SetUSBParameters(8512,256)`. Абстракция нужна, чтобы протестировать
/// порядок на моке без железа.
trait PostSteps {
    fn bitmode_off(&mut self) -> Result<()>;
    fn purge_tx(&mut self) -> Result<()>;
    fn reset(&mut self) -> Result<()>;
    fn retry_count(&mut self, count: u32) -> Result<()>;
    fn latency_ms(&mut self, ms: u64) -> Result<()>;
    fn usb_params(&mut self, in_size: u32, out_size: u32) -> Result<()>;
}

fn run_post_setup<S: PostSteps + ?Sized>(s: &mut S) -> Result<()> {
    s.bitmode_off()?; // SetBitMode(0x07,en=0) — бит-бэнг гасим навсегда
    s.purge_tx()?; // Purge(mask=2) из трассы
    s.reset()?; // FT_ResetDevice
    s.retry_count(1000)?; // SetResetPipeRetryCount(1000)
    s.latency_ms(44)?; // SetLatencyTimer(44)
    s.usb_params(8512, 256) // SetUSBParameters(8460→8512, 256)
}

impl PostSteps for Ftdi {
    fn bitmode_off(&mut self) -> Result<()> {
        self.set_bit_mode(BB_MASK, BitMode::Reset)
            .map_err(map_err)
    }
    fn purge_tx(&mut self) -> Result<()> {
        // Purge(mask=2) из трассы = FT_PURGE_TX (ftd2xx.h: RX=1, TX=2) —
        // чистим переданный буфер драйвера; RX после загрузки пуст.
        FtdiCommon::purge_tx(self).map_err(map_err)
    }
    fn reset(&mut self) -> Result<()> {
        FtdiCommon::reset(self).map_err(map_err)
    }
    fn retry_count(&mut self, count: u32) -> Result<()> {
        let status = unsafe { FT_SetResetPipeRetryCount(FtdiCommon::handle(self), count) };
        if status != 0 {
            log(format!("SetResetPipeRetryCount({count}) вернул статус {status} — продолжаем"));
        }
        Ok(())
    }
    fn latency_ms(&mut self, ms: u64) -> Result<()> {
        self.set_latency_timer(Duration::from_millis(ms))
            .map_err(map_err)
    }
    fn usb_params(&mut self, in_size: u32, out_size: u32) -> Result<()> {
        let status =
            unsafe { FT_SetUSBParameters(FtdiCommon::handle(self), in_size, out_size) };
        if status != 0 {
            log(format!(
                "SetUSBParameters({in_size},{out_size}) вернул статус {status} — пробуем обёрткой crate"
            ));
            self.set_usb_parameters(in_size).map_err(map_err)?;
        }
        Ok(())
    }
}

pub struct PcsuUsb {
    /// None — хэндл закрыт (неудачная реабилитация / ожидание перетыка USB);
    /// capture_once при None сам откроет прибор заново. Единственный FT_Close
    /// делает Drop старого Ftdi: повторный close по номеру хэндла убивал бы
    /// свежий контекст (нумерация D2XX переиспользуется).
    ft: Option<Ftdi>,
    spec: ProtocolSpec,
    settings: Settings,
    state: RunState,
    info: DeviceInfo,
    /// true — прибор вооружён (CW(b13=1) отправлен, поток кадра течёт/потечёт).
    armed: bool,
    /// момент последней строб-записи (ON/A878): OFF «поверх» сразу за стробом
    /// ломает FPGA (замерено 11.12), поэтому перед любой OFF ждём выдержку.
    last_strobe: Instant,
    /// true — при последнем open() образ загружался заново (регистры прибора
    /// сброшены, нужен apply); false — SRAM-конфиг уцелел,применение не обязательно.
    fresh_load: bool,
    /// подряд «медленных» кадров (дольше базового poll-окна) — окно ожидания
    /// следующего кадра удваивается, пока не дойдёт до потолка cap: на
    /// длинных развёртках и с внешним триггером кадр вправе идти секундами,
    /// паниковать и перевооружать его нельзя — сами и убиваем.
    slow_frames: u8,
}

/// Полный сброс USB по серийнику: sysfs-поиск узла → ioctl USBDEVFS_RESET.
/// Ядро дёргает port reset: RECONFIG FPGA, SRAM стёрт, перeнумерация устройства.
#[cfg(unix)]
fn usb_full_reset() -> Result<()> {
    use std::os::unix::io::AsRawFd;
    let want = crate::usb_serial();
    let want = want.trim();
    let mut node = None;
    if let Ok(rd) = std::fs::read_dir("/sys/bus/usb/devices") {
        for e in rd.flatten() {
            let p = e.path();
            let ok = std::fs::read_to_string(p.join("serial"))
                .map(|s| s.trim() == want)
                .unwrap_or(false);
            if !ok {
                continue;
            }
            let bus = std::fs::read_to_string(p.join("busnum"))
                .ok()
                .and_then(|s| s.trim().parse::<u32>().ok());
            let dev = std::fs::read_to_string(p.join("devnum"))
                .ok()
                .and_then(|s| s.trim().parse::<u32>().ok());
            if let (Some(b), Some(d)) = (bus, dev) {
                node = Some(format!("/dev/bus/usb/{b:03}/{d:03}"));
                break;
            }
        }
    }
    let node = node.ok_or(Error::DeviceNotFound)?;
    // USBDEVFS_RESET требует fd с правом записи (как в эталонном usbreset.c)
    let file = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .open(&node)
        .map_err(|e| Error::Usb(format!("{node}: {e}")))?;
    // USBDEVFS_RESET = _IO('U', 20) = 0x5514
    let rc = unsafe { libc::ioctl(file.as_raw_fd(), 0x5514) };
    if rc != 0 {
        return Err(Error::Usb(format!(
            "USBDEVFS_RESET({node}): {}",
            std::io::Error::last_os_error()
        )));
    }
    Ok(())
}

#[cfg(not(unix))]
fn usb_full_reset() -> Result<()> {
    Err(Error::Feature(
        "автореабилитация через sysfs реализована для Linux".into(),
    ))
}

impl PcsuUsb {
    /// Открыть PCSU1000, выполнить вендоров ритуал и ВСЕГДА загрузить образ
    /// в SRAM (FIFO-режим включается внутри [`Self::load_firmware_image`]).
    pub fn open() -> Result<Self> {
        // D2XX перечисляет только «свои» VID/PID; на Linux знакомим драйвер с
        // нестандартными, иначе FT_OpenEx по серийнику не найдёт прибор.
        // На Windows это делает inf-драйвер FTDI — там функции нет (cfg unix).
        #[cfg(unix)]
        libftd2xx::set_vid_pid(crate::USB_VID, crate::USB_PID).map_err(map_err)?;

        let mut ft = Ftdi::with_serial_number(&crate::usb_serial()).map_err(|_| Error::DeviceNotFound)?;
        // вечных блокировок не держим: подвешенную запись/чтение рвёт таймаутом,
        // разбираться будет лестница эскалации в capture_once
        ft.set_timeouts(Duration::from_secs(5), Duration::from_secs(5))
            .map_err(map_err)?;

        // --- ритуал из трассы, ничего лишнего
        FtdiCommon::reset(&mut ft).map_err(map_err)?;

        // Как вендор: если на шине уже живой осциллограф (образ от предыдущего
        // открытия, SRAM не стирался) — НЕ грузим повторно: бит-бэнг по живому
        // FPGA пишет мусор в командный FIFO и иногда его ломает.
        let alive = Self::probe_scope(&mut ft)?;
        if !alive {
            Self::bitbang_vendor_init(&mut ft)?; // бит-бэнг остаётся ВКЛЮЧЕННЫМ
            Self::load_firmware_image(&mut ft)?; // загрузка + пост-настройки по трассе

            // после инициализации шина обязана молчать (трасса: нулевой трафик);
            // если прибор что-то уже шлёт — это аномалия, логируем и дренируем
            match ft.queue_status() {
                Ok(qs) if qs > 0 => {
                    log(format!(
                        "после загрузки прибор шлёт {qs} байт без запроса — дренирую RX"
                    ));
                    Self::drain_rx(&mut ft)?;
                }
                Err(e) => log(format!("queue_status после загрузки недоступен: {e}")),
                _ => {}
            }
        }

        Ok(Self {
            ft: Some(ft),
            spec: ProtocolSpec::cold_start(), // флаги холодного старта: коды без маскирования
            settings: protocol::build_settings(
                protocol::PANEL_DEFAULT_VDIV,
                protocol::PANEL_DEFAULT_TIME,
                TrgSource::Ch1,
            ),
            state: RunState::Stopped,
            info: DeviceInfo {
                backend: "ftd2xx",
                vid: crate::USB_VID,
                pid: crate::USB_PID,
                description: if alive {
                    "PCSU1000 (FTDI D2XX, SRAM-образ активен от прежнего открытия)".into()
                } else {
                    "PCSU1000 (FTDI D2XX, SRAM-образ загружен)".into()
                },
                serial: crate::usb_serial(),
            },
            armed: alive,
            last_strobe: Instant::now(), // probe-ON только что стробнул
            fresh_load: !alive,
            slow_frames: 0,
        })
    }

    /// Реабилитация №1 (мягкая): закрыть хэндл и открыть заново — ровно то,
    /// что делал перезапуск сервера, когда «оглохший» прибор оживал сам.
    /// open() сам решает: SRAM-образ жив → probe-alive, стёрт → полная загрузка.
    pub fn soft_reopen(&mut self) -> Result<()> {
        log("реабилитация #1: закрытие и повторное открытие прибора".to_string());
        let keep = self.settings.clone();
        let keep_state = self.state;
        drop(self.ft.take()); // единственный FT_Close: Drop старого Ftdi;
                              // повторный close по переиспользованному номеру
                              // хэндла убил бы свежий контекст (проверено live)
        std::thread::sleep(Duration::from_millis(500));
        *self = Self::open()?;
        self.state = keep_state;
        if self.fresh_load {
            self.apply_settings(&keep)?;
        } else {
            // SRAM-конфиг уцелел (probe получил кадр!). Apply поверх этого
            // состояния — именно то, что ОГЛУШАЕТ оживший прибор (замерено
            // 11.12 многократно). Оставляем armed=false: capture_once вооружит
            // ровно той же последовательностью OFF→пауза→дренаж→ON, которой
            // живой прибор откликнулся на probe.
            self.armed = false;
        }
        Ok(())
    }

    /// Реабилитация №2 (жёсткая): полный USB-сброс ядром + перeоткрытие.
    pub fn hard_recover(&mut self) -> Result<()> {
        log("реабилитация: полный USB-сброс (RECONFIG) + загрузка образа".to_string());
        let keep = self.settings.clone();
        let keep_state = self.state;
        // закрыть D2XX-хэндл ДО сброса — ровно один раз через take()+Drop
        drop(self.ft.take());
        usb_full_reset()?;
        // перeнумерация/инициализация PROM-загрузчика занимает несколько секунд;
        // D2XX в это время отвечает DEVICE_NOT_OPENED — набираемся терпения
        std::thread::sleep(Duration::from_millis(1500));
        let mut opened = None;
        for attempt in 0..6u8 {
            match Self::open() {
                Ok(d) => {
                    opened = Some(d);
                    break;
                }
                Err(e) => {
                    log(format!("реабилитация: ожидание прибора, попытка {attempt}: {e}"));
                    if attempt == 5 {
                        return Err(e);
                    }
                    std::thread::sleep(Duration::from_millis(900));
                }
            }
        }
        *self = opened.ok_or(Error::DeviceNotFound)?;
        self.state = keep_state;         // сервер считает, что Run продолжается
        self.apply_settings(&keep)?; // вернуть пользовательские настройки
        Ok(())
    }

    /// Разведка «прибор уже в режиме осциллографа?» без бит-бэнга: латентность
    /// 44, OFF→ON словом и попытка прочитать настоящий кадр (`decode_capture`
    /// отсекает филлер `31 60` прошивчика). Успех = образ в SRAM жив, повторная
    /// загрузка не нужна. Два кадра подряд читаем, чтобы первый мог быть
    /// хвостом прошлого вооружения.
    fn probe_scope(ft: &mut Ftdi) -> Result<bool> {
        ft.set_latency_timer(Duration::from_millis(44))
            .map_err(map_err)?;
        let spec = ProtocolSpec::cold_start();
        let settings = protocol::build_settings(
            protocol::PANEL_DEFAULT_VDIV,
            protocol::PANEL_DEFAULT_TIME,
            TrgSource::Ch1,
        );
        let [cw_off, cw_on] = protocol::encode_rearm(&spec, &settings)?;
        for attempt in 0..2u8 {
            // записи здесь могут упереться в таймаут (FPGA не стробирует WR#) —
            // это штатный путь PROM-загрузчика: молча отдаём управление загрузке
            if ft.write_all(&cw_off).is_err() {
                log(format!("probe #{attempt}: запись OFF не прошла — идём путём загрузчика"));
                break;
            }
            std::thread::sleep(Duration::from_millis(30));
            Self::drain_rx(ft)?;
            if ft.write_all(&cw_on).is_err() {
                log(format!("probe #{attempt}: запись ON не прошла — идём путём загрузчика"));
                break;
            }
            let started = Instant::now();
            let mut ready = false;
            loop {
                let qs = ft.queue_status().map_err(map_err)?;
                if qs >= READY_BYTES {
                    ready = true;
                    break;
                }
                if started.elapsed() >= Duration::from_millis(700) {
                    break;
                }
                std::thread::sleep(POLL_STEP);
            }
            if !ready {
                log(format!(
                    "probe #{attempt}: прибор не откликнулся кадром за 700 мс — нужен загрузчик"
                ));
                break;
            }
            let mut buf = vec![0u8; CAPTURE_PACKET];
            if ft.read_all(&mut buf).is_err() {
                continue;
            }
            let mut id = [0u8; 1];
            let _ = ft.read(&mut id);
            if protocol::decode_capture(&buf).is_some() {
                log("probe: прибор уже в режиме осциллографа — загрузка не нужна".to_string());
                return Ok(true);
            }
            log(format!(
                "probe #{attempt}: ответ — не кадр (прошивчик или залипшее состояние)"
            ));
        }
        Self::drain_rx(ft)?;
        Ok(false)
    }

    /// Ритуал FUN_004bbbb8: `SetBitMode(0x07,on)` → одиночные `FF FF FD F7`,
    /// между ними `GetBitMode` (DONE = бит3). Чтения ИНФОРМАЦИОННЫЕ: на Linux
    /// клоне GBM врёт, и в новой модели DONE вообще не критерий — грузим
    /// ВСЕГДА. По возврату бит-бэнг включён (в нём же идёт загрузка).
    fn bitbang_vendor_init(ft: &mut Ftdi) -> Result<()> {
        ft.set_bit_mode(BB_MASK, BitMode::AsyncBitbang)
            .map_err(map_err)?;
        for (i, frame) in protocol::encode_vendor_init(&ProtocolSpec::default())
            .iter()
            .enumerate()
        {
            ft.write_all(frame).map_err(map_err)?;
            let byte = frame[0];
            match ft.bit_mode() {
                Ok(pins) => log(format!(
                    "vendor init #{i} [{byte:02X}] → GetBitMode=0x{pins:02X} DONE(bit3)={}",
                    (pins >> 3) & 1
                )),
                Err(e) => log(format!(
                    "vendor init #{i} [{byte:02X}] → GetBitMode недоступен: {e}"
                )),
            }
        }
        Ok(())
    }

    /// CONVERTED-образ: env `PCSU_FIRMWARE_CW` (готовый .cw из дампа RAM) или
    /// генерация из встроенного st_m.bit — драйвер не зависит от внешних файлов.
    fn firmware_image() -> Result<Vec<u8>> {
        match std::env::var(FIRMWARE_CW_ENV)
            .ok()
            .filter(|p| !p.trim().is_empty())
        {
            Some(path) => std::fs::read(&path).map_err(|e| {
                Error::Usb(format!("{FIRMWARE_CW_ENV}={path}: не удалось прочитать {e}"))
            }),
            None => Ok(protocol::gen_cw_image()),
        }
    }

    /// Загрузка CONVERTED-образа в SRAM (цикл FUN_004bbbb8): encode LSB-first
    /// чанками по [`LOAD_CHUNK_BUS`] шинных байт, между чанками НЕ спать;
    /// после последнего чанка выдержать `total/1000 + 50 мс` прежде чем гасить
    /// бит-бэнг (иначе хвост потока зарежется сменой режима), затем
    /// пост-настройки точно по трассе.
    fn load_firmware_image(ft: &mut Ftdi) -> Result<()> {
        let cw = Self::firmware_image()?;
        if cw.len() != protocol::CW_IMAGE_LEN {
            log(format!(
                "размер CW-образа {} ≠ эталонных {} — грузим как есть",
                cw.len(),
                protocol::CW_IMAGE_LEN
            ));
        }
        let total_bus = cw.len() * 16;
        log(format!(
            "загрузка образа в SRAM: {} Б → {total_bus} байт шины чанками по {LOAD_CHUNK_BUS:#X}",
            cw.len()
        ));
        for chunk in cw.chunks(LOAD_CHUNK_BUS / 16) {
            let encoded = protocol::encode_cw_image(chunk);
            ft.write_all(&encoded).map_err(|e| {
                let _ = ft.set_bit_mode(BB_MASK, BitMode::Reset);
                map_err(e)
            })?;
        }
        // известная грабля буферизации FT_Write: ждём, пока поток стечёт на
        // шину, прежде чем SetBitMode(Reset)
        std::thread::sleep(Duration::from_millis(
            u64::try_from(total_bus).unwrap_or(u64::MAX) / 1000 + 50,
        ));
        run_post_setup(ft)?;
        log("прошивка завершена; прибор в FIFO-режиме, бит-бэнг выключен до его перезагрузки");
        Ok(())
    }

    /// Выдержка перед OFF-записью: сразу за стробом ON/A878 FPGA её не переносит.
    fn settle_after_strobe(&self) {
        const GAP: Duration = Duration::from_millis(20);
        let e = self.last_strobe.elapsed();
        if e < GAP {
            std::thread::sleep(GAP - e);
        }
    }

    /// Доступ к живому хэндлу; None значит «прибор закрыт» (неудачная
    /// реабилитация) — capture_once тогда сам откроет заново.
    fn ft(&mut self) -> Result<&mut Ftdi> {
        self.ft.as_mut().ok_or(Error::DeviceNotFound)
    }

    /// Команда = обычная bulk-запись кадра (25/66 Б) в FIFO-режиме. Никакого
    /// бит-бэнга и пауз: после инициализации шина молчит, порядок сохраняет
    /// драйвер (вендор писал кадры подряд без задержек).
    fn write_frame(&mut self, frame: &WireFrame) -> Result<()> {
        self.ft()?.write_all(frame).map_err(map_err)
    }

    /// Дренаж RX до тишины. Только для начальной очистки и рассинхрона —
    /// Purge/Reset между кадрами запрещены.
    fn drain_rx(ft: &mut Ftdi) -> Result<()> {
        let mut buf = [0u8; 4096];
        let deadline = Instant::now() + Duration::from_millis(300);
        loop {
            let qs = ft.queue_status().map_err(map_err)?;
            if qs == 0 {
                return Ok(());
            }
            if Instant::now() >= deadline {
                log("drain_rx: трафик не кончается за 300 мс — оставляем как есть");
                return Ok(());
            }
            let n = usize::min(qs, buf.len());
            let _ = ft.read(&mut buf[..n]);
        }
    }

    /// Чистое вооружение как на клике Run у вендора: OFF → дренаж → ON.
    /// ON «по ходу» (без OFF) писать нельзя — поток рассинхронизируется.
    fn rearm_clean(&mut self, cw_off: &WireFrame, cw_on: &WireFrame) -> Result<()> {
        // OFF не раньше выдержки после последнего ON — иначе FPGA залипает
        // (brutal-тест 11.12: RUN/Stop сразу за apply с его финальным ON)
        self.settle_after_strobe();
        let ft = self.ft()?;
        ft.write_all(cw_off).map_err(map_err)?;
        std::thread::sleep(Duration::from_millis(30));
        Self::drain_rx(ft)?;
        ft.write_all(cw_on).map_err(map_err)?;
        Ok(())
    }

    /// Один кадр по RUN-циклу трассы: `CW(b13=0)` → поллинг QS ≥ 8192 (шаг
    /// 5 мс, таймаут min(caller, 2 с)) → `Read(8192)` → `Read(1)` = ID →
    /// `CW(b13=1)`. Purge между кадрами запрещён; при рассинхроне (`31 60`
    /// в начале окна) — полный дренаж и переввооружение.
    fn capture_once(&mut self, timeout: Duration) -> Result<(Vec<u8>, Vec<u8>)> {
        if self.ft.is_none() {
            // хэндл закрыт после неудачной реабилитации (или прибор вытыкали
            // из USB и воткнули обратно) — открываемся заново сами
            log("хэндл закрыт — открываю прибор заново".to_string());
            let keep = self.settings.clone();
            let keep_state = self.state;
            *self = Self::open()?;
            self.state = keep_state;
            if self.fresh_load {
                self.apply_settings(&keep)?;
            } else {
                self.armed = false; // вооружит ниже rearm_clean
            }
        }
        let [mut cw_off, mut cw_on] = protocol::encode_rearm(&self.spec, &self.settings)?;
        // Базовое окно = max(2 с, 2×запись + 1 с). На 10ms/div прибор честно
        // выдаёт ~1.4 к/с, а с триггером от висящего щупа интервалы скачут до
        // нескольких секунд: каждое ложное «QS не растёт» обрывает запись и
        // ливлоком гоняет лестницу. Поэтому окно удваивается после каждого
        // медленного кадра (до 20 с) и возвращается к базе после быстрого.
        let record_ms = (self.settings.t_per_div_s() * 10.0 * 1000.0) as u64;
        let base = FRAME_TIMEOUT.max(Duration::from_millis(record_ms * 2 + 1000));
        // взведённый внешний/шумовой триггер: кадр вправе не приходить секунды,
        // базовое окно сразу шире, иначе лестница душит ожидание фронта
        let base = if self.settings.trgon { base.max(Duration::from_secs(8)) } else { base };
        // с взведённым триггером тишина до полуминуты — НОРМА (нет фронта),
        // потолок окна шире, лестница трогает прибор только по-настоящему оглохшем
        let cap = if self.settings.trgon { Duration::from_secs(30) } else { Duration::from_secs(20) };
        let backoff = base.saturating_mul(1u32 << self.slow_frames.min(3));
        let poll_timeout = backoff.min(cap).min(timeout.max(base));
        let mut buf = vec![0u8; CAPTURE_PACKET];
        loop {
            if !self.armed {
                // после open/run/desync: вооружить кадр как вендор на клике Run:
                // OFF → дренаж → ON (ON «поверх» живого потока нельзя).
                self.rearm_clean(&cw_off, &cw_on)?;
                self.armed = true;
                self.last_strobe = Instant::now();
            }
            let mut started = Instant::now();
            let mut wait = Duration::ZERO;
            let mut esc = 0u8; // эскалация: 0=ждём, 1=rearm, 2=реабилитация, 3=Err
            loop {
                let qs = self.ft()?.queue_status().map_err(map_err)?;
                if qs >= READY_BYTES {
                    wait = started.elapsed();
                    break;
                }
                if started.elapsed() >= poll_timeout {
                    let stage = if self.settings.trgon { 0u8 } else { esc };
                    match stage {
                        0 => {
                            // Тишина: полное переприменение текущих настроек
                            // (регистры + 0878→A878). Наблюдено 11.12: OFF→ON-переввооружение
                            // OFF→ON залипший прибор не поднимает, а группа с
                            // записью регистров (триггерный уровень!) — оживает.
                            log("QS не растёт — переприменяю настройки (OFF→регистры→ON)");
                            let cur = self.settings.clone();
                            self.apply_settings(&cur)?;
                        }
                        1 => {
                            // OFF→ON не оживил: закрываем и открываем прибор
                            // заново (именно так оживал перезапуск сервера).
                            log("переввооружение не помогло — мягкое перeоткрытие");
                            self.soft_reopen()?;
                            let [o, n] = protocol::encode_rearm(&self.spec, &self.settings)?;
                            cw_off = o;
                            cw_on = n;
                            // rearm_clean ЗДЕСЬ запрещён: apply_settings внутри
                            // реабилитации только что стробнул A878, а OFF через
                            // микросекунду после строба и ломает FPGA (11.12).
                            // Кадр уже вооружён — просто ждём.
                        }
                        2 => {
                            // и это молчит: полный сброс USB ядром (RECONFIG) +
                            // загрузка образа с чистого FPGA.
                            log("перeоткрытие не помогло — жёсткая реабилитация");
                            self.hard_recover()?;
                            let [o, n] = protocol::encode_rearm(&self.spec, &self.settings)?;
                            cw_off = o;
                            cw_on = n;
                            // то же: A878 из apply уже вооружил кадр, OFF-вставка не нужна
                        }
                        _ => {
                            log(format!(
                                "прибор молчит даже после реабилитации: {qs} из {READY_BYTES} байт за {} мс",
                                poll_timeout.as_millis()
                            ));
                            return Err(Error::Timeout);
                        }
                    }
                    // Взведённый триггер без фронта молчит законно: тяжёлую
                    // эскалацию (перeоткрытие, USB-сброс) замораживаем на
                    // переприменении — оно и есть штатный вендорский пинок.
                    if !self.settings.trgon { esc += 1; }
                    // тишина подряд = растущее терпение (ждём фронт триггера,
                    // а не душим перeвооружениями); сбросится первым быстрым кадром
                    self.slow_frames = (self.slow_frames + 1).min(3);
                    started = Instant::now();
                }
                std::thread::sleep(POLL_STEP);
            }
            if self.ft()?.read_all(&mut buf).is_err() {
                continue; // редкий сбой чтения — цикл сначала
            }
            match protocol::decode_capture(&buf) {
                Some(pair) => {
                    // порядок вендора из runloop-трассы: R(кадр) → W(OFF) → R(1 ID) → W(ON)
                    self.write_frame(&cw_off)?;
                    let mut id = [0u8; 1];
                    if !matches!(self.ft()?.read(&mut id), Ok(1)) {
                        log("ID-байт не прочитан — дренаж и переввооружение");
                        Self::drain_rx(self.ft()?)?;
                        self.armed = false;
                        continue;
                    }
                    self.write_frame(&cw_on)?; // вооружение следующего кадра
                    self.last_strobe = Instant::now();
                    // адаптивное окно: медленный кадр → терпение вдвое больше,
                    // быстрый → обратно к базе
                    self.slow_frames = if wait > base {
                        (self.slow_frames + 1).min(3)
                    } else {
                        0
                    };
                    return Ok(pair);
                }
                None => {
                    log("окно сдвинуто (31 60 в начале пакета) — полный дренаж и переввооружение");
                    Self::drain_rx(self.ft()?)?;
                    self.armed = false;
                }
            }
        }
    }

    /// Метаданные текущего канала для пересчёта отсчётов в мВ.
    fn meta(&self) -> FrameMeta {
        let tdiv = TIME_T_PER_DIV_S[self.settings.time as usize];
        FrameMeta {
            sample_rate_hz: SAMPLES_PER_CHANNEL as f64 / (tdiv * 10.0),
            full_scale_mv: VDIV_MV_PER_DIV[self.settings.vdiv1 as usize],
            ground_level: f64::from(i32::from(self.settings.ypos1) + 0x80),
        }
    }

    /// apply=0 — снять вооружение (стоп-кадры вендора в трассе).
    fn disarm(&mut self) -> Result<()> {
        if self.armed {
            self.settle_after_strobe(); // та же выдержка перед OFF
            let stop = protocol::encode_stop(&self.spec, &self.settings)?;
            self.write_frame(&stop)?;
            self.armed = false;
        }
        Ok(())
    }
}

impl Device for PcsuUsb {
    fn info(&self) -> DeviceInfo {
        self.info.clone()
    }

    fn state(&self) -> RunState {
        self.state
    }

    fn settings(&self) -> Settings {
        self.settings.clone()
    }

    fn apply_settings(&mut self, settings: &Settings) -> Result<()> {
        // ETS time-индексы (15..=18) кодируются ошибкой до всякой записи
        let frames = protocol::encode_apply_settings(&self.spec, settings)?;
        let mut s = settings.clone();
        s.validate();
        // Группу конфигурации пишем ТОЛЬКО на остановленной оцифровке: поверх
        // живого потока она залипает командный FIFO — тот самый «оглох» 11.12.
        // OFF → дренаж, затем группа и apply-пара (0878→A878, A878 вооружает).
        let time_changed = self.settings.time != s.time;
        let [cw_off, _cw_on] = protocol::encode_rearm(&self.spec, &self.settings)?;
        self.settle_after_strobe(); // OFF не раньше выдержки после последнего ON
        self.write_frame(&cw_off)?;
        std::thread::sleep(Duration::from_millis(30));
        Self::drain_rx(self.ft()?)?;
        self.settings = s;
        // группа пишется с дренажом между OFF и ON ровно как rearm_clean:
        // хвоста текущей записи быть не должно — иначе FPGA залипает
        let (last, head) = frames.split_last().ok_or(Error::Protocol("пустая apply-группа".into()))?;
        for f in head {
            self.write_frame(f)?; // reg, reg, reg, CW(apply=0) — как в трассе
        }
        std::thread::sleep(Duration::from_millis(30));
        Self::drain_rx(self.ft()?)?;
        self.write_frame(last)?; // CW(apply=1): b31+b29 — вооружает заново
        self.armed = true; // финальный A878 уже вооружил очередной кадр
        self.last_strobe = Instant::now();
        if time_changed {
            self.slow_frames = 0; // новая развёртка — окно заново с базы
        }
        Ok(())
    }

    fn run(&mut self) -> Result<()> {
        // клик Run у вендора: OFF → дренаж хвостов → ON. Именно так, даже
        // если поток уже течёт (ON «поверх» потока рассинхронизирует FPGA).
        let [cw_off, cw_on] = protocol::encode_rearm(&self.spec, &self.settings)?;
        self.rearm_clean(&cw_off, &cw_on)?;
        self.armed = true;
        self.last_strobe = Instant::now();
        self.state = RunState::Running;
        Ok(())
    }

    fn stop(&mut self) -> Result<()> {
        self.disarm()?;
        self.state = RunState::Stopped;
        Ok(())
    }

    fn single(&mut self) -> Result<()> {
        Self::drain_rx(self.ft()?)?;
        self.armed = false; // capture_once сам вооружит CW(b13=1) перед чтением
        self.state = RunState::Single;
        Ok(())
    }

    fn read_frame(&mut self, timeout: Duration) -> Result<Frame> {
        if self.state == RunState::Stopped {
            return Err(Error::State("захват не запущен (Stop)".into()));
        }
        let (ch1, ch2) = self.capture_once(timeout)?;
        let meta = self.meta();
        if self.state == RunState::Single {
            self.state = RunState::Stopped;
            self.disarm()?;
        }
        Ok(Frame {
            seq: 0, // нумерует сервер
            sample_rate_hz: meta.sample_rate_hz,
            full_scale_mv: meta.full_scale_mv,
            ground_level: meta.ground_level,
            trigger_index: TRIGGER_SAMPLE_INDEX,
            ch1,
            ch2,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Мок пост-настроек: пишет имя шага (с аргументами) и умеет падать.
    struct StepMock {
        done: Vec<String>,
        fail_at: Option<usize>,
    }

    impl StepMock {
        fn step(&mut self, name: &str) -> Result<()> {
            if self.fail_at.is_some_and(|i| i == self.done.len()) {
                self.done.push(format!("{name}!"));
                return Err(Error::Usb("мок-ошибка".into()));
            }
            self.done.push(name.to_string());
            Ok(())
        }
    }

    impl PostSteps for StepMock {
        fn bitmode_off(&mut self) -> Result<()> {
            self.step("bitmode_off")
        }
        fn purge_tx(&mut self) -> Result<()> {
            self.step("purge_tx")
        }
        fn reset(&mut self) -> Result<()> {
            self.step("reset")
        }
        fn retry_count(&mut self, count: u32) -> Result<()> {
            self.step(&format!("retry_count_{count}"))
        }
        fn latency_ms(&mut self, ms: u64) -> Result<()> {
            self.step(&format!("latency_ms_{ms}"))
        }
        fn usb_params(&mut self, in_size: u32, out_size: u32) -> Result<()> {
            self.step(&format!("usb_params_{in_size}_{out_size}"))
        }
    }

    /// Порядок пост-настроек обязан совпадать с эталонной трассой 11.12.
    #[test]
    fn post_setup_order_matches_trace() {
        let mut m = StepMock {
            done: Vec::new(),
            fail_at: None,
        };
        run_post_setup(&mut m).unwrap();
        assert_eq!(
            m.done,
            [
                "bitmode_off",
                "purge_tx",
                "reset",
                "retry_count_1000",
                "latency_ms_44",
                "usb_params_8512_256",
            ]
        );
    }

    #[test]
    fn post_setup_stops_on_first_error() {
        let mut m = StepMock {
            done: Vec::new(),
            fail_at: Some(2), // reset падает
        };
        assert!(run_post_setup(&mut m).is_err());
        assert_eq!(m.done, ["bitmode_off", "purge_tx", "reset!"]);
    }

    /// Конвертер st_m.bit → CONVERTED живёт в protocol; здесь — проверка,
    /// что загрузчик накормит ровно им и что разбивка на чанки совпадает с
    /// трассой: 26 × FT_Write(32768) + FT_Write(26592).
    #[test]
    fn firmware_stream_chunking_matches_trace() {
        let cw = protocol::gen_cw_image();
        assert_eq!(cw.len(), protocol::CW_IMAGE_LEN);
        let chunks: Vec<usize> = cw
            .chunks(LOAD_CHUNK_BUS / 16)
            .map(|c| c.len() * 16)
            .collect();
        assert_eq!(chunks.iter().copied().sum::<usize>(), 878_560);
        assert_eq!(chunks.len(), 27);
        assert!(
            chunks[..26].iter().all(|&n| n == 32_768),
            "26 чанков по 0x8000 как в трассе"
        );
        assert_eq!(chunks[26], 26_592, "хвостовой чанк из трассы");
    }
}
