//! Реальный USB-бэкенд через FTDI D2XX (feature `usb`, crate `libftd2xx`).
//!
//! ФИНАЛЬНАЯ модель протокола (эталонная трасса холодного запуска
//! `cold_run_1212_ok_today.log` + разбор FUN_004bbbb8/FUN_004bbd68,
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
//! (например /home/dsh/scope/pclab/st_m_golden.cw).

use std::time::{Duration, Instant};

use libftd2xx::{BitMode, Ftdi, FtdiCommon};

use crate::usbraw::Usb;

use crate::config::Settings;
use crate::config::{TrgSource, TIME_T_PER_DIV_S, VDIV_MV_PER_DIV};
use crate::device::{DeviceInfo, Device, RunState};
use crate::frame::{Frame, FrameMeta, SAMPLES_PER_CHANNEL, TRIGGER_SAMPLE_INDEX};
use crate::protocol::{self, ProtocolSpec, WireFrame};
use crate::{Error, Result};

/// Полётный самописец: метка каждой записи/чтения + QS в момент действия.
/// Включается переменной окружения PCSU_WIRE=1 (для разбора залипаний).
pub(crate) fn wire_on() -> bool {
    use std::sync::OnceLock;
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("PCSU_WIRE").is_some())
}
fn wlog(tag: &str, qs: usize) {
    if wire_on() {
        eprintln!("WIRE {} t{:?} {tag} qs={qs}",
            crate::epoch_ms(), std::thread::current().id());
    }
}
fn wire_tag(f: &[u8]) -> String {
    if f.first() == Some(&0xfd) {
        format!("REG {}", f.iter().take(4).map(|b| format!("{b:02X}")).collect::<String>())
    } else {
        // управляющее слово: пары по 2 байта, MSB первого слова = b31…; b31=пары[0], b29=пары[2]
        let bit = |i: usize| match (f.get(2 * i), f.get(2 * i + 1)) {
            (Some(&0xff), Some(&0xfd)) => '1',
            (Some(&0xfe), Some(&0xfc)) => '0',
            _ => '?',
        };
        format!("CW a{} s{}", bit(0), bit(2))
    }
}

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

/// Latency timer чипа: вендор ставит 44 мс. На Windows D2XX байты OUT-очереди
/// стекают на шину именно этими тиками — паузы между стробами растягиваются
/// наугад, и OFF/ON приходят не там, где их ждёт FPGA. PCSU_LATENCY_MS (1..=255)
/// позволяет крутить значение без пересборки; молчаливый дефолт — вендорские 44.
pub fn latency_setting_ms() -> u64 {
    std::env::var("PCSU_LATENCY_MS")
        .ok()
        .and_then(|v| v.trim().parse::<u64>().ok())
        .filter(|v| (1..=255).contains(v))
        .unwrap_or(44)
}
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

/// FT_SetResetPipeRetryCount для канала D2XX (обёртки в crate нет).
#[cfg(feature = "usb")]
pub(crate) fn ffi_retry_count(ft: &mut libftd2xx::Ftdi, count: u32) -> Result<()> {
    let status = unsafe { FT_SetResetPipeRetryCount(FtdiCommon::handle(ft), count) };
    if status != 0 {
        log(format!("SetResetPipeRetryCount({count}) вернул статус {status} — продолжаем"));
    }
    Ok(())
}

pub(crate) fn map_err(e: impl std::fmt::Display) -> Error {
    Error::Usb(e.to_string())
}

pub(crate) fn log(msg: impl std::fmt::Display) {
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
    s.latency_ms(latency_setting_ms())?; // SetLatencyTimer(44)
    s.usb_params(8512, 256) // SetUSBParameters(8460→8512, 256)
}

impl PostSteps for Usb {
    fn bitmode_off(&mut self) -> Result<()> { Usb::bitmode_off(self) }
    fn purge_tx(&mut self) -> Result<()> { Usb::purge_tx(self) }
    fn reset(&mut self) -> Result<()> { Usb::reset_channel(self) }
    fn retry_count(&mut self, count: u32) -> Result<()> { Usb::retry_count(self, count) }
    fn latency_ms(&mut self, ms: u64) -> Result<()> { Usb::latency_ms(self, ms) }
    fn usb_params(&mut self, in_size: u32, out_size: u32) -> Result<()> {
        Usb::usb_params(self, in_size, out_size)
    }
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
    ft: Option<Usb>,
    spec: ProtocolSpec,
    settings: Settings,
    state: RunState,
    info: DeviceInfo,
    /// true — прибор вооружён (CW(b13=1) отправлен, поток кадра течёт/потечёт).
    armed: bool,
    /// момент последней строб-записи (ON/A878): OFF «поверх» сразу за стробом
    /// ломает FPGA (замерено 11.12), поэтому перед любой OFF ждём выдержку.
    last_strobe: Instant,
    /// подряд перeоткрытий, после которых поток так и не пошёл густо
    /// (11.12 вечер: болото из одиночных кадров сбрасывало эскалацию, и
    /// лестница вечно крутилась на мягком лечении)
    failed_reopens: u8,
    /// моменты последних перeоткрытий канала: после ночи прибор может
    /// деградировать — оживает на 5-10 с после soft_reopen, густой поток
    /// обнуляет failed_reopens, и лестница вечно крутится на мягком лечении
    /// (замер 12.12 утра: 8 перeоткрытий за 3 минуты). Три перeоткрытия
    /// внутри двух минут = жёсткая реабилитация с перезагрузкой образа.
    reopen_times: Vec<Instant>,
    /// подряд окон, сдвинутых на служебные пары `31 60`: прибор отвечает
    /// только заполнителем и дренаж не помогает — это залипание, его надо
    /// вести по той же лестнице, а не крутить «дренаж→переввооружение»
    /// бесконечно (замер 12.12: ровно такой вечный цикл стоял на libusb)
    desync_streak: u8,
    /// момент последнего принятого кадра — «густой» поток обнуляет счётчик
    last_frame_at: Instant,
    /// когда последний раз стробили apply в межкадровом окне — слишком
    /// частые OFF→регистры→ON вешают FPGA (шквал 80 мс, замер 11.12)
    last_apply: Instant,
    /// true — при последнем open() образ загружался заново (регистры прибора
    /// сброшены, нужен apply); false — SRAM-конфиг уцелел,применение не обязательно.
    fresh_load: bool,
    /// подряд «медленных» кадров (дольше базового poll-окна) — окно ожидания
    /// следующего кадра удваивается, пока не дойдёт до потолка cap: на
    /// длинных развёртках и с внешним триггером кадр вправе идти секундами,
    /// паниковать и перевооружать его нельзя — сами и убиваем.
    slow_frames: u8,
    /// настройки, ожидающие межкадрового окна (применяются после ID перед ON)
    pending_apply: Option<Settings>,
    /// последний прочитанный ID-байт кадра: служебный байт прибора кодирует его
    /// реальную конфигурацию; смена без нашей команды = рассинхрон модели.
    last_id: Option<u8>,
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
        // Канал выбираем по PCSU_BACKEND: d2xx (вендорская библиотека) или
        // libusb напрямую (эксперимент 11.12: залипания чинит только reopen,
        // то есть мёрзнет внутреннее состояние D2XX-слоя).
        let mut ft = Usb::open_auto(&crate::usb_serial())?;
        // вечных блокировок не держим: подвешенную запись/чтение рвёт таймаутом,
        // разбираться будет лестница эскалации в capture_once
        // запись — 2 с: на Windows при выдёргивании кабеля FT_Write иначе висит
        // до бесконечности, а лестница реабилитации за писателем не придёт
        ft.set_timeouts(Duration::from_secs(5), Duration::from_secs(2))?;

        // --- ритуал из трассы, ничего лишнего
        ft.reset_channel()?;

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

        let backend = ft.backend_name();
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
                backend,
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
            last_strobe: Instant::now(),
            last_apply: Instant::now(),
            failed_reopens: 0,
            reopen_times: Vec::new(),
            desync_streak: 0,
            last_frame_at: Instant::now(), // probe-ON только что стробнул
            fresh_load: !alive,
            slow_frames: 0,
        last_id: None,
        pending_apply: None,
        })
    }

    /// Реабилитация №1 (мягкая): закрыть хэндл и открыть заново — ровно то,
    /// что делал перезапуск сервера, когда «оглохший» прибор оживал сам.
    /// open() сам решает: SRAM-образ жив → probe-alive, стёрт → полная загрузка.
    pub fn soft_reopen(&mut self) -> Result<()> {
        log("реабилитация #1: закрытие и повторное открытие прибора".to_string());
        let keep = self.settings.clone();
        let keep_state = self.state;
        // open() обнуляет поля — а счётчики лестницы обязаны пережить
        // перeоткрытие, иначе эскалация никогда не доходит до жёсткой
        // ступени (замер 12.12: soft_reopen стирал failed_reopens и
        // reopen_times, окно серий всегда оставалось равно 1)
        let keep_fr = self.failed_reopens;
        let keep_rt = std::mem::take(&mut self.reopen_times);
        let keep_ds = self.desync_streak;
        let keep_sf = self.slow_frames; // терпение переносим как есть:
                                        // «медленный кадр после перeоткрытия»
                                        // был следствием незаряженного ON,
                                        // теперь сверху всегда rearm_clean
                                        // (12.12: max(2) глушил быстрый
                                        // ladder и топил marginal-канал)
        drop(self.ft.take()); // единственный FT_Close: Drop старого Ftdi;
                              // повторный close по переиспользованному номеру
                              // хэндла убил бы свежий контекст (проверено live)
        std::thread::sleep(Duration::from_millis(500));
        *self = Self::open()?;
        self.state = keep_state;
        self.failed_reopens = keep_fr;
        self.reopen_times = keep_rt;
        self.desync_streak = keep_ds;
        self.slow_frames = keep_sf;
        if self.fresh_load {
            self.apply_settings(&keep)?;
                } else {
            // SRAM-конфиг уцелел (probe получил кадр). Armed оставляем false:
            // probe забирает кадр целиком, но на D2XX-канале прибор после
            // чужого чтения буфера молчит до следующего ON-строба (замер
            // 11.12: armed=true даёт «тишина QS=0» и бесконечный круг
            // перeоткрытий). capture_once вооружит штатно: OFF→тишина→ON.
            self.armed = false;
        }
        Ok(())
    }

    /// Реабилитация №2 (жёсткая): полный USB-сброс ядром + перeоткрытие.
    pub fn hard_recover(&mut self) -> Result<()> {
        log("реабилитация: полный USB-сброс (RECONFIG) + загрузка образа".to_string());
        let keep = self.settings.clone();
        let keep_state = self.state;
        // закрыть D2XX-хэндл ДО сброса — ровно один раз через take()+Drop.
        // На Linux сброс делает sysfs/ioctl (хэндл не нужен), на Windows его
        // делает сам драйвер D2XX — FT_ResetDevice, это тот же port reset
        // (RECONFIG FPGA, стирание SRAM), только из закрытого хэндла не выйти.
        let ft = self.ft.take();
        #[cfg(unix)]
        {
            drop(ft);
            usb_full_reset()?;
        }
        #[cfg(not(unix))]
        {
            let mut ft = ft.ok_or(Error::DeviceNotFound)?;
            ft.reset_channel()?; // FT_ResetDevice: полный сброс устройства
            drop(ft);
        }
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
        self.failed_reopens = 0;
        self.reopen_times.clear();
        self.desync_streak = 0;
        self.slow_frames = 2;
        self.apply_settings(&keep)?; // вернуть пользовательские настройки
        Ok(())
    }

    /// Разведка «прибор уже в режиме осциллографа?» без бит-бэнга: латентность
    /// 44, OFF→ON словом и попытка прочитать настоящий кадр (`decode_capture`
    /// отсекает филлер `31 60` прошивчика). Успех = образ в SRAM жив, повторная
    /// загрузка не нужна. Два кадра подряд читаем, чтобы первый мог быть
    /// хвостом прошлого вооружения.
    fn probe_scope(ft: &mut Usb) -> Result<bool> {
        ft.latency_ms(latency_setting_ms())?;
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
    fn bitbang_vendor_init(ft: &mut Usb) -> Result<()> {
        ft.bitmode_set(BB_MASK, true);
        for (i, frame) in protocol::encode_vendor_init(&ProtocolSpec::default())
            .iter()
            .enumerate()
        {
            ft.write_all(frame)?;
            let byte = frame[0];
            match ft.get_bit_mode() {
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
    fn load_firmware_image(ft: &mut Usb) -> Result<()> {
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
                let _ = ft.bitmode_off();
                e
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

    /// Диагностика USB-канала (для libusb — HALT-биты EP и пробная запись).
    pub fn diag(&mut self) -> String {
        match self.ft.as_mut() {
            Some(ft) => ft.diag(),
            None => "канал закрыт".into(),
        }
    }

    /// Тяжёлый гаечный пинок залипшему FPGA: mode = halt | modem | sio |
    /// reclaim — разные варианты «пнуть» канал, не закрывая хэндл; затем
    /// свежий OFF→ON words текущей конфигурации.
    pub fn wrench_mode(&mut self, mode: &str) -> Result<String> {
        let before = self.diag();
        {
            let ft = self.ft()?;
            match mode {
                "halt" => ft.halt_clear()?,
                "sio" => ft.chip_reset()?,
                "reclaim" => ft.reclaim()?,
                _ => ft.modem_pulse()?,
            }
        }
        std::thread::sleep(Duration::from_millis(400));
        let [o, n] = protocol::encode_rearm(&self.spec, &self.settings)?;
        {
            let ft = self.ft()?;
            ft.write_all(&o)?;
        }
        std::thread::sleep(Duration::from_millis(60));
        {
            let ft = self.ft()?;
            ft.write_all(&n)?;
        }
        std::thread::sleep(Duration::from_millis(1500));
        let q = self.ft()?.queue_status().unwrap_or(0);
        if q >= READY_BYTES {
            self.armed = true;
        }
        Ok(format!("до: {before}; после импульса RTS/DTR и OFF→ON: QS={q}"))
    }

    /// Выдержка перед OFF-записью: сразу за стробом ON/A878 FPGA её не переносит.
    fn settle_after_strobe(&self) {
        // Выдержка OFF после последнего ON-строба. Самописец 11.12: OFF через
        // ~25 мс после ON (прибор ещё оцифровывает кадр ~10 мс и выкладывает
        // его) вешает ПЛИС с QS=0. 20 мс держали «на авось» — на деградировав-
        // шем за ночи приборе stop→apply почти всегда попадал ровно в окно
        // оцифровки и залипал (замер 12.12: шквал перeоткрытий на каждом
        // переключении). 150 мс = кадр заведомо дописан и выдан, прибор в
        // простое; цена — десятые доли секунды на смену настройки.
        // PCSU_GAP_MS крутит выдержку без пересборки (эксперимент 12.12 по
        // Windows: там записи приходят плотнее, чем через юниксовый usbfs).
        static GAP: std::sync::OnceLock<Duration> = std::sync::OnceLock::new();
        let gap = *GAP.get_or_init(|| {
            std::env::var("PCSU_GAP_MS")
                .ok()
                .and_then(|v| v.trim().parse::<u64>().ok())
                .filter(|v| (20..=2000).contains(v))
                .map(Duration::from_millis)
                .unwrap_or_else(|| Duration::from_millis(150))
        });
        let e = self.last_strobe.elapsed();
        if e < gap {
            std::thread::sleep(gap - e);
        }
    }

    /// Доступ к живому хэндлу; None значит «прибор закрыт» (неудачная
    /// реабилитация) — capture_once тогда сам откроет заново.
    fn ft(&mut self) -> Result<&mut Usb> {
        self.ft.as_mut().ok_or(Error::DeviceNotFound)
    }

    /// Команда = обычная bulk-запись кадра (25/66 Б) в FIFO-режиме. Никакого
    /// бит-бэнга и пауз: после инициализации шина молчит, порядок сохраняет
    /// драйвер (вендор писал кадры подряд без задержек).
    fn write_frame(&mut self, frame: &WireFrame) -> Result<()> {
        let ft = self.ft()?;
        let q = ft.queue_status().unwrap_or(usize::MAX);
        let hx = if wire_on() {
            format!(" {}", frame.iter().map(|b| format!("{b:02x}")).collect::<String>())
        } else {
            String::new()
        };
        wlog(&format!("{}{hx}", wire_tag(frame)), q);
        ft.write_all(frame).map_err(map_err)
    }

    /// Дренаж RX до тишины. Только для начальной очистки и рассинхрона —
    /// Purge/Reset между кадрами запрещены.
    fn drain_rx(ft: &mut Usb) -> Result<()> {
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

    /// Пользовательский цикл применения (11.12): «остановить — записать —
    /// включить». OFF читателя уже остановил оцифровку; ждём, пока стечь
    /// хвосты, пишем панельную пачку reg→0878, затем включаем ровно как
    /// клик Run — OFF→тишина→ON (голый rearm, единственное доказанное
    /// лекарство от залипания). ON сразу за CW0 без промежуточного OFF —
    /// именно этот вариант умирал в щели чаще всего.
    fn apply_stop_start(&mut self, pend: Settings) -> Result<()> {
        let g = protocol::encode_apply_settings(&self.spec, &pend)?;
        Self::wait_quiet(self.ft()?, 100, 600)?; // хвосты прерванной записи должны стечь
        for f in g[..4].iter() {
            self.write_frame(f)?; // три регистра + CW a0 s0 (панельные 0878)
        }
        std::thread::sleep(Duration::from_millis(30)); // пауза диалога, как у вендора
        self.settings = pend;
        let [o, n] = protocol::encode_rearm(&self.spec, &self.settings)?;
        self.rearm_clean(&o, &n)?; // «клик Run»: OFF → тишина → ON
        self.armed = true;
        self.last_strobe = Instant::now();
        Ok(())
    }

    /// Съесть всё, что прибор выдохнул после OFF, и дождаться тишины.
    /// Никаких ошибок: тишина нужна для ровного ON, а не для решения.
    fn drain_silent(ft: &mut Usb, quiet_ms: u64, max_ms: u64) {
        let mut buf = [0u8; 4096];
        let t0 = Instant::now();
        let mut quiet_since: Option<Instant> = None;
        loop {
            let qs = match ft.queue_status() {
                Ok(q) => q,
                Err(_) => return,
            };
            if qs > 0 {
                quiet_since = None;
                let n = usize::min(qs, buf.len());
                let _ = ft.read(&mut buf[..n]);
            } else {
                let since = *quiet_since.get_or_insert_with(Instant::now);
                if since.elapsed() >= Duration::from_millis(quiet_ms) {
                    return;
                }
            }
            if t0.elapsed() >= Duration::from_millis(max_ms) {
                return;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// Ждать, пока прибор замолчит: FIFO пуст не менее quiet_ms подряд
    /// (не дольше max_ms). После OFF прерванная запись ещё вытекает пачками;
    /// писать слова поверх бегущего хвоста — FPGA залипает (самописец 11.12:
    /// в момент ядовитой пачки в FIFO текло 1710 байт вместо чистого нуля).
    fn wait_quiet(ft: &mut Usb, quiet_ms: u64, max_ms: u64) -> Result<()> {
        let mut buf = [0u8; 4096];
        let t0 = Instant::now();
        let mut quiet_since: Option<Instant> = None;
        loop {
            let qs = ft.queue_status().map_err(map_err)?;
            if qs > 0 {
                quiet_since = None;
                let n = usize::min(qs, buf.len());
                let _ = ft.read(&mut buf[..n]);
            } else {
                let since = *quiet_since.get_or_insert_with(Instant::now);
                if since.elapsed() >= Duration::from_millis(quiet_ms) {
                    return Ok(());
                }
            }
            if t0.elapsed() >= Duration::from_millis(max_ms) {
                return Err(crate::Error::Timeout);
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// Чистое вооружение как на клике Run у вендора: OFF → дренаж → ON.
    /// ON «по ходу» (без OFF) писать нельзя — поток рассинхронизируется.
    fn rearm_clean(&mut self, cw_off: &WireFrame, cw_on: &WireFrame) -> Result<()> {
        // OFF не раньше выдержки после последнего ON — иначе FPGA залипает
        // (brutal-тест 11.12: RUN/Stop сразу за apply с его финальным ON)
        self.settle_after_strobe();
        let q = self.ft()?.queue_status().unwrap_or(usize::MAX);
        wlog(&wire_tag(cw_off), q); // «OFF» — rearm шлёт мимо write_frame
        let ft = self.ft()?;
        ft.write_all(cw_off).map_err(map_err)?;
        if let Err(e) = Self::wait_quiet(ft, 100, 600) {
            log(format!("rearm: хвост не стих ({}) — пишем ON как есть", e.reason()));
            Self::drain_rx(ft)?;
        }
        let q = self.ft()?.queue_status().unwrap_or(usize::MAX);
        wlog(&wire_tag(cw_on), q); // «ON»
        let ft = self.ft()?;
        ft.drop_rx(); // окно начинается с ON: старое выкинуто ещё до ON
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
        // раздутое окно — только для взведённого триггера (ожидание фронта);
        // в авто-режиме кадр идёт ~70 мс и «медленный кадр» это уже аномалия:
        // без этого ограничения окно дорастает до 16 с и глотает детект
        // залипания (замер 11.12: 22 с тишины при лестнице +0)
        // С 12.12 терпение растёт и в авто-режиме: деградировавший за ночь
        // прибор отвечает первым кадром не за 70 мс, а за секунды; торопливый
        // rearm обрывает уже летящий кадр (OFF посреди оцифровки) и гоняет
        // лестницу по кругу — самоутрата. slow_frames гаснет первым же
        // быстрым кадром, вчерашнюю резвость он не отнимает.
        let backoff = base.saturating_mul(1u32 << self.slow_frames.min(3));
        let mut poll_timeout = backoff.min(cap).min(timeout.max(base));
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
            let mut restart = false; // тяжёлая ступень кончена — наверх, там вооружат ON
            let mut esc = 0u8; // эскалация: 0=ждём, 1=rearm, 2=реабилитация, 3=Err
            loop {
                let qs = self.ft()?.queue_status().map_err(map_err)?;
                if qs >= READY_BYTES {
                    wait = started.elapsed();
                    break;
                }
                // Живой прибор после ON отвечает первыми байтами за ~150 мс.
                // Если на свежем healthy-канале в авто-режиме через 700 мс в
                // FIFO НОЛЬ БАЙТ — канал залип ещё до оцифровки, и ждать
                // штатные 2+4 с бессмысленно: ступень 0 (OFF→ON) тут не при
                // чём, лечит только перeоткрытие хэндла. Замер 12.12 Windows:
                // 13 с простоя на переключении против ~3 с с этим ранним
                // прыжком. На деградировавшем приборе (slow_frames>0) и со
                // взведённым триггером правило молчит — там тишина законна.
                // Мёртвая тишина (после ON ни байта) видна через 700 мс, и
                // ждать штатные 2+4 с бессмысленно — НО ступени лестницы
                // идут в своём порядке: замер 12.12 Windows показал, что
                // залипание посреди потока чинится именно ступенью 0
                // (OFF→ON), а прыжок сразу на перeоткрытие превращает
                // частые короткие сбои в самоподдерживающийся шторм.
                // Укороченное окно: ступень 0 через 700 мс, ступень 1 через
                // 1500 мс; на совсем деградировавшем приборе (терпение=3)
                // возвращается прежнее долгое ожидание — там нулевой FIFO
                // бывает законным.
                let dead_fast = !self.settings.trgon
                    && self.slow_frames <= 2
                    && qs == 0
                    && esc <= 1;
                let wait_now = if dead_fast {
                    if esc == 0 {
                        Duration::from_millis(700)
                    } else {
                        Duration::from_millis(1500)
                    }
                } else {
                    poll_timeout
                };
                if started.elapsed() >= wait_now {
                    let stage = if self.settings.trgon { 0u8 } else { esc };
                    // после каждой ступени даём прибору всё больше времени:
                    // OFF→ON оживает не мгновенно, торопливая следующая ступень
                    // сама становится ядом (замер 11.12)
                    // после ступени 0 ждём столько же, сколько до неё: OFF→ON
                    // оживает за кадр (~70 мс), долгие паузы только растягивают
                    // простой; удвоение — только перед тяжёлыми ступенями
                    poll_timeout = if stage == 0 {
                        base
                    } else {
                        std::cmp::min(base * 2, Duration::from_secs(8))
                    };
                    log(format!(
                        "тишина: QS={qs}/{READY_BYTES} за {} мс, ступень {stage}                          (esc={esc}, терпение={}, ждали {} мс)",
                        poll_timeout.as_millis(),
                        self.slow_frames,
                        started.elapsed().as_millis()
                    ));
                    match stage {
                        0 => {
                            // Тишина: голый OFF→дренаж→ON. Замер 11.12
                            // полётным самописцем: залипание от OFF посреди
                            // оцифровки лечится именно им, а запись регистров
                            // в залипший прибор только продлевает агонию.
                            log("QS не растёт — перевооружаюсь (OFF→дренаж→ON)");
                            self.rearm_clean(&cw_off, &cw_on)?;
                        }
                        1 => {
                            // rearm не оживил. Замеры 11.12 исчерпывающие: на
                            // живом сервере не лечат ни OFF→ON повторно, ни
                            // purge+FT_ResetDevice, ни снятие HALT/toggle, ни
                            // импульс RTS#/DTR#, ни release/claim того же
                            // хэндла — оживает только ЗАКРЫТЬ И ОТКРЫТЬ ХЭНДЛ
                            // заново (свежий USB fd). Значит залипание живёт в
                            // состоянии открытого хэндла/pipe на стороне хоста,
                            // а не в настройке FPGA: тем же словом, но с нового
                            // хэндла, прибор отвечает мгновенно.
                            let now = Instant::now();
                            self.reopen_times.retain(|t| {
                                now.duration_since(*t) < Duration::from_secs(120)
                            });
                            self.reopen_times.push(now);
                            if self.failed_reopens >= 2 || self.reopen_times.len() >= 3 {
                                // болото: перeоткрытия возвращают по одному
                                // кадру, поток не идёт густо — дальше только
                                // холодная загрузка с RECONFIG. С 12.12 сюда же
                                // ведёт и серия из трёх перeоткрытий за две
                                // минуты: после них густой поток временно чист,
                                // но деградировавший прибор глохнет снова.
                                log("серия перeоткрытий канала — жёсткая реабилитация (перезагрузка образа)");
                                self.hard_recover()?;
                                self.failed_reopens = 0;
                                self.reopen_times.clear();
                            } else {
                                self.failed_reopens += 1;
                                log("перевооружение не помогло — перeоткрываю канал");
                                log(&format!("диагноз канала: {}", self.ft()?.diag()));
                                self.soft_reopen()?;
                            }
                            let [o, n] = protocol::encode_rearm(&self.spec, &self.settings)?;
                            cw_off = o;
                            cw_on = n;
                            // rearm_clean ЗДЕСЬ запрещён: apply_settings внутри
                            // реабилитации только что стробнул A878, а OFF через
                            // микросекунду после строба и ломает FPGA (11.12).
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
                    if stage >= 1 {
                        // Тяжёлую ступень отработали — из внутреннего цикла
                        // НАВЕРХ. Он ON не пишет, а soft_reopen/hard_recover
                        // после себя armed=false оставляют (или A878-строб,
                        // который залипший FPGA не будит): ждать кадр внутри
                        // было бессмысленно, и он ждал ровно то окно терпения
                        // (замер 12.12: 8 с мёртвой тишины после каждого
                        // перeоткрытия на обеих платформах). Наверху rearm_clean
                        // штатно прогонит OFF→тишина→ON со выдержкой settle.
                        restart = true;
                        break;
                    }
                    if !self.settings.trgon { esc += 1; }
                    // тишина подряд = растущее терпение (ждём фронт триггера,
                    // а не душим перeвооружениями); сбросится первым быстрым кадром
                    self.slow_frames = (self.slow_frames + 1).min(3);
                    started = Instant::now();
                }
                std::thread::sleep(POLL_STEP);
            }
            if restart {
                continue; // вооружение кадра наверху внешнего цикла
            }
            let qq = self.ft()?.queue_status().unwrap_or(usize::MAX);
            wlog("R8192", qq);
            if self.ft()?.read_all(&mut buf).is_err() {
                log("read_all кадра не удался — цикл заново");
                continue; // редкий сбой чтения — цикл сначала
            }
            match protocol::decode_capture(&buf) {
                Some(pair) => {
                    // густой поток (кадр за кадром) — значит лечение сработало,
                    // счётчик неудач больше не держит эскалацию
                    if self.last_frame_at.elapsed() < Duration::from_millis(1500) {
                        self.failed_reopens = 0;
                    }
                    self.last_frame_at = Instant::now();
                    self.desync_streak = 0;
                    // порядок вендора из runloop-трассы: R(кадр) → W(OFF) → R(1 ID) → W(ON)
                    self.write_frame(&cw_off)?;
                    let mut id = [0u8; 1];
                    wlog("RID", self.ft()?.queue_status().unwrap_or(usize::MAX));
                    if !matches!(self.ft()?.read(&mut id), Ok(1)) {
                        log("ID-байт не прочитан — дренаж и переввооружение");
                        Self::drain_rx(self.ft()?)?;
                        self.armed = false;
                        continue;
                    }
                    if self.last_id != Some(id[0]) {
                        log(format!("ID-байт кадра сменился: {:02X} → {:02X}",
                            self.last_id.unwrap_or(0), id[0]));
                        self.last_id = Some(id[0]);
                    }
                    // не чаще одного применения в 150 мс: шквал изменений
                    // каждые 80 мс даёт стробы плотнее, чем любой диалог
                    // вендора, и именно он вешает FPGA (замер 11.12)
                    // Точный порядок вендора при клике по панели во время RUN
                    // (re_chain_report §4): сначала штатный ON цикла, и только
                    // потом регистры и apply-пара — все слова при поднятом
                    // b29, ни одного ребра b29 рядом с регистрами. Прежний
                    // слот писал пачку в щель между OFF и ON, то есть
                    // регистры попадали сразу после падения b29 — остаточные
                    // залипания при редких кликах были оттуда (замер 11.12:
                    // клик CH2 через 3 с после CH1 подвешивал оцифровку).
                    // Применение панели во время RUN: сначала штатный ON
                    // цикла, затем (если есть свежий патч) регистры и ОДНО
                    // вооружающее A878. Без слова 2878 — Windows-батарея
                    // 11.12 доказала: 2878 в потоке = лишний строб и WEDGE.
                    // Ротация кадра точно по вендору и рабочему Windows-
                    // отладчику: R(8192) -> R(ID) -> OFF -> ON. Никакого
                    // drop_rx между кадрами: чистка приёмного буфера каждый
                    // кадр съедала перезаписанный хвост, и применение поверх
                    // неё вешало оцифровку через клик (замер 11.12 ночь;
                    // цикл без чистки — ноль зависаний на Windows).
                    // Цикл доказал свою стабильность днём 11.12 (0/105):
                    // чистка приёмного окна и один ON-строб за кадр, OFF
                    // посреди потока не пишем. Панель меняется только через
                    // «стоп → применить → старт» (main.rs), живых пачек нет.
                    self.ft()?.drop_rx(); // окно начинается с ON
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
                    {
                        let head: String = buf[..6]
                            .iter()
                            .map(|b| format!("{b:02X} "))
                            .collect();
                        log(&format!(
                            "окно сдвинуто (31 60 в начале пакета), начало {head}— полный дренаж и переввооружение"
                        ));
                    }
                    self.desync_streak = self.desync_streak.saturating_add(1);
                    if self.desync_streak >= 4 {
                        // дренаж не лечит: прибор отвечает лишь заполнителем.
                        // Та же лестница, что и при тишине QS=0: перeоткрытие
                        // канала, а при серии — жёсткая реабилитация.
                        self.desync_streak = 0;
                        let now = Instant::now();
                        self.reopen_times.retain(|t| {
                            now.duration_since(*t) < Duration::from_secs(120)
                        });
                        self.reopen_times.push(now);
                        if self.failed_reopens >= 2 || self.reopen_times.len() >= 3 {
                            log("серия сдвигов окна — жёсткая реабилитация (перезагрузка образа)");
                            self.hard_recover()?;
                        } else {
                            self.failed_reopens += 1;
                            log("дренаж не помог — перeоткрываю канал");
                            self.soft_reopen()?;
                        }
                        let [o, n] = protocol::encode_rearm(&self.spec, &self.settings)?;
                        cw_off = o;
                        cw_on = n;
                    }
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
            // Ноль сырых отсчётов НЕ зависит от POS-регистра (замер: при
            // ypos ±100 данные не сдвигаются ни на LSB). Раньше сюда
            // подставляли текущий ypos1, и перетаскивание трассы дёргало
            // ноль в противоход экранному смещению — картинка пружинила
            // обратно (12.12). Держим константу: 0x80 + дефолтный ypos1.
            // 0x80 плюс стартовое слово POS из трассы (−9): реальный ноль
            // шины = 119, и он не зависит от POS (замер: данные не сдвигаются).
            ground_level: 119.0,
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

    pub fn set_pending(&mut self, settings: &Settings) -> Settings {
        let mut s = settings.clone();
        s.validate();
        self.pending_apply = Some(s.clone());
        s
    }
}

impl Device for PcsuUsb {
    fn diag(&mut self) -> String {
        PcsuUsb::diag(self)
    }
    fn wrench(&mut self) -> Result<String> {
        PcsuUsb::wrench_mode(self, "modem")
    }
    fn wrench_mode(&mut self, mode: &str) -> Result<String> {
        PcsuUsb::wrench_mode(self, mode)
    }
    fn info(&self) -> DeviceInfo {
        self.info.clone()
    }

    fn state(&self) -> RunState {
        self.state
    }

    fn settings(&self) -> Settings {
        self.settings.clone()
    }

    /// Настройки в очередь межкадрового применения. Отдельный OFF посреди
    /// оцифровки — яд (замер 11.12 самописцем: OFF через ~25 мс после ON
    /// вешает FPGA с QS=0 намертво). Применяются читателем в единственной
    /// безопасной щели: буфер выпит, оцифровка OFF'ом остановлена, ON ещё не
    /// дан — ровно там вендор пишет панельные reg→0878→A878.
    fn set_pending_settings(&mut self, s: &Settings) -> Result<Settings> {
        protocol::time_rate(&self.spec, s.time)?; // ETS отбиваем как обычно
        Ok(self.set_pending(s))
    }

    fn apply_settings(&mut self, settings: &Settings) -> Result<()> {
        self.last_apply = Instant::now();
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
        Self::wait_quiet(self.ft()?, 100, 600)?; // хвост прерванной записи должен стечь
        let q_after_off = self.ft()?.queue_status().map_err(map_err)?;
        log(format!("apply: после OFF+дренажа в FIFO {q_after_off} байт"));
        self.settings = s;
        // группа пишется с дренажом между OFF и ON ровно как rearm_clean:
        // хвоста текущей записи быть не должно — иначе FPGA залипает
        let (_last, head) = frames.split_last().ok_or(Error::Protocol("пустая apply-группа".into()))?;
        for f in head {
            self.write_frame(f)?; // reg, reg, reg, CW(apply=0,b29=0) — как в трассе
        }
        // Вендор на остановленной оцифровке заканчивает apply ЛИНЧЕМ 8878
        // (b31=1,b29=0), а не вооружающим A878: стоб делает только клик RUN,
        // ровно один раз (re_chain_report §2/§4). Наш прежний финальный A878
        // вооружал кадр, а следующий за ним OFF от run() вешал FPGA — это и
        // есть яд связки «apply сразу за RUN/Stop».
        Self::wait_quiet(self.ft()?, 60, 500)?; // перед латчем — тишина
        self.write_frame(&cw_off)?; // 8878 — линч, оцифровка не вооружена
        self.armed = false; // вооружит штатно только run()/capture_once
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

    fn recover(&mut self) -> Result<()> {
        // «вынь и вставь шнур» извне: RECONFIG + загрузка образа + ран
        self.hard_recover()?;
        self.run()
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
        let (mut ch1, mut ch2) = match self.capture_once(timeout) {
            Ok(v) => v,
            Err(e) => {
                // Жёсткая USB-ошибка (прибор снят с шины, чип залип на
                // записи/чтении) — хэндл мёртв, лестница внутри capture_once
                // ему не поможет: она работает с живым хэндлом. Закрываем
                // канал; следующая итерация capture_once откроет прибор с
                // нуля — probe увидит PROM-заполнитель и сам загрузит образ
                // (замер 12.12: без этого поток молчал минуты, лишь
                // молча ретрая мёртвый хэндл).
                if matches!(e, Error::Usb(_) | Error::DeviceNotFound) && self.ft.is_some() {
                    log(format!("жёсткая USB-ошибка ({e}) — закрываю канал, жду перетыка"));
                    drop(self.ft.take());
                }
                if matches!(e, Error::DeviceNotFound) && self.ft.is_none() {
                    // прибора ещё нет на шине — не крутить open() 20 раз в
                    // секунду, стучаться раз в секунду
                    std::thread::sleep(Duration::from_millis(900));
                }
                return Err(e);
            }
        };
        let meta = self.meta();
        if self.state == RunState::Single {
            self.state = RunState::Stopped;
            self.disarm()?;
        }
        // бинарный контракт WS/UI — всегда по SAMPLES_PER_CHANNEL на канал:
        // хвост дополняем повтором последнего отсчёта, а настоящих отсчётов
        // ровно samples_real (окно короче после вырезки пауз `31 60`)
        let real = usize::min(ch1.len(), ch2.len());
        pad_tail(&mut ch1, SAMPLES_PER_CHANNEL);
        pad_tail(&mut ch2, SAMPLES_PER_CHANNEL);
        Ok(Frame {
            seq: 0, // нумерует сервер
            sample_rate_hz: meta.sample_rate_hz,
            full_scale_mv: meta.full_scale_mv,
            ground_level: meta.ground_level,
            trigger_index: TRIGGER_SAMPLE_INDEX,
            ch1,
            ch2,
            samples_real: real,
        })
    }
}

/// Дополнить массив повтором последнего значения до n (хвост-заполнитель).
fn pad_tail(v: &mut Vec<u8>, n: usize) {
    let last = v.last().copied().unwrap_or(0);
    while v.len() < n {
        v.push(last);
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

#[cfg(test)]
mod lab {
    use super::*;
    use crate::protocol;

    fn wait_qs(dev: &mut PcsuUsb, need: usize, secs: u64) -> bool {
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_secs(secs) {
            if dev.ft.as_mut().unwrap().queue_status().unwrap_or(usize::MAX) >= need {
                return true;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        false
    }

    /// штатный читатель: ждать кадр → R(8192) → OFF → R(ID) → ON
    fn read_one(dev: &mut PcsuUsb) -> bool {
        let [off, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
        if !wait_qs(dev, READY_BYTES, 3) {
            return false;
        }
        let mut buf = vec![0u8; CAPTURE_PACKET];
        if dev.ft.as_mut().unwrap().read_all(&mut buf).is_err() {
            return false;
        }
        let _ = dev.write_frame(&off);
        let mut id = [0u8; 1];
        let _ = dev.ft.as_mut().unwrap().read(&mut id);
        let _ = dev.write_frame(&on);
        dev.last_strobe = Instant::now();
        true
    }

    type Seq = dyn Fn(&mut PcsuUsb) -> Result<()>;

    fn run_mode(name: &str, n: u32, seq: &Seq) {
        let mut dev = PcsuUsb::open().expect("прибор занят?");
        let mut stuck = 0u32;
        let mut revived = 0u32;
        for i in 0..n {
            if !read_one(&mut dev) {
                eprintln!("{name} [{i}]: кадр не пришёл даже ДО последовательности — rearm");
                let [o, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
                dev.rearm_clean(&o, &on).unwrap();
            }
            seq(&mut dev).unwrap();
            if wait_qs(&mut dev, READY_BYTES, 2) {
                continue;
            }
            stuck += 1;
            eprintln!("{name} [{i}]: ЗАЛИПЛО (QS=0 за 2 с)");
            let [o, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
            dev.rearm_clean(&o, &on).unwrap();
            if wait_qs(&mut dev, READY_BYTES, 5) {
                revived += 1;
            } else {
                eprintln!("{name} [{i}]: rearm не оживил — жёсткая реабилитация");
                dev.hard_recover().unwrap();
            }
        }
        eprintln!("РЕЗУЛЬТАТ {name}: залипло {stuck}/{n}, оживлено rearm {revived}");
    }

    #[test]
    #[ignore]
    fn sequences_freeze_matrix() {
        // A: голый OFF→дренаж→ON (клик Run)
        run_mode("A rearm_clean", 30, &|d: &mut PcsuUsb| {
            let [o, on] = protocol::encode_rearm(&d.spec, &d.settings)?;
            d.rearm_clean(&o, &on)?;
            d.armed = true;
            Ok(())
        });
        // B: теперешнее полное применение (OFF→регистры→CW0→дренаж→CW1)
        run_mode("B apply_current", 30, &|d: &mut PcsuUsb| {
            let s = d.settings.clone();
            d.apply_settings(&s)
        });
        // C: группа без OFF и дренажей (как есть, но строб-слова внутри группы)
        run_mode("C group_no_off", 30, &|d: &mut PcsuUsb| {
            let g = protocol::encode_apply_settings(&d.spec, &d.settings)?;
            for f in &g[..4] {
                d.write_frame(f)?;
            }
            std::thread::sleep(Duration::from_millis(30));
            d.write_frame(&g[4])?;
            d.armed = true;
            d.last_strobe = Instant::now();
            Ok(())
        });
        // D: OFF→дренаж→регистры→CW1 (без среднего CW0 и второго дренажа)
        run_mode("D off_regs_on", 30, &|d: &mut PcsuUsb| {
            let g = protocol::encode_apply_settings(&d.spec, &d.settings)?;
            let [o, _] = protocol::encode_rearm(&d.spec, &d.settings)?;
            d.settle_after_strobe();
            d.write_frame(&o)?;
            std::thread::sleep(Duration::from_millis(30));
            PcsuUsb::drain_rx(d.ft()?)?;
            for f in &g[..3] {
                d.write_frame(f)?;
            }
            std::thread::sleep(Duration::from_millis(30));
            d.write_frame(&g[4])?;
            d.armed = true;
            d.last_strobe = Instant::now();
            Ok(())
        });
        // G: полное применение, но OFF ждёт конца кадра (QS>=8192) — OFF не посреди записи
        run_mode("G apply_after_frame", 30, &|d: &mut PcsuUsb| {
            wait_qs(d, READY_BYTES, 3);
            let s = d.settings.clone();
            d.apply_settings(&s)
        });
        // H: живое применение — b29 не роняем вовсе, оцифровка не прерывается
        run_mode("H live_b29_hold", 30, &|d: &mut PcsuUsb| {
            let g = protocol::encode_apply_live(&d.spec, &d.settings)?;
            for f in &g {
                d.write_frame(f)?;
            }
            d.last_strobe = Instant::now();
            Ok(())
        });
    }
}

#[cfg(test)]
mod lab2 {
    use super::*;
    use crate::protocol;

    fn wait_qs(dev: &mut PcsuUsb, need: usize, secs: u64) -> bool {
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_secs(secs) {
            if dev.ft.as_mut().unwrap().queue_status().unwrap_or(usize::MAX) >= need {
                return true;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        false
    }

    fn read_one(dev: &mut PcsuUsb) -> bool {
        let [off, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
        if !wait_qs(dev, READY_BYTES, 3) {
            return false;
        }
        let mut buf = vec![0u8; CAPTURE_PACKET];
        if dev.ft.as_mut().unwrap().read_all(&mut buf).is_err() {
            return false;
        }
        let _ = dev.write_frame(&off);
        let mut id = [0u8; 1];
        let _ = dev.ft.as_mut().unwrap().read(&mut id);
        let _ = dev.write_frame(&on);
        dev.last_strobe = Instant::now();
        true
    }

    fn run_idx(name: &str, n: u32, seq: &dyn Fn(&mut PcsuUsb, u32) -> Result<()>) {
        let mut dev = PcsuUsb::open().expect("прибор занят?");
        let mut stuck = 0u32;
        for i in 0..n {
            if !read_one(&mut dev) {
                eprintln!("{name} [{i}]: нет кадра ДО — rearm");
                let [o, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
                dev.rearm_clean(&o, &on).unwrap();
            }
            let _ = seq(&mut dev, i);
            if wait_qs(&mut dev, READY_BYTES, 2) {
                continue;
            }
            stuck += 1;
            eprintln!("{name} [{i}]: ЗАЛИПЛО");
            let [o, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
            dev.rearm_clean(&o, &on).unwrap();
            if !wait_qs(&mut dev, READY_BYTES, 5) {
                eprintln!("{name} [{i}]: rearm не оживил — hard");
                dev.hard_recover().unwrap();
            }
        }
        eprintln!("РЕЗУЛЬТАТ2 {name}: залипло {stuck}/{n}");
    }

    fn alt(i: u32) -> i8 {
        if i % 2 == 0 { 16 } else { -16 }
    }

    #[test]
    #[ignore]
    fn sequences_freeze_matrix2() {
        run_idx("B2 apply_changing", 30, &|d: &mut PcsuUsb, i: u32| {
            let mut s = d.settings.clone();
            s.ypos1 = alt(i);
            s.trglevel = (120 + (i % 5) as u16 * 4) as u8;
            d.apply_settings(&s)
        });
        run_idx("D2 off_regs_on_changing", 30, &|d: &mut PcsuUsb, i: u32| {
            let mut s = d.settings.clone();
            s.ypos1 = alt(i);
            let g = protocol::encode_apply_settings(&d.spec, &s)?;
            let [o, _] = protocol::encode_rearm(&d.spec, &d.settings)?;
            d.settle_after_strobe();
            d.write_frame(&o)?;
            std::thread::sleep(Duration::from_millis(30));
            PcsuUsb::drain_rx(d.ft()?)?;
            for f in &g[..3] {
                d.write_frame(f)?;
            }
            std::thread::sleep(Duration::from_millis(30));
            d.write_frame(&g[4])?;
            d.settings = s;
            d.armed = true;
            d.last_strobe = Instant::now();
            Ok(())
        });
        run_idx("H2 live_changing", 30, &|d: &mut PcsuUsb, i: u32| {
            let mut s = d.settings.clone();
            s.ypos1 = alt(i);
            let g = protocol::encode_apply_live(&d.spec, &s)?;
            for f in &g {
                d.write_frame(f)?;
            }
            d.settings = s;
            d.last_strobe = Instant::now();
            Ok(())
        });
        run_idx("G2 apply_after_frame_changing", 30, &|d: &mut PcsuUsb, i: u32| {
            wait_qs(d, READY_BYTES, 3);
            let mut s = d.settings.clone();
            s.ypos1 = alt(i);
            d.apply_settings(&s)
        });
        run_idx("I2 apply_slowgap_changing", 30, &|d: &mut PcsuUsb, i: u32| {
            std::thread::sleep(Duration::from_millis(150));
            let mut s = d.settings.clone();
            s.ypos1 = alt(i);
            d.apply_settings(&s)
        });
    }
}

#[cfg(test)]
mod lab3 {
    use super::*;
    use crate::protocol;

    const N: u32 = 60;

    fn wait_qs(dev: &mut PcsuUsb, need: usize, secs: u64) -> bool {
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_secs(secs) {
            if dev.ft.as_mut().unwrap().queue_status().unwrap_or(usize::MAX) >= need {
                return true;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        false
    }

    // штатный читатель: кадр дождаться, выпить, OFF, ID, ON — как capture_once
    fn cycle(dev: &mut PcsuUsb) -> bool {
        let [off, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
        if !wait_qs(dev, READY_BYTES, 3) {
            return false;
        }
        let mut buf = vec![0u8; CAPTURE_PACKET];
        if dev.ft.as_mut().unwrap().read_all(&mut buf).is_err() {
            return false;
        }
        let _ = dev.write_frame(&off);
        let mut id = [0u8; 1];
        let _ = dev.ft.as_mut().unwrap().read(&mut id);
        let _ = dev.write_frame(&on);
        dev.last_strobe = Instant::now();
        true
    }

    fn run_mode(name: &str, seq: &dyn Fn(&mut PcsuUsb, u32)) {
        let mut dev = PcsuUsb::open().expect("прибор занят?");
        let mut stuck = 0u32;
        for i in 0..N {
            if !cycle(&mut dev) {
                eprintln!("{name} [{i}]: нет кадра ДО — rearm");
                let [o, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
                dev.rearm_clean(&o, &on).unwrap();
            }
            // позиция серверного слота: сразу после ID, до ON
            seq(&mut dev, i);
            let [_, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
            let _ = dev.write_frame(&on);
            dev.last_strobe = Instant::now();
            if wait_qs(&mut dev, READY_BYTES, 2) {
                continue;
            }
            stuck += 1;
            eprintln!("{name} [{i}]: ЗАЛИПЛО");
            let [o, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
            dev.rearm_clean(&o, &on).unwrap();
            if !wait_qs(&mut dev, READY_BYTES, 5) {
                eprintln!("{name} [{i}]: rearm не оживил — hard");
                dev.hard_recover().unwrap();
            }
        }
        eprintln!("РЕЗУЛЬТАТ3 {name}: залипло {stuck}/{N}");
    }

    fn alt(i: u32) -> i8 {
        if i % 2 == 0 { 16 } else { -16 }
    }
    fn settings_i(dev: &PcsuUsb, i: u32) -> Settings {
        let mut s = dev.settings.clone();
        s.ypos1 = alt(i);
        s.trglevel = (100 + (i % 40) * 3) as u8;
        s
    }

    #[test]
    #[ignore]
    fn slot_factorial() {
        // M1: OFF, ID, [REG REG REG CW0], ON — ровно ядовитая пачка сервера
        run_mode("M1 regs_cw0", &|d: &mut PcsuUsb, i: u32| {
            let g = protocol::encode_apply_settings(&d.spec, &settings_i(d, i)).unwrap();
            for f in &g[..4] {
                d.write_frame(f).unwrap();
            }
            d.settings = settings_i(d, i);
        });
        // M2: как M1, но без CW0 — ON сам принесёт apply=1
        run_mode("M2 regs_only", &|d: &mut PcsuUsb, i: u32| {
            let g = protocol::encode_apply_settings(&d.spec, &settings_i(d, i)).unwrap();
            for f in &g[..3] {
                d.write_frame(f).unwrap();
            }
            d.settings = settings_i(d, i);
        });
        // M3: выдержка 100 мс после OFF перед регистрами + CW0
        run_mode("M3 dwell_regs", &|d: &mut PcsuUsb, i: u32| {
            std::thread::sleep(Duration::from_millis(100));
            let g = protocol::encode_apply_settings(&d.spec, &settings_i(d, i)).unwrap();
            for f in &g[..4] {
                d.write_frame(f).unwrap();
            }
            d.settings = settings_i(d, i);
        });
        // M4: регистров вообще нет — лишний OFF+ON посреди цикла (изоляция слов b29)
        run_mode("M4 extra_off_on", &|d: &mut PcsuUsb, _i: u32| {
            let [o, on] = protocol::encode_rearm(&d.spec, &d.settings).unwrap();
            d.write_frame(&o).unwrap();
            std::thread::sleep(Duration::from_millis(30));
            let _ = d.ft().unwrap().queue_status().unwrap_or(usize::MAX);
            d.write_frame(&on).unwrap();
        });
        // M5: только регистры, ни одного лишнего CW-слова
        run_mode("M5 regs_no_cw_at_all", &|d: &mut PcsuUsb, i: u32| {
            let s = settings_i(d, i);
            let g = protocol::encode_apply_settings(&d.spec, &s).unwrap();
            for f in &g[..3] {
                d.write_frame(f).unwrap();
            }
            d.settings = s;
        });
    }
}

#[cfg(test)]
mod lab4 {
    use super::*;
    use crate::protocol;

    #[test]
    #[ignore]
    fn burst_after_rearm() {
        // яд «первая пачка сразу после клика Run»: rearm_clean → сразу кадр →
        // RID-щель → reg×3+CW0+ON. Именно так выглядит первый apply гаунтлета.
        let mut dev = PcsuUsb::open().expect("прибор занят?");
        let [o, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
        dev.rearm_clean(&o, &on).unwrap();
        let mut stuck = 0u32;
        for i in 0..40u32 {
            // штатный цикл читателя
            let [off, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
            let t0 = Instant::now();
            while t0.elapsed() < Duration::from_secs(3) {
                if dev.ft.as_mut().unwrap().queue_status().unwrap_or(usize::MAX) >= READY_BYTES {
                    break;
                }
                std::thread::sleep(Duration::from_millis(1));
            }
            let mut buf = vec![0u8; CAPTURE_PACKET];
            if dev.ft.as_mut().unwrap().read_all(&mut buf).is_err() {
                eprintln!("M6 [{i}]: нет кадра — rearm");
                dev.rearm_clean(&off, &on).unwrap();
                continue;
            }
            dev.write_frame(&off).unwrap();
            let mut id = [0u8; 1];
            let _ = dev.ft.as_mut().unwrap().read(&mut id);
            // ядовитая пачка M1 в щели
            let mut s2 = dev.settings.clone();
            s2.ypos1 = if i % 2 == 0 { -48 } else { 45 };
            s2.trglevel = (100 + (i % 40) * 3) as u8;
            let (lvl_dbg, yp_dbg) = (s2.trglevel, i64::from(s2.ypos1));
            let g = protocol::encode_apply_settings(&dev.spec, &s2).unwrap();
            for f in g[..4].iter() {
                dev.write_frame(f).unwrap();
            }
            dev.settings = s2;
            let [o2, n2] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
            dev.write_frame(&n2).unwrap();
            dev.last_strobe = Instant::now();
            let t1 = Instant::now();
            let mut okq = false;
            while t1.elapsed() < Duration::from_secs(2) {
                if dev.ft.as_mut().unwrap().queue_status().unwrap_or(usize::MAX) >= READY_BYTES {
                    okq = true;
                    break;
                }
                std::thread::sleep(Duration::from_millis(1));
            }
            if !okq {
                stuck += 1;
                eprintln!("M6 [{i}]: ЗАЛИПЛО");
                dev.rearm_clean(&o2, &n2).unwrap();
                if dev.ft.as_mut().unwrap().queue_status().unwrap_or(usize::MAX) < READY_BYTES {
                    eprintln!("M6 [{i}]: rearm не оживил — hard");
                    dev.hard_recover().unwrap();
                }
                let _ = o2;
            }
        }
        eprintln!("РЕЗУЛЬТАТ4 M6 burst_after_rearm: залипло {stuck}/40");
    }
}

#[cfg(test)]
mod lab5 {
    use super::*;

    struct Ev {
        ms: u128,
        kind: char, // W | R (R8192) | I (RID)
        data: Vec<u8>,
    }

    fn parse(path: &str) -> Vec<Ev> {
        let mut evs = Vec::new();
        for l in std::fs::read_to_string(path).unwrap().lines() {
            let Some(rest) = l.strip_prefix("WIRE ") else { continue };
            // формат: "<ms> tThreadId(N) <tag…> [hex] qs=<n>"
            let mut it = rest.split(' ');
            let Some(ms) = it.next().and_then(|x| x.parse::<u128>().ok()) else { continue };
            let Some(_tid) = it.next() else { continue };
            let Some(tag) = it.next() else { continue };
            let hex = it.next().unwrap_or("");
            match tag {
                "REG" | "CW" => {
                    if hex.len() >= 50 || hex.len() >= 130 {
                        let data = (0..hex.len() / 2)
                            .map(|i| u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16).unwrap())
                            .collect();
                        evs.push(Ev { ms, kind: 'W', data });
                    }
                }
                "R8192" => evs.push(Ev { ms, kind: 'R', data: Vec::new() }),
                "RID" => evs.push(Ev { ms, kind: 'I', data: Vec::new() }),
                _ => {}
            }
        }
        evs
    }

    #[test]
    #[ignore]
    fn replay_fatal_session() {
        let path = std::env::var("PCSU_REPLAY").expect("PCSU_REPLAY=<лог>");
        for pass in 0..3u32 {
            let evs = parse(&path);
            let mut dev = PcsuUsb::open().expect("прибор занят?");
            eprintln!("replay pass {pass}: {} событий", evs.len());
            let mut stuck_pass = false;
            let base = Instant::now();
            let t_ms = evs.first().map(|e| e.ms).unwrap_or(0);
            for (k, e) in evs.iter().enumerate() {
                if k > 0 {
                    let d = e.ms.saturating_sub(t_ms).min(30_000) as u64;
                    let target = base + Duration::from_millis(d);
                    while Instant::now() < target {
                        std::thread::sleep(Duration::from_millis(1));
                    }
                }
                // читаем только то, что реально пришло: ждём данных, иначе
                // считаем, что прибор умер РОВНО на этом месте трассы
                let need = if e.kind == 'R' { READY_BYTES } else { 1 };
                let tw = Instant::now();
                let mut got = false;
                while tw.elapsed() < Duration::from_secs(4) {
                    if dev.ft.as_mut().unwrap().queue_status().unwrap_or(usize::MAX) >= need {
                        got = true;
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(1));
                }
                if !got {
                    eprintln!("РЕЗУЛЬТАТ5 replay pass {pass}: ЗАЛИПЛО на событии {k}/{} (яд в байтах/таймингах!)", evs.len());
                    stuck_pass = true;
                    break;
                }
                match e.kind {
                    'W' => { let _ = dev.ft.as_mut().unwrap().write_all(&e.data); }
                    'R' => {
                        let mut buf = vec![0u8; CAPTURE_PACKET];
                        let _ = dev.ft.as_mut().unwrap().read_all(&mut buf);
                    }
                    _ => { let mut b = [0u8; 1]; let _ = dev.ft.as_mut().unwrap().read(&mut b); }
                }
            }
            if stuck_pass {
                dev.hard_recover().unwrap();
                std::thread::sleep(Duration::from_millis(500));
                continue;
            }
            // долетит ли кадр после последнего ON?
            let t1 = Instant::now();
            let mut okq = false;
            while t1.elapsed() < Duration::from_secs(4) {
                if dev.ft.as_mut().unwrap().queue_status().unwrap_or(usize::MAX) >= READY_BYTES {
                    okq = true;
                    break;
                }
                std::thread::sleep(Duration::from_millis(10));
            }
            let verdict = if okq { "ожил" } else { "ЗАЛИПЛО (яд в байтах/таймингах!)" };
            eprintln!("РЕЗУЛЬТАТ5 replay pass {pass}: {verdict}");
            // реабилитация перед следующим прогоном
            if !okq {
                dev.hard_recover().unwrap();
            }
            std::thread::sleep(Duration::from_millis(500));
        }
    }
}

#[cfg(test)]
mod lab6 {
    use super::*;
    use crate::protocol;

    fn wait_q(ft: &mut Usb, ms: u64) -> bool {
        let t = Instant::now();
        while t.elapsed() < Duration::from_millis(ms) {
            if ft.queue_status().unwrap_or(usize::MAX) >= READY_BYTES { return true; }
            std::thread::sleep(Duration::from_millis(10));
        }
        false
    }

    #[test]
    #[ignore]
    fn poison_values() {
        // яд ли НЕ-центровые значения? цикл: штатный кадр → в щели пачка с
        // trglevel/ypos из гаунтлета → кадр; если залипло — пишем ту же пачку
        // с trglevel=127,ypos=0x80 и смотрим, оживёт ли без rearm.
        let mut dev = PcsuUsb::open().expect("прибор занят?");
        let [o, n] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
        dev.rearm_clean(&o, &n).unwrap();
        let mut stuck = 0u32;
        let mut cured_by_neutral = 0u32;
        for i in 0..40u32 {
            let [off, on] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
            if !wait_q(dev.ft.as_mut().unwrap(), 3000) {
                eprintln!("P [{i}]: нет кадра до пачки — rearm");
                dev.rearm_clean(&off, &on).unwrap();
                continue;
            }
            let mut buf = vec![0u8; CAPTURE_PACKET];
            if dev.ft.as_mut().unwrap().read_all(&mut buf).is_err() { continue; }
            dev.write_frame(&off).unwrap();
            let mut id = [0u8; 1];
            let _ = dev.ft.as_mut().unwrap().read(&mut id);
            let mut s2 = dev.settings.clone();
            s2.ypos1 = if i % 2 == 0 { -48 } else { 45 };
            s2.trglevel = (100 + (i % 40) * 3) as u8;
            let (lvl_dbg, yp_dbg) = (s2.trglevel, i64::from(s2.ypos1));
            let g = protocol::encode_apply_settings(&dev.spec, &s2).unwrap();
            for f in g[..4].iter() {
                dev.write_frame(f).unwrap();
            }
            dev.settings = s2;
            let [o2, n2] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
            dev.write_frame(&n2).unwrap();
            dev.last_strobe = Instant::now();
            if wait_q(dev.ft.as_mut().unwrap(), 2000) { continue; }
            stuck += 1;
            eprintln!("P [{i}]: ЗАЛИПЛО (lvl=0x{lvl_dbg:02X}, ypos={yp_dbg})");
            // лекарство нейтральными значениями БЕЗ OFF/ON-рёбер:
            let mut s3 = dev.settings.clone();
            s3.trglevel = 0x7F;
            s3.ypos1 = 0;
            let g3 = protocol::encode_apply_settings(&dev.spec, &s3).unwrap();
            for f in g3.iter().take(4) {
                dev.write_frame(f).unwrap();
            }
            dev.write_frame(&g3[4]).unwrap(); // A878 от s3
            dev.settings = s3;
            if wait_q(dev.ft.as_mut().unwrap(), 3000) {
                cured_by_neutral += 1;
                eprintln!("P [{i}]: оживило нейтральными значениями!");
            } else {
                eprintln!("P [{i}]: нейтральные не оживили — rearm");
                let [o3, n3] = protocol::encode_rearm(&dev.spec, &dev.settings).unwrap();
                dev.rearm_clean(&o3, &n3).unwrap();
                if !wait_q(dev.ft.as_mut().unwrap(), 3000) {
                    dev.hard_recover().unwrap();
                }
            }
        }
        eprintln!("РЕЗУЛЬТАТ6: залипло {stuck}/40, из них нейтралями оżyло {cured_by_neutral}");
    }
}

#[cfg(test)]
mod lab7 {
    use super::*;
    use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
    use std::sync::{Arc, Mutex};

    // полная копия серверного окружения: поток-читатель крутит capture_once,
    // поток-applier каждые 300 мс дёргает state() и кладёт pending — ровно как
    // applier-задача в serve. Если яд в среде — он здесь и проявится.
    #[test]
    #[ignore]
    fn server_env_replica() {
        let dev = Arc::new(Mutex::new(PcsuUsb::open().expect("прибор занят?")));
        {
            let mut d = dev.lock().unwrap();
            let [o, n] = protocol::encode_rearm(&d.spec, &d.settings).unwrap();
            d.rearm_clean(&o, &n).unwrap();
            d.state = RunState::Running;
        }
        let stop = Arc::new(AtomicBool::new(false));
        let frames = Arc::new(AtomicU32::new(0));

        let d2 = Arc::clone(&dev);
        let s2 = Arc::clone(&stop);
        let f2 = Arc::clone(&frames);
        let reader = std::thread::spawn(move || {
            while !s2.load(Ordering::Relaxed) {
                let mut d = d2.lock().unwrap();
                let r = d.capture_once(Duration::from_secs(40));
                drop(d);
                match r {
                    Ok(_) => { f2.fetch_add(1, Ordering::Relaxed); }
                    Err(e) => eprintln!("R: capture_once ошибка: {}", e.reason()),
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        });

        let d3 = Arc::clone(&dev);
        let s3 = Arc::clone(&stop);
        std::thread::spawn(move || {
            // applier: state() каждый цикл, раз в ~5 циклов — новый pending
            let mut i = 0u32;
            while !s3.load(Ordering::Relaxed) {
                {
                    let mut d = d3.lock().unwrap();
                    let _ = d.state();
                    if i % 5 == 0 {
                        let mut s2c = d.settings.clone();
                        s2c.ypos1 = (((i * 7) % 96) as i16 - 48) as i8;
                        s2c.trglevel = (100 + (i % 40) * 3) as u8;
                        let _ = d.set_pending(&s2c);
                    }
                }
                i += 1;
                std::thread::sleep(Duration::from_millis(60));
            }
        });

        std::thread::sleep(Duration::from_secs(75));
        stop.store(true, Ordering::Relaxed);
        let _ = reader.join();
        eprintln!("РЕЗУЛЬТАТ7: кадров за 75 с = {}", frames.load(Ordering::Relaxed));
    }
}

#[cfg(test)]
mod lab8 {
    use super::*;
    use std::sync::atomic::{AtomicU32, Ordering};
    use std::sync::{Arc, Mutex};

    // яд — смена ОС-потока между кадрами? Каждый capture_once запускается
    // НОВЫМ потоком (как tokio spawn_blocking крутит пул), applier — тоже из
    // новых потоков. Тот же прибор, те же слова.
    #[test]
    #[ignore]
    fn thread_churn() {
        let dev = Arc::new(Mutex::new(PcsuUsb::open().expect("прибор занят?")));
        {
            let mut d = dev.lock().unwrap();
            let [o, n] = protocol::encode_rearm(&d.spec, &d.settings).unwrap();
            d.rearm_clean(&o, &n).unwrap();
            d.state = RunState::Running;
        }
        let stalls = Arc::new(AtomicU32::new(0));
        for i in 0..60u32 {
            // applier из нового потока каждые 300 мс
            let d3 = Arc::clone(&dev);
            let h = std::thread::spawn(move || {
                let mut d = d3.lock().unwrap();
                let _ = d.state();
                if i % 3 == 0 {
                    let mut s2c = d.settings.clone();
                    s2c.ypos1 = ((i * 7) % 96) as i16 as i8 - 48;
                    s2c.trglevel = (100 + (i % 40) * 3) as u8;
                    let _ = d.set_pending(&s2c);
                }
            });
            // кадр в НОВОМ потоке
            let d2 = Arc::clone(&dev);
            let st = Arc::clone(&stalls);
            let r = std::thread::spawn(move || {
                let t0 = Instant::now();
                let mut d = d2.lock().unwrap();
                let res = d.capture_once(Duration::from_secs(4));
                drop(d);
                if res.is_err() && t0.elapsed() >= Duration::from_secs(3) {
                    st.fetch_add(1, Ordering::Relaxed);
                }
                res.map(|_| ()).map_err(|e| e.reason().to_string())
            });
            let _ = h.join();
            match r.join() {
                Ok(Ok(())) => {}
                Ok(Err(e)) => eprintln!("T [{i}]: {e}"),
                Err(_) => eprintln!("T [{i}]: поток читателя panic"),
            }
        }
        eprintln!("РЕЗУЛЬТАТ8 thread_churn: залипаний {}", stalls.load(Ordering::Relaxed));
    }
}

/// Лабораторная проба 11.12 (lab10): довести прибор до залипания штатной
/// штурмовкой apply_settings, затем перебрать лекарства: голые OFF→ON,
/// импульс RTS#/DTR#, загрузка образа. Печатает, что вернуло поток.
#[cfg(all(test, feature = "usb"))]
mod lab10 {
    use super::*;
    use crate::usbraw::Usb;

    fn rate(ft: &mut Usb, ms: u64) -> usize {
        let t0 = Instant::now();
        let mut got = 0usize;
        let mut sink = vec![0u8; 8192];
        while t0.elapsed() < Duration::from_millis(ms) {
            match ft.read(&mut sink) {
                Ok(n) => got += n,
                Err(_) => {}
            }
        }
        got
    }

    #[test]
    #[ignore]
    fn wedge_then_cure() {
        let mut ft = Usb::open_auto(&crate::usb_serial()).expect("прибор занят?");
        ft.set_timeouts(Duration::from_millis(500), Duration::from_secs(2))
            .unwrap();
        let spec = ProtocolSpec::cold_start();
        let base = protocol::build_settings(
            protocol::PANEL_DEFAULT_VDIV,
            protocol::PANEL_DEFAULT_TIME,
            TrgSource::Ch1,
        );
        let [off, on] = protocol::encode_rearm(&spec, &base).unwrap();
        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        log(format!("W0 старт: {} Б/с", rate(&mut ft, 1000)));

        // штурмовка: OFF → пачка регистров (ypos/trglevel как в гаунтлете) → ON
        let mut dead_at = None;
        for i in 0..120usize {
            let mut st = base.clone();
            st.ypos1 = ((i * 7) % 96).abs_diff(48) as i8;
            st.trglevel = (100 + (i % 40) * 3) as u8;
            let g = protocol::encode_apply_settings(&spec, &st).unwrap();
            ft.write_all(&off).unwrap();
            std::thread::sleep(Duration::from_millis(30));
            for f in g[..4].iter() {
                ft.write_all(f).unwrap();
                std::thread::sleep(Duration::from_millis(8));
            }
            ft.write_all(&on).unwrap();
            if i % 5 == 4 {
                let r = rate(&mut ft, 1500);
                if r < 4096 {
                    log(format!("W{i}: поток умер ({r} Б/1.5 с) при ypos={} trg={}",
                        st.ypos1, st.trglevel));
                    dead_at = Some(i);
                    break;
                }
            }
        }
        let Some(i) = dead_at else {
            log("W: за 120 применений залипания нет");
            return;
        };
        // лекарство 1: OFF→ON
        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        let r = rate(&mut ft, 2000);
        log(format!("L1 после OFF→ON: {} Б/2 с {}", r, if r > 8192 { "← ВЫЛЕЧЕНО" } else { "" }));
        if r > 8192 { let _ = i; return; }
        // лекарство 2: импульс RTS#/DTR# + OFF→ON
        ft.modem_pulse().unwrap();
        std::thread::sleep(Duration::from_millis(300));
        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        let r = rate(&mut ft, 2000);
        log(format!("L2 после импульса RTS/DTR и OFF→ON: {} Б/2 с {}", r, if r > 8192 { "← ВЫЛЕЧЕНО" } else { "" }));
        if r > 8192 { return; }
        // лекарство 3: загрузка образа заново (через полный PcsuUsb-путь)
        drop(ft);
        std::thread::sleep(Duration::from_millis(500));
        log("L3: полная перезагрузка образа — проверим вручную");
    }
}

/// Лабораторная проба 11.12 (lab11): штурмовка ПОЛНОЙ панелью — все 15
/// значений time/div + vdiv + ypos/trglevel, три цикла стоп/пуск — ровно то,
/// что делает гаунтлет через /api/config. Ловит заливание и перебирает
/// лекарства: OFF→ON, импульс RTS#/DTR#, reload.
#[cfg(all(test, feature = "usb"))]
mod lab11 {
    use super::*;
    use crate::usbraw::Usb;

    fn rate(ft: &mut Usb, ms: u64) -> usize {
        let t0 = Instant::now();
        let mut got = 0usize;
        let mut sink = vec![0u8; 8192];
        while t0.elapsed() < Duration::from_millis(ms) {
            match ft.read(&mut sink) {
                Ok(n) => got += n,
                Err(_) => {}
            }
        }
        got
    }

    #[test]
    #[ignore]
    fn full_panel_wedge() {
        let mut ft = Usb::open_auto(&crate::usb_serial()).expect("прибор занят?");
        ft.set_timeouts(Duration::from_millis(500), Duration::from_secs(2))
            .unwrap();
        let spec = ProtocolSpec::cold_start();
        let base = protocol::build_settings(
            protocol::PANEL_DEFAULT_VDIV,
            protocol::PANEL_DEFAULT_TIME,
            TrgSource::Ch1,
        );
        let [off, on] = protocol::encode_rearm(&spec, &base).unwrap();
        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        log(format!("W0 старт: {} Б/с", rate(&mut ft, 1000)));

        let mut dead_at: Option<(usize, u8)> = None;
        for pass in 0..4usize {
            for t in 0..15u8 {
                let mut st = base.clone();
                st.time = t;
                st.ypos1 = ((pass * 13 + t as usize * 7) % 96).abs_diff(48) as i8;
                st.trglevel = (100 + (t as usize * 5) % 120) as u8;
                let g = protocol::encode_apply_settings(&spec, &st).unwrap();
                ft.write_all(&off).unwrap();
                std::thread::sleep(Duration::from_millis(30));
                for f in g[..4].iter() {
                    ft.write_all(f).unwrap();
                    std::thread::sleep(Duration::from_millis(8));
                }
                ft.write_all(&on).unwrap();
                // ждём кадр: на медленных делениях буфер идёт секунды
                let r = rate(&mut ft, 3000);
                if r < 512 {
                    log(format!(
                        "W pass{pass} time={t}: ПОТОК ВСТАЛ ({r} Б/3 с), ypos={} trg={}",
                        st.ypos1, st.trglevel
                    ));
                    dead_at = Some((pass, t));
                    break;
                }
            }
            if dead_at.is_some() {
                break;
            }
            log("W pass{pass}: полный круг времени чист");
        }
        let Some((_p, t)) = dead_at else {
            log("W: 4 круга по 15 time/div — залипания нет");
            return;
        };
        // если встал на медленном масштабе — даём 10 с (буфер большой)
        let r = rate(&mut ft, 10_000);
        log(format!("после 10 с ожидания: {r} Б {}", if r > 8192 { "← сам ожил (медленный масштаб)" } else { "" }));
        if r > 8192 { return; }

        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        let r = rate(&mut ft, 3000);
        log(format!("L1 после OFF→ON: {} Б/3 с {}", r, if r > 8192 { "← ВЫЛЕЧЕНО" } else { "" }));
        if r > 8192 { return; }

        ft.modem_pulse().unwrap();
        std::thread::sleep(Duration::from_millis(400));
        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        let r = rate(&mut ft, 3000);
        log(format!(
            "L2 после импульса RTS/DTR и OFF→ON (time={t}): {} Б/3 с {}",
            r,
            if r > 8192 { "← ВЫЛЕЧЕНО" } else { "" }
        ));
    }
}

/// Лабораторная проба 11.12 (lab12): бисект лекарства. Сервер доводит прибор
/// до залипания и умирает; лаб на СВЕЖЕМ хэндле сначала лечит словами (повтор
/// lab9), затем снова доводит до залипания тем же хэндлом и пробует по
/// порядку: SIO_RESET_SIO → release/claim того же хэндла → слова. Что вернёт
/// поток — то и есть настоящее лекарство.
#[cfg(all(test, feature = "usb"))]
mod lab12 {
    use super::*;
    use crate::usbraw::Usb;

    fn rate(ft: &mut Usb, ms: u64) -> usize {
        let t0 = Instant::now();
        let mut got = 0usize;
        let mut sink = vec![0u8; 8192];
        while t0.elapsed() < Duration::from_millis(ms) {
            match ft.read(&mut sink) {
                Ok(n) => got += n,
                Err(_) => {}
            }
        }
        got
    }

    fn storm(ft: &mut Usb, spec: &ProtocolSpec, base: &Settings, words: bool) -> bool {
        // true = поток жив после штурма, false = встал
        let [off, on] = protocol::encode_rearm(spec, base).unwrap();
        for i in 0..60usize {
            let mut st = base.clone();
            st.time = (i % 15) as u8;
            st.ypos1 = ((i * 7) % 128).abs_diff(64) as i8;
            st.trglevel = (100 + (i % 40) * 3) as u8;
            let g = protocol::encode_apply_settings(spec, &st).unwrap();
            if ft.write_all(&off).is_err() { return false; }
            std::thread::sleep(Duration::from_millis(30));
            for f in g[..4].iter() {
                let _ = ft.write_all(f);
                std::thread::sleep(Duration::from_millis(8));
            }
            let _ = ft.write_all(&on);
            if i % 5 == 4 && rate(ft, 1500) < 4096 {
                log(format!("S: поток встал на i={i} (time={} ypos={} trg={})",
                    st.time, st.ypos1, st.trglevel));
                return false;
            }
        }
        let _ = words;
        true
    }

    #[test]
    #[ignore]
    fn cure_bisect() {
        let mut ft = Usb::open_auto(&crate::usb_serial()).expect("прибор занят?");
        ft.set_timeouts(Duration::from_millis(500), Duration::from_secs(2))
            .unwrap();
        let spec = ProtocolSpec::cold_start();
        let base = protocol::build_settings(
            protocol::PANEL_DEFAULT_VDIV,
            protocol::PANEL_DEFAULT_TIME,
            TrgSource::Ch1,
        );
        let [off, on] = protocol::encode_rearm(&spec, &base).unwrap();

        // фаза 1: если прибор в залипании с сервера — лечим словами (лаб9-путь)
        let r0 = rate(&mut ft, 2000);
        log(format!("B0 свежий хэндл, поток за 2 с: {r0} Б"));
        if r0 < 4096 {
            ft.write_all(&off).unwrap();
            std::thread::sleep(Duration::from_millis(60));
            ft.write_all(&on).unwrap();
            log(format!("B1 слова на свежем хэндле: {} Б/2 с {}", rate(&mut ft, 2000),
                ""));
        }
        // разогнать до нормального потока
        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        let alive = rate(&mut ft, 2000);
        log(format!("B2 база перед штурмом: {alive} Б/2 с"));
        if alive < 4096 {
            log("B: не удалось разогнать — выход");
            return;
        }

        // фаза 2: вешаем тем же хэндлом
        if storm(&mut ft, &spec, &base, true) {
            log("B3: штурм тем же хэндлом НЕ вешает прибор (яд не воспроизвёлся)");
            return;
        }
        // лекарство A: SIO_RESET_SIO + OFF→ON
        ft.chip_reset().unwrap();
        std::thread::sleep(Duration::from_millis(300));
        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        let r = rate(&mut ft, 2500);
        log(format!("B4 после SIO_RESET_SIO и слов: {} Б/2.5 с {}", r, if r > 8192 { "← ВЫЛЕЧЕНО" } else { "" }));
        if r > 8192 { return; }

        // лекарство B: release/claim того же хэндла + OFF→ON
        ft.reclaim().unwrap();
        std::thread::sleep(Duration::from_millis(300));
        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        let r = rate(&mut ft, 2500);
        log(format!("B5 после release/claim и слов: {} Б/2.5 с {}", r, if r > 8192 { "← ВЫЛЕЧЕНО" } else { "" }));
    }
}

/// Лабораторная проба 11.12 (lab13): точная реплика межкадрового слота
/// сервера — R(кадр)→OFF→RID→[35 мс]→регистры(8 мс)→[30 мс]→ON, стробы с
/// периодом кадра (~100 мс), ×120. Если вешает — яд в самом ритме слота.
#[cfg(all(test, feature = "usb"))]
mod lab13 {
    use super::*;
    use crate::usbraw::Usb;

    #[test]
    #[ignore]
    fn slot_cadence() {
        let mut ft = Usb::open_auto(&crate::usb_serial()).expect("прибор занят?");
        ft.set_timeouts(Duration::from_secs(6), Duration::from_secs(2))
            .unwrap();
        // как сервер: выдержка IN-пакетов 44 мс (FT232 latency timer)
        ft.latency_ms(44).unwrap();
        let spec = ProtocolSpec::cold_start();
        let base = protocol::build_settings(
            protocol::PANEL_DEFAULT_VDIV,
            protocol::PANEL_DEFAULT_TIME,
            TrgSource::Ch1,
        );
        let [off, on] = protocol::encode_rearm(&spec, &base).unwrap();
        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        let mut buf = vec![0u8; 8193];
        let mut dead = None;
        for i in 0..120usize {
            // R(кадр): ждём 8193 не дольше 3 с — как capture_once
            let t0 = Instant::now();
            let mut got = 0usize;
            while got < CAPTURE_PACKET && t0.elapsed() < Duration::from_secs(3) {
                match ft.read(&mut buf[got..CAPTURE_PACKET]) {
                    Ok(n) => got += n,
                    Err(_) => break,
                }
            }
            if got < CAPTURE_PACKET {
                log(format!("S{i}: кадр не пришёл ({got} Б за 3 с) — СМЕРТЬ на итерации {i}"));
                dead = Some(i);
                break;
            }
            ft.write_all(&off).unwrap();
            let off_at = Instant::now();
            let mut id = [0u8; 1];
            let _ = ft.read(&mut id);
            let mut st = base.clone();
            st.ypos1 = ((i * 7) % 96).abs_diff(48) as i8;
            st.trglevel = (100 + (i % 40) * 3) as u8;
            let g = protocol::encode_apply_settings(&spec, &st).unwrap();
            let gap = Duration::from_millis(35).saturating_sub(off_at.elapsed());
            if !gap.is_zero() {
                std::thread::sleep(gap);
            }
            for f in g[..4].iter() {
                ft.write_all(f).unwrap();
                std::thread::sleep(Duration::from_millis(8));
            }
            std::thread::sleep(Duration::from_millis(30));
            ft.write_all(&on).unwrap();
        }
        if dead.is_none() {
            log("S: 120 слот-стробов подряд — прибор жив, яд НЕ в ритме слота");
        }
    }
}

/// Лабораторная проба 11.12: прибор в залипании либusb-сервера (только
/// статусные пары 2 байта каждые ~44 мс, оцифровка не поднимается ни OFF→ON,
/// ни регистрами). Лестница: ON-слово → полная пачка apply → purge+reset чипа
/// → перeоткрытие канала. Останавливаемся там, где поток кадров вернулся —
/// это и есть лекарство, остальное можно вычеркнуть.
#[cfg(all(test, feature = "usb"))]
mod lab9 {
    use super::*;
    use crate::usbraw::Usb;

    fn stream_rate(ft: &mut Usb, secs: u64) -> usize {
        let t0 = Instant::now();
        let mut got = 0usize;
        let mut sink = vec![0u8; 8192];
        while t0.elapsed() < Duration::from_secs(secs) {
            match ft.read(&mut sink) {
                Ok(n) => got += n,
                Err(_) => {}
            }
        }
        got
    }

    #[test]
    #[ignore]
    fn revive_probe() {
        let mut ft = Usb::open_auto(&crate::usb_serial()).expect("прибор занят?");
        ft.set_timeouts(Duration::from_millis(500), Duration::from_secs(2))
            .unwrap();
        let base = stream_rate(&mut ft, 2);
        log(format!("A0 базовый поток за 2 с: {base} Б"));

        let spec = ProtocolSpec::cold_start();
        let settings = protocol::build_settings(
            protocol::PANEL_DEFAULT_VDIV,
            protocol::PANEL_DEFAULT_TIME,
            TrgSource::Ch1,
        );
        let [off, on] = protocol::encode_rearm(&spec, &settings).unwrap();

        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        let r = stream_rate(&mut ft, 2);
        log(format!("A1 после OFF→ON за 2 с: {r} Б {}", if r > 8192 { "← ПОТОК ВЕРНУЛСЯ" } else { "" }));
        if r > 8192 { return; }

        let g = protocol::encode_apply_settings(&spec, &settings).unwrap();
        for f in g[..4].iter() {
            ft.write_all(f).unwrap();
            std::thread::sleep(Duration::from_millis(8));
        }
        let r = stream_rate(&mut ft, 2);
        log(format!("A2 после пачки apply за 2 с: {r} Б {}", if r > 8192 { "← ПОТОК ВЕРНУЛСЯ" } else { "" }));
        if r > 8192 { return; }

        let _ = ft.purge_tx();
        ft.reset_channel().unwrap();
        ft.drop_rx();
        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        let r = stream_rate(&mut ft, 2);
        log(format!("A3 после purge+reset чипа и OFF→ON за 2 с: {r} Б {}", if r > 8192 { "← ПОТОК ВЕРНУЛСЯ" } else { "" }));
        if r > 8192 { return; }

        drop(ft);
        std::thread::sleep(Duration::from_millis(500));
        let mut ft = Usb::open_auto(&crate::usb_serial()).expect("перeоткрытие не вышло");
        ft.set_timeouts(Duration::from_millis(500), Duration::from_secs(2))
            .unwrap();
        ft.write_all(&off).unwrap();
        std::thread::sleep(Duration::from_millis(60));
        ft.write_all(&on).unwrap();
        let r = stream_rate(&mut ft, 2);
        log(format!("A4 после перeоткрытия канала и OFF→ON за 2 с: {r} Б {}", if r > 8192 { "← ПОТОК ВЕРНУЛСЯ" } else { "" }));
    }
}
