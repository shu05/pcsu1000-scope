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

/// Журнал — через очередь и отдельную нить-писатель. Прямой eprintln в
/// рабочую нить tokio опасен: stderr перенаправлен в файл, а во время
/// SMB-чтения этого файла Windows может держать его занятым — WriteFile
/// встает на секунды/минуты, рабочие нити рантайма голодают, HTTP молчит,
/// сторож будит процесс (замер 12.12 papa2). Очередь non-blocking: журнал
/// тонкий, терять нечего при переполнении.
static LOGQ: std::sync::OnceLock<std::sync::mpsc::SyncSender<String>> =
    std::sync::OnceLock::new();

pub fn spawn_log_writer() {
    let (tx, rx) = std::sync::mpsc::sync_channel::<String>(4096);
    let _ = LOGQ.set(tx);
    std::thread::Builder::new()
        .name("log-writer".into())
        .spawn(move || {
            for m in rx {
                let now = std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .unwrap_or_default()
                    .as_millis();
                let t = (now / 1000 + 3 * 3600) % 86400; // МСК
                eprintln!(
                    "[{:02}:{:02}:{:02}.{:03}] {m}",
                    t / 3600,
                    (t / 60) % 60,
                    t % 60,
                    now % 1000
                );
            }
        })
        .ok();
}

/// Строка журнала без префикса прибора (для серверных сообщений).
pub fn note(msg: impl std::fmt::Display) {
    match LOGQ.get() {
        Some(tx) => {
            let _ = tx.try_send(format!("{msg}"));
        }
        None => eprintln!("{msg}"),
    }
}

pub(crate) fn log(msg: impl std::fmt::Display) {
    note(format_args!("pcsu-core: {msg}"));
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
    /// измеренный период несущей последнего кадра (отсчётов на период), NAN если
    /// не видно; нужен для честной шкалы времени при эквивалентной оцифровке
    carrier_period: f64,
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
    /// подряд идущие кадры с «залипшим» каналом (>85% отсчётов на одном
    /// уровне) — ПЛИС отдаёт мёртвый канал поочерёдно то CH1, то CH2
    /// (замер 12.12 глубокой ночью: good/stuck чередуются волна за волной,
    /// экран при этом рисует «квадрат с плоскими макушками» вместо синуса).
    dead_frames: u32,
    /// флаг «панель ждёт команду» (ставит AsyncDevice до блокировки mutex);
    /// долгий захват видит его в циклах ожидания и отпускает замок
    cmd_pending: Option<std::sync::Arc<std::sync::atomic::AtomicBool>>,
    /// ПЛИС не переключилась на ETS-волны — не соваться в ETS-цикл до
    /// следующей команды панели (иначе каждая волна ждёт таймаут и кнопки
    /// висят за mutex'ом; владелец: «родная программа не виснет никогда»)
    ets_gave_up: bool,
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
    /// Слова для шины: без PCSU_ETS ступени ETS едут на шину как 2 мкс/дел
    /// (rate=0x00 в full-wave пачке ПЛИС понимает как ETS-режим и молчит,
    /// окно 8193 не набирается — отсюда «зависание» после клика по ETS).
    /// Шкала и метас при этом остаются настоящие (кнопка живая, fs=1 ГГц).
    fn wire_settings(&self) -> crate::config::Settings {
        let mut w = self.settings.clone();
        if !std::env::var("PCSU_ETS").is_ok() && w.is_ets() {
            w.time = crate::config::ETS_FIRST_INDEX - 1;
        }
        w
    }

    /// есть ли команда панели в очереди (см. AsyncDevice)
    fn cmd_wants(&self) -> bool {
        self.cmd_pending
            .as_ref()
            .map(|f| f.load(std::sync::atomic::Ordering::Acquire))
            .unwrap_or(false)
    }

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

        // docs/vendor-protocol-full.md раздел A (трасса вендора 12.12):
        // вендор НЕ пишет в чип до SetBitMode(7,en=1) и перезагружает образ
        // при КАЖДОМ открытии — даже по живому FPGA. Мы сначала зондировали
        // FIFO-режим — именно эти пробы по неперещёлкнутому чипу вешали
        // канал на холодном старте (замеры ночи 12–13.12, «повис не прибор»).
        ft.reset_channel()?;
        std::thread::sleep(Duration::from_millis(50));
        ft.set_timeouts(Duration::from_secs(5), Duration::from_secs(60))?;
        let loaded = (|| -> Result<()> {
            Self::bitbang_vendor_init(&mut ft)?; // бит-бэнг остаётся ВКЛЮЧЕННЫМ
            Self::load_firmware_image(&mut ft)?; // загрузка + пост-настройки по трассе
            Ok(())
        })();
        ft.set_timeouts(Duration::from_secs(5), Duration::from_secs(2))?;
        loaded?;
        if true {
            // PROM-режим: FPGA ещё не переварил ни байта, буфер FTDI забит,
            // и записи грузчика блокируются до тех пор, пока загрузчик ПЛИС
            // их выкушает (на Windows вендорский FT_Write без таймаута ждёт
            // ровно столько же). Штатный таймаут записи 2 с здесь рвёт
            // загрузку на первом же кадре инициализации — расширяем на время
            // ритуала и загрузки, потом возвращаем быстрый режим.
            ft.set_timeouts(Duration::from_secs(5), Duration::from_secs(60))?;
            let loaded = (|| -> Result<()> {
                Self::bitbang_vendor_init(&mut ft)?; // бит-бэнг остаётся ВКЛЮЧЕННЫМ
                Self::load_firmware_image(&mut ft)?; // загрузка + пост-настройки по трассе
                Ok(())
            })();
            ft.set_timeouts(Duration::from_secs(5), Duration::from_secs(2))?;
            loaded?;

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
            carrier_period: f64::NAN,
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
                description: "PCSU1000 (FTDI D2XX, SRAM-образ загружен)".into(),
                serial: crate::usb_serial(),
            },
            armed: false,
            last_strobe: Instant::now(),
            last_apply: Instant::now(),
            failed_reopens: 0,
            reopen_times: Vec::new(),
            desync_streak: 0,
            last_frame_at: Instant::now(), // probe-ON только что стробнул
            fresh_load: true,
            slow_frames: 0,
            dead_frames: 0,
            ets_gave_up: false,
            cmd_pending: None,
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
            // ПАНЕЛЬ ВСЁ РАВНО НУЖНО ВЕРНУТЬ: *self=Self::open() обнулил
            // программные настройки до заводских (time=6), а сервер про это
            // не знает — мета кадров врала развёртку после каждого
            // перeоткрытия, экран «мусорил» даже при живом потоке (12.12).
            self.armed = false;
            self.apply_settings(&keep)?;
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
    #[allow(dead_code)] // остаётся как диагностический зонд (recover/тесты)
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
                // Снять вооружение (apply=0) и вычистить хвосты: иначе ON из
                // probe оставляет ПЛИС вооружённой, она дописывает ещё кадры,
                // и capture_once спотыкается о рассогласованный поток
                // («QS=24576, волн 105» — замер 13.12 ночи).
                let _ = ft.write_all(&cw_off);
                std::thread::sleep(Duration::from_millis(30));
                let _ = Self::drain_rx(ft);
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
        // 13.12: по трассе вендор ставит SetBitMode(0) в том же тике, что
        // возврат последнего FT_Write — паузы не нужны. Оставляем 100 мс
        // только на недощёлкнутый чипом хвост его внутреннего буфера.
        let _ = total_bus;
        std::thread::sleep(Duration::from_millis(100));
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
        // ВРЕМЕННАЯ ДИАГНОСТИКА (12.12 вечер):_hex слов и что пришло на ON.
        {
            use std::fmt::Write as _;
            let mut s = String::new();
            for b in cw_off.iter() {
                let _ = write!(s, "{b:02X}");
            }
            s.push('|');
            for b in cw_on.iter() {
                let _ = write!(s, "{b:02X}");
            }
            std::thread::sleep(Duration::from_millis(700));
            let qs = self.ft()?.queue_status().unwrap_or(usize::MAX);
            log(format!("diag rearm: слова {s}; через 700 мс QS={qs}"));
        }
        Ok(())
    }

    /// Один кадр по RUN-циклу трассы: `CW(b13=0)` → поллинг QS ≥ 8192 (шаг
    /// 5 мс, таймаут min(caller, 2 с)) → `Read(8192)` → `Read(1)` = ID →
    /// `CW(b13=1)`. Purge между кадрами запрещён; при рассинхроне (`31 60`
    /// в начале окна) — полный дренаж и переввооружение.
    /// Прочитать ровно len байт, поминая что D2XX-чтение блокируется на свой
    /// таймаут; при пустом канале заблаговременно выходим по ошибке.
    fn read_exact_timeout(ft: &mut Usb, buf: &mut [u8]) -> Result<()> {
        let mut off = 0;
        while off < buf.len() {
            let n = ft.read(&mut buf[off..]).map_err(map_err)?;
            if n == 0 {
                return Err(Error::Usb("поток оборвался в середине окна".to_string()));
            }
            off += n;
        }
        Ok(())
    }

    fn capture_once(&mut self, timeout: Duration) -> Result<(Vec<u8>, Vec<u8>)> {
        if self.ft.is_none() {
            // хэндл закрыт после неудачной реабилитации (или прибор вытыкали
            // из USB и воткнули обратно) — открываемся заново сами
            log("хэндл закрыт — открываю прибор заново".to_string());
            let keep = self.settings.clone();
            let keep_state = self.state;
            let keep_cmd = self.cmd_pending.take();
            *self = Self::open()?;
            self.cmd_pending = keep_cmd;
            self.state = keep_state;
            // Как и в soft_reopen (12.12): `*self = Self::open()` обнулил
            // программные настройки до панельных (time=6), а сервер про это
            // не знает — без возврата панели мета кадров врала развёрткой
            // после каждого самоперeоткрытия (замер 12.12 ночь: после
            // «жёсткой USB-ошибки» экран показывал 10 мс/дел, а прибор
            // молча ехал на 1 мс/дел).
            self.armed = false;
            self.apply_settings(&keep)?;
        }
        // PCSU_ETS=1 включает настоящую ETS-охоту; по умолчанию кнопки ETS
        // меняют шкалу и продолжают обычный поток: ПЛИС после ETS-arm
        // залипает до recover, а владелец требует «не виснет никогда» (13.12)
        let ets_live = std::env::var("PCSU_ETS").is_ok();
        if ets_live && self.settings.is_ets() && !self.ets_gave_up {
            return self.capture_ets(Instant::now() + timeout.max(FRAME_TIMEOUT));
        }
        // Эталонный цикл оцифровки (12.12 вечер, трасса cold_run_1212_ok_today):
        // свежепрошитая ПЛИС игнорирует одиночные CW-стробы; каждую волну
        // поднимает ПОЛНАЯ пачка {рег уровня, рег7, рег5, строб A, строб B} +
        // ещё один строб A. Окно = 8192 отсчёта, ID приходит ПОСЛЕ данных
        // отдельным чтением после строба B. Проверено живьём: пачка даёт
        // настоящие отсчёты сигнала, старый OFF/ON-цикл — только филлер.
        let t_end = Instant::now() + timeout.max(FRAME_TIMEOUT);
        let mut waves = 0u8;
        // после неудачного хвостового окна — в следующий заход стробим
        // наверняка, сколько бы ни лежало (филлер не считается волной)
        let mut force_strobe = false;
        // Пачка строится из ТЕКУЩИХ настроек: регистры уровня и POS + пара
        // CW-стробов. Байт-в-байт совпадает с эталонной пачкой вендора
        // (рег0=уровень, рег7=POS1=119, рег5=POS2=120, A=1A341E15, B=1A341E11 —
        // брутфорс 12.12), поэтому кнопки Time/Div теперь реально переставляют
        // панель: прежние константы намертво держали 1 мс/дел 1 В/дел.
        loop {
            // команда панели обслуживается МЕЖДУ волнами: посреди волны её
            // не дождаться на медленных шкалах (кадр до ~2,8 с, ровно столько
            // рисует и вендор), а прерывание на каждом клике обрушивало поток
            // в ноль (замер 13.12). Кнопка ждёт максимум одну волну.
            if self.cmd_wants() {
                return Err(Error::State("команда панели — уступаю замок".into()));
            }
            // СБРОС МУСОРА перед каждой волной: после чужих слов (применение
            // настроек посреди потока, филлер загрузчика) в FIFO остаётся хвост
            // лишней волны — пачка на нём не поднимает окно, и кадры сыплются
            // мусором или встают намертво (замер 12.12 вечер: клики по панели
            // роняли поток в ноль). Выпиваем ровно столько, сколько лежит,
            // до тишины — как проигрывание золотой трассы. На здоровом цикле
            // FIFO пуст (прибор выдаёт волну только по нашей пачке), поэтому
            // дренаж ничего не стоит.
            // Очередь уже полнее окна — ПЛИС что-то выдала сама (после
            // командной бури бывает свободный ход). Окно берём из ХВОСТА
            // очереди: последние 8193 байта = [8192 данных][1 ID], это всегда
            // свежая волна, выравнивание не нужно вовсе (замер 13.12 утра:
            // QS=10500 и 215 пустых стробов при старом «дренаже до тишины»).
            let mut qs = self.ft()?.queue_status().map_err(map_err)?;
            let strobed_here = qs < CAPTURE_PACKET + 1 || force_strobe;
            if strobed_here {
                // недобор — съедаем огрызки и вооружаем заново
                let t_drain = Instant::now();
                while qs > 0 && t_drain.elapsed() < Duration::from_millis(1300) {
                    if self.cmd_wants() {
                        return Err(Error::State("команда панели — уступаю замок".into()));
                    }
                    let n = qs.min(4096);
                    let ft = self.ft()?;
                    let mut junk = vec![0u8; n];
                    Self::read_exact_timeout(ft, &mut junk)?;
                    qs = self.ft()?.queue_status().map_err(map_err)?;
                }
                let wire = self.wire_settings();
                let live = protocol::encode_apply_live(&self.spec, &wire)?;
                let rearm = protocol::encode_rearm(&self.spec, &wire)?;
                let words: Vec<&[u8]> = live
                    .iter()
                    .map(Vec::as_slice)
                    .chain([rearm[0].as_slice(), live[live.len() - 1].as_slice()])
                    .collect();
                for w in words {
                    self.ft()?.write_all(w).map_err(map_err)?;
                }
                let t0 = Instant::now();
                qs = loop {
                    if self.cmd_wants() {
                        return Err(Error::State("команда панели — уступаю замок".into()));
                    }
                    let q = self.ft()?.queue_status().map_err(map_err)?;
                    if q >= CAPTURE_PACKET + 1 || t0.elapsed() > Duration::from_secs(2) {
                        break q;
                    }
                    std::thread::sleep(Duration::from_millis(1));
                };
            }
            if qs >= CAPTURE_PACKET + 1 {
                // читаем весь хвост очереди, кадром считаются ПОСЛЕДНИЕ 8193
                // байта — огрызки впереди на них не влияют никогда
                let rearm = protocol::encode_rearm(&self.spec, &self.wire_settings())?;
                let ft = self.ft()?;
                let total = (qs as usize).min(65_536);
                let mut all = vec![0u8; total];
                Self::read_exact_timeout(ft, &mut all)?;
                ft.write_all(rearm[0].as_slice()).map_err(map_err)?;
                if let Some(ms) = std::env::var("PCSU_WAVE_PAUSE").ok()
                    .and_then(|s| s.trim().parse::<u64>().ok())
                {
                    std::thread::sleep(Duration::from_millis(ms));
                }
                if std::env::var("PCSU_RAW_DEBUG").is_ok() {
                    let w = &all[total.saturating_sub(8193)..total.min(8193 + total)];
                    let head: String = w[..48].iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().chunks(8).map(|c| c.join(" ")).collect::<Vec<_>>().join(" | ");
                    let hist = |par: usize| -> (usize, usize) {
                        let mut z = 0; let mut f = 0;
                        for (i, b) in w.iter().enumerate().skip(2) {
                            if (i - 2) % 2 == par {
                                if *b == 0x00 { z += 1; }
                                if *b == 0xFF { f += 1; }
                            }
                        }
                        (z, f)
                    };
                    let pairs = w.windows(2).filter(|x| x == b"\x31\x60").count();
                    log(format!("RAW-щуп: total={total} пар 31-60 в окне={pairs} голова: {head} чёт(00/FF)={:?} нечёт={:?}", hist(0), hist(1)));
                }
                if total >= CAPTURE_PACKET + 1 {
                    let off = total - (CAPTURE_PACKET + 1);
                    if let Some(frame) =
                        protocol::decode_capture_golden(&all[off..off + CAPTURE_PACKET])
                    {
                        force_strobe = false;
                        self.slow_frames = 0;
                        self.carrier_period = carrier_period(&frame.0);
                        let fs_btn = (122_880.0
                            / TIME_T_PER_DIV_S[self.settings.time as usize]).min(25.12e6);
                        if self.carrier_period.is_finite() {
                            log(format!(
                                "несущая кадра: P={:.2} отсч, f≈{:.1} кГц при шкале кнопки",
                                self.carrier_period,
                                fs_btn / self.carrier_period / 1e3
                            ));
                        } else {
                            log("несущая кадра: P=н/д (кадр короче периода)");
                        }
                        return Ok(frame);
                    }
                }
            }
            if strobed_here {
                force_strobe = false;
            } else {
                // хвост очереди волной не оказался (филлер/огрызок): сливаем
                // сколько успеем и в следующий раз стробим принудительно
                force_strobe = true;
                Self::drain_rx(self.ft()?)?;
            }
            waves += 1;
            if Instant::now() > t_end {
                // молчание/невыровненность — НЕ мёртвый канал: State, чтобы
                // read_frame не закрывал хэндл и не грузил образ заново
                return Err(Error::State(format!(
                    "пачка не подняла кадр: QS={qs}, волн {waves}"
                )));
            }
        }
    }

    /// ETS-цикл оцифровки (трасса 898–905 с + живой разбор 13.12): волна по
    /// 512 байт при пороге очереди 0x200 несёт ОДИН канал (256 отсчётов),
    /// волны чередуются CH1/CH2; после чтения — пара rearm off→on (4000/6000).
    /// Кадр = 16 волн на канал. Вендорский темп ~203 мс на волну.
    fn capture_ets(&mut self, t_end: Instant) -> Result<(Vec<u8>, Vec<u8>)> {
        let mut ch: [Vec<u8>; 2] = [
            Vec::with_capacity(4096),
            Vec::with_capacity(4096),
        ];
        let mut bad = 0u32;
        let mut waves = 0u32;
        while ch[0].len() < crate::frame::SAMPLES_PER_CHANNEL
            || ch[1].len() < crate::frame::SAMPLES_PER_CHANNEL
        {
            if self.cmd_wants() {
                return Err(Error::State("команда панели — уступаю замок".into()));
            }
            if Instant::now() > t_end {
                return Err(Error::State(format!(
                    "ETS не добрал кадр: {}+{} отсчётов, бракованных волн {bad}",
                    ch[0].len(),
                    ch[1].len()
                )));
            }
            // дренаж до нуля: остаток полноволнового потока после переключения
            // иначе читается «волной» (замер qs=5696) и заполняет кадр филлером
            let mut qs0 = self.ft()?.queue_status().map_err(map_err)?;
            let t_drain = Instant::now();
            while qs0 > 0 && t_drain.elapsed() < Duration::from_millis(1300) {
                let n = qs0.min(4096);
                let ft = self.ft()?;
                let mut junk = vec![0u8; n];
                Self::read_exact_timeout(ft, &mut junk)?;
                qs0 = self.ft()?.queue_status().map_err(map_err)?;
            }
            // Трасса 898437 мс, дословно: ПЛИС рождает волну только на полную
            // триплет-пачку A000(ch2|0x80) → 4000(старший ETS) → 6000(старший
            // ETS), записанную подряд. Одиночный arm без пары 4000/6000 волны
            // не даёт никогда — отсюда вечные «волны не пришли» (разбор 13.12).
            let [arm, off, on] = protocol::encode_ets_words(&self.spec, &self.settings)?;
            {
                let ft = self.ft()?;
                ft.write_all(&arm).map_err(map_err)?;
                ft.write_all(&off).map_err(map_err)?;
                ft.write_all(&on).map_err(map_err)?;
            }
            let t0 = Instant::now();
            let qs = loop {
                if self.cmd_wants() {
                    return Err(Error::State("команда панели — уступаю замок".into()));
                }
                let qs = self.ft()?.queue_status().map_err(map_err)?;
                // вендорская волна arrives ~200 мс после пачки; нет за 1,5 с — цикл сорвался
                if qs >= 512 || t0.elapsed() > Duration::from_millis(1500) {
                    break qs;
                }
                std::thread::sleep(Duration::from_millis(1));
            };
            if qs < 512 {
                bad += 1;
                if bad >= 3 {
                    log("ETS: триплеты не дают волны — кадр обычным циклом".to_string());
                    self.ets_gave_up = true;
                    let keep = self.settings.time;
                    self.settings.time = crate::config::ETS_FIRST_INDEX - 1;
                    let r = self.capture_once(Duration::from_secs(30));
                    self.settings.time = keep;
                    return r;
                }
                continue;
            }
            let ft = self.ft()?;
            let mut buf = vec![0u8; 512];
            Self::read_exact_timeout(ft, &mut buf)?;
            if std::env::var("PCSU_ETS_DEBUG").is_ok() && waves < 3 {
                let ev: Vec<u8> = buf[..64].iter().step_by(2).copied().collect();
                let od: Vec<u8> = buf[1..65].iter().step_by(2).copied().collect();
                log(format!(
                    "ETS-debug: qs={qs} {:.0}мс чёт:{} нечёт:{}",
                    t0.elapsed().as_millis(),
                    ev.iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(" "),
                    od.iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(" ")
                ));
            }
            match protocol::decode_ets_wave(&buf) {
                Some((samples, _parity)) => {
                    let slot = (waves % 2) as usize;
                    ch[slot].extend_from_slice(&samples);
                    waves += 1;
                }
                None => {
                    bad += 1;
                    // ПЛИС не переключилась на ETS-волну (холодный старт,
                    // остаток полноволнового потока): 8 бракованных подряд —
                    // честный откат на обычный кадр, кнопки ETS при этом
                    // остаются живыми, поток не падает в петлю ошибок.
                    if bad >= 2 {
                        log("ETS: волны не пришли — кадр обычным циклом \
                             (повторим только при смене настроек)".to_string());
                        self.ets_gave_up = true;
                        let keep = self.settings.time;
                        self.settings.time = crate::config::ETS_FIRST_INDEX - 1;
                        let r = self.capture_once(Duration::from_secs(30));
                        self.settings.time = keep;
                        return r;
                    }
                }
            }
        }
        ch[0].truncate(crate::frame::SAMPLES_PER_CHANNEL);
        ch[1].truncate(crate::frame::SAMPLES_PER_CHANNEL);
        // первые ~3 отсчёта каждой 255-волны — мусор шины (206/142 и т.п.,
        // тот же эффект, что на полном кадре), на склейке торчат иглы.
        // Задним числом замазываем их четвёртым отсчётом той же волны.
        for v in ch.iter_mut() {
            let mut k = 0usize;
            while k + 4 < v.len() {
                let good = v[k + 3];
                v[k] = good;
                v[k + 1] = good;
                v[k + 2] = good;
                k += 255;
            }
        }
        let sp = |v: &[u8]| -> u64 {
            let mut s = v.to_vec();
            s.sort_unstable();
            u64::from(s[s.len() - s.len() / 100 - 1]) - u64::from(s[s.len() / 100])
        };
        log(format!(
            "ETS кадр: {} волн, span CH1={} CH2={}",
            waves,
            sp(&ch[0]),
            sp(&ch[1])
        ));
        let [a, b] = ch;
        Ok((a, b))
    }

    /// Метаданные текущего канала для пересчёта отсчётов в мВ.
    fn meta(&self) -> FrameMeta {
        let tdiv = TIME_T_PER_DIV_S[self.settings.time as usize];
        FrameMeta {
            // Реальная частота КАНАЛА на панели 1 мс/дел = 200 кО/с, а не
            // 409,6 кО/с. Замер 12.12 вечер на входе 200,000 кГц: волна кадра
            // плавная (не двуточечный зигзаг) и замыкается ровно за 625
            // отсчёта — так может выглядеть только срыв биения при fs_ch ≈
            // 200,0 кО/с ±0,3%. Прежняя формула 4096/(10·tdiv) считала байты
            // Шкала КАДРА привязана к КНОПКЕ ВРЕМЕНИ, а не к частоте входа
            // (прямое указание владельца 12.12 ночь: «должен привязываться к
            // нажатой временной кнопке, а не к частоте входного сигнала»).
            // Тактовый закон ПЛИС, измеренный по всем ступеням:
            //   fs = min(122 880 / tdiv, 25.12e6)
            // точки: P=501@50ms, 1237@20ms, 2450@10ms, ~4900@5ms (сигнал 5 кГц),
            //        P=251.2@2us (сигнал 100 кГц → ровно потолок 25.12 МСт/с).
            // До 5 ms/дел включительно развёртка эквивалентная РАСТЯНУТАЯ
            // (окно кадра = tdiv/30), с 2 ms/дел — полная скорость. Точность
            // закона ±2% — это целочисленный k-lock ПЛИС (P кратно периоду
            // входа), лучше без знания входной частоты в принципе нельзя;
            // ручная доводка есть в интерфейсе («Калибр. по эталону», ×k),
            // сервер от частоты входа больше НЕ зависит (PCSU_CAL_FZ убран:
            // при смене генератора 5к→100к он врает в разы — проверка 12.12).
            sample_rate_hz: if self.settings.is_ets() {
                1e9 // ETS: паспортная эквивалентная скорость 1 Гвыб/с
            } else {
                (122_880.0 / tdiv).min(25.12e6)
            },
            // Полный масштаб АЦП = 8 делений экрана, а не одно: 5 Vpp при
            // 1 В/div дают ровно 160 отсчётов размаха (замер 12.12 с эталонным
            // WinDso на входе), то есть 8·vdiv/256 = 31,25 мВ/отсчёт.
            full_scale_mv: VDIV_MV_PER_DIV[self.settings.vdiv1 as usize] * 8.0,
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

    fn attach_cmd(&mut self, flag: std::sync::Arc<std::sync::atomic::AtomicBool>) {
        self.cmd_pending = Some(flag);
        log("флаг команд панели пристёгнут к драйверу".to_string());
    }

    fn apply_settings(&mut self, settings: &Settings) -> Result<()> {
        // ETS пробуем один раз: переключение между самими ETS-ступенями
        // повторной пробы не заслуживает (иначе каждый клик по ETS стоит
        // панель ~7 с). Разрешаем новую пробу при входе в ETS снаружи и
        // при выходе из него.
        let was_ets = self.settings.is_ets();
        if !(was_ets && settings.is_ets()) {
            self.ets_gave_up = false;
        }
        self.last_apply = Instant::now();
        // Выход из ETS по трассе 925750: сначала закрывающая пара слов,
        // всё ещё с ETS-битом и НОВЫМ rate — иначе ПЛИС остаётся в
        // гигагерцовой машине и шлёт 512-байтовые волны под обычную шкалу
        // (прямоугольники на экране 09.12).
        if self.settings.is_ets() && !settings.is_ets() {
            let close = protocol::encode_ets_exit(&self.spec, settings)?;
            for f in close.iter() {
                self.write_frame(f)?;
            }
            log("выход из ETS: закрывающая пара со старшим битом отправлена".to_string());
        }
        let mut wire = settings.clone();
        if !std::env::var("PCSU_ETS").is_ok() && wire.is_ets() {
            wire.time = crate::config::ETS_FIRST_INDEX - 1;
        }
        let frames = protocol::encode_apply_live(&self.spec, &wire)?;
        let mut s = settings.clone();
        s.validate();
        let time_changed = self.settings.time != s.time;
        self.settings = s;
        log(format!(
            "apply: настройки прибора теперь time={} vdiv1={} (метас: fs={:.0} Гц, fsmv={:.0} мВ)",
            self.settings.time,
            self.settings.vdiv1,
            self.meta().sample_rate_hz,
            self.meta().full_scale_mv
        ));
        // Эталонный мир (трасса cold_run_1212): вендор пишет пачки слов ПРЯМО
        // ПОСРЕДИ живого потока; OFF/дренаж/линч — ритуалы старого PROM-режима,
        // на свежей ПЛИС они как раз и вешают оцифровку (замер 12.12 вечер:
        // apply с OFF обрушил поток в ноль). Группа = три регистра + одно
        // CW(apply=1,strobe=1); capture_once соберёт следующую волну уже из
        // новых настроек.
        for f in frames.iter() {
            self.write_frame(f)?;
        }
        // ВНИМАНИЕ (замеры 13.12): пара перевооружения C.4 поверх нашей пачки
        // даёт ЛИШНИЙ строб, а дренаж между словами съедает уже начатую
        // ответную волну — ПЛИС замолкает до recover (QS=911, «пачка не
        // подняла кадр»). Наша пачка сама по себе = apply+строб, поэтому
        // остаток очереди вычищает следующий capture_once (хвостовое окно +
        // force_strobe), а не apply.
        if time_changed {
            self.slow_frames = 0;
        }
        Ok(())
    }

    fn run(&mut self) -> Result<()> {
        // Гонку оцифровки ведёт capture_once: каждая волна начинается полной
        // пачкой слов. Run = разрешение потока; OFF+ON-ритуал свежей ПЛИС
        // только вредит.
        self.armed = false;
        self.state = RunState::Running;
        Ok(())
    }

    fn recover(&mut self) -> Result<()> {
        // «вынь и вставь шнур» извне: RECONFIG + загрузка образа + ран
        self.hard_recover()?;
        self.run()
    }

    fn stop(&mut self) -> Result<()> {
        // OFF-слово на свежей ПЛИС — яд; остановка = просто закрыть поток.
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
        // захват начался СВЕЖИМ — флаг старой команды больше не актуален
        if let Some(f) = &self.cmd_pending {
            f.store(false, std::sync::atomic::Ordering::Release);
        }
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

    #[test]
    fn carrier_period_finds_locked_sine() {
        // синус с P=491 отсчётов/период (как 5 кГц на 50 ms/дел) — детектор
        // обязан вернуть период, а не субгармонику
        let ch: Vec<u8> = (0..4096)
            .map(|i| (96.0 + 80.0 * (2.0 * std::f64::consts::PI * i as f64 / 491.0).sin()) as u8)
            .collect();
        let p = carrier_period(&ch);
        assert!(p.is_finite() && (p - 491.0).abs() < 12.0, "P={p}");
    }

    #[test]
    fn carrier_period_fits_subperiod_arc() {
        // кадр короче периода (видно 0.5 периода дуги) — МНК-подготовка
        // обязана достать P и оттуда, в пределах нескольких процентов
        let ch: Vec<u8> = (0..4096)
            .map(|i| (96.0 + 80.0 * (2.0 * std::f64::consts::PI * i as f64 / 8000.0 + 0.6).sin()) as u8)
            .collect();
        let p = carrier_period(&ch);
        assert!(p.is_finite() && (p - 8000.0).abs() < 0.08 * 8000.0, "P={p}");
    }

    #[test]
    fn carrier_period_refuses_noise() {
        // постоянная подложка с мелким шумом — периода нет, NaN
        let ch: Vec<u8> = (0..4096).map(|i| 96 + (i % 7) as u8 - 3).collect();
        assert!(carrier_period(&ch).is_nan());
    }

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
                let res = d.capture_once(Duration::from_secs(12));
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

/// Период несущей в отсчётах: снять медленную огибающую скользящим средним
/// (окно 257) и взять медиану расстояний между подъёмами через среднее.
/// true — канал мёртв: одна и та же кодовая точка держится >85% кадра.
fn dead_channel(ch: &[u8]) -> bool {
    let mut hist = [0u32; 256];
    for &v in ch {
        hist[v as usize] += 1;
    }
    let top = hist.iter().max().copied().unwrap_or(0);
    ch.len() >= 512 && top * 100 / (ch.len() as u32) > 85
}

fn carrier_period(ch: &[u8]) -> f64 {
    // Период сигнала в отсчётах кадра ПОДГОТОВКОЙ СИНУСА. Автокорреляция
    // работает только когда в кадре есть целый период; на 5 ms/дел кадр
    // вмещает 0.8 периода и выдумывала P (владелец: «5мс — 853 Гц вместо
    // ~10 кГц на полупериоде»). Протяжённый же синус дёшево и точно
    // подгоняется МНК: модель A·sin(2πn/P)+B·cos(… )+C+D·n линейна по
    // (A,B,C,D), поэтому для каждого кандидата P остаётся решить 4×4 —
    // а P перебираем логарифмической сеткой с сужением. Так период виден
    // и в полном периоде, и в дуге в 0.5–0.9 периода.
    let n = ch.len();
    if n < 300 {
        return f64::NAN;
    }
    let mn = *ch.iter().min().unwrap_or(&0) as f64;
    let mx = *ch.iter().max().unwrap_or(&0) as f64;
    if mx - mn < 8.0 {
        return f64::NAN; // тишина/шум
    }
    let y: Vec<f64> = ch.iter().map(|&v| v as f64).collect();

    // невязка МНК при периоде P (базис sin,cos,1,n)
    let resid = |p: f64| -> Option<(f64, f64)> {
        let th = 2.0 * std::f64::consts::PI / p;
        let (mut sc, mut cc) = (0.0f64, 1.0f64);
        let mut a = [[0.0f64; 5]; 4];
        for i in 0..n {
            let s = (th * i as f64).sin();
            let c = (th * i as f64).cos();
            let _ = (&mut sc, &mut cc);
            let b = [s, c, 1.0, i as f64];
            for r in 0..4 {
                for k in 0..4 {
                    a[r][k] += b[r] * b[k];
                }
                a[r][4] += b[r] * y[i];
            }
        }
        // гауссово решение 4×5
        let m = &mut a;
        for col in 0..4 {
            let mut piv = col;
            for r in col + 1..4 {
                if m[r][col].abs() > m[piv][col].abs() {
                    piv = r;
                }
            }
            if m[piv][col].abs() < 1e-9 {
                return None;
            }
            m.swap(col, piv);
            for r in 0..4 {
                if r == col {
                    continue;
                }
                let f = m[r][col] / m[col][col];
                for k in col..5 {
                    m[r][k] -= f * m[col][k];
                }
            }
        }
        let coef: Vec<f64> = (0..4).map(|r| m[r][4] / m[r][r]).collect();
        let amp = (coef[0] * coef[0] + coef[1] * coef[1]).sqrt();
        let mut rss = 0.0f64;
        for i in 0..n {
            let f = coef[0] * (th * i as f64).sin() + coef[1] * (th * i as f64).cos()
                + coef[2] + coef[3] * i as f64;
            rss += (y[i] - f) * (y[i] - f);
        }
        Some((rss / n as f64, amp))
    };

    // сетка кандидатов 150..40000 отсчётов/период, затем сужение в 3 раунда
    let mut best = (f64::INFINITY, 0.0f64);
    let (mut lo, mut hi) = (150.0f64, 40000.0f64);
    for round in 0..3 {
        let steps = if round == 0 { 260 } else { 24 };
        let ratio = (hi / lo).powf(1.0 / steps as f64);
        let mut p = lo;
        let mut rp = (f64::INFINITY, 0.0f64);
        while p <= hi {
            if let Some((r, amp)) = resid(p) {
                if amp > 6.0 && r < rp.0 {
                    rp = (r, p);
                }
            }
            p *= ratio;
        }
        if !rp.1.is_finite() || rp.0 >= best.0 * 1e9 && round > 0 {
            break;
        }
        best = (rp.0, rp.1);
        // сузим окно вокруг победителя
        lo = rp.1 / 1.35;
        hi = rp.1 * 1.35;
    }
    if !best.1.is_finite() {
        return f64::NAN;
    }
    let (rms, amp) = match resid(best.1) {
        Some(v) => v,
        None => return f64::NAN,
    };
    // качество: синус должен объяснять форму, а не шум
    if rms.sqrt() < 0.28 * amp && amp > 6.0 && best.1 >= 150.0 && best.1 <= 40000.0 {
        best.1
    } else {
        f64::NAN
    }
}