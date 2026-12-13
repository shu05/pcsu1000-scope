//! Двухканальный USB-транспорт: вендорский D2XX или libusb напрямую.
//!
//! Полётный журнал 11.12 показал: залипание лечится только повторным
//! открытием USB-контекста (он включает сброс чипа), а «словесные» реанимации
//! бессильны — то есть мёрзнет состояние канала приёма. Канал `Raw` убирает
//! непрозрачный слой D2XX целиком: свои bulk-пересылки через libusb и ПОСТОЯННЫЙ
//! насос входящего потока — отдельный поток держит в ядре незавершённый bulk-IN
//! UРБ без пауз вообще. Паузы между опросами приёма (миллисекунды на декод
//! кадра, вещание и запись слов) переполняли FIFO чипа на несколько байт, срывали
//! фазу потока и через десятки кадров приводили к залипанию. Выбор канала —
//! переменная окружения `PCSU_BACKEND=d2xx|libusb` (по умолчанию libusb).

use std::collections::VecDeque;
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::time::{Duration, Instant};

use crate::{
    ftdi::log,
    Error, Result,
};

#[cfg(feature = "usb")]
use libftd2xx::FtdiCommon;

/// Общий транспорт для PcsuUsb: пять операций поверх любого канала.
pub enum Usb {
    D2xx(Box<D2xxLink>),
    Raw(Box<RawLink>),
}

/// Обёртка вендорского D2XX: держим Ftdi и прокидываем вызовы.
#[cfg(feature = "usb")]
pub struct D2xxLink {
    pub ft: libftd2xx::Ftdi,
}

impl Usb {
    /// Выбор канала по PCSU_BACKEND (libusb|d2xx), умолчание libusb.
    /// С 12.12 libusb — канал по умолчанию: многословные записи поверх
    /// идущего потока статическая libftd2xx портила через один клик
    /// (около 20 зависаний за вечер на прямом порту), насос rusb те же
    /// 70 переключений шкал не потерял ни одного. D2XX оставлен как
    /// явный PCSU_BACKEND=d2xx для сравнений.
    pub fn open_auto(serial: &str) -> Result<Self> {
        let be = std::env::var("PCSU_BACKEND").unwrap_or_default();
        // На Windows D2XX — родная дорожка: прибор сидит на ftdibus, а
        // libusb-каналу там нечем взять интерфейс. Молчаливый дефолт — D2XX.
        if be.eq_ignore_ascii_case("d2xx") || (be.is_empty() && cfg!(windows)) {
            Self::open_d2xx(serial)
        } else {
            Ok(Self::Raw(Box::new(RawLink::open(serial)?)))
        }
    }

    #[cfg(feature = "usb")]
    pub fn open_d2xx(serial: &str) -> Result<Self> {
        // FT_SetVIDPID существует только в юниксовой D2XX: там чипы с чужими
        // VID/PID иначе в список не попадают. На Windows привязку делает
        // INF-драйвер ftdibus, а не вызов из приложения.
        #[cfg(unix)]
        libftd2xx::set_vid_pid(crate::USB_VID, crate::USB_PID)
            .map_err(crate::ftdi::map_err)?;
        let ft = libftd2xx::Ftdi::with_serial_number(serial)
            .map_err(|_| Error::DeviceNotFound)?;
        Ok(Self::D2xx(Box::new(D2xxLink { ft })))
    }

    #[cfg(not(feature = "usb"))]
    pub fn open_d2xx(_serial: &str) -> Result<Self> {
        Err(Error::Feature("сборка без D2XX: канал libusb".into()))
    }
}

// ───────────────────────────── прямой libusb ─────────────────────────────

enum Cmd {
    Write(Vec<u8>, mpsc::Sender<Result<()>>),
    Req(u8, u16),
    Reset(mpsc::Sender<Result<()>>),
    Diag(mpsc::Sender<String>),
    ChipReset(mpsc::Sender<Result<()>>),
    Reclaim(mpsc::Sender<Result<()>>),
    HaltClear(mpsc::Sender<Result<()>>),
    Halt,
}

/// Канал прямого libusb. Все пересылки выполняет один поток-владелец: он же
/// выгребает bulk-IN без остановки (UРБ стоит в ядре 24/7), он же пишет OUT и
/// служебные запросы — порядок операций над чипом линейный, гонок нет.
pub struct RawLink {
    cmd_tx: SyncSender<Cmd>,
    up_rx: Receiver<Result<Vec<u8>>>,
    rx: VecDeque<u8>,
    read_to: Duration,
    write_to: Duration,
    pump: Option<std::thread::JoinHandle<()>>,
}

impl RawLink {
    pub fn open(serial: &str) -> Result<Self> {
        let (cmd_tx, cmd_rx) = mpsc::sync_channel::<Cmd>(8);
        let (up_tx, up_rx) = mpsc::channel::<Result<Vec<u8>>>();
        let serial_owned = serial.to_string();
        let pump = std::thread::spawn(move || {
            use rusb::UsbContext;
            // насос владеет контекстом и хэндлом целиком (rusb-типы не Send)
            let ctx = match rusb::Context::new() {
                Ok(c) => c,
                Err(e) => {
                    let _ = up_tx.send(Err(Error::Usb(e.to_string())));
                    return;
                }
            };
            let dl = match ctx.devices() {
                Ok(dl) => dl,
                Err(e) => {
                    let _ = up_tx.send(Err(Error::Usb(e.to_string())));
                    return;
                }
            };
            let mut dev = None;
            for d in dl.iter() {
                let dd = match d.device_descriptor() {
                    Ok(dd) => dd,
                    Err(_) => continue,
                };
                if dd.vendor_id() != crate::USB_VID
                    || dd.product_id() != crate::USB_PID
                {
                    continue;
                }
                let h = match d.open() {
                    Ok(h) => h,
                    Err(_) => continue,
                };
                match h.read_serial_number_string_ascii(&dd) {
                    Ok(sn) if sn == serial_owned || serial_owned.is_empty() => {}
                    _ => {
                        if !serial_owned.is_empty() {
                            continue;
                        }
                    }
                }
                dev = Some(h);
                break;
            }
            let handle = match dev {
                Some(h) => h,
                None => {
                    let _ = up_tx.send(Err(Error::DeviceNotFound));
                    return;
                }
            };
            // FTDI в FIFO-режиме: EP1 IN = 0x81, EP2 OUT = 0x02, интерфейс 0
            // (проверено lsusb на этом стенде).
            const EP_IN: u8 = 0x81;
            const EP_OUT: u8 = 0x02;
            const IFACE: u8 = 0;
            #[cfg(unix)]
            {
                let _ = handle.detach_kernel_driver(IFACE);
            }
            // 13.12 ночь, правило владельца «повис не прибор, что-то в ОС»:
            // после перетыкания/переподключения в другой порт pipe bulk OUT
            // мёртв, даже когда конфигурация «активна» — ядро/xhci с клоном
            // GBM оставляют данные без хода, и любой write висит до таймаута.
            // Лечится только ПРИНУДИТЕЛЬНЫМ переустановлением конфигурации
            // (вендорский D2XX FT_OpenEx делает это внутри, наш raw-бэкенд
            // обязан делать явно). Замер: голая запись до — висит, сразу
            // после set_configuration(1) — проходит за нули. Держим безусловно
            // при каждом открытии; halt с обоих EP снимаем на всякий случай.
            if let Err(e) = handle.set_active_configuration(1) {
                log(format!(
                    "usbraw: принудительная конфигурация 1 вернула {e} — пробуем дальше"
                ));
            }
            if let Err(e) = handle.claim_interface(IFACE) {
                let _ = up_tx.send(Err(Error::Usb(format!("claim_interface: {e}"))));
                return;
            }
            let _ = handle.clear_halt(EP_IN);
            let _ = handle.clear_halt(EP_OUT);
            let _ = up_tx.send(Ok(Vec::new())); // рукопожатие: канал открыт

            let mut tmp = vec![0u8; 4096];
            loop {
                // служебные операции и записи — без ожидания
                while let Ok(cmd) = cmd_rx.try_recv() {
                    match cmd {
                        Cmd::Write(data, ack) => {
                            let mut off = 0usize;
                            let mut res = Ok(());
                            while off < data.len() {
                                let n = usize::min(data.len() - off, 4096);
                                match handle.write_bulk(
                                    EP_OUT,
                                    &data[off..off + n],
                                    Duration::from_secs(5),
                                ) {
                                    Ok(_) => off += n,
                                    Err(e) => {
                                        res = Err(Error::Usb(e.to_string()));
                                        break;
                                    }
                                }
                            }
                            let _ = ack.send(res);
                        }
                        Cmd::Req(request, value) => {
                            let _ = handle.write_control(
                                0x40, request, value, 0, &[],
                                Duration::from_millis(300));
                        }
                        Cmd::Reset(ack) => {
                            let _ = handle.clear_halt(EP_IN);
                            let _ = handle.clear_halt(EP_OUT);
                            // SIO RESET_MODEM: сброс потока чипа без перезагрузки
                            let _ = handle.write_control(
                                0x40, 0x00, 0x0001, 0, &[],
                                Duration::from_millis(300));
                            let _ = ack.send(Ok(()));
                        }
                        Cmd::Diag(ack) => {
                            // GET_STATUS(ENDPOINT): бит HALT у каждого EP +
                            // пробная запись 66 байт на OUT
                            let mut st = [0u8; 2];
                            let rin = handle.read_control(
                                0xC2, 0x00, 0x0000, 0x0081, &mut st,
                                Duration::from_millis(300));
                            let hin = rin.as_ref().map(|_| st[0] & 1).unwrap_or(9);
                            let rout = handle.read_control(
                                0xC2, 0x00, 0x0000, 0x0002, &mut st,
                                Duration::from_millis(300));
                            let hout = rout.as_ref().map(|_| st[0] & 1).unwrap_or(9);
                            let wres = handle.write_bulk(
                                EP_OUT, &[0xffu8; 66], Duration::from_millis(500));
                            let _ = ack.send(format!(
                                "HALT in={hin} out={hout} wres={wres:?}"));
                        }
                        Cmd::ChipReset(ack) => {
                            // SIO_RESET_SIO (value=0): полный сброс чипа,
                            // снимает FIFO и toggle обоих pipes
                            let r = handle.write_control(
                                0x40, 0x00, 0x0000, 0, &[],
                                Duration::from_millis(500));
                            let _ = handle.clear_halt(EP_IN);
                            let _ = handle.clear_halt(EP_OUT);
                            let _ = ack.send(r.map(|_| ()).map_err(|e| Error::Usb(e.to_string())));
                        }
                        Cmd::Reclaim(ack) => {
                            // отпустить и заново заявить интерфейс на том же
                            // хэндле: отделяет «состояние pipe-пар» от «состояния
                            // хэндла/процесса»
                            let _ = handle.release_interface(IFACE);
                            std::thread::sleep(Duration::from_millis(200));
                            let r = handle.claim_interface(IFACE);
                            let _ = ack.send(r.map(|_| ()).map_err(|e| Error::Usb(e.to_string())));
                        }
                        Cmd::HaltClear(ack) => {
                            // только CLEAR_FEATURE(ENDPOINT_HALT) на оба EP:
                            // сбрасывает data-toggle хоста И прибора, чип не трогает
                            let a = handle.clear_halt(EP_IN);
                            let b = handle.clear_halt(EP_OUT);
                            let res = a.and(b).map(|_| ()).map_err(|e| Error::Usb(e.to_string()));
                            let _ = ack.send(res);
                        }
                        Cmd::Halt => return,
                    }
                }
                // один UРБ на чтение: таймаут короткий, чтобы записям не ждать
                match handle.read_bulk(EP_IN, &mut tmp, Duration::from_millis(10)) {
                    Ok(n) if n > 0 => {
                        if std::env::var("PCSU_WIRE").is_ok() {
                            crate::ftdi::log(&format!(
                                "WIRE {} IN {n}",
                                crate::epoch_ms()));
                        }
                        if up_tx.send(Ok(tmp[..n].to_vec())).is_err() {
                            return; // читатель умер
                        }
                    }
                    Ok(_) => {}
                    Err(rusb::Error::Timeout) | Err(rusb::Error::Io) => {}
                    Err(e) => {
                        let _ = up_tx.send(Err(Error::Usb(e.to_string())));
                        return;
                    }
                }
            }
        });
        // ждём рукопожатие
        match up_rx.recv_timeout(Duration::from_secs(3)) {
            Ok(Ok(_)) => {}
            Ok(Err(e)) => return Err(e),
            Err(_) => return Err(Error::Usb("насос не открыл канал".into())),
        }
        Ok(Self {
            cmd_tx,
            up_rx,
            rx: VecDeque::new(),
            read_to: Duration::from_secs(5),
            write_to: Duration::from_secs(5),
            pump: Some(pump),
        })
    }

    /// Забрать из очереди насоса всё, что там накопилось.
    fn poll(&mut self) {
        while let Ok(item) = self.up_rx.try_recv() {
            match item {
                Ok(v) => self.rx.extend(v.into_iter()),
                Err(e) => {
                    crate::ftdi::log(&format!("канал libusb: {e}"));
                    self.rx.clear();
                }
            }
        }
    }

    fn req(&mut self, request: u8, value: u16) {
        let _ = self.cmd_tx.send(Cmd::Req(request, value));
    }
}

impl Drop for RawLink {
    fn drop(&mut self) {
        if let Some(tx) = self.pump.take() {
            let _ = self.cmd_tx.send(Cmd::Halt);
            let _ = tx.join();
        }
    }
}

// ───────────────────────── единый интерфейс операций ─────────────────────────

impl Usb {
    pub fn queue_status(&mut self) -> Result<usize> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft.queue_status().map_err(crate::ftdi::map_err),
            Self::Raw(l) => {
                l.poll();
                Ok(l.rx.len())
            }
        }
    }

    /// Один необязательно полный кусок (как FT_Read с таймаутом).
    pub fn read(&mut self, buf: &mut [u8]) -> Result<usize> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft.read(buf).map_err(crate::ftdi::map_err),
            Self::Raw(l) => {
                let deadline = Instant::now() + l.read_to;
                while l.rx.is_empty() && Instant::now() < deadline {
                    match l.up_rx.recv_timeout(Duration::from_millis(50)) {
                        Ok(Ok(v)) => l.rx.extend(v.into_iter()),
                        Ok(Err(e)) => return Err(e),
                        Err(mpsc::RecvTimeoutError::Timeout) => {}
                        Err(mpsc::RecvTimeoutError::Disconnected) => {
                            return Err(Error::Usb("насос остановлен".into()));
                        }
                    }
                }
                if l.rx.is_empty() {
                    return Err(Error::Timeout);
                }
                let n = usize::min(l.rx.len(), buf.len());
                for b in buf[..n].iter_mut() {
                    *b = l.rx.pop_front().unwrap();
                }
                Ok(n)
            }
        }
    }

    /// Забить буфер целиком (как FT_Read без досрочного возврата).
    pub fn read_all(&mut self, buf: &mut [u8]) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft.read_all(buf).map_err(crate::ftdi::map_err),
            Self::Raw(l) => {
                let deadline = Instant::now() + l.read_to;
                let mut off = 0usize;
                while off < buf.len() {
                    if let Some(b) = l.rx.pop_front() {
                        buf[off] = b;
                        off += 1;
                        continue;
                    }
                    match l.up_rx.recv_timeout(Duration::from_millis(100)) {
                        Ok(Ok(v)) => l.rx.extend(v.into_iter()),
                        Ok(Err(e)) => return Err(e),
                        Err(mpsc::RecvTimeoutError::Timeout) => {}
                        Err(mpsc::RecvTimeoutError::Disconnected) => {
                            return Err(Error::Usb("насос остановлен".into()));
                        }
                    }
                    if off == 0 && Instant::now() >= deadline {
                        return Err(Error::Timeout);
                    }
                }
                Ok(())
            }
        }
    }

    /// Сбросить очередь приёма канала (Raw — буфер, D2XX — нечего: там
    /// очередь = FIFO чипа, его чистит purge/reset).
    pub fn drop_rx(&mut self) {
        if let Self::Raw(l) = self {
            l.rx.clear();
        }
    }

    /// Выкинуть n байт из очереди приёма (Raw): пересинхронизация окна.
    pub fn skip(&mut self, n: usize) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(_) => {
                let mut tmp = [0u8; 512];
                let mut left = n;
                while left > 0 {
                    let k = usize::min(left, tmp.len());
                    self.read(&mut tmp[..k])?;
                    left -= k;
                }
                Ok(())
            }
            Self::Raw(l) => {
                let mut left = n;
                while left > 0 {
                    if let Some(_b) = l.rx.pop_front() {
                        left -= 1;
                        continue;
                    }
                    match l.up_rx.recv_timeout(Duration::from_millis(100)) {
                        Ok(Ok(v)) => l.rx.extend(v.into_iter()),
                        Ok(Err(e)) => return Err(e),
                        Err(mpsc::RecvTimeoutError::Timeout) => {}
                        Err(mpsc::RecvTimeoutError::Disconnected) => {
                            return Err(Error::Usb("насос остановлен".into()));
                        }
                    }
                }
                Ok(())
            }
        }
    }

    /// Диагностика состояния pipes: HALT-биты эндпоинтов и пробная запись.
    /// Полный сброс чипа запросом SIO_RESET_SIO (value=0).
    pub fn chip_reset(&mut self) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft.reset().map_err(crate::ftdi::map_err),
            Self::Raw(l) => {
                let (ack_tx, ack_rx) = mpsc::channel();
                l.cmd_tx.send(Cmd::ChipReset(ack_tx))
                    .map_err(|_| Error::Usb("насос остановлен".into()))?;
                l.rx.clear();
                ack_rx
                    .recv_timeout(Duration::from_secs(3))
                    .map_err(|_| Error::Timeout)?
            }
        }
    }

    /// Только снятие HALT/toggle обоих эндпоинтов (без сброса чипа).
    pub fn halt_clear(&mut self) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(_) => Err(Error::Feature("halt_clear только для libusb".into())),
            Self::Raw(l) => {
                let (ack_tx, ack_rx) = mpsc::channel();
                l.cmd_tx.send(Cmd::HaltClear(ack_tx))
                    .map_err(|_| Error::Usb("насос остановлен".into()))?;
                l.rx.clear();
                ack_rx
                    .recv_timeout(Duration::from_secs(3))
                    .map_err(|_| Error::Timeout)?
            }
        }
    }

    /// Отпустить и заново заявить интерфейс, не закрывая хэндл.
    pub fn reclaim(&mut self) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(_) => Err(Error::Feature("reclaim только для libusb".into())),
            Self::Raw(l) => {
                let (ack_tx, ack_rx) = mpsc::channel();
                l.cmd_tx.send(Cmd::Reclaim(ack_tx))
                    .map_err(|_| Error::Usb("насос остановлен".into()))?;
                l.rx.clear();
                ack_rx
                    .recv_timeout(Duration::from_secs(3))
                    .map_err(|_| Error::Timeout)?
            }
        }
    }

    pub fn diag(&mut self) -> String {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(_) => "diag только для канала libusb".into(),
            Self::Raw(l) => {
                let (ack_tx, ack_rx) = mpsc::channel();
                if l.cmd_tx.send(Cmd::Diag(ack_tx)).is_err() {
                    return "насос остановлен".into();
                }
                ack_rx
                    .recv_timeout(Duration::from_secs(3))
                    .unwrap_or_else(|_| "нет ответа насоса".into())
            }
        }
    }

    pub fn write_all(&mut self, data: &[u8]) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft.write_all(data).map_err(crate::ftdi::map_err),
            Self::Raw(l) => {
                let (ack_tx, ack_rx) = mpsc::channel();
                l.cmd_tx.send(Cmd::Write(data.to_vec(), ack_tx))
                    .map_err(|_| Error::Usb("насос остановлен".into()))?;
                ack_rx
                    .recv_timeout(l.write_to + Duration::from_millis(500))
                    .map_err(|_| Error::Timeout)?
            }
        }
    }

    pub fn set_timeouts(&mut self, read: Duration, write: Duration) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft.set_timeouts(read, write)
                .map_err(crate::ftdi::map_err),
            Self::Raw(l) => {
                l.read_to = read;
                l.write_to = write;
                Ok(())
            }
        }
    }

    /// Сброс канала: D2XX — FT_ResetDevice; libusb — clear_halt обоих
    /// эндпоинтов + SIO RESET_MODEM. Точечное лекарство вместо перезакрытия.
    pub fn reset_channel(&mut self) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft.reset().map_err(crate::ftdi::map_err),
            Self::Raw(l) => {
                let (ack_tx, ack_rx) = mpsc::channel();
                l.cmd_tx.send(Cmd::Reset(ack_tx))
                    .map_err(|_| Error::Usb("насос остановлен".into()))?;
                l.rx.clear();
                ack_rx
                    .recv_timeout(Duration::from_secs(3))
                    .map_err(|_| Error::Timeout)?
            }
        }
    }

    // — шаги ритуала загрузки образа (для Raw — best-effort) —

    /// Вкл/выкл бит-бэнга (ритуал загрузки). Для Raw — запрос FT232R 0x0B:
    /// холодная загрузка через libusb на живом стенде не нужна (прибор всегда
    /// живой после вендорской прошивки), но путь не ломаем.
    pub fn bitmode_set(&mut self, mask: u8, on: bool) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft.set_bit_mode(
                mask,
                if on {
                    libftd2xx::BitMode::AsyncBitbang
                } else {
                    libftd2xx::BitMode::Reset
                },
            )
            .map_err(crate::ftdi::map_err),
            Self::Raw(l) => {
                // 13.12: настоящий контракт FTDI SIO_SET_BITMODE (0x0B):
                // wValue = маска | (вкл<<8). Наш 0x8000 клон GBM не включал
                // бит-бэнг вовсе — загрузка образа упиралась в FIFO-режим и
                // вешала канал (замер pyusb: с 0x0107 инициализация идёт).
                let value = ((mask as u16) & 0xff) | if on { 0x0100 } else { 0 };
                l.req(0x0B, value);
                Ok(())
            }
        }
    }

    /// Состояние линий при бит-бэнге; для libusb недоступно.
    pub fn get_bit_mode(&mut self) -> Result<u8> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft.bit_mode().map_err(crate::ftdi::map_err),
            Self::Raw(_) => Err(Error::Feature("GetBitMode только для D2XX".into())),
        }
    }

    pub fn bitmode_off(&mut self) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft
                .set_bit_mode(0x07, libftd2xx::BitMode::Reset)
                .map_err(crate::ftdi::map_err),
            Self::Raw(l) => {
                l.req(0x0B, 0x0007); // снять бит-бэнг (FT232R-запрос)
                Ok(())
            }
        }
    }

    pub fn purge_tx(&mut self) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft.purge_tx().map_err(crate::ftdi::map_err),
            Self::Raw(_) => Ok(()), // записи блокирующие — чистить нечего
        }
    }

    pub fn retry_count(&mut self, count: u32) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => crate::ftdi::ffi_retry_count(&mut l.ft, count),
            Self::Raw(_) => Ok(()), // у libusb ретраи делает ядро
        }
    }

    pub fn latency_ms(&mut self, ms: u64) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft
                .set_latency_timer(Duration::from_millis(ms))
                .map_err(crate::ftdi::map_err),
            Self::Raw(l) => {
                l.req(0x88, u16::try_from(ms).unwrap_or(16)); // SIO_SET_LATENCY_TIMER
                Ok(())
            }
        }
    }

    pub fn usb_params(&mut self, in_size: u32, _out_size: u32) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(l) => l.ft
                .set_usb_parameters(in_size)
                .map_err(crate::ftdi::map_err),
            Self::Raw(l) => {
                l.rx.reserve(in_size as usize);
                Ok(())
            }
        }
    }

    /// Имя канала для панели/логов.
    pub fn backend_name(&self) -> &'static str {
        match self {
            Self::D2xx(_) => "ftd2xx",
            Self::Raw(_) => "ftd2xx-libusb",
        }
    }
}

impl Usb {
    /// Импульс на линиях модем-контрола FT232R (SIO_SET_MODEM_CTRL, запрос
    /// 0x01): снятие и возврат RTS#/DTR#. На PCSU1000 эти линии висят на
    /// сбросе FPGA — именно их переключение делает перeоткрытие хэндла, чем
    /// и лечится залипание оцифровки (lab9/lab10, 11.12).
    pub fn modem_pulse(&mut self) -> Result<()> {
        match self {
            #[cfg(feature = "usb")]
            Self::D2xx(_) => Err(Error::Feature(
                "modem pulse реализован для канала libusb".into(),
            )),
            Self::Raw(l) => {
                l.req(0x01, 0x000A); // DTR off + RTS off
                std::thread::sleep(Duration::from_millis(120));
                l.req(0x01, 0x0005); // DTR on + RTS on
                Ok(())
            }
        }
    }
}
