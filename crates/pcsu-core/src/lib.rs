//! pcsu-core — драйвер USB-осциллографа Velleman PCSU1000.
//!
//! Слои:
//! - [`protocol`] — ЕДИНСТВЕННОЕ место кодирования wire-байтов (ProtocolSpec);
//! - [`stream`] — фильтр потока статусов (пары `0x31 XX`) и конвейер поток→кадр;
//! - [`frame`] — структура кадра и его парсер (склейка данных из потока);
//! - [`config`] — настройки в нумерации индексов DLL-API PCSU1000D.DLL;
//! - [`device`] — блокирующий трейт прибора + фабрика `open()`;
//! - [`sim`] (feature `sim`) — симулятор без железа;
//! - [`ftdi`] (feature `usb`) — реальный USB через FTDI D2XX;
//! - [`r#async`] — токий-обёртка над блокирующим драйвером.

pub mod config;
pub mod device;
pub mod error;
pub mod frame;
pub mod protocol;
pub mod stream;
pub mod usbraw;

#[cfg(feature = "usb")]
pub mod ftdi;
#[cfg(feature = "sim")]
pub mod sim;

pub mod r#async;

pub use config::{Coupling, Settings, TrgEdge, TrgSource};
pub use device::{DeviceInfo, Device, RunState};
pub use error::{Error, Result};

/// Миллисекунды с эпохи — для таймстемпов полётного журнала.
pub fn epoch_ms() -> u128 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_millis())
        .unwrap_or(0)
}
pub use frame::{Frame, FrameMeta, SAMPLES_PER_CHANNEL, TRIGGER_SAMPLE_INDEX};
pub use protocol::ProtocolSpec;
pub use r#async::AsyncDevice;

/// VID:PID прибора (ПРОВЕРЕНО ЖИВЬЁМ: Velleman использует нестандартные ID).
pub const USB_VID: u16 = 0x10cf;
/// PID прибора.
pub const USB_PID: u16 = 0x1000;
/// Описание устройства в дескрипторах FTDI.
pub const USB_DESCRIPTION: &str = "PCSU1000";
/// Серийныйник по умолчанию; свой экземпляр задают переменной окружения
/// `PCSU_SERIAL` (см. [`usb_serial`]).
pub const USB_SERIAL: &str = "YEL952TL";

/// Серийныйник прибора: `PCSU_SERIAL`, иначе значение по умолчанию.
pub fn usb_serial() -> String {
    std::env::var("PCSU_SERIAL").unwrap_or_else(|_| USB_SERIAL.to_string())
}

/// Открыть прибор: симулятор по флагу `use_sim`, иначе реальный USB-бэкенд
/// (feature `usb`), при его отсутствии — заглушка `mock-usb`.
pub fn open(use_sim: bool) -> Result<Box<dyn Device>> {
    if use_sim {
        #[cfg(feature = "sim")]
        return Ok(Box::new(sim::SimDevice::default()));
        #[cfg(not(feature = "sim"))]
        return Err(Error::Feature(
            "симулятор недоступен: пересоберите с feature `sim`".into(),
        ));
    }
    #[cfg(feature = "usb")]
    return ftdi::PcsuUsb::open().map(|d| Box::new(d) as Box<dyn Device>);
    #[cfg(all(not(feature = "usb"), feature = "mock-usb"))]
    {
        let _ = 0u8;
        Err(Error::NoUsbBackend)
    }
    #[cfg(all(not(feature = "usb"), not(feature = "mock-usb")))]
    {
        let _ = 0u8;
        Err(Error::NoUsbBackend)
    }
}
