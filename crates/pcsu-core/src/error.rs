use thiserror::Error;

pub type Result<T> = std::result::Result<T, Error>;

#[derive(Debug, Error)]
pub enum Error {
    /// Ошибка транспорта USB/D2XX.
    #[error("ошибка USB: {0}")]
    Usb(String),
    /// Сборка не содержит реального USB-бэкенда (собрано с mock-usb без usb).
    #[error("нет USB-бэкенда: соберите с feature `usb` или запускайте с --sim")]
    NoUsbBackend,
    /// Прибор не найден на шине.
    #[error("устройство не найдено (VID:PID {:04x}:{:04x})", super::USB_VID, super::USB_PID)]
    DeviceNotFound,
    /// Таймаут ожидания кадра/данных.
    #[error("таймаут ожидания прибора")]
    Timeout,
    /// Ошибка протокольного парсера.
    #[error("ошибка протокола: {0}")]
    Protocol(String),
    /// Запрошенная функция не собрана (feature выключена).
    #[error("{0}")]
    Feature(String),
    /// Прибор в состоянии, несовместимом с командой.
    #[error("недопустимое состояние прибора: {0}")]
    State(String),
}

impl Error {
    /// Человекочитаемая причина для JSON-ответа сервера в offline-режиме.
    pub fn reason(&self) -> String {
        match self {
            Error::DeviceNotFound => "устройство не найдено".into(),
            other => other.to_string(),
        }
    }
}
