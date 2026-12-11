//! Трейт блокирующего драйвера прибора и фабрика бэкендов.

use serde::{Deserialize, Serialize};
use std::time::Duration;

use crate::config::Settings;
use crate::frame::Frame;
use crate::Result;

/// Состояние захвата.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum RunState {
    #[default]
    Stopped,
    Running,
    /// Ожидание одиночного захвата.
    Single,
}

/// Паспорт устройства для /api/info.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceInfo {
    pub backend: &'static str, // "ftd2xx" | "sim" | "mock"
    pub vid: u16,
    pub pid: u16,
    pub description: String,
    pub serial: String,
}

/// Блокирующий интерфейс прибора. Все вызовы синхронные; токий-обёртка —
/// в [`crate::r#async`].
pub trait Device: Send {
    fn info(&self) -> DeviceInfo;
    fn state(&self) -> RunState;
    fn settings(&self) -> Settings;
    /// Закодировать (через [`crate::protocol`]) и отправить настройки прибору.
    fn apply_settings(&mut self, s: &Settings) -> Result<()>;
    /// Непрерывная развёртка.
    fn run(&mut self) -> Result<()>;
    fn stop(&mut self) -> Result<()>;
    /// Одиночный захват.
    fn single(&mut self) -> Result<()>;
    /// Дождаться следующего кадра (не дольше `timeout`).
    fn read_frame(&mut self, timeout: Duration) -> Result<Frame>;
}
