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
    /// Позволяет командам панели (run/stop/single/apply)Bud прерывать долгий
    /// захват: флаг выставляется до ожидания mutex, читатель кадров проверяет
    /// его в циклах ожидания и отпускает замок. По умолчанию — глухо.
    fn attach_cmd(&mut self, _flag: std::sync::Arc<std::sync::atomic::AtomicBool>) {}

    fn apply_settings(&mut self, s: &Settings) -> Result<()>;
    /// Смена настроек без срыва оцифровки: на ходу — в межкадровое окно,
    /// на останове — сразу. Дефолт для простых реализаций — обычное применение.
    fn set_pending_settings(&mut self, s: &Settings) -> Result<Settings> {
        self.apply_settings(s)?;
        Ok(self.settings())
    }
    /// Диагностика USB-канала (текстовый отчёт для журнала/JSON).
    fn diag(&mut self) -> String {
        "диагностика не реализована на этом канале".into()
    }
    /// Аварийное лечение залипания: сброс FPGA линиями модем-контрола + OFF→ON.
    fn wrench(&mut self) -> Result<String> {
        self.wrench_mode("modem")
    }
    /// Лечение залипания выбранным способом: halt | modem | sio | reclaim.
    fn wrench_mode(&mut self, mode: &str) -> Result<String> {
        let _ = mode;
        Err(crate::Error::Feature("лечение залипания не реализовано".into()))
    }
    /// Непрерывная развёртка.
    fn run(&mut self) -> Result<()>;
    fn stop(&mut self) -> Result<()>;
    /// Одиночный захват.
    fn single(&mut self) -> Result<()>;
    /// Жёсткая реабилитация без выдёргивания кабеля: полный USB-сброс с
    /// перезагрузкой образа (лечит «кадр идёт, но канал прибит к 0 или 255»),
    /// затем штатный пуск. Реализует только живой прибор.
    fn recover(&mut self) -> Result<()> {
        Err(crate::Error::Feature("жёсткая реабилитация не реализована на этом канале".into()))
    }
    /// Дождаться следующего кадра (не дольше `timeout`).
    fn read_frame(&mut self, timeout: Duration) -> Result<Frame>;
}
