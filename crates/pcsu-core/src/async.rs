//! Токий-обёртка над блокирующим драйвером: все операции прибора уходят в
//! `spawn_blocking`, асинхронный код (axum-сервер) не блокирует executor.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use crate::config::Settings;
use crate::device::{DeviceInfo, Device, RunState};
use crate::frame::Frame;
use crate::Result;

pub struct AsyncDevice {
    inner: Arc<Mutex<Box<dyn Device>>>,
    /// «в очереди команда панели» — выставляется ДО блокировки mutex, чтобы
    /// захват внутри замка мог сдаться и отпустить замок. Владелец 13.12:
    /// «родная программа не виснет никогда, кнопки можно давить без ограничений».
    cmd: Arc<std::sync::atomic::AtomicBool>,
}

impl AsyncDevice {
    pub fn new(dev: Box<dyn Device>) -> Self {
        let flag: Arc<std::sync::atomic::AtomicBool> =
            Arc::new(std::sync::atomic::AtomicBool::new(false));
        let inner = Arc::new(Mutex::new(dev));
        // прикрутить флаг драйверу: гонка за mutex на старте тривиальна
        {
            let inner2 = Arc::clone(&inner);
            let flag2 = Arc::clone(&flag);
            std::thread::spawn(move || {
                if let Ok(mut d) = inner2.lock() {
                    d.attach_cmd(flag2);
                }
            });
        }
        Self { inner, cmd: flag }
    }

    /// пометить, что панель чего-то ждёт — долгий захват прервётся сам
    fn ping(&self) {
        self.cmd.store(true, std::sync::atomic::Ordering::Release);
    }

    async fn block<F, T>(&self, f: F) -> Result<T>
    where
        F: FnOnce(&mut dyn Device) -> Result<T> + Send + 'static,
        T: Send + 'static,
    {
        let guard = self.inner.clone();
        tokio::task::spawn_blocking(move || {
            if crate::ftdi::wire_on() {
                eprintln!("CALL t{:?} enter", std::thread::current().id());
            }
            let mut dev = guard.lock().expect("mutex прибора");
            let r = f(dev.as_mut());
            if crate::ftdi::wire_on() {
                eprintln!("CALL t{:?} exit ok={}", std::thread::current().id(), r.is_ok());
            }
            r
        })
        .await
        .map_err(|e| crate::Error::State(format!("поток драйвера: {e}")))?
    }

    pub async fn info(&self) -> DeviceInfo {
        self.block(|d| Ok(d.info()))
            .await
            .unwrap_or_else(|_| DeviceInfo {
                backend: "unknown",
                vid: crate::USB_VID,
                pid: crate::USB_PID,
                description: String::new(),
                serial: String::new(),
            })
    }

    pub async fn state(&self) -> RunState {
        self.block(|d| Ok(d.state()))
            .await
            .unwrap_or(RunState::Stopped)
    }

    /// Диагностика USB-канала без остановки сервера.
    pub async fn diag(&self) -> String {
        self.block(|d| Ok(d.diag()))
            .await
            .unwrap_or_else(|e| format!("diag: {}", e.reason()))
    }

    /// Лечение залипания выбранным способом + OFF→ON.
    pub async fn wrench_mode(&self, mode: String) -> Result<String> {
        self.block(move |d| d.wrench_mode(&mode)).await
    }

    pub async fn settings(&self) -> Settings {
        self.block(|d| Ok(d.settings()))
            .await
            .unwrap_or_default()
    }

    pub async fn apply_settings(&self, s: Settings) -> Result<Settings> {
        self.ping();
        self.block(move |d| d.apply_settings(&s).map(|_| d.settings())).await
    }

    /// Настройки в межкадровое окно (без OFF/ON-строба посреди потока).
    pub async fn set_pending(&self, s: Settings) -> Result<Settings> {
        self.block(move |d| d.set_pending_settings(&s)).await
    }

    /// На бегущей оцифровке — в межкадровое окно, на останове — полный цикл.
    /// Возвращает эффективные настройки прибора.
    pub async fn apply_or_pending(&self, s: Settings) -> Result<Settings> {
        let st = self.state().await;
        if matches!(st, RunState::Running | RunState::Single) {
            self.set_pending(s.clone()).await
        } else {
            self.apply_settings(s).await
        }
    }

    pub async fn run(&self) -> Result<()> {
        self.ping();
        self.block(|d| d.run()).await
    }

    pub async fn stop(&self) -> Result<()> {
        self.ping();
        self.block(|d| d.stop()).await
    }

    pub async fn single(&self) -> Result<()> {
        self.ping();
        self.block(|d| d.single()).await
    }

    pub async fn recover(&self) -> Result<()> {
        self.block(|d| d.recover()).await
    }

    pub async fn read_frame(&self, timeout: Duration) -> Result<Frame> {
        self.block(move |d| d.read_frame(timeout)).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn async_wrapper_drives_sim() {
        let dev = AsyncDevice::new(Box::new(crate::sim::SimDevice::default()));
        assert_eq!(dev.info().await.backend, "sim");
        dev.run().await.unwrap();
        let f = tokio::time::timeout(
            Duration::from_secs(2),
            dev.read_frame(Duration::from_millis(1500)),
        )
        .await
        .unwrap()
        .unwrap();
        assert_eq!(f.ch1.len(), crate::frame::SAMPLES_PER_CHANNEL);
        dev.stop().await.unwrap();
        assert_eq!(dev.state().await, RunState::Stopped);
    }
}
