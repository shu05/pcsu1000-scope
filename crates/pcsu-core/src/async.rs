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
}

impl AsyncDevice {
    pub fn new(dev: Box<dyn Device>) -> Self {
        Self {
            inner: Arc::new(Mutex::new(dev)),
        }
    }

    async fn block<F, T>(&self, f: F) -> Result<T>
    where
        F: FnOnce(&mut dyn Device) -> Result<T> + Send + 'static,
        T: Send + 'static,
    {
        let guard = self.inner.clone();
        tokio::task::spawn_blocking(move || {
            let mut dev = guard.lock().expect("mutex прибора");
            f(dev.as_mut())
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

    pub async fn settings(&self) -> Settings {
        self.block(|d| Ok(d.settings()))
            .await
            .unwrap_or_default()
    }

    pub async fn apply_settings(&self, s: Settings) -> Result<Settings> {
        self.block(move |d| d.apply_settings(&s).map(|_| d.settings())).await
    }

    pub async fn run(&self) -> Result<()> {
        self.block(|d| d.run()).await
    }

    pub async fn stop(&self) -> Result<()> {
        self.block(|d| d.stop()).await
    }

    pub async fn single(&self) -> Result<()> {
        self.block(|d| d.single()).await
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
