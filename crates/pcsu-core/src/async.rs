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
    /// Очередь команд в стиле рабочего EXE вендора: пока читатель гоняет волны,
    /// команды не борются с ним за замок — становятся в очередь и применяются
    /// читателем на границе кадра (как вендорный worker между кадрами).
    queue: Arc<Mutex<std::collections::VecDeque<Settings>>>,
    /// читатель активен (acquisition-цикл запущен) — команды идут в очередь
    streaming: std::sync::atomic::AtomicBool,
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
        Self {
            inner,
            cmd: flag,
            queue: Arc::new(Mutex::new(std::collections::VecDeque::new())),
            streaming: std::sync::atomic::AtomicBool::new(false),
        }
    }

    /// включить/выключить режим «читатель крутит волны» (делает acquisition_loop)
    pub fn set_streaming(&self, on: bool) {
        self.streaming.store(on, std::sync::atomic::Ordering::Release);
    }

    pub fn is_streaming(&self) -> bool {
        self.streaming.load(std::sync::atomic::Ordering::Acquire)
    }

    /// поставить настройку в очередь читателя; вернётся мгновенно, как
    /// вендорная DLL пишет слот SharePCSUData за 0,1 мкс
    pub fn enqueue_settings(&self, s: Settings) {
        let mut q = self.queue.lock().unwrap();
        // last-write-wins по дубликатам подряд — как один слот вендора:
        // одинаковые соседние значения не копят очередь
        if q.back().map(|last| last == &s).unwrap_or(false) {
            return;
        }
        q.push_back(s);
    }

    /// применить всё, что накопилось в очереди (вызывает читатель на границе
    /// кадра; команды идут строго по одной, как клик-пакеты между волнами)
    pub async fn drain_cmds(&self) -> Result<()> {
        loop {
            let Some(s) = self.queue.lock().unwrap().pop_front() else {
                return Ok(());
            };
            self.block(move |d| d.apply_settings(&s)).await?;
        }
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

    /// путь панели/моста: пока читатель крутит волны — в очередь (мгновенный
    /// ответ, применение на границе кадра); на останове — сразу на шину
    pub async fn apply_worker_style(&self, s: Settings) -> Result<Settings> {
        if self.is_streaming() {
            self.enqueue_settings(s.clone());
            return Ok(s);
        }
        self.apply_settings(s).await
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
        self.drain_cmds().await.ok();
        self.ping();
        self.block(|d| d.run()).await
    }

    pub async fn stop(&self) -> Result<()> {
        self.drain_cmds().await.ok();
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
    async fn worker_queue_applies_in_order_between_frames() {
        let dev = AsyncDevice::new(Box::new(crate::sim::SimDevice::default()));
        // читатель активен — команды становятся в очередь и не трогают шину
        dev.set_streaming(true);
        let mut s1 = Settings::default();
        s1.vdiv1 = 3;
        let mut s2 = Settings::default();
        s2.vdiv1 = 5;
        s2.time = 9;
        dev.apply_worker_style(s1.clone()).await.unwrap();
        dev.apply_worker_style(s2.clone()).await.unwrap();
        // на приборе ещё ничего не применилось — только очередь
        assert_eq!(dev.settings().await.vdiv1, Settings::default().vdiv1);
        // граница кадра: читатель применяет всё по порядку, последнее — второе
        dev.drain_cmds().await.unwrap();
        let eff = dev.settings().await;
        assert_eq!(eff.vdiv1, 5);
        assert_eq!(eff.time, 9);
        // очередь пуста
        dev.drain_cmds().await.unwrap();
        // дубликат подряд не копится (last-write-wins как один слот вендора)
        dev.enqueue_settings(s2.clone());
        dev.enqueue_settings(s2.clone());
        assert_eq!(dev.queue.lock().unwrap().len(), 1);
        // на останове (читателя нет) — применение сразу, без очереди
        dev.set_streaming(false);
        let mut s3 = Settings::default();
        s3.vdiv1 = 7;
        dev.apply_worker_style(s3).await.unwrap();
        assert_eq!(dev.settings().await.vdiv1, 7);
    }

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
