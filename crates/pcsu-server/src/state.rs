//! Общее состояние сервера: прибор (или offline), кэш настроек, «последний
//! кадр» в один слот, широковещательный канал и метрики потока.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use axum::extract::ws::Message;
use pcsu_core::config::Settings;
use pcsu_core::device::{DeviceInfo, RunState};
use pcsu_core::frame::Frame;
use pcsu_core::{AsyncDevice, FrameMeta};
use tokio::sync::{broadcast, Notify};

/// Метрики живости потока кадров (для /api/status и статус-бара страницы).
#[derive(Default)]
pub struct StreamStats {
    pub frames_total: u64,
    pub last_frame_at: Option<Instant>,
    /// Моменты последних ~200 кадров — скользящее окно для fps.
    window: VecDeque<Instant>,
}

impl StreamStats {
    /// Зафиксировать кадр и вернуть его порядковый номер (1..).
    pub fn record(&mut self) -> u64 {
        let now = Instant::now();
        self.frames_total += 1;
        self.last_frame_at = Some(now);
        self.window.push_back(now);
        while let Some(&front) = self.window.front() {
            if now.duration_since(front) > Duration::from_secs(2) {
                self.window.pop_front();
            } else {
                break;
            }
        }
        self.frames_total
    }

    pub fn fps(&self) -> f64 {
        let Some(&back) = self.window.back() else {
            return 0.0;
        };
        let Some(&front) = self.window.front() else {
            return 0.0;
        };
        let span = back.duration_since(front).as_secs_f64();
        if span < 0.05 || self.window.len() < 2 {
            return 0.0;
        }
        (self.window.len() - 1) as f64 / span
    }

    pub fn frame_age_ms(&self) -> Option<u64> {
        self.last_frame_at.map(|t| t.elapsed().as_millis() as u64)
    }
}

pub struct Shared {
    /// None = offline: прибор не открыт (нет USB или собран без бэкенда).
    pub dev: Option<Arc<AsyncDevice>>,
    pub offline_error: Option<String>,
    pub info: Option<DeviceInfo>,
    /// Кэш последних применённых настроек — источник для /api/status и
    /// слияния PATCH-подобных запросов /api/config.
    pub settings: Mutex<Settings>,
    /// Состояние захвата глазами сервера.
    pub state: Mutex<RunState>,
    /// ЕДИНСТВЕННЫЙ слот последнего кадра: новый кадр вытесняет неотправленный
    /// старый, клиенты всегда получают свежий.
    pub last_frame: Mutex<Option<Arc<Frame>>>,
    /// broadcast capacity=1 — «последний кадр побеждает», очередь не копится.
    pub bus: broadcast::Sender<Arc<Frame>>,
    /// Будит читателя кадров при run/single.
    pub wake: Notify,
    /// Последний вариант настроек, реально записанный в прибор (для пропуска
    /// повторов) и момент последней записи — глобальная выдержка между ними.
    pub cfg_applied: std::sync::Mutex<Option<pcsu_core::Settings>>,
    pub cfg_last_apply: std::sync::Mutex<std::time::Instant>,
    /// Есть некие новые настройки, Waiting применения к прибору (коалесинг:
    /// поток событий от ползунков превращается в одну запись в паузе).
    pub cfg_pending: std::sync::atomic::AtomicBool,
    pub stats: Mutex<StreamStats>,
    /// Экранное состояние (режим/зум/курсоры/SA) — общее для страницы и MCP.
    pub ui: Mutex<crate::ui::UiState>,
    pub host: String,
    pub port: u16,
}

impl Shared {
    pub fn new(dev: Option<AsyncDevice>, offline_error: Option<String>) -> Self {
        let (bus, _) = broadcast::channel(1);
        Self {
            dev: dev.map(Arc::new),
            offline_error,
            info: None,
            // Старт = базис драйвера, а не либеральные дефолты: ПЛИС после
            // прошивки живёт словом build_settings(PANEL_DEFAULT_*), и панель
            // обязана показывать то же, иначе враньё с первой секунды
            // (13.12: панель рисовала 0.5 В/дел при работающем 1 В/дел).
            settings: Mutex::new({
                let mut s = pcsu_core::protocol::build_settings(
                    pcsu_core::protocol::PANEL_DEFAULT_VDIV,
                    pcsu_core::protocol::PANEL_DEFAULT_TIME,
                    pcsu_core::config::TrgSource::Ch1,
                );
                // reg0=0 из трассы — это МИНИМУМ уровня, а не центр: при старте
                // триггер не видит сигнала и фазы кадров сыплются (13.12 вечер,
                // «полосатый блок» на базовом экране). Центр шкалы = 127.
                s.trglevel = 127;
                s
            }),
            state: Mutex::new(RunState::Stopped),
            last_frame: Mutex::new(None),
            bus,
            wake: Notify::new(),
            cfg_pending: std::sync::atomic::AtomicBool::new(false),
            cfg_applied: std::sync::Mutex::new(None),
            cfg_last_apply: std::sync::Mutex::new(std::time::Instant::now()),
            stats: Mutex::new(StreamStats::default()),
            ui: Mutex::new(crate::ui::UiState::new()),
            host: "0.0.0.0".into(),
            port: 8080,
        }
    }

    pub async fn fetch_info(&mut self) {
        if let Some(dev) = &self.dev {
            self.info = Some(dev.info().await);
        }
    }

    pub fn is_offline(&self) -> bool {
        self.dev.is_none()
    }

    pub fn state_now(&self) -> RunState {
        *self.state.lock().unwrap()
    }

    pub fn settings_now(&self) -> Settings {
        self.settings.lock().unwrap().clone()
    }

    /// Сериализовать кадр в бинарный WS-конверт:
    /// `[u8 magic/version=0x51][u32 seq][f32 fs_hz][f32 full_scale_mv]
    /// [f32 full_scale_ch2_mv][i16 ground][u8 flags(bit0=ETS)][u8 nch=2]
    /// [ch1..4096][ch2..4096]`, LE. С 13.12 у каждого канала своя шкала.
    pub fn encode_binary(frame: &Frame, ets: bool) -> Vec<u8> {
        let mut out = Vec::with_capacity(17 + frame.ch1.len() + frame.ch2.len());
        out.push(0x51); // магический байт/версия контракта
        out.extend_from_slice(&(frame.seq as u32).to_le_bytes());
        out.extend_from_slice(&(frame.sample_rate_hz as f32).to_le_bytes());
        out.extend_from_slice(&(frame.full_scale_mv as f32).to_le_bytes());
        out.extend_from_slice(&(frame.full_scale_ch2_mv as f32).to_le_bytes());
        let g = (frame.ground_level.round().clamp(i16::MIN as f64, i16::MAX as f64)) as i16;
        out.extend_from_slice(&g.to_le_bytes());
        out.push(if ets { 1 } else { 0 });
        out.push(2); // nch
        out.extend_from_slice(&frame.ch1);
        out.extend_from_slice(&frame.ch2);
        out
    }

    pub fn last_meta(&self) -> Option<FrameMeta> {
        self.last_frame
            .lock()
            .unwrap()
            .as_ref()
            .map(|f| f.meta())
    }

    /// JSON-статус: отвечает ВСЕГДА (offline — state="offline" + error).
    pub fn status_json(&self) -> serde_json::Value {
        use serde_json::json;
        let stats = self.stats.lock().unwrap();
        let base = json!({
            "port": self.port,
            "host": self.host,
            "version": env!("CARGO_PKG_VERSION"),
            "stream_fps": (stats.fps() * 10.0).round() / 10.0,
            "frame_age_ms": stats.frame_age_ms(),
            "frames_total": stats.frames_total,
        });
        if self.is_offline() {
            return serde_json::json!({
                "state": "offline",
                "error": self.offline_error.clone().unwrap_or_else(|| "прибор не подключён".into()),
                "port": self.port,
                "host": self.host,
                "version": env!("CARGO_PKG_VERSION"),
            });
        }
        let state = self.state_now();
        let settings = self.settings_now();
        let meta = self.last_meta();
        let mut v = serde_json::to_value(&settings).unwrap();
        v["state"] = serde_json::to_value(state).unwrap();
        v["port"] = base["port"].clone();
        v["host"] = base["host"].clone();
        v["version"] = base["version"].clone();
        v["stream_fps"] = base["stream_fps"].clone();
        v["frame_age_ms"] = base["frame_age_ms"].clone();
        v["frames_total"] = base["frames_total"].clone();
        if let Some(m) = meta {
            v["sample_rate_hz"] = serde_json::json!(m.sample_rate_hz);
            v["full_scale_mv"] = serde_json::json!(m.full_scale_mv);
            v["full_scale_ch2_mv"] = serde_json::json!(m.full_scale_ch2_mv);
            v["ground_level"] = serde_json::json!(m.ground_level);
        }
        v
    }

    pub fn frame_json(frame: &Frame) -> serde_json::Value {
        use base64::Engine;
        let b64 = base64::engine::general_purpose::STANDARD;
        serde_json::json!({
            "seq": frame.seq,
            "sample_rate_hz": frame.sample_rate_hz,
            "full_scale_mv": frame.full_scale_mv,
            "full_scale_ch2_mv": frame.full_scale_ch2_mv,
            "ground_level": frame.ground_level,
            "trigger_index": frame.trigger_index,
            "samples": frame.ch1.len(),
            "ch1": b64.encode(&frame.ch1),
            "ch2": b64.encode(&frame.ch2),
        })
    }
}

/// Собщение для WS-клиента из кадра (текстовый статус-нотификатор не нужен —
/// только бинарь).
pub fn ws_binary_message(frame: &Frame, ets: bool) -> Message {
    Message::Binary(Shared::encode_binary(frame, ets).into())
}
