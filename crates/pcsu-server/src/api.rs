//! REST API. /api/status и /api/info отвечают ВСЕГДА (offline — JSON с
//! state="offline", не 404). Командные POST при offline возвращают ok:false с
//! причиной; GET /api/frame без прибора — 503.

use axum::extract::{Query, State};
use axum::http::StatusCode;
use axum::response::{IntoResponse, Response};
use axum::Json;
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::sync::Arc;
use std::time::Duration;

use pcsu_core::config::{Coupling, Settings, TrgEdge, TrgSource};
use pcsu_core::frame::Frame;

use crate::state::Shared;

pub type App = Arc<Shared>;

// ---------------------------------------------------------------- status

pub async fn status(State(app): State<App>) -> Json<serde_json::Value> {
    Json(app.status_json())
}

pub async fn info(State(app): State<App>) -> Json<serde_json::Value> {
    if app.is_offline() {
        return Json(json!({
            "ok": false,
            "error": app.offline_error.clone().unwrap_or_default(),
            "vid": format!("0x{:04x}", pcsu_core::USB_VID),
            "pid": format!("0x{:04x}", pcsu_core::USB_PID),
            "software": env!("CARGO_PKG_VERSION"),
        }));
    }
    let info = app.info.clone().unwrap();
    Json(json!({
        "ok": true,
        "backend": info.backend,
        "vid": format!("0x{:04x}", info.vid),
        "pid": format!("0x{:04x}", info.pid),
        "description": info.description,
        "serial": info.serial,
        "software": env!("CARGO_PKG_VERSION"),
    }))
}

// ---------------------------------------------------------------- config

/// Патч настроек: все поля опциональны, пропущенные сохраняют текущее значение.
/// Имена полей — нумерация GetSettings из DLL-API.
#[derive(Debug, Default, Deserialize)]
pub struct SettingsPatch {
    pub vdiv1: Option<u8>,
    pub vdiv2: Option<u8>,
    pub time: Option<u8>,
    pub ypos1: Option<i8>,
    pub ypos2: Option<i8>,
    pub coup1: Option<Coupling>,
    pub coup2: Option<Coupling>,
    pub trgon: Option<bool>,
    pub trgsrc: Option<TrgSource>,
    pub trgedge: Option<TrgEdge>,
    pub trglevel: Option<u8>,
}

#[derive(Serialize)]
struct ConfigResponse {
    ok: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    error: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    settings: Option<Settings>,
}

pub(crate) fn merge(cur: &Settings, p: &SettingsPatch) -> Settings {
    Settings {
        vdiv1: p.vdiv1.unwrap_or(cur.vdiv1),
        vdiv2: p.vdiv2.unwrap_or(cur.vdiv2),
        time: p.time.unwrap_or(cur.time),
        ypos1: p.ypos1.unwrap_or(cur.ypos1),
        ypos2: p.ypos2.unwrap_or(cur.ypos2),
        coup1: p.coup1.unwrap_or(cur.coup1),
        coup2: p.coup2.unwrap_or(cur.coup2),
        trgon: p.trgon.unwrap_or(cur.trgon),
        trgsrc: p.trgsrc.unwrap_or(cur.trgsrc),
        trgedge: p.trgedge.unwrap_or(cur.trgedge),
        trglevel: p.trglevel.unwrap_or(cur.trglevel),
    }
}

pub async fn config(
    State(app): State<App>,
    Json(patch): Json<SettingsPatch>,
) -> (StatusCode, Json<serde_json::Value>) {
    if app.is_offline() {
        return offline_reply();
    }
    // Не пишем в USB на каждое событие ползунка: полное применение — это
    // OFF→группа→ON ~100 мс на едином device-локе, а drag даёт десятки
    // событий в секунду. Здесь только слияние в желаемое состояние;
    // единственная фоновая задача применит его один раз, когда поток утихнет.
    let cur = app.settings_now();
    let mut next = merge(&cur, &patch);
    next.validate();
    // 13.12: ETS (15..=18) больше не откатывается на 2 мкс/дел — драйвер
    // умеет настоящий ETS-цикл по трассе вендора.
    // POS-регистры инертны: и для CH1, и для CH2 нули данных от них не
    // зависят (замер 12.12: ypos2 ±60..±100 — медиана сырых отсчётов не
    // сдвинулась ни на LSB). Позиция у нас экранный posV, поэтому патч,
    // меняющий ТОЛЬКО ypos, в прибор не идёт вовсе — перетаскивание трасс
    // перестаёт порождать USB-записи и залипания на ph. Значение всё равно
    // запоминается и уедет с следующей реальной командой группой регистров.
    {
        let mut cmp = next.clone();
        cmp.ypos1 = cur.ypos1;
        cmp.ypos2 = cur.ypos2;
        if cmp == cur {
            *app.settings.lock().unwrap() = next.clone();
            return (
                StatusCode::OK,
                Json(
                    serde_json::to_value(ConfigResponse {
                        ok: true,
                        error: None,
                        settings: Some(next),
                    })
                    .unwrap(),
                ),
            );
        }
    }
    // identical-патч (тот же V/div, возврат ползунка) в прибор не уходит:
    // вендор пишет пачку только на реальное изменение, а драйвер сверх того
    // схлопывает одинаковые apply <150 мс. (Прежняя вера в «лотерею отводов»
    // оказалась багом wire-таблицы cold_start — исправлен в core 13.12.)
    if next == cur {
        return (
            StatusCode::OK,
            Json(
                serde_json::to_value(ConfigResponse {
                    ok: true,
                    error: None,
                    settings: Some(cur),
                })
                .unwrap(),
            ),
        );
    }
    *app.settings.lock().unwrap() = next.clone();
    app.cfg_pending
        .store(true, std::sync::atomic::Ordering::Relaxed);
    (
        StatusCode::OK,
        Json(
            serde_json::to_value(ConfigResponse {
                ok: true,
                error: None,
                settings: Some(next),
            })
            .unwrap(),
        ),
    )
}

fn offline_reply() -> (StatusCode, Json<serde_json::Value>) {
    (
        StatusCode::OK,
        Json(json!({"ok": false, "error": "прибор не подключён"})),
    )
}

// ---------------------------------------------------------------- run/stop/single

type Reply = (StatusCode, Json<serde_json::Value>);

pub async fn run(State(app): State<App>) -> Reply {
    exec_cmd(&app, |d| async move { d.run().await }, pcsu_core::device::RunState::Running).await
}

pub async fn recover(State(app): State<App>) -> Reply {
    exec_cmd(&app, |d| async move { d.recover().await }, pcsu_core::device::RunState::Running).await
}

pub async fn stop(State(app): State<App>) -> Reply {
    exec_cmd(&app, |d| async move { d.stop().await }, pcsu_core::device::RunState::Stopped).await
}

pub async fn single(State(app): State<App>) -> Reply {
    exec_cmd(&app, |d| async move { d.single().await }, pcsu_core::device::RunState::Single).await
}

/// Диагностика USB-канала (HALT эндпоинтов, пробная запись) — для расследования.
pub async fn diag(State(app): State<App>) -> Json<serde_json::Value> {
    let s = match app.dev.as_ref() {
        Some(d) => d.diag().await,
        None => "прибор не подключён".into(),
    };
    Json(serde_json::json!({"diag": s}))
}

/// Аварийное лечение залипания: импульс сброса FPGA на линиях модем-контрола
/// + свежий OFF→ON, без перeоткрытия USB-канала.
pub async fn wrench(
    State(app): State<App>,
    axum::extract::Query(q): axum::extract::Query<std::collections::HashMap<String, String>>,
) -> Reply {
    let mode = q.get("mode").cloned().unwrap_or_else(|| "modem".into());
    match app.dev.as_ref() {
        Some(d) => match d.wrench_mode(mode).await {
            Ok(s) => (StatusCode::OK, Json(serde_json::json!({"wrench": s}))),
            Err(e) => (StatusCode::SERVICE_UNAVAILABLE, Json(serde_json::json!({"error": e.reason()}))),
        },
        None => (StatusCode::SERVICE_UNAVAILABLE, Json(serde_json::json!({"error": "прибор не подключён"}))),
    }
}

/// Экранное состояние (режим, зум, курсоры, SA) — канон для страницы и MCP.
pub async fn get_ui(State(app): State<App>) -> Json<serde_json::Value> {
    Json(app.ui.lock().unwrap().to_json())
}

/// Частичный патч экранного состояния; rev растёт только при реальном
/// изменении, чтобы браузер не гонял пустые обновления.
pub async fn post_ui(
    State(app): State<App>,
    Json(body): Json<serde_json::Value>,
) -> Json<serde_json::Value> {
    let mut u = app.ui.lock().unwrap();
    if u.patch(&body) {
        u.rev += 1;
    }
    let out = u.to_json();
    Json(out)
}

async fn exec_cmd<F, Fut>(app: &App, f: F, new_state: pcsu_core::device::RunState) -> Reply
where
    F: FnOnce(Arc<pcsu_core::AsyncDevice>) -> Fut,
    Fut: std::future::Future<Output = pcsu_core::Result<()>>,
{
    if app.is_offline() {
        return offline_reply();
    }
    let dev = app.dev.clone().unwrap();
    // если на кнопочной паузе остались неприменённые настройки — догоняем
    // СЕЙЧАС (в очередь или прямо, по состоянию потока), чтобы run/single
    // стартовали с актуальной развёрткой: run() сам drenит очередь до старта
    if app.cfg_pending.swap(false, std::sync::atomic::Ordering::AcqRel) {
        let want = app.settings_now();
        if let Ok(a) = dev.apply_worker_style(want).await {
            *app.cfg_applied.lock().unwrap() = Some(a);
        }
        *app.cfg_last_apply.lock().unwrap() = std::time::Instant::now();
    }
    match f(dev).await {
        Ok(()) => {
            *app.state.lock().unwrap() = new_state;
            app.wake.notify_waiters();
            (StatusCode::OK, Json(json!({"ok": true, "state": status_name(new_state)})))
        }
        Err(e) => (StatusCode::OK, Json(json!({"ok": false, "error": e.reason()}))),
    }
}

fn status_name(s: pcsu_core::device::RunState) -> &'static str {
    use pcsu_core::device::RunState::*;
    match s {
        Running => "running",
        Single => "single",
        Stopped => "stopped",
    }
}

// ---------------------------------------------------------------- frame

#[derive(Debug, Default, Deserialize)]
pub struct FrameQuery {
    /// json (default) | raw (бинарный конверт как в WS)
    pub format: Option<String>,
    /// 1 = принудительно сделать single-захват вместо ожидания потока
    pub single: Option<u8>,
}

pub async fn frame(
    State(app): State<App>,
    Query(q): Query<FrameQuery>,
) -> Response {
    if app.is_offline() {
        return (
            StatusCode::SERVICE_UNAVAILABLE,
            Json(json!({"error": "прибор не подключён"})),
        )
            .into_response();
    }
    let want_single = q.single == Some(1);
    let f: Arc<Frame> = if !want_single && matches!(app.state_now(), pcsu_core::device::RunState::Running) {
        // в Running отдаём последний кадр слота (или подождём следующий ≤5 с)
        match wait_slot(&app, Duration::from_millis(50)).await {
            Some(f) => f,
            None => match wait_slot(&app, Duration::from_secs(5)).await {
                Some(f) => f,
                None => Arc::new(Frame {
                    seq: u64::MAX,
                    sample_rate_hz: 0.0,
                    full_scale_mv: 0.0,
                    full_scale_ch2_mv: 0.0,
                    ground_level: 0.0,
                    trigger_index: pcsu_core::TRIGGER_SAMPLE_INDEX,
                    ch1: vec![],
                    ch2: vec![],
                    samples_real: 0,
                }),
            },
        }
    } else {
        match do_single_capture(&app).await {
            Some(f) => f,
            None => {
                return (
                    StatusCode::SERVICE_UNAVAILABLE,
                    Json(json!({"error": "захват не удался"})),
                )
                    .into_response()
            }
        }
    };
    if q.format.as_deref() == Some("raw") {
        let ets = app.settings_now().is_ets();
        (
            StatusCode::OK,
            [("content-type", "application/octet-stream")],
            Shared::encode_binary(&f, ets),
        )
            .into_response()
    } else {
        (StatusCode::OK, Json(Shared::frame_json(&f))).into_response()
    }
}

pub(crate) async fn wait_slot(app: &App, max_age: Duration) -> Option<Arc<Frame>> {
    // слот «последний кадр»: берём, если свежее max_age; иначе ждём следующий
    for _ in 0..(max_age.as_millis() as u32 / 10 + 1) {
        if let Some(f) = app.last_frame.lock().unwrap().clone() {
            return Some(f);
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    None
}

/// Одноразовый single-захват поверх потока (для агента и для REST /api/frame).
pub async fn do_single_capture(app: &App) -> Option<Arc<Frame>> {
    let dev = app.dev.clone()?;
    dev.single().await.ok()?;
    *app.state.lock().unwrap() = pcsu_core::device::RunState::Single;
    let mut f = dev.read_frame(Duration::from_secs(8)).await.ok()?;
    *app.state.lock().unwrap() = pcsu_core::device::RunState::Stopped;
    f.seq = app.stats.lock().unwrap().record();
    let f = Arc::new(f);
    *app.last_frame.lock().unwrap() = Some(Arc::clone(&f));
    let _ = app.bus.send(Arc::clone(&f));
    Some(f)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn patch_merges_only_present_fields() {
        let cur = Settings::default();
        let p: SettingsPatch =
            serde_json::from_str(r#"{"vdiv1": 5, "trgon": false, "time": 12}"#).unwrap();
        let m = merge(&cur, &p);
        assert_eq!(m.vdiv1, 5);
        assert_eq!(m.time, 12);
        assert!(!m.trgon);
        assert_eq!(m.vdiv2, cur.vdiv2);
        assert_eq!(m.coup1, cur.coup1);
        assert_eq!(m.trglevel, cur.trglevel);
        assert_eq!(m.ypos2, cur.ypos2);
    }

    #[test]
    fn patch_accepts_dll_numeric_enums() {
        let p: SettingsPatch =
            serde_json::from_str(r#"{"coup2": 2, "trgedge": 0, "trgsrc": 2}"#).unwrap();
        assert_eq!(p.coup2, Some(Coupling::Gnd));
        assert_eq!(p.trgedge, Some(TrgEdge::Negative));
        assert_eq!(p.trgsrc, Some(TrgSource::Ext));
    }

    #[test]
    fn empty_patch_keeps_everything() {
        let cur = Settings::default();
        let p: SettingsPatch = serde_json::from_str("{}").unwrap();
        assert_eq!(merge(&cur, &p), cur);
    }
}
