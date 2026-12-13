//! MCP (Model Context Protocol) поверх Streamable HTTP: POST /mcp c JSON-RPC
//! 2.0. Инструменты работают directly на общем состоянии (Shared) — без
//! лишних сетевых прыжков. Реализован stateless-профиль: сессия не
//! требуется, каждый запрос самодостаточен — идеально для LAN-прибора.

use std::time::Duration;

use axum::body::Bytes;
use axum::http::StatusCode;
use axum::response::{IntoResponse, Response};
use serde_json::{json, Value};

use pcsu_core::config::Settings;

use crate::api::{self, App};
use crate::state::Shared;

pub const PROTOCOL_VERSION: &str = "2025-06-18";

/// Таблицы переводов индексов прошивки в физические единицы (для человека
/// и агента): time 0..14 → с/деление, vdiv 0..8 → В/деление.
const TIME_DIV_S: [f64; 15] = [
    0.1, 0.05, 0.02, 0.01, 0.005, 0.002, 0.001, 5e-4, 2e-4, 1e-4, 5e-5, 2e-5, 1e-5, 5e-6, 2e-6,
];
const VDIV_V: [f64; 9] = [2.0, 1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01, 0.005];

fn human_scales(s: &Settings) -> Value {
    json!({
        "time_div_s": TIME_DIV_S.get(s.time as usize).copied(),
        "vdiv_v": [VDIV_V.get(s.vdiv1 as usize), VDIV_V.get(s.vdiv2 as usize)],
    })
}

// ------------------------------------------------------------------ транспорт

pub async fn handle(axum::extract::State(app): axum::extract::State<App>, body: Bytes) -> Response {
    let req: Value = match serde_json::from_slice(&body) {
        Ok(v) => v,
        Err(_) => return rpc_error(Value::Null, -32700, "некорректный JSON"),
    };
    // пакетирование не используем, но одиночный массив терпим
    if let Some(arr) = req.as_array() {
        if arr.len() == 1 {
            return dispatch(&app, &arr[0]).await;
        }
        return rpc_error(Value::Null, -32600, "пакетные запросы не поддерживаются");
    }
    dispatch(&app, &req).await
}

pub async fn describe() -> Response {
    (
        StatusCode::OK,
        [("content-type", "text/plain; charset=utf-8")],
        format!(
            "PCSU1000 scope MCP endpoint.\n\
             POST JSON-RPC 2.0 на этот URL (Streamable HTTP, stateless).\n\
             methods: initialize, tools/list, tools/call, ping.\n\
             tools: scope_status, scope_info, scope_configure, scope_control,\n\
             \x20      scope_capture, scope_spectrum, scope_wait\n"
        ),
    )
        .into_response()
}

async fn dispatch(app: &App, req: &Value) -> Response {
    let id = req.get("id").cloned().unwrap_or(Value::Null);
    let notification = req.get("id").is_none();
    let method = req.get("method").and_then(Value::as_str).unwrap_or("");
    let params = req.get("params").cloned().unwrap_or(json!({}));
    if method.is_empty() {
        return rpc_error(id, -32600, "нет поля method");
    }
    let result: Value = match method {
        "initialize" => json!({
            "protocolVersion": PROTOCOL_VERSION,
            "capabilities": {"tools": {}},
            "serverInfo": {"name": "pcsu1000-scope", "version": env!("CARGO_PKG_VERSION")},
            "instructions": "USB oscilloscope PCSU1000. Настройки — индексы прошивки (\
                             time 0=100ms..14=2us per div, vdiv 0=2V..8=5mV); ответы содержат \
                             human_scales в физических единицах."
        }),
        "notifications/initialized" | "notifications/cancelled" => return StatusCode::ACCEPTED.into_response(),
        "ping" => json!({}),
        "tools/list" => json!({"tools": tools_spec()}),
        "tools/call" => {
            let name = params.get("name").and_then(Value::as_str).unwrap_or("");
            let args = params.get("arguments").cloned().unwrap_or(json!({}));
            match call_tool(app, name, &args).await {
                Ok(v) => json!({"content": [{"type": "text", "text": v.to_string()}], "isError": false}),
                Err(e) => json!({"content": [{"type": "text", "text": e}], "isError": true}),
            }
        }
        _ => return rpc_error(id, -32601, &format!("метод не поддерживается: {method}")),
    };
    if notification {
        return StatusCode::ACCEPTED.into_response();
    }
    json_response(json!({"jsonrpc":"2.0","id":id,"result":result}))
}

fn rpc_error(id: Value, code: i32, msg: &str) -> Response {
    json_response(json!({"jsonrpc":"2.0","id":id,"error":{"code":code,"message":msg}}))
}

fn json_response(v: Value) -> Response {
    (StatusCode::OK, [("content-type", "application/json")], v.to_string()).into_response()
}

// ------------------------------------------------------------------ инструменты

fn tools_spec() -> Vec<Value> {
    let obj = |props: Value| json!({"type":"object","properties":props,"additionalProperties":false});
    vec![
        json!({"name":"scope_status","description":"Состояние прибора: running/stopped/offline, настройки, fps, fs, полный масштаб, GND.","inputSchema":obj(json!({}))}),
        json!({"name":"scope_info","description":"Паспорт устройства: backend, VID/PID, серийник, версия ПО.","inputSchema":obj(json!({}))}),
        json!({"name":"scope_configure","description":"Изменить настройки (частичный патч). Индексы прошивки: time 0=100ms..14=2us/дел; vdiv 0=2V..8=5mV/дел; coup 0=AC 1=DC 2=GND; trgsrc 0=Ch1 1=Ch2 2=Ext; trgedge 0=падение 1=подъём; trglevel 0..255 counts; ypos -128..127.","inputSchema":obj(json!({
            "vdiv1":{"type":"integer"},"vdiv2":{"type":"integer"},"time":{"type":"integer"},
            "ypos1":{"type":"integer"},"ypos2":{"type":"integer"},
            "coup1":{"type":"integer"},"coup2":{"type":"integer"},
            "trgon":{"type":"boolean"},"trgsrc":{"type":"integer"},
            "trgedge":{"type":"integer"},"trglevel":{"type":"integer"}}))}),
        json!({"name":"scope_control","description":"Управление захватом: run | stop | single.","inputSchema":obj(json!({"action":{"type":"string","enum":["run","stop","single"]}}))}),
        json!({"name":"scope_capture","description":"Кадры + измерения (Vmax/Vmin/Vpp/Vmean/Vrms, частота, период, скважность, фронты). samples>0 — прореженный массив точек (вольты) для графика; full=true — полный массив всех 4096 отсчётов подряд с dt_s/t0_s для произвольной обработки (unit=counts — сырые отсчёты АЦП).","inputSchema":obj(json!({
            "ch":{"type":"string","enum":["ch1","ch2","both"],"default":"both"},
            "samples":{"type":"integer","minimum":0,"maximum":4096,"default":0},
            "full":{"type":"boolean","default":false,"description":"массив всех настоящих отсчётов подряд (без хвоста-заполнителя); t0_s=0 у первой точки, момент триггера в trigger_at_s"},
            "unit":{"type":"string","enum":["volts","counts"],"default":"volts","description":"единицы полного массива"},
            "single":{"type":"boolean","default":false,"description":"принудительно один захват вместо последнего кадра потока"}}))}),
        json!({"name":"scope_spectrum","description":"БПФ 4096 текущего кадра: пики в дБ мкВ, верхние тона, даунсэмплированный спектр. Окно: rect|hamming|blackman, по умолчанию — как на странице (обычно hann).","inputSchema":obj(json!({
            "ch":{"type":"string","enum":["ch1","ch2"],"default":"ch1"},
            "peaks":{"type":"integer","minimum":1,"maximum":20,"default":5},
            "window":{"type":"string","enum":["rect","hann","hamming","blackman"]}}))}),
        json!({"name":"scope_ui","description":"Экранное состояние осциллографа (общее для веб-страницы и агента): режим, зум, панорама, позиции, курсоры, настройки SA/водопада. Пустые аргументы — прочитать; патч — изменить (страница подхватит сама). cmd: auto|fit|reset_cursors — выполнить экранные кнопки.","inputSchema":obj(json!({
            "mode":{"type":"integer","minimum":0,"maximum":2,"description":"0=SCOPE 1=SA 2=SPECTRO"},
            "vis":{"type":"array","items":{"type":"boolean"},"minItems":2,"maxItems":2},
            "hz":{"type":"number","minimum":0.01,"maximum":100,"description":"зум по горизонтали: 0.01=уменьшение в 100 раз, 100=увеличение в 100 раз"},
            "vz":{"type":"array","items":{"type":"number","minimum":0.01,"maximum":100},"minItems":2,"maxItems":2},
            "vpan":{"type":"array","items":{"type":"integer"},"minItems":2,"maxItems":2},
            "shift_n":{"type":"integer","description":"сдвиг окна в отсчётах (1 деление = 409.6 отсчёта)"},
            "posv":{"type":"array","items":{"type":"number"},"minItems":2,"maxItems":2,"description":"позиция каналов в вольтах"},
            "phosphor":{"type":"boolean"},
            "cursors_on":{"type":"boolean"},
            "cur":{"type":"object","properties":{"xi1":{"type":"integer"},"xi2":{"type":"integer"},"yi1":{"type":"integer"},"yi2":{"type":"integer"}},"description":"курсоры: X — номер отсчёта 0..4095 (1024=триггер), Y — counts 0..255","additionalProperties":false},
            "sa":{"type":"object","properties":{"win":{"type":"string","enum":["rect","hann","hamming","blackman"]},"div_idx":{"type":"integer","minimum":0,"maximum":2},"log_x":{"type":"boolean"},"unit":{"type":"integer","minimum":0,"maximum":1},"peak":{"type":"boolean"},"avg_pct":{"type":"integer","minimum":0,"maximum":95},"ref":{"type":"number"},"auto_ref":{"type":"boolean"}},"additionalProperties":false},
            "cmd":{"type":"string","enum":["auto","fit","reset_cursors"]}}))}),
        json!({"name":"scope_wait","description":"Подождать новый кадр (триггер/поток) до таймаута; полезен после single или при等待 срабатывания.","inputSchema":obj(json!({
            "timeout_ms":{"type":"integer","minimum":100,"maximum":30000,"default":5000}}))}),
    ]
}

async fn call_tool(app: &App, name: &str, args: &Value) -> Result<Value, String> {
    match name {
        "scope_status" => {
            let mut v = app.status_json();
            if !app.is_offline() {
                v["human_scales"] = human_scales(&app.settings_now());
            }
            Ok(v)
        }
        "scope_info" => Ok(if app.is_offline() {
            json!({"ok": false, "error": app.offline_error.clone().unwrap_or_default()})
        } else {
            let i = app.info.clone().unwrap();
            json!({"ok": true, "backend": i.backend, "vid": format!("0x{:04x}", i.vid),
                   "pid": format!("0x{:04x}", i.pid), "serial": i.serial,
                   "description": i.description, "software": env!("CARGO_PKG_VERSION")})
        }),
        "scope_configure" => {
            if app.is_offline() {
                return Err("прибор не подключён".into());
            }
            let patch: api::SettingsPatch =
                serde_json::from_value(args.clone()).map_err(|e| format!("параметры: {e}"))?;
            let cur = app.settings_now();
            let mut next = api::merge(&cur, &patch);
            next.validate();
    // 13.12: ETS (15..=18) больше не откатывается на 2 мкс/дел — драйвер
    // умеет настоящий ETS-цикл по трассе вендора.
            // тот же коалесинг, что и у REST: слияние + отложенная единственная
            // запись; быстрые подряд configure-вызовы не затыкают захват
            *app.settings.lock().unwrap() = next.clone();
            app.cfg_pending
                .store(true, std::sync::atomic::Ordering::Relaxed);
            Ok(json!({"ok": true, "queued": true, "settings": next,
                      "human_scales": human_scales(&next)}))
        }
        "scope_control" => {
            let action = args.get("action").and_then(Value::as_str).unwrap_or("run");
            if app.cfg_pending.swap(false, std::sync::atomic::Ordering::AcqRel) {
                let want = app.settings_now();
                if let Ok(a) = app.dev.as_ref().unwrap().apply_worker_style(want).await {
                    *app.cfg_applied.lock().unwrap() = Some(a);
                }
                *app.cfg_last_apply.lock().unwrap() = std::time::Instant::now();
            }
            let (res, new_state) = match action {
                "run" => (app.dev.as_ref().unwrap().run().await, "running"),
                "stop" => (app.dev.as_ref().unwrap().stop().await, "stopped"),
                "single" => (app.dev.as_ref().unwrap().single().await, "single"),
                other => return Err(format!("неизвестное действие: {other}")),
            };
            if app.is_offline() {
                return Err("прибор не подключён".into());
            }
            res.map_err(|e| format!("команда не прошла: {}", e.reason()))?;
            use pcsu_core::device::RunState::*;
            *app.state.lock().unwrap() = match new_state {
                "running" => Running,
                "single" => Single,
                _ => Stopped,
            };
            app.wake.notify_waiters();
            Ok(json!({"ok": true, "state": new_state}))
        }
        "scope_capture" => {
            if app.is_offline() {
                return Err("прибор не подключён".into());
            }
            let want_single = args.get("single").and_then(Value::as_bool).unwrap_or(false);
            let frame = if want_single {
                api::do_single_capture(app).await.ok_or("захват не удался")?
            } else {
                api::wait_slot(app, Duration::from_millis(50))
                    .await
                    .or(api::wait_slot(app, Duration::from_secs(6)).await)
                    .ok_or("кадров нет — включите run или single")?
            };
            let n_samples = args.get("samples").and_then(Value::as_u64).unwrap_or(0).min(4096) as usize;
            // full=true — полный кадр без прореживания: массив всех 4096 отсчётов
            // подряд (для произвольной обработки), unit — вольты или сырые counts.
            let full = args.get("full").and_then(Value::as_bool).unwrap_or(false);
            let counts_unit = args.get("unit").and_then(Value::as_str) == Some("counts");
            let ch = args.get("ch").and_then(Value::as_str).unwrap_or("both");
            let mut out = frame_meta_json(&frame);
            let chans: Vec<(&str, &Vec<u8>)> = match ch {
                "ch1" => vec![("ch1", &frame.ch1)],
                "ch2" => vec![("ch2", &frame.ch2)],
                _ => vec![("ch1", &frame.ch1), ("ch2", &frame.ch2)],
            };
            let mut measures = serde_json::Map::new();
            let mut samples = serde_json::Map::new();
            for (nm, d) in chans {
                let chix = usize::from(nm == "ch2");
                measures.insert(nm.into(), measure(d, &frame, chix));
                if full {
                    // только настоящие отсчёты: хвост-заполнитель до 4096
                    // (повтор последнего значения) в массив данных не отдаём
                    let real = usize::min(frame.samples_real, d.len());
                    let arr: Vec<Value> = if counts_unit {
                        d[..real].iter().map(|c| json!(*c)).collect()
                    } else {
                        d[..real].iter().map(|c| json!(volt(*c, &frame, usize::from(nm == "ch2")))).collect()
                    };
                    samples.insert(nm.into(), Value::Array(arr));
                } else if n_samples > 0 {
                    samples.insert(nm.into(), json!(decimated(d, &frame, usize::from(nm == "ch2"), n_samples)));
                }
            }
            out["measures"] = Value::Object(measures);
            if full {
                // шкала времени начинается с нуля у первой точки массива;
                // момент триггера — отдельное положительное число
                out["units"] = json!(if counts_unit { "counts" } else { "V" });
                out["t0_s"] = json!(0.0);
                out["dt_s"] = json!(1.0 / frame.sample_rate_hz);
                out["trigger_at_s"] = json!(frame.trigger_index as f64 / frame.sample_rate_hz);
                out["samples_real"] = json!(frame.samples_real);
                out["samples"] = Value::Object(samples);
            } else if n_samples > 0 {
                out["t0_s"] = json!(-(frame.trigger_index as f64) / frame.sample_rate_hz);
                out["dt_s"] = json!(1.0 / frame.sample_rate_hz * (frame.ch1.len() as f64 / n_samples.max(1) as f64));
                out["samples"] = Value::Object(samples);
            }
            Ok(out)
        }
        "scope_spectrum" => {
            if app.is_offline() {
                return Err("прибор не подключён".into());
            }
            let frame = api::wait_slot(app, Duration::from_millis(50))
                .await
                .or(api::wait_slot(app, Duration::from_secs(6)).await)
                .ok_or("кадров нет — включите run или single")?;
            let (data, chix) = match args.get("ch").and_then(Value::as_str).unwrap_or("ch1") {
                "ch2" => (&frame.ch2, 1usize),
                _ => (&frame.ch1, 0usize),
            };
            let want_peaks = args.get("peaks").and_then(Value::as_u64).unwrap_or(5).clamp(1, 20) as usize;
            let win_idx = match args.get("window").and_then(Value::as_str) {
                Some(w) => crate::ui::SA_WINDOWS.iter().position(|n| *n == w).unwrap_or(1) as u8,
                None => app.ui.lock().unwrap().sa.win_idx,
            };
            Ok(spectrum(data, &frame, chix, want_peaks, win_idx))
        }
        "scope_ui" => {
            let mut u = app.ui.lock().unwrap();
            let has_patch = args.as_object().map(|o| !o.is_empty()).unwrap_or(false);
            let mut applied = false;
            if has_patch && u.patch(args) {
                u.rev += 1;
                applied = true;
            }
            let state = u.to_json();
            Ok(json!({"state": state, "applied": applied}))
        }
        "scope_wait" => {
            if app.is_offline() {
                return Err("прибор не подключён".into());
            }
            let timeout = args
                .get("timeout_ms")
                .and_then(Value::as_u64)
                .unwrap_or(5000)
                .clamp(100, 30000);
            let last_seen = app.stats.lock().unwrap().frames_total;
            let mut rx = app.bus.subscribe();
            let t0 = std::time::Instant::now();
            let frame = loop {
                match tokio::time::timeout(Duration::from_millis(timeout), rx.recv()).await {
                    Ok(Ok(f)) if f.seq > last_seen => break f,
                    Ok(Ok(_)) => continue,
                    Ok(Err(_)) => return Err("поток кадров закрылся".into()),
                    Err(_) => {
                        return Ok(json!({"ok": false, "timed_out": true,
                            "waited_ms": t0.elapsed().as_millis(),
                            "hint": "нет новых кадров: проверьте trgon/уровень/источник триггера или state=running"}))
                    }
                }
            };
            Ok(json!({"ok": true, "waited_ms": t0.elapsed().as_millis(), "frame": frame_meta_json(&frame)}))
        }
        other => Err(format!("неизвестный инструмент: {other}")),
    }
}

fn frame_meta_json(f: &pcsu_core::frame::Frame) -> Value {
    json!({
        "seq": f.seq,
        "sample_rate_hz": f.sample_rate_hz,
        "full_scale_mv": f.full_scale_mv,
        "full_scale_ch2_mv": f.full_scale_ch2_mv,
        "ground_level": f.ground_level,
        "trigger_index": f.trigger_index,
        "samples_total": f.ch1.len(),
    })
}

// ---------------------------------------------------------------- измерения

/// count → вольты по шкале КАНАЛА (13.12: у CH2 своя полная шкала).
#[inline]
fn volt(c: u8, f: &pcsu_core::frame::Frame, ch: usize) -> f64 {
    (f64::from(c) - f.ground_level) * f.volts_per_count(ch)
}

fn measure(d: &[u8], f: &pcsu_core::frame::Frame, ch: usize) -> Value {
    if d.is_empty() {
        return json!({"error": "нет данных"});
    }
    let n = d.len();
    let mut vmin = f64::MAX;
    let mut vmax = f64::MIN;
    let mut sum = 0f64;
    for c in d {
        let v = volt(*c, f, ch);
        vmin = vmin.min(v);
        vmax = vmax.max(v);
        sum += v;
    }
    let mean = sum / n as f64;
    let mut sq = 0f64;
    for c in d {
        let v = volt(*c, f, ch) - mean;
        sq += v * v;
    }
    let vrms_ac = (sq / n as f64).sqrt();
    let fs_hz = f.sample_rate_hz.max(1.0);
    let dt = 1.0 / fs_hz;
    let vpp = vmax - vmin;

    // частота/скважность: гистерезисные переходы через середину размаха
    let mut freq = f64::NAN;
    let mut period = f64::NAN;
    let mut duty = f64::NAN;
    let mut rise = f64::NAN;
    let mut fall = f64::NAN;
    if vpp > f.volts_per_count(ch) * 3.0 {
        // ≥3 LSB размах — иначе это шум
        let mid = (vmax + vmin) / 2.0;
        let band = vpp * 0.05;
        let mut high = volt(d[0], f, ch) > mid;
        let mut edges: Vec<(usize, bool)> = Vec::new();
        for i in 1..n {
            let v = volt(d[i], f, ch);
            if high && v < mid - band {
                high = false;
                edges.push((i, false));
            } else if !high && v > mid + band {
                high = true;
                edges.push((i, true));
            }
        }
        let rises: Vec<usize> = edges.iter().filter(|(_, r)| *r).map(|(i, _)| *i).collect();
        if rises.len() >= 2 {
            let span = (rises.last().unwrap() - rises[0]) as f64 * dt;
            freq = (rises.len() - 1) as f64 / span;
            period = 1.0 / freq;
            // скважность: доля времени выше mid между первым и последним фронтами
            let mut hi_samples = 0f64;
            let (a, b) = (rises[0], *rises.last().unwrap());
            for i in a..b {
                if volt(d[i], f, ch) > mid {
                    hi_samples += 1.0;
                }
            }
            duty = hi_samples / (b - a) as f64;
        }
        // фронты 10→90 и 90→10 на первом подъёме
        let lo = vmin + vpp * 0.1;
        let hi = vmin + vpp * 0.9;
        let (mut t10, mut t90) = (None, None);
        for i in 0..n {
            let v = volt(d[i], f, ch);
            if t10.is_none() && v >= lo {
                t10 = Some(i);
            } else if t10.is_some() && t90.is_none() && v >= hi {
                t90 = Some(i);
                break;
            }
        }
        if let (Some(a), Some(b)) = (t10, t90) {
            rise = (b - a) as f64 * dt;
        }
        let (mut u90, mut u10) = (None, None);
        for i in 0..n {
            let v = volt(d[i], f, ch);
            if u90.is_none() && v <= hi {
                u90 = Some(i);
            } else if u90.is_some() && u10.is_none() && v <= lo {
                u10 = Some(i);
                break;
            }
        }
        if let (Some(a), Some(b)) = (u90, u10) {
            fall = (b - a) as f64 * dt;
        }
    }
    json!({
        "vmax": r6(vmax), "vmin": r6(vmin), "vpp": r6(vpp),
        "vmean": r6(mean), "vrms_ac": r6(vrms_ac),
        "freq_hz": if freq.is_finite() { serde_json::json!(r6(freq)) } else { Value::Null },
        "period_s": if period.is_finite() { serde_json::json!(r6(period)) } else { Value::Null },
        "duty_pct": if duty.is_finite() { serde_json::json!((duty * 100.0 * 1e3).round() / 1e3) } else { Value::Null },
        "rise_10_90_s": if rise.is_finite() { serde_json::json!(r6(rise)) } else { Value::Null },
        "fall_90_10_s": if fall.is_finite() { serde_json::json!(r6(fall)) } else { Value::Null },
    })
}

fn r6(v: f64) -> f64 {
    (v * 1e6).round() / 1e6
}

fn decimated(d: &[u8], f: &pcsu_core::frame::Frame, ch: usize, points: usize) -> Vec<f64> {
    let n = d.len();
    if points == 0 || n == 0 {
        return vec![];
    }
    let step = n as f64 / points as f64;
    (0..points)
        .map(|k| {
            let lo = (k as f64 * step) as usize;
            let hi = (((k + 1) as f64 * step) as usize).max(lo + 1).min(n);
            // по бакету — экстремум ближе к нулю, чтобы не терять пики
            let (mut mn, mut mx) = (f64::MAX, f64::MIN);
            for c in &d[lo..hi] {
                let v = volt(*c, f, ch);
                mn = mn.min(v);
                mx = mx.max(v);
            }
            r6(if mn.abs() > mx.abs() { mn } else { mx })
        })
        .collect()
}

// ---------------------------------------------------------------- БПФ

/// Итеративное radix-2 БПФ Куту—Тьюки (in-place). len — степень двойки.
fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let ang = -std::f64::consts::TAU / len as f64;
        let wr1 = ang.cos();
        let wi1 = ang.sin();
        // классический цикл по блокам
        let mut block = 0;
        while block < n {
            let (mut wr, mut wi) = (1.0, 0.0);
            for k in 0..len / 2 {
                let a = block + k;
                let b = a + len / 2;
                let xr = re[b] * wr - im[b] * wi;
                let xi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - xr;
                im[b] = im[a] - xi;
                re[a] += xr;
                im[a] += xi;
                let nwr = wr * wr1 - wi * wi1;
                wi = wr * wi1 + wi * wr1;
                wr = nwr;
            }
            block += len;
        }
        len <<= 1;
    }
}

fn spectrum(data: &[u8], f: &pcsu_core::frame::Frame, ch: usize, want_peaks: usize, win_idx: u8) -> Value {
    let n = data.len().next_power_of_two();
    if n < 64 || f.sample_rate_hz <= 0.0 {
        return json!({"error": "кадр непригоден для БПФ"});
    }
    let mut re = vec![0f64; n];
    let mut im = vec![0f64; n];
    // окно БПФ как в панели SPECTRUM: 0=RECT 1=HANN 2=HAMM 3=BLACKM
    let cg = match win_idx {
        0 => 1.0,
        1 => 0.5,
        2 => 0.54,
        _ => 0.42,
    };
    for i in 0..data.len() {
        let x = (std::f64::consts::TAU * i as f64) / n as f64;
        let w = match win_idx {
            0 => 1.0,
            1 => 0.5 * (1.0 - x.cos()),
            2 => 0.54 - 0.46 * x.cos(),
            _ => 0.42 - 0.5 * x.cos() + 0.08 * (2.0 * x).cos(),
        };
        re[i] = volt(data[i], f, ch) * w;
    }
    fft(&mut re, &mut im);
    let df = f.sample_rate_hz / n as f64;
    let amp = |k: usize| -> f64 { (re[k].hypot(im[k])) * 2.0 / (n as f64 * cg) }; // амплитуда синуса, В
    let db = |k: usize| -> f64 {
        let vrms = amp(k) / std::f64::consts::SQRT_2;
        (20.0 * (vrms / 1e-6).max(1e-9).log10() * 10.0).round() / 10.0
    };
    let half = n / 2;
    let mut floor = f64::MAX;
    for k in 2..half {
        floor = floor.min(db(k));
    }
    // локальные максимумы выше floor+6 дБ
    let mut peaks: Vec<(usize, f64)> = Vec::new();
    for k in 3..half - 1 {
        let d = db(k);
        if d > floor + 6.0 && d >= db(k - 1) && d >= db(k + 1) {
            peaks.push((k, d));
        }
    }
    peaks.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap());
    peaks.truncate(want_peaks);
    let peak_list: Vec<Value> = peaks
        .iter()
        .map(|(k, d)| json!({"freq_hz": r6(*k as f64 * df), "dbuV": d}))
        .collect();
    // даунсэмпл в 96 бакетов (максимум в бакете) — компактный график
    let buckets = 96usize;
    let per = half / buckets;
    let down: Vec<Value> = (0..buckets)
        .map(|b| {
            let best = (0..per).map(|i| db(b * per + i)).fold(f64::MIN, f64::max);
            json!([r6((b * per + per / 2) as f64 * df), best])
        })
        .collect();
    json!({
        "ch_note": "дБ мкВ, RMS на бин, окно Hann",
        "fs_hz": f.sample_rate_hz, "df_hz": r6(df), "bins": half, "nfft": n,
        "floor_dbuV": floor,
        "peak": peak_list.first(),
        "peaks": peak_list,
        "spectrum_96": down,
    })
}

#[allow(dead_code)]
fn unused(_: &Shared) {}
