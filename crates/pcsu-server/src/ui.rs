//! Общее состояние экрана: режим, зум, панорама, позиции, курсоры, SA.
//!
//! Исторически эти параметры жили только в браузере, из-за чего MCP-агент
//! не мог ни увидеть, ни перестроить картинку. Теперь каноническое значение
//! хранит сервер ([`UiState`] со счётчиком `rev`): страница периодически
//! забирает его через GET /api/ui (если локальный пользователь не трогал
//! интерфейс), а изменения шлёт POST /api/ui; MCP правит тот же самый
//! [`UiState`] через инструмент scope_ui. Кто последний изменил — тот и
//! рисует; `rev` растёт только при реальном изменении.

use serde_json::{json, Value};

fn clamp_f(v: f64, lo: f64, hi: f64) -> f64 {
    if !v.is_finite() {
        return lo;
    }
    v.clamp(lo, hi)
}

/// Окна БПФ как в панели SPECTRUM на странице.
pub const SA_WINDOWS: [&str; 4] = ["rect", "hann", "hamming", "blackman"];

#[derive(Clone, Debug, PartialEq)]
pub struct SaState {
    pub win_idx: u8,
    pub div_idx: u8,
    pub log_x: bool,
    pub unit: u8,
    pub peak: bool,
    pub avg_pct: u8,
    pub reference: f64,
    pub auto_ref: bool,
}

impl Default for SaState {
    fn default() -> Self {
        Self {
            win_idx: 1,
            div_idx: 1,
            log_x: false,
            unit: 0,
            peak: true,
            avg_pct: 50,
            reference: -20.0,
            auto_ref: true,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct CursorState {
    /// X — номер отсчёта (0..4096), Y — counts АЦП (0..255).
    pub xi1: i32,
    pub xi2: i32,
    pub yi1: i32,
    pub yi2: i32,
}

impl Default for CursorState {
    fn default() -> Self {
        Self { xi1: 224, xi2: 1424, yi1: 190, yi2: 66 }
    }
}

#[derive(Clone, Debug, Default)]
pub struct UiState {
    /// 0 = SCOPE, 1 = SA, 2 = SPECTRO.
    pub mode: u8,
    pub vis: [bool; 2],
    pub active_ch: u8,
    pub hz: f64,
    pub vz: [f64; 2],
    pub vpan: [i32; 2],
    pub shift_n: i32,
    pub posv: [f64; 2],
    pub phosphor: bool,
    pub cursors_on: bool,
    pub cur: CursorState,
    pub sa: SaState,
    /// Одноразовая команда браузеру: "auto" | "fit" | "reset_cursors".
    /// Сервер выставляет, браузер исполняет и сбрасывает null'ом.
    pub cmd: Option<String>,
    pub rev: u64,
}

impl UiState {
    pub fn new() -> Self {
        let mut s = Self::default();
        s.vis = [true, true];
        s.hz = 1.0;
        s.vz = [1.0, 1.0];
        s.cur = CursorState::default();
        s.sa = SaState::default();
        s
    }

    /// Применяет частичный патч (неизвестные ключи игнорируются, значения
    /// зажимаются в допустимый диапазон). Возвращает true, если что-то
    /// изменилось — счётчик `rev` поднимает вызывающий.
    pub fn patch(&mut self, v: &Value) -> bool {
        let Some(obj) = v.as_object() else { return false };
        let mut changed = false;
        macro_rules! set {
            ($field:ident, $conv:expr) => {
                if let Some(x) = obj.get(stringify!($field)).and_then($conv) {
                    if self.$field != x {
                        self.$field = x;
                        changed = true;
                    }
                }
            };
        }
        if let Some(m) = obj.get("mode").and_then(Value::as_u64) {
            let m = (m % 3) as u8;
            if self.mode != m {
                self.mode = m;
                changed = true;
            }
        }
        if let Some(arr) = obj.get("vis").and_then(Value::as_array).filter(|a| a.len() == 2) {
            let n = [arr[0].as_bool().unwrap_or(self.vis[0]), arr[1].as_bool().unwrap_or(self.vis[1])];
            if self.vis != n {
                self.vis = n;
                changed = true;
            }
        }
        set!(active_ch, |x: &Value| x.as_u64().map(|u| u.min(1) as u8));
        if let Some(h) = obj.get("hz").and_then(Value::as_f64) {
            let h = clamp_f(h, 0.01, 100.0);
            if (self.hz - h).abs() > f64::EPSILON {
                self.hz = h;
                changed = true;
            }
        }
        if let Some(arr) = obj.get("vz").and_then(Value::as_array).filter(|a| a.len() == 2) {
            let n = [
                arr[0].as_f64().map(|x| clamp_f(x, 0.01, 100.0)).unwrap_or(self.vz[0]),
                arr[1].as_f64().map(|x| clamp_f(x, 0.01, 100.0)).unwrap_or(self.vz[1]),
            ];
            if self.vz != n {
                self.vz = n;
                changed = true;
            }
        }
        if let Some(arr) = obj.get("vpan").and_then(Value::as_array).filter(|a| a.len() == 2) {
            let n = [
                arr[0].as_i64().map(|x| x.clamp(-480, 480) as i32).unwrap_or(self.vpan[0]),
                arr[1].as_i64().map(|x| x.clamp(-480, 480) as i32).unwrap_or(self.vpan[1]),
            ];
            if self.vpan != n {
                self.vpan = n;
                changed = true;
            }
        }
        if let Some(s) = obj.get("shift_n").and_then(Value::as_i64) {
            let s = s.clamp(-8192, 8192) as i32;
            if self.shift_n != s {
                self.shift_n = s;
                changed = true;
            }
        }
        if let Some(arr) = obj.get("posv").and_then(Value::as_array).filter(|a| a.len() == 2) {
            let lim = 8.0;
            let n = [
                arr[0].as_f64().map(|x| clamp_f(x, -lim, lim)).unwrap_or(self.posv[0]),
                arr[1].as_f64().map(|x| clamp_f(x, -lim, lim)).unwrap_or(self.posv[1]),
            ];
            if self.posv != n {
                self.posv = n;
                changed = true;
            }
        }
        set!(phosphor, |x: &Value| x.as_bool());
        set!(cursors_on, |x: &Value| x.as_bool());
        if let Some(c) = obj.get("cur").and_then(|c| c.as_object()) {
            let mut nc = self.cur.clone();
            for (k, field, lo, hi) in [
                ("xi1", 0usize, 0i32, 4095i32),
                ("xi2", 1, 0, 4095),
                ("yi1", 2, 0, 255),
                ("yi2", 3, 0, 255),
            ] {
                if let Some(x) = c.get(k).and_then(Value::as_i64) {
                    let val = (x as i32).clamp(lo, hi);
                    match field {
                        0 => nc.xi1 = val,
                        1 => nc.xi2 = val,
                        2 => nc.yi1 = val,
                        _ => nc.yi2 = val,
                    }
                }
            }
            if self.cur != nc {
                self.cur = nc;
                changed = true;
            }
        }
        if let Some(sa) = obj.get("sa").and_then(|s| s.as_object()) {
            let mut ns = self.sa.clone();
            if let Some(w) = sa.get("win_idx").and_then(Value::as_u64) {
                ns.win_idx = (w % 4) as u8;
            }
            if let Some(w) = sa.get("win").and_then(Value::as_str) {
                if let Some(i) = SA_WINDOWS.iter().position(|n| *n == w.to_ascii_lowercase()) {
                    ns.win_idx = i as u8;
                }
            }
            if let Some(d) = sa.get("div_idx").and_then(Value::as_u64) {
                ns.div_idx = (d.min(2)) as u8;
            }
            if let Some(l) = sa.get("log_x").and_then(Value::as_bool) {
                ns.log_x = l;
            }
            if let Some(u) = sa.get("unit").and_then(Value::as_u64) {
                ns.unit = (u % 2) as u8;
            }
            if let Some(p) = sa.get("peak").and_then(Value::as_bool) {
                ns.peak = p;
            }
            if let Some(a) = sa.get("avg_pct").and_then(Value::as_u64) {
                ns.avg_pct = a.min(95) as u8;
            }
            if let Some(r) = sa.get("ref").and_then(Value::as_f64) {
                ns.reference = clamp_f(r, -160.0, 160.0);
            }
            if let Some(a) = sa.get("auto_ref").and_then(Value::as_bool) {
                ns.auto_ref = a;
            }
            if self.sa != ns {
                self.sa = ns;
                changed = true;
            }
        }
        if obj.contains_key("cmd") {
            let nc = obj.get("cmd").and_then(Value::as_str).map(|s| match s {
                "auto" | "fit" | "reset_cursors" => s.to_string(),
                _ => String::new(),
            });
            let nc = nc.filter(|s| !s.is_empty());
            if self.cmd != nc {
                self.cmd = nc;
                changed = true;
            }
        }
        changed
    }

    pub fn to_json(&self) -> Value {
        let mode_name = ["scope", "sa", "spectro"]
            .get(self.mode as usize)
            .copied()
            .unwrap_or("scope");
        json!({
            "rev": self.rev,
            "mode": self.mode,
            "mode_name": mode_name,
            "vis": self.vis,
            "active_ch": self.active_ch,
            "hz": self.hz,
            "vz": self.vz,
            "vpan": self.vpan,
            "shift_n": self.shift_n,
            "posv": self.posv,
            "phosphor": self.phosphor,
            "cursors_on": self.cursors_on,
            "cur": { "xi1": self.cur.xi1, "xi2": self.cur.xi2, "yi1": self.cur.yi1, "yi2": self.cur.yi2 },
            "sa": {
                "win_idx": self.sa.win_idx,
                "win": SA_WINDOWS.get(self.sa.win_idx as usize).copied().unwrap_or("hann"),
                "div_idx": self.sa.div_idx,
                "log_x": self.sa.log_x,
                "unit": self.sa.unit,
                "peak": self.sa.peak,
                "avg_pct": self.sa.avg_pct,
                "ref": self.sa.reference,
                "auto_ref": self.sa.auto_ref,
            },
            "cmd": self.cmd,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn patch_clamps_and_detects_change() {
        let mut u = UiState::new();
        assert!(u.patch(&json!({"mode": 1, "hz": 5000, "posv": [99.0, -99.0]})));
        assert_eq!(u.mode, 1);
        assert!((u.hz - 100.0).abs() < f64::EPSILON);   // 5000 режется потолком 100 (влад. 13.12)
        assert_eq!(u.posv, [8.0, -8.0]);
        // повтор того же патча — изменений нет
        assert!(!u.patch(&json!({"mode": 1, "hz": 100, "posv": [8.0, -8.0]})));
        assert!(u.patch(&json!({"hz": 0.001})));          // ползёт вниз
        assert!((u.hz - 0.01).abs() < f64::EPSILON);     // но не ниже ×0.01
    }

    #[test]
    fn sa_window_by_name_and_cmd_once() {
        let mut u = UiState::new();
        assert!(u.patch(&json!({"sa": {"win": "blackman"}, "cmd": "auto"})));
        assert_eq!(u.sa.win_idx, 3);
        assert_eq!(u.cmd.as_deref(), Some("auto"));
        assert!(u.patch(&json!({"cmd": null})));
        assert_eq!(u.cmd, None);
        assert!(!u.patch(&json!({"unknown": 7})));
    }
}
