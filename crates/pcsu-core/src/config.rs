//! Настройки прибора в точной нумерации индексов DLL-API `PCSU1000D.DLL`
//! (источник: `спецификация DLL вендора`, таблицы сошлись
//! по трём независимым источникам: PDF DLL, VB-демо `Index`, Delphi-демо `Tag`).

use serde::{Deserialize, Serialize};
use serde_repr::{Deserialize_repr, Serialize_repr};

/// Время/дел, сек, по индексу `Time(TpDiv)` 0..=18.
/// Индексы 15..=18 — ETS/RIS «эффективные 1 GS/s», только повторяющиеся
/// сигналы, триггер обязан быть включён (TrgOn=true).
pub const TIME_T_PER_DIV_S: [f64; 19] = [
    0.1, 0.05, 0.02, 0.01, 0.005, 0.002, 0.001, 5e-4, 2e-4, 1e-4, 50e-6, 20e-6, 10e-6, 5e-6,
    2e-6, 0.2e-6, 0.1e-6, 0.05e-6, 0.02e-6,
];

/// ИСТИННАЯ частота дискретизации ПЛИС на ступень развёртки, Гц. Измерена
/// 13.12 вечер прогоном всех кнопок при известном входе: до 200 мкс/дел
/// включительно прибор отдаёт РОВНО 125 отсчётов на деление (fs = 125/tdiv:
/// 100ms→1250 Гц … 200µs→625 кГц), на быстрых — 50…62,5 отсчётов/дел
/// (0.1ms→1,25 МГц, 50µs→2,5 МГц, 20µs→6,25 МГц, 10µs→12,5 МГц,
/// 5µs→25,12 МГц, 2µs→~50 МГц). Лестница 125 отсчётов/дел держится до 5µs
/// включительно; индекс 9 (0.1 ms) ЖИВОЙ — у вендора код 0x7C (разбор
/// switch(e722) + метки кнопок + полный раскод трассы, 13.12). Прежняя
/// формула min(122880/tdiv, 25.12e6) врает в разы на медленных развёртках.
/// idx14=0x00 это 50 MS/s по коду селектора; тактовую поправку уточнит
/// первый живой прогон. ETS (15..18) здесь не используется.
pub const RATE_FS_HZ: [f64; 15] = [
    1250.0, 2500.0, 6250.0, 12500.0, 25000.0, 62500.0, 125000.0, 250000.0, 625000.0, 1250000.0,
    2500000.0, 6250000.0, 12500000.0, 25120000.0, 50000000.0,
];

/// Человеческие подписи Time/Div для веб-панели (индексы 15..=18 помечены ETS).
pub const TIME_LABELS: [&str; 19] = [
    "100ms", "50ms", "20ms", "10ms", "5ms", "2ms", "1ms", "0.5ms", "0.2ms", "0.1ms", "50µs",
    "20µs", "10µs", "5µs", "2µs", "ETS 1GS/s", "ETS 1GS/s", "ETS 1GS/s", "ETS 1GS/s",
];

/// Первый индекс ETS/RIS (1 GS/s).
pub const ETS_FIRST_INDEX: u8 = 15;

/// В/дел, мВ, по индексу `Voltage1/2(VpDiv)` 0..=8.
/// ВНИМАНИЕ: значения УБЫВАЮТ с ростом индекса: 0=2V … 8=5mV. Частая ошибка —
/// обратный порядок; держим ровно так, как в DLL.
pub const VDIV_MV_PER_DIV: [f64; 9] = [
    2000.0, 1000.0, 500.0, 200.0, 100.0, 50.0, 20.0, 10.0, 5.0,
];

/// Подписи V/Div для веб-панели (индекс == позиция в массиве).
pub const VDIV_LABELS: [&str; 9] = [
    "2V", "1V", "0.5V", "0.2V", "0.1V", "50mV", "20mV", "10mV", "5mV",
];

/// Верх рабочей границы уровня триггера: PDF говорит «0…255», демо ограничивают
/// 254 (VB `VScroll3.Max=254`, Delphi `TrackBar3.Max=254`).
pub const TRG_LEVEL_MAX: u8 = 254;

/// Центр шкалы уровня триггера (демо Value=127).
pub const TRG_LEVEL_CENTER: u8 = 127;

/// Подключение входа (`Coupling1/2(AC_DC_GND)`): 0=AC, 1=DC, 2=GND.
/// GND = вход отключён, усилитель заземлён (трасса на нуле).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize_repr, Deserialize_repr)]
#[repr(u8)]
pub enum Coupling {
    Ac = 0,
    Dc = 1,
    Gnd = 2,
}

/// Фронт триггера (`TrgEdge`): 0=Negative (падение), 1=Positive (возрастание).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize_repr, Deserialize_repr)]
#[repr(u8)]
pub enum TrgEdge {
    Negative = 0,
    Positive = 1,
}

/// Источник триггера (`TrgSource`): 0=CH1, 1=CH2, 2=Ext.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize_repr, Deserialize_repr)]
#[repr(u8)]
pub enum TrgSource {
    Ch1 = 0,
    Ch2 = 1,
    Ext = 2,
}

/// Полный набор настроек — те же 11 полей и та же нумерация индексов, что
/// `GetSettings(SettingsArray[11])` из DLL-API, чтобы агент сверялся с
/// документацией 1:1:
///
/// ```text
/// [0] vdiv1   [5] coup1     [10] trglevel
/// [1] vdiv2   [6] coup2
/// [2] time    [7] trgon
/// [3] ypos1   [8] trgsrc
/// [4] ypos2   [9] trgedge
/// ```
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Settings {
    /// [0] Volts/Div CH1, индекс 0..=8 (0=2V … 8=5mV).
    pub vdiv1: u8,
    /// [1] Volts/Div CH2.
    pub vdiv2: u8,
    /// [2] Time/Div, индекс 0..=18 (15..=18 — ETS).
    pub time: u8,
    /// [3] Y-position CH1, −128…+127.
    pub ypos1: i8,
    /// [4] Y-position CH2.
    pub ypos2: i8,
    /// [5] Coupling CH1.
    pub coup1: Coupling,
    /// [6] Coupling CH2.
    pub coup2: Coupling,
    /// [7] Trigger On/Off (off = free-run).
    pub trgon: bool,
    /// [8] Trigger source.
    pub trgsrc: TrgSource,
    /// [9] Trigger edge.
    pub trgedge: TrgEdge,
    /// [10] Trigger level, отсчёты АЦП 0..=254.
    pub trglevel: u8,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            vdiv1: 2, // 0.5 V/div
            vdiv2: 2,
            time: 8, // 0.2 ms/div — окно 2 мс; шаг 0.1 ms у прибора отсутствует
            ypos1: 0,
            ypos2: 0,
            coup1: Coupling::Dc,
            coup2: Coupling::Dc,
            // 13.12, живой A/B с родной на ph: родная при запуске Trig ON и
            // Src=Ch1, и экран держит стабильно; наш прежний дефолт «Trig Off,
            // Ext» гонял прибор в свободном беге — кривая ползёт, владелец
            // справедливо назвал это «триггер не работает». Ставим дефолт как
            // у вендора: ON, Ch1, подъём, середина.
            trgon: true,
            trgsrc: TrgSource::Ch1,
            trgedge: TrgEdge::Positive,
            trglevel: TRG_LEVEL_CENTER,
        }
    }
}

impl Settings {
    /// Привести значения к допустимым пределам (индексы таблиц, пределы демо).
    pub fn validate(&mut self) {
        self.vdiv1 = self.vdiv1.min(VDIV_MV_PER_DIV.len() as u8 - 1);
        self.vdiv2 = self.vdiv2.min(VDIV_MV_PER_DIV.len() as u8 - 1);
        self.time = self.time.min(TIME_T_PER_DIV_S.len() as u8 - 1);

        self.trglevel = self.trglevel.min(TRG_LEVEL_MAX);
        // i8 сам по себе −128..=127 — YPosition валиден всегда.
    }

    /// Секунд на деление по текущему индексу time.
    pub fn t_per_div_s(&self) -> f64 {
        TIME_T_PER_DIV_S[self.time as usize]
    }

    /// ETS (15..=18) первой версией не кодируется в регистры: чтобы выбор ETS
    /// не ломал каждое последующее применение, путь к реальному прибору
    /// откатывает развёртку на самую быструю реальную (индекс 14, 2 мкс/дел).
    pub fn clamp_realtime(&mut self) {
        if self.time >= ETS_FIRST_INDEX {
            self.time = ETS_FIRST_INDEX - 1;
        }
    }

    /// true, если выбран ETS-диапазон (15..=18).
    pub fn is_ets(&self) -> bool {
        self.time >= ETS_FIRST_INDEX
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables_match_vendor_spec() {
        assert_eq!(TIME_LABELS.len(), 19);
        assert_eq!(TIME_T_PER_DIV_S[0], 0.1);
        assert_eq!(TIME_T_PER_DIV_S[14], 2e-6);
        assert_eq!(TIME_T_PER_DIV_S[18], 0.02e-6);
        // V/DIV УБЫВАЕТ с ростом индекса — частая ошибка, держим тестом.
        assert_eq!(VDIV_MV_PER_DIV[0], 2000.0);
        assert_eq!(VDIV_MV_PER_DIV[8], 5.0);
        assert!(VDIV_MV_PER_DIV.windows(2).all(|w| w[0] > w[1]));
        assert_eq!(Coupling::Ac as u8, 0);
        assert_eq!(Coupling::Dc as u8, 1);
        assert_eq!(Coupling::Gnd as u8, 2);
        assert_eq!(TrgEdge::Negative as u8, 0);
        assert_eq!(TrgEdge::Positive as u8, 1);
        assert_eq!(TrgSource::Ch1 as u8, 0);
        assert_eq!(TrgSource::Ext as u8, 2);
    }

    #[test]
    fn settings_json_uses_getsettings_names() {
        let s = Settings::default();
        let v: serde_json::Value = serde_json::to_value(&s).unwrap();
        for key in [
            "vdiv1", "vdiv2", "time", "ypos1", "ypos2", "coup1", "coup2", "trgon", "trgsrc",
            "trgedge", "trglevel",
        ] {
            assert!(v.get(key).is_some(), "нет поля {key}");
        }
        // coupling/edge/source сериализуются ЧИСЛАМИ (нумерация DLL), не строками
        assert_eq!(v["coup1"], 1);
        assert_eq!(v["trgsrc"], 0); // Ch1 (нумерация DLL)
        assert_eq!(v["trgedge"], 1);
        assert_eq!(v["trgon"], true);
        let back: Settings = serde_json::from_value(v).unwrap();
        assert_eq!(back, s);
    }

    #[test]
    fn validate_clamps_out_of_range() {
        let mut s = Settings {
            vdiv1: 99,
            vdiv2: 42,
            time: 250,
            trglevel: 255,
            ..Default::default()
        };
        s.validate();
        assert_eq!(s.vdiv1, 8);
        assert_eq!(s.vdiv2, 8);
        assert_eq!(s.time, 18);
        assert_eq!(s.trglevel, TRG_LEVEL_MAX);
    }

    #[test]
    fn ypos_full_range_roundtrips() {
        let s = Settings {
            ypos1: -128,
            ypos2: 127,
            ..Default::default()
        };
        let j = serde_json::to_string(&s).unwrap();
        let b: Settings = serde_json::from_str(&j).unwrap();
        assert_eq!((b.ypos1, b.ypos2), (-128, 127));
    }
}
