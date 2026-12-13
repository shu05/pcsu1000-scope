//! Кадр прибора и его парсер.
//!
//! Контракт кадра взят из буфера `ReadCh1/ReadCh2` DLL DSOLink
//! (`спецификация DLL вендора` §4):
//! - `[0]` sample rate в Гц, `[1]` full scale в мВ, `[2]` GND level в отсчётах
//!   АЦП (может выходить за 0..255 при смещении Y-position),
//!   `[3..4098]` 4096 отсчётов АЦП 0..255; точка триггера PCSU1000 — `[1027]`,
//!   то есть пре-триггер ровно 1024 отсчёта.
//!
//! Пересчёт: `V(n) = (counts[n] − ground) · full_scale_mv / 256 / 1000`,
//! `t(n) = (n − 1024) / sample_rate_hz` относительно точки триггера.

use serde::{Deserialize, Serialize};

/// Отсчётов АЦП на канал в кадре PCSU1000 (подтверждено всеми источниками).
pub const SAMPLES_PER_CHANNEL: usize = 4096;

/// Индекс отсчёта (внутри данных канала), соответствующий точке триггера
/// `buffer[1027]`: пре-триггер 1024 отсчёта.
pub const TRIGGER_SAMPLE_INDEX: usize = 1024;

/// Метаданные кадра (= элементы заголовка буфера DLL).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FrameMeta {
    /// Фактическая частота дискретизации кадра, Гц (buffer[0]). Она НЕ
    /// выводится из индекса time/div — единственный авторитетный источник.
    pub sample_rate_hz: f64,
    /// Полный размах АЦП в мВ на текущих настройках CH1 (buffer[1]).
    /// У каждого канала СВОЯ шкала: 13.12 вечер — владелец выбрал CH1 2 В/дел,
    /// и трасса CH2 выросла в два раза, потому что оба канала масштабировали
    /// шкалой CH1. С тех пор CH2 несёт собственное поле.
    pub full_scale_mv: f64,
    /// Полный размах АЦП в мВ на настройках CH2.
    pub full_scale_ch2_mv: f64,
    /// Уровень GND в отсчётах АЦП (buffer[2]); может выходить за 0..255 при
    /// сдвинутой Y-position.
    pub ground_level: f64,
}

/// Один захваченный кадр двух каналов.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Frame {
    /// Порядковый номер кадра с момента запуска.
    pub seq: u64,
    pub sample_rate_hz: f64,
    pub full_scale_mv: f64,
    pub full_scale_ch2_mv: f64,
    pub ground_level: f64,
    /// Индекс точки триггера внутри данных (всегда 1024 для PCSU1000).
    pub trigger_index: usize,
    /// Отсчёты АЦП канала CH1 (0..255), длина [`SAMPLES_PER_CHANNEL`].
    pub ch1: Vec<u8>,
    /// Отсчёты АЦП канала CH2.
    pub ch2: Vec<u8>,
    /// Сколько отсчётов в начале массивов настоящие. Кадр всегда дополнен до
    /// [`SAMPLES_PER_CHANNEL`] повтором последнего значения — хвост-заполнитель
    /// нужен постоянному бинарному контракту WS/UI, а потребителю данных
    /// (MCP, JSON) честная длина нужна без фантома: этот поле её и даёт.
    pub samples_real: usize,
}

impl Frame {
    pub fn meta(&self) -> FrameMeta {
        FrameMeta {
            sample_rate_hz: self.sample_rate_hz,
            full_scale_mv: self.full_scale_mv,
            full_scale_ch2_mv: self.full_scale_ch2_mv,
            ground_level: self.ground_level,
        }
    }

    /// Шкала канала в В/отсчёт: 0 → CH1, 1 → CH2.
    pub fn volts_per_count(&self, ch: usize) -> f64 {
        let fs = if ch == 1 { self.full_scale_ch2_mv } else { self.full_scale_mv };
        fs / 256.0 / 1000.0
    }

    /// Пересчёт отсчётов в вольты относительно GND-метки текущего кадра
    /// (шкала CH1 — исторический вызов; для CH2 нужен [`Self::volts_ch`]).
    pub fn volts(&self, counts: &[u8]) -> Vec<f64> {
        let k = self.volts_per_count(0);
        counts
            .iter()
            .map(|&c| (f64::from(c) - self.ground_level) * k)
            .collect()
    }

    pub fn ch1_volts(&self) -> Vec<f64> {
        self.volts(&self.ch1)
    }
    /// Пересчёт отсчётов произвольного канала в вольты по ЕГО шкале.
    pub fn volts_ch(&self, ch: usize, counts: &[u8]) -> Vec<f64> {
        let k = self.volts_per_count(ch);
        counts
            .iter()
            .map(|&c| (f64::from(c) - self.ground_level) * k)
            .collect()
    }

    pub fn ch2_volts(&self) -> Vec<f64> {
        self.volts_ch(1, &self.ch2)
    }

    /// Секунды до/после точки триггера для n-го отсчёта.
    pub fn time_s(&self, n: usize) -> f64 {
        (n as f64 - self.trigger_index as f64) / self.sample_rate_hz
    }
}

/// Парсер потока ОТСЮДА-ТОЛЬКО-ДАННЫХ в кадры.
///
/// Гипотеза о wire-раскладке (см. TODO ниже): после команды запуска прибор
/// отдаёт сначала 4096 байт CH1, затем 4096 байт CH2 — по аналогии с
/// раздельными `ReadCh1`/`ReadCh2` DLL. Метаданные (fs/full scale/ground)
/// приходят отдельно; парсеру их передаёт драйвер из контекста настроек.
#[derive(Debug)]
pub struct FrameParser {
    meta: FrameMeta,
    ch1: Vec<u8>,
    ch2: Vec<u8>,
    done: bool,
}

impl FrameParser {
    pub fn new(meta: FrameMeta) -> Self {
        Self {
            meta,
            ch1: Vec::with_capacity(SAMPLES_PER_CHANNEL),
            ch2: Vec::with_capacity(SAMPLES_PER_CHANNEL),
            done: false,
        }
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// Скормить порцию байт данных; вернуть готовый кадр, если набор замкнулся.
    pub fn feed(&mut self, bytes: &[u8], seq: u64) -> Option<Frame> {
        if self.done {
            return None;
        }
        let mut rest = bytes;
        if self.ch1.len() < SAMPLES_PER_CHANNEL {
            let take = SAMPLES_PER_CHANNEL - self.ch1.len();
            let take = take.min(rest.len());
            self.ch1.extend_from_slice(&rest[..take]);
            rest = &rest[take..];
        }
        if !rest.is_empty() && self.ch2.len() < SAMPLES_PER_CHANNEL {
            let take = SAMPLES_PER_CHANNEL - self.ch2.len();
            let take = take.min(rest.len());
            self.ch2.extend_from_slice(&rest[..take]);
        }
        if self.ch1.len() == SAMPLES_PER_CHANNEL && self.ch2.len() == SAMPLES_PER_CHANNEL {
            self.done = true;
            Some(Frame {
                seq,
                sample_rate_hz: self.meta.sample_rate_hz,
                full_scale_mv: self.meta.full_scale_mv,
                full_scale_ch2_mv: self.meta.full_scale_ch2_mv,
                ground_level: self.meta.ground_level,
                trigger_index: TRIGGER_SAMPLE_INDEX,
                ch1: std::mem::take(&mut self.ch1),
                ch2: std::mem::take(&mut self.ch2),
                samples_real: SAMPLES_PER_CHANNEL,
            })
        } else {
            None
        }
    }
}

// TODO(protocol-re): уточнить по разбору — реальная wire-раскладка канала
// (CH1→CH2 блоками или чередование) и где в потоке лежат байты заголовка
// fs/full-scale/ground. Сейчас блоки CH1-then-CH2, заголовок из контекста.

#[cfg(test)]
mod tests {
    use super::*;

    fn meta() -> FrameMeta {
        FrameMeta {
            sample_rate_hz: 1e6,
            full_scale_mv: 4000.0,
            full_scale_ch2_mv: 4000.0,
            ground_level: 128.0,
        }
    }

    #[test]
    fn parser_stitches_split_stream() {
        let mut p = FrameParser::new(meta());
        // режем поток кусками разных размеров через границу каналов
        let chunk1 = vec![0x40u8; 3000];
        let chunk2 = vec![0x41u8; 2000]; // хвост CH1 + начало CH2
        let chunk3 = vec![0x42u8; 3192]; // 4096*2 − 3000 − 2000
        assert!(p.feed(&chunk1, 7).is_none());
        assert!(p.feed(&chunk2, 7).is_none());
        let f = p.feed(&chunk3, 7).expect("кадр должен собраться");
        assert_eq!(f.seq, 7);
        assert_eq!(f.ch1.len(), SAMPLES_PER_CHANNEL);
        assert_eq!(f.ch2.len(), SAMPLES_PER_CHANNEL);
        assert_eq!(f.trigger_index, TRIGGER_SAMPLE_INDEX);
        assert!(f.ch1[..3000].iter().all(|&b| b == 0x40));
        assert!(f.ch2[1096..].iter().all(|&b| b == 0x42));
    }

    #[test]
    fn volts_formula_matches_dll_contract() {
        let f = Frame {
            seq: 0,
            sample_rate_hz: 1e6,
            full_scale_mv: 4000.0,
            full_scale_ch2_mv: 4000.0, // 256 кодов = 4 В
            ground_level: 128.0,
            trigger_index: TRIGGER_SAMPLE_INDEX,
            ch1: vec![128, 255, 0],
            ch2: vec![],
            samples_real: 3,
        };
        let v = f.volts(&f.ch1);
        assert!((v[0] - 0.0).abs() < 1e-12); // ground -> 0 В
        assert!((v[1] - (127.0 * 4000.0 / 256.0 / 1000.0)).abs() < 1e-12);
        assert!((v[2] + 128.0 * 4000.0 / 256.0 / 1000.0).abs() < 1e-12);
    }

    #[test]
    fn time_relative_to_trigger() {
        let mut f = Frame {
            seq: 0,
            sample_rate_hz: 1e6,
            full_scale_mv: 1.0,
            full_scale_ch2_mv: 1.0,
            ground_level: 0.0,
            trigger_index: TRIGGER_SAMPLE_INDEX,
            ch1: vec![],
            ch2: vec![],
            samples_real: 0,
        };
        f.trigger_index = 1024;
        assert!((f.time_s(1024) - 0.0).abs() < 1e-15);
        assert!((f.time_s(2048) - 1024.0 / 1e6).abs() < 1e-15);
        assert!((f.time_s(0) + 1024.0 / 1e6).abs() < 1e-15);
    }
}
