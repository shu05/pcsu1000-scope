//! Симулятор PCSU1000 (feature `sim`, флаг запуска `--sim`).
//!
//! Генерирует два канала по контракту кадра из DLL-спеки §4: CH1 — меандр
//! 1 кГц, CH2 — синус 500 Гц + шум; прогоняет байты через тот же конвейер
//! [`crate::stream::Pipeline`], что и настоящий USB-драйвер (статусные пары
//! `31 60`/`31 00` + данные), чтобы сервер/веб жили без железа на честном
//! коде разбора.

use std::time::{Duration, Instant};

use crate::config::{Settings, TrgSource, TIME_T_PER_DIV_S, VDIV_MV_PER_DIV};
use crate::device::{DeviceInfo, Device, RunState};
use crate::frame::{Frame, FrameMeta, SAMPLES_PER_CHANNEL, TRIGGER_SAMPLE_INDEX};
use crate::protocol::{self, ProtocolSpec};
use crate::stream::{self, Pipeline, PipelineEvent};
use crate::{Error, Result};

/// Периоды генерируемых сигналов.
const CH1_FREQ_HZ: f64 = 1000.0; // меандр
const CH2_FREQ_HZ: f64 = 500.0; // синус + шум
/// Пол размаха АЦП, при котором рисуются сигналы: меандр ±FS/4, синус ±FS/8.
const SQUARE_HALF_FS: f64 = 0.25;
const SINE_HALF_FS: f64 = 0.125;
/// Нижняя граница паузы между кадрами симулятора (щадит CPU; реальный
/// прибор на быстрых развёртках тоже ограничен ~122 к/с).
const MIN_FRAME_INTERVAL: Duration = Duration::from_millis(5);

pub struct SimDevice {
    spec: ProtocolSpec,
    settings: Settings,
    state: RunState,
    seq: u64,
    /// Непрерывные «часы» развёртки симулятора, с — куда стартует следующий
    /// кадр в free-run.
    free_clock_s: f64,
    pipeline: Pipeline,
    last_frame_at: Option<Instant>,
}

impl Default for SimDevice {
    fn default() -> Self {
        Self {
            spec: ProtocolSpec::default(),
            settings: Settings::default(),
            state: RunState::Stopped,
            seq: 0,
            free_clock_s: 0.0,
            pipeline: Pipeline::new(stream::STATUS_MARKER),
            last_frame_at: None,
        }
    }
}

impl SimDevice {
    /// Метаданные кадра. TODO(sim): на реальном приборе fs/full-scale/ground
    /// приходят в заголовке потока (buffer[0..2]); здесь — правдоподобная
    /// модель: fs из индекса time с ограничением реального времени 50 МГц и
    /// «эффективными» 1 ГС/с для ETS 15..=18.
    fn meta(&self) -> FrameMeta {
        let t_div = TIME_T_PER_DIV_S[self.settings.time as usize];
        let sample_rate_hz = if self.settings.is_ets() {
            1e9
        } else {
            (SAMPLES_PER_CHANNEL as f64 / (10.0 * t_div)).min(50e6)
        };
        // TODO(protocol-re): полный размах АЦП на реальном приборе приходит в
        // buffer[1]; модель = 8 делений по текущему V/div CH1.
        let full_scale_mv = VDIV_MV_PER_DIV[self.settings.vdiv1 as usize] * 8.0;
        let full_scale_ch2_mv = VDIV_MV_PER_DIV[self.settings.vdiv2 as usize] * 8.0;
        // TODO(protocol-re): направление YPosition→GND level уточнить по живому
        // кадру; модель: ground = 128 + ypos.
        let ground_level = 128.0 + f64::from(self.settings.ypos1);
        FrameMeta {
            sample_rate_hz,
            full_scale_mv,
            full_scale_ch2_mv,
            ground_level,
        }
    }

    /// Непрерывный сигнал канала в вольтах (до квантования), мВ.
    fn signal_mv(&self, ch: u8, t_s: f64, meta: &FrameMeta) -> f64 {
        let amp = meta.full_scale_mv;
        if ch == 0 {
            let ph = (t_s * CH1_FREQ_HZ) % 1.0;
            if ph < 0.5 {
                amp * SQUARE_HALF_FS
            } else {
                -amp * SQUARE_HALF_FS
            }
        } else {
            amp * SINE_HALF_FS * (2.0 * std::f64::consts::PI * CH2_FREQ_HZ * t_s).sin()
        }
    }

    /// Шум ±3 отсчёта — дешёвый хэш от (seq, n), детерминированный между
    /// перерисовками одного кадра.
    fn noise_counts(seq: u64, n: usize) -> f64 {
        let h = (n as u64).wrapping_mul(2_654_435_761) ^ seq.wrapping_mul(40_503);
        ((h >> 13) % 7) as f64 - 3.0
    }

    /// Отсчёты АЦП в момент t (без шума) — для поиска точки триггера.
    fn counts_raw(&self, ch: u8, t_s: f64, meta: &FrameMeta) -> f64 {
        let v = self.signal_mv(ch, t_s, meta);
        let c = v * 256.0 / meta.full_scale_mv + meta.ground_level;
        c.clamp(0.0, 255.0)
    }

    /// Время пересечения уровнем триггера (скан с шагом кадра), начиная с t0.
    fn find_trigger_time(&self, meta: &FrameMeta, t0: f64) -> Option<f64> {
        if !self.settings.trgon {
            return None;
        }
        let src = match self.settings.trgsrc {
            TrgSource::Ch1 => 0u8,
            TrgSource::Ch2 => 1,
            // Ext: считаем, что внешний вход = меандр CH1 (TODO(protocol-re))
            TrgSource::Ext => 0,
        };
        let level = f64::from(self.settings.trglevel);
        let rising = matches!(self.settings.trgedge, crate::config::TrgEdge::Positive);
        let dt = 1.0 / meta.sample_rate_hz;
        let max_steps = 3 * SAMPLES_PER_CHANNEL;
        let mut prev = self.counts_raw(src, t0, meta);
        for i in 1..=max_steps {
            let t = t0 + i as f64 * dt;
            let cur = self.counts_raw(src, t, meta);
            let hit = if rising {
                prev < level && cur >= level
            } else {
                prev > level && cur <= level
            };
            if hit {
                return Some(t);
            }
            prev = cur;
        }
        None
    }

    /// Сгенерировать следующий кадр и прогнать его через конвейер потока.
    fn produce_frame(&mut self) -> Frame {
        let meta = self.meta();
        let fs = meta.sample_rate_hz;
        let n = SAMPLES_PER_CHANNEL;

        // старт кадра: по триггеру или free-run
        let t_start = match self.find_trigger_time(&meta, self.free_clock_s) {
            Some(tc) => tc - TRIGGER_SAMPLE_INDEX as f64 / fs,
            None => self.free_clock_s,
        };
        self.free_clock_s = t_start + n as f64 / fs;

        let seq = self.seq;
        let mut ch1 = Vec::with_capacity(n);
        let mut ch2 = Vec::with_capacity(n);
        for i in 0..n {
            let t = t_start + i as f64 / fs;
            let q = |ch: u8| {
                let c = self.counts_raw(ch, t, &meta)
                    + SimDevice::noise_counts(seq, if ch == 0 { i } else { i + n });
                (c.round().clamp(0.0, 255.0)) as u8
            };
            ch1.push(q(0));
            ch2.push(q(1));
        }

        // Честный путь через поток: статусы простоя → команда запуска (ACK) →
        // данные блоками → кадр собирается парсером конвейера.
        // статусы простоя — ДО начала набора (в режиме данных байт 0x31 легален)
        let mut events = Vec::new();
        events.extend(self.pipeline.feed(&[stream::STATUS_MARKER, stream::STATUS_IDLE]));
        self.pipeline.start_capture(meta);
        events.extend(self.pipeline.feed(&ch1[..2048]));
        events.extend(self.pipeline.feed(&ch1[2048..]));
        events.extend(self.pipeline.feed(&ch2[..2048]));
        events.extend(self.pipeline.feed(&ch2[2048..]));
        let frame = events.into_iter().find_map(|e| match e {
            PipelineEvent::Frame(f) => Some(f),
            _ => None,
        });
        let frame = frame.unwrap_or_else(|| Frame {
            seq,
            sample_rate_hz: meta.sample_rate_hz,
            full_scale_mv: meta.full_scale_mv,
            full_scale_ch2_mv: meta.full_scale_ch2_mv,
            ground_level: meta.ground_level,
            trigger_index: TRIGGER_SAMPLE_INDEX,
            ch1: ch1.clone(),
            ch2: ch2.clone(),
            samples_real: SAMPLES_PER_CHANNEL,
        });
        self.seq += 1;
        frame
    }
}

impl Device for SimDevice {
    fn info(&self) -> DeviceInfo {
        DeviceInfo {
            backend: "sim",
            vid: crate::USB_VID,
            pid: crate::USB_PID,
            description: "PCSU1000 (симулятор)".into(),
            serial: "SIM-0001".into(),
        }
    }

    fn state(&self) -> RunState {
        self.state
    }

    fn settings(&self) -> Settings {
        self.settings.clone()
    }

    fn apply_settings(&mut self, s: &Settings) -> Result<()> {
        let mut s = s.clone();
        s.validate();
        // «отправка» настроек: прогоняем через честный кодер протокола
        // (ошибку ETS симулятор проглатывает — он умеет всё)
        let _frames = protocol::encode_apply_settings(&self.spec, &s);
        self.settings = s;
        if !self.pipeline.capturing() {
            let _ = self
                .pipeline
                .feed(&[stream::STATUS_MARKER, stream::STATUS_ACK]);
        }
        Ok(())
    }

    fn recover(&mut self) -> Result<()> {
        self.state = RunState::Running;
        Ok(())
    }

    fn run(&mut self) -> Result<()> {
        let _ = protocol::encode_run(&self.spec, &self.settings);
        self.state = RunState::Running;
        self.last_frame_at = None; // первый кадр — сразу
        Ok(())
    }

    fn stop(&mut self) -> Result<()> {
        let _ = protocol::encode_stop(&self.spec, &self.settings);
        self.state = RunState::Stopped;
        self.pipeline.cancel_capture();
        Ok(())
    }

    fn single(&mut self) -> Result<()> {
        let _ = protocol::encode_single(&self.spec, &self.settings);
        self.state = RunState::Single;
        self.last_frame_at = None;
        Ok(())
    }

    fn read_frame(&mut self, timeout: Duration) -> Result<Frame> {
        match self.state {
            RunState::Stopped => {
                std::thread::sleep(timeout.min(Duration::from_millis(50)));
                return Err(Error::Timeout);
            }
            RunState::Running | RunState::Single => {}
        }
        // аппаратная пауза набора кадра: 4096/fs, но не чаще MIN_FRAME_INTERVAL
        let frame_time = (SAMPLES_PER_CHANNEL as f64 / self.meta().sample_rate_hz * 1000.0)
            .clamp(MIN_FRAME_INTERVAL.as_secs_f64() * 1000.0, 2000.0);
        if let Some(at) = self.last_frame_at {
            let due = at + Duration::from_millis(frame_time as u64);
            let now = Instant::now();
            if due > now {
                std::thread::sleep(due - now);
            }
        }
        self.last_frame_at = Some(Instant::now());
        let frame = self.produce_frame();
        if self.state == RunState::Single {
            self.state = RunState::Stopped; // одиночный захват завершён
        }
        Ok(frame)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn single_frame_contract() {
        let mut d = SimDevice::default();
        d.single().unwrap();
        let f = d.read_frame(Duration::from_millis(500)).expect("кадр симулятора");
        assert_eq!(f.ch1.len(), SAMPLES_PER_CHANNEL);
        assert_eq!(f.ch2.len(), SAMPLES_PER_CHANNEL);
        assert_eq!(f.trigger_index, TRIGGER_SAMPLE_INDEX);
        assert!(f.sample_rate_hz > 0.0 && f.sample_rate_hz <= 1e9);
        assert!(f.full_scale_mv > 0.0);
        // после single прибор снова остановлен
        assert_eq!(d.state(), RunState::Stopped);
        assert!(d.read_frame(Duration::from_millis(60)).is_err());
    }

    #[test]
    fn trigger_aligns_on_sample_1024() {
        let mut d = SimDevice::default();
        // дефолт драйвера теперь Trig Off (как эталонное слово вендора) —
        // выравнивание проверяем с включённым уровнем на CH1
        d.apply_settings(&Settings {
            trgon: true,
            trgsrc: TrgSource::Ch1,
            ..Settings::default()
        })
        .unwrap();
        d.single().unwrap();
        let f = d.read_frame(Duration::from_millis(500)).unwrap();
        let lvl = f64::from(d.settings.trglevel);
        let before = f64::from(f.ch1[TRIGGER_SAMPLE_INDEX - 1]);
        let at = f64::from(f.ch1[TRIGGER_SAMPLE_INDEX]);
        assert!(
            before < lvl && at >= lvl,
            "ожидался нарастающий фронт на отсчёте 1024: before={before} at={at} lvl={lvl}"
        );
    }

    #[test]
    fn signals_present_on_both_channels() {
        let mut d = SimDevice::default();
        d.single().unwrap();
        let f = d.read_frame(Duration::from_millis(500)).unwrap();
        let span = |v: &[u8]| -> u8 {
            *v.iter().max().unwrap() - *v.iter().min().unwrap()
        };
        assert!(span(&f.ch1) > 100, "меандр CH1 должен иметь большой размах");
        assert!(span(&f.ch2) > 30, "синус CH2 должен быть виден");
    }

    #[test]
    fn settings_change_moves_ground_and_scale() {
        let mut d = SimDevice::default();
        let s = Settings {
            ypos1: 50,
            vdiv1: 0, // 2V/div → FS 16 В
            ..Default::default()
        };
        d.apply_settings(&s).unwrap();
        d.single().unwrap();
        let f = d.read_frame(Duration::from_millis(500)).unwrap();
        assert!((f.ground_level - 178.0).abs() < 1e-9);
        assert!((f.full_scale_mv - 16000.0).abs() < 1e-9);
    }

    #[test]
    fn ets_indices_report_1gs_effective() {
        let mut d = SimDevice::default();
        let s = Settings {
            time: 18,
            ..Default::default()
        };
        d.apply_settings(&s).unwrap();
        d.single().unwrap();
        let f = d.read_frame(Duration::from_millis(500)).unwrap();
        assert!((f.sample_rate_hz - 1e9).abs() < 1.0);
    }
}
