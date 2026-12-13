//! Фильтр потока статусов и конвейер «поток USB → события/кадры».
//!
//! ПРОВЕРЕНО ЖИВЬЁМ: прибор НЕПРЕРЫВНО шлёт поток статусов парами байтов
//! `31 60` в простое и `31 00` после получения команды; отдельного «курса»
//! ответов нет — статусы лежат в том же bulk-IN потоке, что и данные, и их
//! надо отличать от данных. Байт `0x31` внутри данных канала легален, поэтому
//! фильтр имеет два режима: СКАНИРОВАНИЕ (между захватами — режем пары
//! 0x31 XX) и ДАННЫЕ (идёт набор кадра — все байты идут в парсер).

use crate::frame::{Frame, FrameMeta, FrameParser};

/// Маркер статусной пары в FIFO-потоке. // ПРОВЕРЕНО ЖИВЬЁМ.
pub const STATUS_MARKER: u8 = 0x31;
/// Код простоя `31 60`. // ПРОВЕРЕНО ЖИВЬЁМ.
pub const STATUS_IDLE: u8 = 0x60;
/// Код подтверждения `31 00`. // ПРОВЕРЕНО ЖИВЬЁМ.
pub const STATUS_ACK: u8 = 0x00;

/// Событие разбора потока.
#[derive(Debug, Clone, PartialEq)]
pub enum StreamItem {
    /// Пришёл статус-код XX из пары 0x31 XX (0x60 = простой, 0x00 = ACK).
    Status(u8),
    /// Порция байт данных (в режиме сканирования — между статусными парами).
    Data(Vec<u8>),
}

/// Фильтр потокa: вырезает статусные пары `marker XX`, пропуская всё остальное
/// как данные. В `data_mode` все байты — данные (даже 0x31).
#[derive(Debug)]
pub struct StatusFilter {
    marker: u8,
    pending_marker: bool,
    data_mode: bool,
    buf: Vec<u8>,
}

impl StatusFilter {
    pub fn new(marker: u8) -> Self {
        Self {
            marker,
            pending_marker: false,
            data_mode: false,
            buf: Vec::new(),
        }
    }

    /// Начать набор кадра: следующие байты — только данные.
    pub fn enter_data_mode(&mut self) {
        self.data_mode = true;
        self.pending_marker = false;
    }

    /// Набор закончен: снова отличаем статусы от данных.
    pub fn exit_data_mode(&mut self) {
        self.data_mode = false;
    }

    pub fn is_data_mode(&self) -> bool {
        self.data_mode
    }

    /// Скормить кусок bulk-IN; вернуть извлечённые события.
    pub fn feed(&mut self, chunk: &[u8]) -> Vec<StreamItem> {
        let mut out = Vec::new();
        for &b in chunk {
            if self.data_mode {
                self.buf.push(b);
                continue;
            }
            if self.pending_marker {
                self.pending_marker = false;
                out.push(StreamItem::Status(b));
                continue;
            }
            if b == self.marker {
                if !self.buf.is_empty() {
                    out.push(StreamItem::Data(std::mem::take(&mut self.buf)));
                }
                self.pending_marker = true; // пара может быть разорвана по чанкам
            } else {
                self.buf.push(b);
            }
        }
        // флешем накопленные данные всегда (в т.ч. в режиме данных)
        if !self.buf.is_empty() {
            out.push(StreamItem::Data(std::mem::take(&mut self.buf)));
        }
        out
    }
}

/// События верхнего уровня конвейера.
#[derive(Debug)]
pub enum PipelineEvent {
    Status(u8),
    Frame(Frame),
}

/// Конвейер: фильтр статусов + парсер кадров. Драйвер вызывает
/// [`Pipeline::start_capture`] сразу после команды запуска, затем кормит его
/// кусками bulk-IN; когда кадр собран — конвейер сам выходит из режима данных
/// (прибор возвращается к потоку статусов).
pub struct Pipeline {
    filter: StatusFilter,
    parser: Option<FrameParser>,
    seq: u64,
}

impl Pipeline {
    pub fn new(marker: u8) -> Self {
        Self {
            filter: StatusFilter::new(marker),
            parser: None,
            seq: 0,
        }
    }

    /// Начать ожидание кадра с указанными метаданными (из контекста настроек;
    /// TODO(protocol-re): позже — из заголовка потока).
    pub fn start_capture(&mut self, meta: FrameMeta) {
        self.parser = Some(FrameParser::new(meta));
        self.filter.enter_data_mode();
    }

    pub fn capturing(&self) -> bool {
        self.parser.is_some()
    }

    pub fn feed(&mut self, chunk: &[u8]) -> Vec<PipelineEvent> {
        let mut out = Vec::new();
        for item in self.filter.feed(chunk) {
            match item {
                StreamItem::Status(code) => out.push(PipelineEvent::Status(code)),
                StreamItem::Data(bytes) => {
                    if let Some(p) = &mut self.parser {
                        let seq = self.seq;
                        if let Some(frame) = p.feed(&bytes, seq) {
                            self.seq += 1;
                            self.parser = None;
                            self.filter.exit_data_mode();
                            out.push(PipelineEvent::Frame(frame));
                        }
                    }
                    // данные вне захвата (например, гоним поток до команды) — отбрасываем
                }
            }
        }
        out
    }

    /// Отменить текущий набор (Stop).
    pub fn cancel_capture(&mut self) {
        self.parser = None;
        self.filter.exit_data_mode();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::{SAMPLES_PER_CHANNEL, TRIGGER_SAMPLE_INDEX};

    fn meta() -> FrameMeta {
        FrameMeta {
            sample_rate_hz: 1e6,
            full_scale_mv: 2000.0,
            full_scale_ch2_mv: 2000.0,
            ground_level: 128.0,
        }
    }

    #[test]
    fn status_pairs_are_filtered_out() {
        let mut f = StatusFilter::new(STATUS_MARKER);
        // поток простоя: 31 60 31 60 ...
        let items = f.feed(&[0x31, 0x60, 0x31, 0x60]);
        assert_eq!(items, vec![StreamItem::Status(0x60), StreamItem::Status(0x60)]);
    }

    #[test]
    fn ack_pair_recognized() {
        let mut f = StatusFilter::new(STATUS_MARKER);
        let items = f.feed(&[0x31, 0x00]);
        assert_eq!(items, vec![StreamItem::Status(0x00)]);
    }

    #[test]
    fn data_between_statuses_preserved() {
        let mut f = StatusFilter::new(STATUS_MARKER);
        let items = f.feed(&[0xAA, 0xBB, 0x31, 0x60, 0xCC]);
        assert_eq!(
            items,
            vec![
                StreamItem::Data(vec![0xAA, 0xBB]),
                StreamItem::Status(0x60),
                StreamItem::Data(vec![0xCC]),
            ]
        );
    }

    #[test]
    fn status_pair_split_across_chunks() {
        let mut f = StatusFilter::new(STATUS_MARKER);
        assert_eq!(f.feed(&[0x31]), Vec::<StreamItem>::new());
        let items = f.feed(&[0x60]);
        assert_eq!(items, vec![StreamItem::Status(0x60)]);
    }

    #[test]
    fn marker_0x31_inside_data_mode_passes_through() {
        // байт 0x31 легален в отсчётах АЦП — в режиме данных ничего не режем
        let mut f = StatusFilter::new(STATUS_MARKER);
        f.enter_data_mode();
        let items = f.feed(&[0x31, 0x60, 0x31, 0x00]);
        assert_eq!(items, vec![StreamItem::Data(vec![0x31, 0x60, 0x31, 0x00])]);
    }

    #[test]
    fn pipeline_builds_frame_from_mixed_stream() {
        // склейка статуса/данных: до захвата — статусы, в захвате — данные,
        // после — снова статусы; кадры нумеруются
        let mut p = Pipeline::new(STATUS_MARKER);
        let ev = p.feed(&[0x31, 0x60, 0x31, 0x00]);
        assert!(matches!(
            &ev[..],
            [PipelineEvent::Status(0x60), PipelineEvent::Status(0x00)]
        ));

        p.start_capture(meta());
        let n = SAMPLES_PER_CHANNEL;
        // CH1 режем на куски, в данных встречается маркер 0x31
        let mut d1 = vec![0x80u8; n];
        d1[10] = 0x31;
        d1[11] = 0x60;
        p.feed(&d1[..1000]);
        p.feed(&d1[1000..]);
        let mut d2 = vec![0x40u8; n];
        d2[TRIGGER_SAMPLE_INDEX] = 200;
        let ev = p.feed(&d2);
        let frame = match &ev[..] {
            [PipelineEvent::Frame(f)] => f.clone(),
            other => panic!("ожидался кадр, получено {other:?}"),
        };
        assert_eq!(frame.seq, 0);
        assert_eq!(frame.ch1[10], 0x31); // маркер внутри данных не съеден
        assert_eq!(frame.ch2[TRIGGER_SAMPLE_INDEX], 200);

        // после кадра фильтр снова в режиме статусов
        let ev = p.feed(&[0x31, 0x60]);
        assert!(matches!(&ev[..], [PipelineEvent::Status(0x60)]));

        // следующий кадр получает seq=1
        p.start_capture(meta());
        p.feed(&vec![0x01u8; n]);
        let ev = p.feed(&vec![0x02u8; n]);
        assert!(matches!(&ev[..], [PipelineEvent::Frame(f)] if f.seq == 1));
    }
}
