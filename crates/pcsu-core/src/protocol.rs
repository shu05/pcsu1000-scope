//! ЕДИНСТВЕННОЕ место кодирования команд прибора в wire-байты.
//!
//! Протокол закрыт полностью: разбор PCSU1000.EXE  + эталонная
//! трасса холодного запуска `golden-trace-1212.log` + живые
//! pyusb/D2XX-проверки (10–11.12.2026). ФИНАЛЬНАЯ модель: PROM-конфигурация
//! FPGA — только «загрузчик» (бесконечный поток-заполнитель `31 60`+ff, на
//! управляющие слова не реагирует); настоящая осциллографная машина = образ
//! st_m.bit, загруженный в SRAM (после перетыка USB загрузка обязательна при
//! каждом открытии). Инициализация идёт бит-бэнгом FTDI, но ПОСЛЕ ЗАГРУЗКИ
//! ПРИБОР НАВСЕГДА переходит в **FIFO-режим** (бит-бэнг выключен до
//! перезагрузки прибора): команды — обычные bulk-записи кадров, никакого
//! SetBitMode в RUN-цикле. Кадр = один `FT_Write` целиком:
//!
//! * регистровая команда — 25 байт: `[0]=0xFD`, 11 пар `{0xFC|d, 0xFE|d}`
//!   MSB-first для слова `(reg<<8)|data` (биты 10..0; data в бите0, CLK — бит1,
//!   в этой команде возрастающий), `[23]=0xFB` (STROBE), хвост `0xFF`;
//! * управляющее слово — 66 байт: два 16-битных слова MSB-first парами
//!   `{0xFE|d, 0xFC|d}` (**СТАРШЕЕ слово первым**, трасса; d=1 → пара
//!   `FF/FD`, d=0 → `FE/FC`; CLK падает 1→0), затем `0xF7`, `0xFF`.
//!
//! Раскладка управляющего слова (32-битное значение high<<16|low, GOLDEN из
//! живого вендорова RUN — панель 50µs/div, CH1 50mV, CH2 20mV):
//! `0xA27D4902` (b29=1) / `0x827D4902` (b29=0), т.е. high=`0xA27D`/`0x827D`,
//! low=`0x4902`:
//!
//! ```text
//! b31 apply          — «применить» (всегда 1 в рабочем слове)
//! b30 ETS            — режим ETS (e91a≠0); при ETS код развёртки |= 0x80
//! b29 строб оцифровки — пульс захвата: 1 → идёт кадр, 0 → пауза (наш strobe)
//! b28 фронт e72d     — inverted for EXT only; ↑→0, ↓→1 (наблюдение)
//! b27 свободный ход e72c — СТАВИТСЯ ПРИ ВЫКЛЮЧЕННОМ триггере (наш !trgon).
//!   Живое наблюдение 13.12 вечер (трасса на бегущем вендоре, pid 16196):
//!   клик Off → RUN-пара B800/9800 (b27=1, волна на каждый строб независимо
//!   от уровня), клик On → B000/9000 (b27=0, ПЛИС ждёт компаратор и при
//!   недостижимом уровне молчит: шина пуста, экран «Waiting for trigger»).
//!   Прежняя трактовка «b27=разрешение уровня» была вывернута наизнанку —
//!   с ней наш триггер никогда не gating-овал. Старое золотое A27D4902 из
//!   холодного трейса 12.12 имело b27=0 ⇒ та сессия работала С ВКЛЮЧЁННЫМ
//!   триггером (метка «Trig Off» в тесте была ошибочной).
//! b9..8 источник     — 0=CH1, 2=CH2, 1=EXT (vendor program)
//! b7..0 код развёртки — лестница подтверждена живьём (7C=100µs, 7D=50µs...)
//! b15..8 low: байт CH1, b7..0 low: байт CH2 (маскированные, см. ch_byte)
//! ```
//!
//! Байты каналов (расшифрованы ДО БАЙТА): берётся код аттенюатора (наша
//! таблица e720/e721 или wire-форма из `vdiv_raw_*`), затем если канал ВКЛЮЧЁН
//! (флаги e732/e734==1) применяется МАСКА: CH1 `&= 0x5F`, CH2 `&= 0x3F`; если
//! выключен — вместо маски `|= 0x10` (CH1, e733==0) / `|= 0x20` (CH2, e735==0).
//! Пример золотого слова: CH1 50mV → wire-форма 0x69 → `&0x5F` = 0x49;
//! CH2 20mV → 0x42 → `&0x3F` = 0x02. При ETS в байт CH2 ещё `|= 0x80`
//! (e8ff && e740==1). ВНИМАНИЕ: сразу после холодного старта (трасса 11.12)
//! флаги находятся в состоянии, при котором байты проходят БЕЗ маскирования —
//! низкое слово дефолтной панели `0x2C58` = сырые wire-коды CH1 `0x2C` (1V/div)
//! и CH2 `0x58`. Для этого состояния — [`ProtocolSpec::cold_start`] с единичными
//! масками; золотой путь `default()` им не трогается.
//!
//! Дисциплина записи (ФИНАЛЬНАЯ трасса 11.12): после инициализации и загрузки
//! шина МОЛЧИТ (нулевой трафик, никакого idle-потока); команды = обычный
//! `FT_Write` кадра (25/66 Б) в FIFO-режиме, порядок сохраняет драйвер.
//! Бит-бэнг — только в фазе загрузки прошивки.
//!
//! RUN-цикл вендора (трасса, кадр каждые 62–63 мс при rate 0x78 = 1 ms/div):
//! `CW(b13=0)` → поллинг `FT_GetQueueStatus` (~200/с) → при QS ≥ 0x2000:
//! `FT_Read(8192)` → `FT_Read(1)` = ID-байт → `CW(b13=1)` (вооружение
//! следующего кадра). Purge/Reset между кадрами запрещены; полный дренаж RX —
//! только при рассинхроне (пара `31 60` в НАЧАЛЕ окна: кадр отбрасывается
//! целиком, выкидывать байты из середины нельзя).
//!
//! Прошивочный поток (FUN_004bbd68): encode LSB-first от CONVERTED-образа
//! ([`gen_cw_image`]): бит=1 → пара `FE FF`, бит=0 → пара `FA FB`; 54 910
//! «прошивочных» байтов × 16 = 878 560 байт шины = чанки трассы
//! 26×32768 + 26592. Это НЕ encode(st_m.bit): st_m.bit — ICA-контейнер.
//!
//! Плавающий вход даёт код 0 → `~0 = FF` в потоке: «ff-поток» при щупах в
//! воздухе — ВАЛИДНЫЕ данные (скорость совпала с fs-формулой), тронуть жало
//! пальца = размах.
//!
//! Правки байтов сводятся к числам в [`ProtocolSpec`]; кодеры не трогаем.

use crate::config::{Coupling, Settings, TrgEdge, TrgSource};
use crate::{Error, Result};
use serde::{Deserialize, Serialize};

/// Кадр = один FT_Write целиком.
pub type WireFrame = Vec<u8>;

/// Карта wire-протокола: байты-константы кодировщиков и таблицы кодов FPGA.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ProtocolSpec {
    // ---- бит-бэнг: маска и «высокие» биты idle (только фаза загрузки образа)
    pub bitbang_mask: u8, // 0x07: бит0=DATA, бит1=CLK, бит2=STROBE
    // ---- регистровая команда (25 байт)
    pub reg_sync: u8,          // 0xFD
    pub reg_clk_low_base: u8,  // 0xFC | data_bit (CLK низкий + дата)
    pub reg_clk_high_base: u8, // 0xFE | data_bit (CLK высокий)
    pub reg_strobe: u8,        // 0xFB (STROBE низкий)
    pub reg_idle: u8,          // 0xFF
    /// Хвост idle-байтами; эталонный вендорский кадр в FIFO-режиме — ровно 25,
    /// хвоста нет (трасса 11.12: FT_Write n=25).
    pub reg_trailing_idle: usize,
    // ---- управляющее слово (66 байт); data=бит0 обоих байтов, CLK=бит1 падающий
    pub cw_pair_hi_base: u8, // 0xFE (d=1 → FF)
    pub cw_pair_lo_base: u8, // 0xFC (d=1 → FD)
    pub cw_end: u8,          // 0xF7
    pub cw_idle: u8,         // 0xFF
    /// Хвост idle-байтами; эталонный кадр — ровно 66 (трасса: FT_Write n=66).
    pub cw_trailing_idle: usize,
    // ---- коды V/div: индекс DLL (0=2V…8=5mV) → чистый код FPGA (e720/e721)
    pub vdiv_codes: [u8; 9],
    /// Wire-форма кода до маскировки (наблюдено: CH1 50mV: 0x1e→0x69,
    /// CH2 20mV: 0x0e→0x42). None = wire-форма равна чистой таблице.
    /// Остальные индексы заполнит дифф-прогон agent-1. // TODO(protocol-re)
    pub vdiv_raw_ch1: [Option<u8>; 9],
    pub vdiv_raw_ch2: [Option<u8>; 9],
    /// Флаги «канал включён» (e732/e734): true → маска, false → OR-флаг OFF.
    pub ch_on: [bool; 2],
    pub ch_mask_on: [u8; 2], // включённый канал уходит wire-формой без маски (прогон 12.12)
    /// Выключенный канал: байт **& 0xDF** — бит b5 (0x20) есть флаг «канал включён»
    /// для обоих каналов (прогон 12.12 ночь: 2C→0C, 24→04, 53→33 при On/Off).
    pub ch_mask_off: [u8; 2],
    pub ch_or_off: [u8; 2],  // (старая модель, больше не применяется на проводе)
    // ---- коды развёртки: поле rate (биты 0..7 старшего слова); лестница
    // подтверждена разбором + трассой целиком (7C=0.1ms, 7D=50µs, 7E=20µs,
    // 40=10µs, 20=5µs, 00=2µs/50MS/s). ETS (15..18) первой версией НЕ реализован.
    pub rate_codes: [u8; 19],
    // ---- триггер: источник на проводе 0=Ch1, 1=Ch2, 2=Ext (уточнено трассой)
    pub trg_src_ch1: u8,
    pub trg_src_ch2: u8,
    pub trg_src_ext: u8,
    pub trig_level_reg_ch1: u8, // регистр 0
    pub trig_level_reg_ch2: u8, // регистр 1
    pub ypos_reg_ch1: u8,       // регистр 7
    pub ypos_reg_ch2: u8,       // регистр 5
    pub ypos_center: u8,        // 0x80 = центр позиции
    // ---- биты старшего слова управляющего слова (нумерация 32-битного CW:
    // b31..b16 здесь; b27=e72c разр. уровня, b28=e72d фронт, b29 строб,
    // b30 ETS, b31 apply — золотое слово 0xA27D4902)
    pub bit_lvl_en: u8, // 11 (в 16-битном high) = b27 e72c свободный ход
    pub bit_edge: u8,   // 12 = b28 e72d (инвертируется при источнике Ch2)
    pub bit_strobe: u8, // 13 = b29 строб оцифровки (пульс захвата)
    pub bit_ets: u8,    // 14 = b30 режим ETS
    pub bit_apply: u8,  // 15 = b31 применить
    /// Таймаут ожидания кадра, мс.
    pub read_timeout_ms: u64,
}

impl Default for ProtocolSpec {
    fn default() -> Self {
        // Wire-форма байтов канала (включён) — прогон панелей вендора 12.12.2026,
        // fp_9256.log: CH1 нажатия 2V…5mV дали ровно эти 9 слов в CW:
        // 24 2c 6c 21 29 69 22 2a 6a (совпали с switch(e720/e721) из кода).
        let mut vdiv_raw_ch1: [Option<u8>; 9] = [
            Some(0x24), Some(0x2C), Some(0x6C), Some(0x21), Some(0x29),
            Some(0x69), Some(0x22), Some(0x2A), Some(0x6A),
        ];
        let mut vdiv_raw_ch2: [Option<u8>; 9] = [
            Some(0x48), Some(0x58), Some(0x59), Some(0x44), Some(0x54),
            Some(0x55), Some(0x42), Some(0x52), Some(0x53),
        ];
        // ВРЕМЕННЫЙ ЛАЗЕЙКА ДЛЯ ЗАМЕРОВ (12.12 ночь, разбор «2V/div saturates»;
        // 13.12 вечер — тот же разбор для CH1): PCSU_RAW_CH1_0 / PCSU_RAW_CH2_0
        // переопределяют код шага 2V на соответствующем канале.
        for (var, dst) in [
            ("PCSU_RAW_CH1_0", &mut vdiv_raw_ch1[0]),
            ("PCSU_RAW_CH2_0", &mut vdiv_raw_ch2[0]),
        ] {
            if let Some(v) = std::env::var(var).ok()
                .and_then(|t| u8::from_str_radix(t.trim().trim_start_matches("0x"), 16).ok())
            {
                *dst = Some(v);
            }
        }
        Self {
            bitbang_mask: 0x07,
            reg_sync: 0xFD,
            reg_clk_low_base: 0xFC,
            reg_clk_high_base: 0xFE,
            reg_strobe: 0xFB,
            reg_idle: 0xFF,
            reg_trailing_idle: 0,
            cw_pair_hi_base: 0xFE,
            cw_pair_lo_base: 0xFC,
            cw_end: 0xF7,
            cw_idle: 0xFF,
            cw_trailing_idle: 0,
            vdiv_codes: [
                0x01, 0x1B, 0x0B, 0x1D, 0x0D, 0x1E, 0x0E, 0x16, 0x06,
            ],
            vdiv_raw_ch1,
            vdiv_raw_ch2,
            ch_on: [true; 2], // дефолт драйвера = каналы включены (как вендор)
            // В эталонной сессии (и в прогоне 12.12) флаги e732/e733 нулевые:
            // включённый канал уходит НАПРЯМУЮ wire-формой (0x2c/0x58/0x6c…
            // наблюдались целиком), маски &0x5F/&0x3F не применялись.
            // 13.12 вечер: маска CH1 &0x5F оказалась МИСРИДОМ трассы. Слово
            // lo=0C48 — это не «1V с маской», а CH1 ВЫКЛ: в трассе 112 c его
            // привели туда именно кнопкой канала (6A→4A = &DF, офф-маска).
            // Вендор во всех CW шлёт wire-форму ЦЕЛИКОМ (2C58, 2458, 6C..),
            // а &0x5F чистит бит5 = маркер «канал выключен»: прибор глушил
            // CH1 в 00/FF (утренние прямоугольники владельца). Маску сняли.
            ch_mask_on: [0xFF, 0xFF],
            ch_mask_off: [0xDF, 0xDF],
            ch_or_off: [0x10, 0x20],
            rate_codes: [
                0x60, 0x61, 0x62, 0x70, 0x71, 0x72, 0x78, 0x79, 0x7A, 0x7C, 0x7D, 0x7E,
                0x40, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00,
            ], // лестница развёртки вендора (разбор switch(e722), метки кнопок mem.bin
               // и полный раскод 18 807 CW-кадров fp9256b.log, сверка agent-12 13.12):
               // 100ms=60 50=61 20=62 10=70 5=71 2=72 1m=78 .5=79 .2=7a .1m=7C | 50u=7D
               // 20u=7E 10u=40 5u=20 2u=00. Прежняя таблица была сдвинута на шаг в хвосте:
               // 0.1ms считалась мёртвой, а кнопка 2µs реально ездила как 5µs.
               // idx14=0x00 (50 MS/s) кодом подтверждён, но живьём нами ещё не отправлялся.
               // TODO(protocol-re): ETS-множители idx15..18
            trg_src_ch1: 0,
            // Vendor program (control word builder): CH1=0, CH2=2, EXT=1. CH1 and CH2
            // share level register 0, EXT has register 1 and the inverted edge bit.
            trg_src_ch2: 2,
            trg_src_ext: 1,
            trig_level_reg_ch1: 0,
            trig_level_reg_ch2: 0,
            ypos_reg_ch1: 7,
            ypos_reg_ch2: 5,
            ypos_center: 0x80,
            bit_lvl_en: 11,
            bit_edge: 12,
            bit_strobe: 13,
            bit_ets: 14,
            bit_apply: 15,
            read_timeout_ms: 5000,
        }
    }
}

impl ProtocolSpec {
    /// Состояние флагов e732/e734 сразу после загрузки SRAM-образа (эталонная
    /// трасса 11.12, дефолтная панель WinDso.ini): байты каналов в низком слове
    /// CW проходят **без маскирования** — низкое слово `0x2C58` = сырые
    /// wire-коды CH1 `0x2C` (1V/div) и CH2 `0x58`. Единичные маски при
    /// `ch_on=true` дают ровно это; золотое слово A27D:4902 старым путём
    /// `default()` остаётся нетронутым.
    pub fn cold_start() -> Self {
        // 13.12 вечер, корень «2В квадрат / 2В мёртв»: прежняя версия гасила
        // vdiv_raw_* в None на всех индексах кромe 1В, и ch_byte проваливался
        // в ЧИСТУЮ таблицу vdiv_codes (0x01,0x1B…) — а это коды switch() DLL,
        // не wire-форма. На шину уходил 0x01 вместо вендоровских 0x24/0x48 →
        // ПЛИС ставила неверный банк: 2В/дел = обрез, CH2 2В = ноль.
        // Wire-формы всех 9 ступеней обоих каналов наблюдены из fp_9256
        // (24 2c 6c 21 29 69 22 2a 6a / 48 58 59 44 54 55 42 52 53) — их и
        // держит default(); здесь только маски в 0xFF (коды без маскирования).
        Self {
            ch_mask_on: [0xFF, 0xFF],
            ..Self::default()
        }
    }
}

// ---------------------------------------------------------------- кодеры

/// Регистровая команда: `write_register(reg[3бита], data)` → 25 байт.
pub fn write_register(spec: &ProtocolSpec, reg: u8, data: u8) -> WireFrame {
    let word = (((reg & 0b111) as u16) << 8) | u16::from(data);
    let mut out = Vec::with_capacity(25);
    out.push(spec.reg_sync);
    for bit in (0..11).rev() {
        let d = ((word >> bit) & 1) as u8;
        out.push(spec.reg_clk_low_base | d); // CLK низкий + дата
        out.push(spec.reg_clk_high_base | d); // CLK высокий
    }
    out.push(spec.reg_strobe);
    out.push(spec.reg_idle);
    out.resize(out.len() + spec.reg_trailing_idle, spec.reg_idle);
    out
}

/// Поля управляющего слова — см. раскладку в доке модуля.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CwParams {
    pub ch1_byte: u8,   // маскированный байт CH1 (см. [`ch_byte`])
    pub ch2_byte: u8,   // маскированный байт CH2
    pub rate: u8,       // код развёртки (без b30)
    pub src_bits: u8,   // 0=Ch1, 1=Ch2, 2=Ext
    pub free_run: bool, // b27 e72c — свободный ход: ставится при trgon=false (13.12)
    pub edge_bit: bool, // b28 e72d — уже с учётом инверсии при Ch2
    pub ets: bool,      // b30; также rate|=0x80 и ch2|=0x80
    /// Трасса ETS 898–905 с: слова цикла ставят **только** бит 7 байта CH2
    /// (arm A000/0CD3) или только старший бит ETS вместе с ним (4000/6000),
    /// но НЕ таскают за собой rate|=0x80. Флаг для точного воспроизведения.
    pub ets_ch2_only: bool,
    /// Только старший бит ETS (b30) без побочных эффектов — для off/on слов.
    pub ets_high_only: bool,
    pub strobe: bool,   // b29 — фаза пульса захвата
    pub apply: bool,    // b31
}

/// Управляющее слово → 66 байт. Порядок слов: **СТАРШЕЕ первым** (трасса).
pub fn control_word(spec: &ProtocolSpec, p: &CwParams) -> WireFrame {
    let mut rate = p.rate;
    let mut ch2 = p.ch2_byte;
    if p.ets {
        rate |= 0x80; // e91a≠0
        ch2 |= 0x80; // e8ff && e740==1
    }
    if p.ets_ch2_only {
        ch2 |= 0x80; // трасса ETS: бит7 CH2 есть во всех трёх словах цикла
    }
    let low16: u16 = (u16::from(ch2)) | (u16::from(p.ch1_byte) << 8);
    let mut high16: u16 = (u16::from(rate) & 0xFF) | ((u16::from(p.src_bits & 0b11)) << 8);
    if p.ets_high_only {
        high16 |= 1 << spec.bit_ets; // трасса ETS: 4000/6000 без rate|0x80
    }
    if p.free_run {
        high16 |= 1 << spec.bit_lvl_en;
    }
    if p.edge_bit {
        high16 |= 1 << spec.bit_edge;
    }
    if p.strobe {
        high16 |= 1 << spec.bit_strobe;
    }
    if p.ets {
        high16 |= 1 << spec.bit_ets;
    }
    if p.apply {
        high16 |= 1 << spec.bit_apply;
    }
    let mut out = Vec::with_capacity(66);
    for word in [high16, low16] {
        for bit in (0..16).rev() {
            let d = ((word >> bit) & 1) as u8;
            // Пара {0xFE|d, 0xFC|d}: data в бите0, CLK(бит1) падает 1→0;
            // d=1 → FF/FD, d=0 → FE/FC — байт-в-байт из трассы.
            out.push(spec.cw_pair_hi_base | d);
            out.push(spec.cw_pair_lo_base | d);
        }
    }
    out.push(spec.cw_end);
    out.push(spec.cw_idle);
    out.resize(out.len() + spec.cw_trailing_idle, spec.cw_idle);
    out
}

/// Разобрать управляющее слово обратно (для тестов и самодиагностики).
pub fn decode_control_word(spec: &ProtocolSpec, frame: &[u8]) -> Option<(u16, u16)> {
    if frame.len() != 64 + 2 + spec.cw_trailing_idle {
        return None;
    }
    if frame[64] != spec.cw_end || frame[65] != spec.cw_idle {
        return None;
    }
    let mut words = [0u16; 2]; // [high, low] — порядок передачи
    for (wi, word) in words.iter_mut().enumerate() {
        let base = wi * 32;
        for bi in 0..16 {
            let p = base + bi * 2;
            let hi = frame.get(p)? & 1;
            let lo = frame.get(p + 1)? & 1;
            if (frame[p] & !1) != spec.cw_pair_hi_base
                || (frame[p + 1] & !1) != spec.cw_pair_lo_base
            {
                return None;
            }
            if hi != lo {
                return None;
            }
            *word |= (hi as u16) << (15 - bi);
        }
    }
    Some((words[1], words[0])) // вернём (low, high)
}

// ---------------------------------------------------------------- семантика

/// Чистый код FPGA для индекса V/div (DLL-нумерация 0=2V…8=5mV), без
/// маскировки каналов.
pub fn vdiv_code(spec: &ProtocolSpec, _ch: u8, idx: u8) -> u8 {
    spec.vdiv_codes[idx.min(8) as usize]
}

/// Байт канала в управляющем слове: wire-форма (или чистая таблица) плюс
/// маскировка флагами канала: ВКЛЮЧЁН → маска (CH1 `&0x5F`, CH2 `&0x3F`),
/// ВЫКЛЮЧЕН → `|0x10`/`|0x20`. Подтверждено золотым словом 0xA27D4902.
pub fn ch_byte(spec: &ProtocolSpec, ch: u8, idx: u8) -> u8 {
    let idx = idx.min(8) as usize;
    let raw = match ch & 1 {
        0 => spec.vdiv_raw_ch1[idx].unwrap_or(spec.vdiv_codes[idx]),
        _ => spec.vdiv_raw_ch2[idx].unwrap_or(spec.vdiv_codes[idx]),
    };
    if spec.ch_on[(ch & 1) as usize] {
        raw & spec.ch_mask_on[(ch & 1) as usize]
    } else {
        raw & spec.ch_mask_off[(ch & 1) as usize]
    }
}

pub fn time_rate(spec: &ProtocolSpec, idx: u8) -> Result<u8> {
    // 13.12: ETS оживил (трасса 898–905 с): на шине все четыре кнопки ETS
    // дают rate=0x00, отличия — в бите ETS старшего слова и бите 7 байта
    // CH2 (это делает control_word по флагу ets).
    if idx >= crate::config::ETS_FIRST_INDEX {
        return Ok(0x00);
    }
    let code = spec.rate_codes[idx as usize];
    if code == 0xFF {
        // sentinel больше не встречается в таблице (0.1ms = 0x7C, агент-12 13.12);
        // ветка остаётся страховкой для кастомных спецификаций
        return Err(Error::Feature(
            "нет кода развёртки для этого индекса".to_string(),
        ));
    }
    Ok(code)
}

/// Три слова ETS-цикла ровно как трасса 898–905 с: вооружение A000/0CD3
/// (apply+strobe, бита ETS в старшем слове НЕТ, бит7 CH2 есть), затем после
/// чтения 512 байт — 4000/0CD3 (ETS=1, str=0) и 6000/0CD3 (ETS=1, str=1).
pub fn encode_ets_words(
    spec: &ProtocolSpec,
    s: &Settings,
) -> Result<[WireFrame; 3]> {
    let base = CwParams {
        ch1_byte: ch_byte_coupled(spec, 0, s.vdiv1, s.coup1),
        ch2_byte: ch_byte_coupled(spec, 1, s.vdiv2, s.coup2),
        rate: time_rate(spec, s.time)?,
        src_bits: trg_src_bits(spec, s.trgsrc),
        free_run: !s.trgon,
        edge_bit: edge_bit(spec, s.trgedge, s.trgsrc),
        ets: false,
        ets_ch2_only: true,
        ets_high_only: false,
        strobe: true,
        apply: true,
    };
    let arm = control_word(
        spec,
        &CwParams { apply: true, strobe: true, ..base },
    );
    let off = control_word(
        spec,
        &CwParams { apply: false, strobe: false, ets_high_only: true, ..base },
    );
    let on = control_word(
        spec,
        &CwParams { apply: false, strobe: true, ets_high_only: true, ..base },
    );
    Ok([arm, off, on])
}

/// Trigger level register for a source: CH1 and CH2 share one, EXT has its own.
fn level_reg(spec: &ProtocolSpec, src: TrgSource) -> u8 {
    match src {
        TrgSource::Ch1 => spec.trig_level_reg_ch1,
        TrgSource::Ch2 => spec.trig_level_reg_ch2,
        TrgSource::Ext => 1,
    }
}

/// Channel byte with input coupling, as in the vendor program: AC clears the
/// DC bit, GND sets the ground bit and opens the attenuator taps.
pub fn ch_byte_coupled(spec: &ProtocolSpec, ch: u8, idx: u8, c: crate::config::Coupling) -> u8 {
    use crate::config::Coupling::*;
    let b = ch_byte(spec, ch, idx);
    match (ch & 1, c) {
        (_, Dc) => b,
        (0, Ac) => b & 0x5F,
        (_, Ac) => b & 0x3F,
        (0, Gnd) => (b | 0x10) & 0xF8,
        (_, Gnd) => (b | 0x20) & 0xF1,
    }
}

pub fn trg_src_bits(spec: &ProtocolSpec, src: TrgSource) -> u8 {
    match src {
        TrgSource::Ch1 => spec.trg_src_ch1,
        TrgSource::Ch2 => spec.trg_src_ch2,
        TrgSource::Ext => spec.trg_src_ext,
    }
}

/// Байт YPosition: диапозон −128..=127 со смещением центра 0x80.
pub fn ypos_byte(spec: &ProtocolSpec, ypos: i8) -> u8 {
    (spec.ypos_center as i16 + i16::from(ypos)) as u8
}

/// Банковская поправка регистра позиции в зависимости от ступени V/div.
/// Трасса вендора 12.12 (прогоны кнопок В/дел CH1 и CH2): REG7/REG5 при смене
/// В/дел пересчитываются по циклу трёх значений — это не позиция курсора, а
/// калибровочная сумма банка усилителя. Без неё ПЛИС остаётся в банке
/// предыдущей ступени: на 2 В/дел усиление не падает вдвое, экран рисует
/// двойной размах («размах больше и макушки плоские» — разбор 13.12 ночи).
pub const CAL_BANK_CH1: [i16; 9] = [-8, -9, -11, -8, -9, -11, -8, -9, -11];
pub const CAL_BANK_CH2: [i16; 9] = [-8, -6, -3, -8, -6, -3, -8, -6, -3];

/// Байт регистра позиции с банковскалой выбранной ступени V/div.
pub fn ypos_cal_byte(spec: &ProtocolSpec, ypos: i8, vdiv: u8, ch2: bool) -> u8 {
    // ВРЕМЕННАЯ ЛАЗЕЙКА (13.12 вечер): абсолютный байт r7/r5 для ступени 2В
    // (vdiv=0) — поиск истинного банка усилителя, т.к. 2В ведёт себя как 0.5В.
    if vdiv == 0 {
        let var = if ch2 { "PCSU_R5_V0" } else { "PCSU_R7_V0" };
        if let Ok(t) = std::env::var(var) {
            if let Some(v) = u8::from_str_radix(t.trim().trim_start_matches("0x"), 16).ok() {
                return v;
            }
        }
    }
    let bank = if ch2 {
        CAL_BANK_CH2[vdiv.min(8) as usize]
    } else {
        CAL_BANK_CH1[vdiv.min(8) as usize]
    };
    (spec.ypos_center as i16 + i16::from(ypos) + bank).clamp(0, 255) as u8
}

/// Бит фронта b28: по наблюдению ↑→0, ↓→1; при источнике Ch2 ИНВЕРТИРУЕТСЯ
/// (e72d). // TODO(protocol-re): второе наблюдение для подтверждения полярности
pub fn edge_bit(_spec: &ProtocolSpec, edge: TrgEdge, src: TrgSource) -> bool {
    let base = matches!(edge, TrgEdge::Negative);
    if matches!(src, TrgSource::Ext) {
        !base
    } else {
        base
    }
}

fn cw_for(spec: &ProtocolSpec, s: &Settings, apply: bool, strobe: bool) -> WireFrame {
    control_word(
        spec,
        &CwParams {
            ch1_byte: ch_byte_coupled(spec, 0, s.vdiv1, s.coup1),
            ch2_byte: ch_byte_coupled(spec, 1, s.vdiv2, s.coup2),
            rate: time_rate(spec, s.time).unwrap_or(0), // ETS отсекается выше по стеку
            src_bits: trg_src_bits(spec, s.trgsrc),
            free_run: !s.trgon,
            edge_bit: edge_bit(spec, s.trgedge, s.trgsrc),
            // ETS по трассе 898–905 с: legacy-комбо (rate|0x80 + старший бит
            // сразу везде) прибор в ETS не вводил — волна оставалась филлером.
            // Трасса: бит7 CH2 есть во всех словах, старший бит ETS — только
            // в словах без apply (4000/6000), слова apply чистые (A000/0CD3).
            ets: false,
            ets_ch2_only: s.is_ets(),
            ets_high_only: s.is_ets() && !apply, // трасса 898453: A000/ap=1 идёт с ets=0,
                                       // старший бит только на 4000/6000
            strobe,
            apply,
        },
    )
}

/// Выход из ETS (трасса 925750 мс): закрывающая пара 6060→E060 — слова ВСЁ
/// ЕЩЁ несут старший ETS-бит, но rate уже новый. Только после них ПЛИС
/// отпускает гигагерцовую машину и снова рождает 8193-байтовые волны.
/// Без этой пары прибор часами продолжает слать 512-байтовые ETS-волны
/// даже после возврата на 2µs/дел: чётность данных попадает в один канал,
/// филлер 00/FF — в другой, экран ходит «то синус, то прямоугольник»
/// (жалоба владельца 09.12).
pub fn encode_ets_exit(spec: &ProtocolSpec, s: &Settings) -> Result<[WireFrame; 2]> {
    time_rate(spec, s.time)?; // s — НОВЫЕ (не-ETS) настройки
    let mk = |apply: bool| {
        control_word(
            spec,
            &CwParams {
                ch1_byte: ch_byte_coupled(spec, 0, s.vdiv1, s.coup1),
                ch2_byte: ch_byte_coupled(spec, 1, s.vdiv2, s.coup2),
                rate: time_rate(spec, s.time).unwrap_or(0),
                src_bits: trg_src_bits(spec, s.trgsrc),
                free_run: !s.trgon,
                edge_bit: edge_bit(spec, s.trgedge, s.trgsrc),
                ets: false,
                ets_ch2_only: false, // трасса: ch2=53 без 0x80 уже здесь
                ets_high_only: true, // старший ETS-бит — суть закрывающего слова
                strobe: true,
                apply,
            },
        )
    };
    Ok([mk(false), mk(true)])
}

/// Trigger level → DAC of the FPGA's comparator.
///
/// The comparator sits behind the input attenuator, so the level follows the raw
/// ADC count (the height on the screen) and does not depend on V/div. A higher
/// DAC value means a lower voltage. Measured on a PCSU1000: counts 32 / 127 / 223
/// need DAC 137 / 90 / 49 (CH2 within 5 steps). The vendor's own calibration
/// (WinDso.ini [Calibration_1000]) has the same mid value 90 and end stops 47/130.
pub fn trig_dac(s: &Settings) -> u8 {
    if matches!(s.trgsrc, TrgSource::Ext) {
        // vendor calibration: mid level of the external comparator is about 50
        return (50.0 - (f64::from(s.trglevel) - 127.0) * 0.47)
            .round()
            .clamp(0.0, 254.0) as u8;
    }
    let dac = 90.0 - (f64::from(s.trglevel) - 127.0) * 0.46;
    dac.round().clamp(0.0, 254.0) as u8
}

/// Пульс оцифровки: пара CW со strobe=0 / strobe=1. Между ними драйвер держит
/// чтение ID-байта (см. док модуля); Purge/Reset запрещены.
pub fn encode_rearm(spec: &ProtocolSpec, s: &Settings) -> Result<[WireFrame; 2]> {
    time_rate(spec, s.time)?;
    Ok([cw_for(spec, s, true, false), cw_for(spec, s, true, true)])
}

/// Полная последовательность применения настроек — ровно как в родном
/// приложении: reg(level) → reg(7) → reg(5) → CW(apply=0) → CW(apply=1).
pub fn encode_apply_settings(spec: &ProtocolSpec, s: &Settings) -> Result<Vec<WireFrame>> {
    time_rate(spec, s.time)?; // ETS → ошибка
    let lvl_reg = level_reg(spec, s.trgsrc);
    Ok(vec![
        write_register(spec, lvl_reg, trig_dac(s)),
        write_register(spec, spec.ypos_reg_ch1, ypos_byte(spec, s.ypos1)),
        write_register(spec, spec.ypos_reg_ch2, ypos_byte(spec, s.ypos2)),
        cw_for(spec, s, false, false), // rate уже провалидирован выше
        // apply=1 слове вендора стоит И b31(apply), И b29(строб оцифровки):
        // золотая пара панели 0878 → A878. Без строба FPGA перестает
        // оцифровывать после смены настроек (проверено живьём 11.12).
        cw_for(spec, s, true, true),
    ])
}

/// Живое применение: регистры + ОДНО вооружающее слово (apply=1, strobe=1).
/// Промежуточное слово apply=0+strobe=1 (2878) из вендорской пары изгнано:
/// батарея на Windows (11.12 ночь, pcsudbg) дала WEDGE ровно в тех режимах,
/// где 2878 присутствовал (полная пачка и пара без регистров), и ноль
/// зависаний без него; ПЛИС воспринимает его как лишний строб оцифровки.
pub fn encode_apply_live(spec: &ProtocolSpec, s: &Settings) -> Result<Vec<WireFrame>> {
    time_rate(spec, s.time)?; // ETS → ошибка
    let lvl_reg = level_reg(spec, s.trgsrc);
    Ok(vec![
        write_register(spec, lvl_reg, trig_dac(s)),
        // 13.12 вечер (STARTUP.md): вендор пишет r7/r5 С БАНКОСКАЛОЙ декады:
        // 121 + {CH1: 0,−1,−3 | CH2: 0,+2,+5} + ypos − 1. Прежняя константа
        // 0x77/0x80 на всех ступенях — расхождение с трассой до 4 LSB и,
        // возможно, причина чужого банка у аналога. Пишем банковый байт.
        write_register(spec, spec.ypos_reg_ch1, ypos_cal_byte(spec, s.ypos1, s.vdiv1, false)),
        write_register(spec, spec.ypos_reg_ch2, ypos_cal_byte(spec, s.ypos2, s.vdiv2, true)),
        // 13.12 вечер: вендор при КАЖДОМ нажатии пишет ДВА слова —
        // сначала CW(ap=0, str=1) («2Rxx»), затем CW(ap=1, str=1) («ARxx»);
        // трасса 78968 мс: REG0/7/5 → 2878 → A878. Одиночное A-слово
        // недозагружает лестник усиления. Копируем пару дословно.
        cw_for(spec, s, false, true), // ap=0, strobe=1 — подготовительное
        cw_for(spec, s, true, true),  // ap=1, strobe=1 — применяющее
    ])
}

/// Только запись регистра уровня триггера: в залипшем состоянии прибора
/// именно она перезапускает компаратор (голый CW-строб FPGA игнорит).
pub fn encode_trig_level_reg(spec: &ProtocolSpec, s: &Settings) -> Result<WireFrame> {
    time_rate(spec, s.time)?;
    let lvl_reg = level_reg(spec, s.trgsrc);
    Ok(write_register(spec, lvl_reg, trig_dac(s)))
}

/// «Run» = вооружить непрерывный цикл: управляющее слово с apply=1.
pub fn encode_run(spec: &ProtocolSpec, s: &Settings) -> Result<WireFrame> {
    time_rate(spec, s.time)?;
    Ok(cw_for(spec, s, true, false))
}

/// «Single» — то же вооружение; читатель заберёт один кадр.
pub fn encode_single(spec: &ProtocolSpec, s: &Settings) -> Result<WireFrame> {
    encode_run(spec, s)
}

/// «Stop» — управляющее слово с apply=0 (снять вооружение).
/// TODO(protocol-re): подтвердить по разбору точную команду останова.
pub fn encode_stop(spec: &ProtocolSpec, s: &Settings) -> Result<WireFrame> {
    time_rate(spec, s.time)?;
    Ok(cw_for(spec, s, false, false))
}

/// Инициализационный ритуал — эталонная трасса `golden-trace-1212_ok_today`
/// (11.12): `OpenEx(BY_SERIAL "YEL952TL")` → `FT_ResetDevice` →
/// `SetBitMode(0x07,en=1)` → одиночные записи `FF FF FD F7` с `GetBitMode`
/// между ними (после `FD` DONE=0, после `F7` DONE=1; на Linux GBM врёт —
/// чтения только информационные). `FD`/`F7` — импульс PROGRAM линией AD1 и
/// отпускание строба AD2 (FUN_004bbef8/FUN_004bbbb8); в новой модели DONE —
/// не критерий, грузим ВСЕГДА. Бит-бэнг ПОСЛЕ ритуала остаётся включённым —
/// в нём же грузится образ ([`encode_cw_image`], см. ftdi::PcsuUsb::open).
/// Каждый байт — отдельная запись (не bulk!).
pub fn encode_vendor_init(_spec: &ProtocolSpec) -> Vec<WireFrame> {
    [0xFFu8, 0xFF, 0xFD, 0xF7]
        .iter()
        .map(|b| vec![*b])
        .collect()
}

// ------------------------------------------------- эталонные слова вендора (12.12 вечер)
// Дословные байты из золотой трассы холодного запуска (golden-trace-1212.log):
// после загрузки образа ПЛИС поднимает оцифровку ТОЛЬКО полной пачкой
// {рег уровня, рег7, рег5, строб A, строб B}; одиночные CW-стробы свежая ПЛИС
// игнорирует. Кадры при этом идут в порядке [8192 отсчёта][ID], чётные байты —
// CH1. Проверено живьём 12.12: пачка даёт настоящие отсчёты (ptp 240 на входе
// 5 В), наш прежний OFF/ON-цикл — только филлер загрузчика.
pub const GOLDEN_REG_LEVEL: &[u8] = &[0xFD, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFB, 0xFF];
pub const GOLDEN_REG_Y1: &[u8] = &[0xFD, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFB, 0xFF];
pub const GOLDEN_REG_Y2: &[u8] = &[0xFD, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFB, 0xFF];
pub const GOLDEN_REG_ALT3: &[u8] = &[0xFD, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFC, 0xFE, 0xFB, 0xFF];
pub const GOLDEN_REG_ALT4: &[u8] = &[0xFD, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFB, 0xFF];
pub const GOLDEN_REG_ALT5: &[u8] = &[0xFD, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFB, 0xFF];
pub const GOLDEN_STROBE_A: &[u8] = &[0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xF7, 0xFF];
pub const GOLDEN_STROBE_B: &[u8] = &[0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xF7, 0xFF];

/// Эталонный Xilinx-битстрим вендора (ICA-контейнер, 54 977 байт; md5
/// ec291ce2216947c86821224f731ceced), лежит рядом с кодом — драйвер не
/// зависит от внешних файлов.
pub const ST_M_BIT: &[u8] = include_bytes!("../assets/st_m.bit");

/// Размер CONVERTED-образа прошивки в RAM вендора (DAT_005aa41c): ровно
/// 54 910 байт; поток на шину = ×16 = 878 560 байт.
pub const CW_IMAGE_LEN: usize = 54_910;

/// Панель по умолчанию эталонной трассы (WinDso.ini): V/div оба канала 1V
/// (индекс 1), Time/Div 1 ms (индекс 6, rate 0x78 — кадр 62–63 мс).
pub const PANEL_DEFAULT_VDIV: u8 = 1;
pub const PANEL_DEFAULT_TIME: u8 = 6;

/// CONVERTED-образ прошивки из st_m.bit. Формула вскрыта побайтово 11.12 по
/// дампу ОЗУ живого вендора (`pclab/st_m_golden.cw`, md5
/// bdf75f191c8604dcc1be837991921e2e): пропустить 69 байт ICA-контейнера,
/// перевернуть биты в каждом байте, дополнить двумя `0x00` → ровно
/// [`CW_IMAGE_LEN`] байт. Начало: `FF FF FF FF 55 99 AA 66 …` (Xilinx
/// преамбула + команда program). Это НЕ сам файл st_m.bit.
pub fn gen_cw_image() -> Vec<u8> {
    const _: () = assert!(ST_M_BIT.len() == 54_977); // 69 заголовок + 54 908 payload
    let payload = &ST_M_BIT[69..];
    let mut cw = Vec::with_capacity(CW_IMAGE_LEN);
    for b in payload.iter().take(CW_IMAGE_LEN - 2) {
        cw.push(b.reverse_bits());
    }
    cw.extend_from_slice(&[0x00, 0x00]); // паддинг до 54 910 (наблюдено в RAM)
    cw
}

/// Настройки «панель по умолчанию» эталонной трассы: группа конфигурации
/// 11.12 писала reg0=0x00 (уровень Ch1), reg7=0x77, reg5=0x7A — это
/// калибровочные Y-позиции/уровень машины-эталона; триггер Ch1 по уровню,
/// фронт ↑, обе кнопки DC.
pub fn build_settings(vdiv: u8, time_idx: u8, trg_src: TrgSource) -> Settings {
    Settings {
        vdiv1: vdiv,
        vdiv2: vdiv,
        time: time_idx,
        ypos1: -9, // reg7 = 0x77 из трассы
        ypos2: -6, // reg5 = 0x7A из трассы
        coup1: Coupling::Dc,
        coup2: Coupling::Dc,
        // 13.12 вечер: золотое слово запуска A878 имеет b27=1 — панель
        // стартует с ВЫКЛЮЧЕННЫМ триггером (b27 = свободный ход). Прежний
        // trgon:true противоречил собственному золотому слову.
        trgon: false,
        trgsrc: trg_src,
        trgedge: TrgEdge::Positive,
        trglevel: 0, // экранное дно; в DAC пересчитывается trig_dac()
    }
}

/// Кодировщик прошивки FPGA (FUN_004bbd68, точный): данные LSB-first, бит=1 →
/// пара `FE FF`, бит=0 → пара `FA FB`; линия данных AD2 (бит2), тактовая AD0
/// (бит0). Байт CONVERTED-образа → 16 байт шины; всего 54 910×16 = 878 560 =
/// чанки трассы 26×32768 + 26592. Кормить [`gen_cw_image`]/st_m_golden.cw,
/// НЕ сырой st_m.bit (бывший `encode_firmware_bitstream`: тот же код, input
/// переосмыслен).
pub fn encode_cw_image(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() * 16);
    for byte in data {
        for bit in 0..8 {
            // LSB first
            if (byte >> bit) & 1 == 1 {
                out.extend_from_slice(&[0xFE, 0xFF]);
            } else {
                out.extend_from_slice(&[0xFA, 0xFB]);
            }
        }
    }
    out
}

// ---------------------------------------------------------------- дамп захвата

/// Разбор пакета захвата: читаем РОВНО 8192 байта; `[0]` — ID пакета (мусор),
/// остальные инвертируем (`~x`) и раскладываем de-interleave:
/// `ch1[k]=b[2k]`, `ch2[k]=b[2k+1]`, k=0..4095.
///
/// Заголовка sample-rate в потоке НЕТ — fs/масштаб вычисляет драйвер
/// (ПРОВЕРЕНО ЖИВЬЁМ: поток при 1 мс/дел = 821 КиБ/с = 4096/(10·t_div)).
///
/// Рассинхрон (финальная модель): при правильной загрузке образа пары `31 60`
/// в потоке НЕТ вообще — это был заполнитель PROM-загрузчика. Пара в НАЧАЛЕ окна =
/// сдвиг окна: кадр отбрасываем целиком (возвращаем `None`), драйвер делает
/// полный дренаж и переввооружение. Выкидывать два байта из середины нельзя —
/// развалится де-interleave каналов.
///
/// TODO(protocol-re): метрологический блок 144 байта идёт БЕЗ инверсии и с
/// ОБРАТНЫМ порядком каналов (CH2 = чётные); ETS-поток: ID+512, пропуск 5
/// байт, пары ~x. Оба формата — не здесь (захват real-time).
/// TODO(protocol-re): после отброса ID остаётся 8191 байт — последний отсчёт
/// Разбор кадра ЭТАЛОННОЙ дорожки (пачка вендора): окно = РОВНО 8192 отсчёта,
// ID идёт ПОСЛЕ данных отдельным чтением; чётные байты окна — CH1, нечётные —
/// CH2 (замер 12.12 вечер: на входе 5 В сигнал лёг ровно на чётные). Инверсия
/// и вырезание пар `31 60` — как в [`decode_capture`].
pub fn decode_capture_golden(buf: &[u8]) -> Option<(Vec<u8>, Vec<u8>)> {
    if buf.len() < 8192 {
        return None;
    }
    // байт [0] — ID пакета (замер 12.12 вечер: он выпадает из плавной
    // последовательности отсчётов, как в старой трассе `00 86 88…`), данные —
    // с [1]; чётные байты данных = CH1.
    let payload = &buf[1..8192];
    if payload.starts_with(&[crate::stream::STATUS_MARKER, crate::stream::STATUS_IDLE]) {
        return None;
    }
    const STRIP_MIN: usize = 8;
    let pairs = payload
        .windows(2)
        .filter(|w| w[0] == crate::stream::STATUS_MARKER && w[1] == crate::stream::STATUS_IDLE)
        .count();
    let clean: Vec<u8> = if pairs >= STRIP_MIN {
        let mut out = Vec::with_capacity(payload.len());
        let mut i = 0usize;
        while i < payload.len() {
            if i + 1 < payload.len()
                && payload[i] == crate::stream::STATUS_MARKER
                && payload[i + 1] == crate::stream::STATUS_IDLE
            {
                i += 2;
                continue;
            }
            out.push(payload[i]);
            i += 1;
        }
        if i < payload.len() {
            out.push(payload[payload.len() - 1]);
        }
        out
    } else {
        payload.to_vec()
    };
    // структурная честность окна: настоящая волна почти целиком из отсчётов,
    // служебных пар в ней единицы процентов. Если после зачистки осталось
    // меньше ~75% — это поклёв филлера 31 60, а не волна (замер 13.12:
    // хвостовое окно ловило чистый филлер и рисовало мусорный кадр)
    if clean.len() < payload.len() * 3 / 4 {
        return None;
    }
    let n = clean.len();
    let half = n.div_ceil(2);
    let mut ch1 = Vec::with_capacity(half);
    let mut ch2 = Vec::with_capacity(n / 2);
    // данные начинаются с [1], и CH1 сидит на ЧЁТНЫХ байтах самого окна
    // (нечётные смещения после пропуска ID) — ровно так, как сигнал лёг на
    // живом приборе 12.12 вечер.
    for (i, &b) in clean.iter().enumerate() {
        let v = !b;
        if i % 2 == 1 {
            ch1.push(v);
        } else {
            ch2.push(v);
        }
    }
    let need = crate::frame::SAMPLES_PER_CHANNEL;
    ch1.resize(need, *ch1.last().unwrap_or(&0x80));
    ch2.resize(need, *ch2.last().unwrap_or(&0x80));
    despike_head(&mut ch1);
    despike_head(&mut ch2);
    Some((ch1, ch2))
}

/// Волна ETS (трасса 898–905 с: `Read(0x200)`, порог очереди `qs ≥ 0x200`).
/// Живой замер 13.12: волна 512 байт несёт ОДИН канал — настоящие отсчёты
/// сидят на одной чётности байтов (на другой — филлер FF/00), поэтому канал
/// определяется по разбросу чётностей, а отсчёты — из байтов рабочей чётности
/// с инверсией, как во полном окне. Волны в потоке чередуются CH1/CH2.
pub fn decode_ets_wave(buf: &[u8]) -> Option<(Vec<u8>, u8)> {
    if buf.len() < 512 {
        return None;
    }
    // ВАЖНО (13.12): каждая ETS-волна честно начинается со служебной пары
    // `31 60` — это заголовок, а не филлер; прежний отказ по starts_with
    // браковал 100% настоящих волн. Чистый филлер отсеется ниже: у него
    // обе чётности плоские.
    let _ = (crate::stream::STATUS_MARKER, crate::stream::STATUS_IDLE);
    // Живой разбор 13.12: волна начинается с заголовка `31 60`, дальше 255
    // отсчётов одного канала идут по одной чётности байтов (шаг 2), вторая
    // чётность — филлер (FF или 00). Отсчёт ETS плавный (эквивалентная
    // выборка!), поэтому разброс считаем суммой соседних разностей: у
    // живых данных он сотни, у филлера — ноль.
    // Разбор 13.12 (отладочные дампы волн): рабочие отсчёты идут по одной
    // чётности и плавно перебирают ДЕСЯТКИ разных значений, вторая чётность —
    // филлер из 1-3 констант (00/FF). Сумма разностей путала плавную лесенку
    // с единственном скачком 00→FF у филлера, поэтому выбираем чётность по
    // числу РАЗЛИЧНЫХ байтов: у живой волны их сотни, у филлера — единицы.
    let uniq = |parity: usize| -> usize {
        let mut seen = [false; 256];
        let mut n = 0usize;
        for (i, &b) in buf[2..512].iter().enumerate() {
            if (i + 2) % 2 == parity && !seen[usize::from(b)] {
                seen[usize::from(b)] = true;
                n += 1;
            }
        }
        n
    };
    let ue = uniq(0);
    let uo = uniq(1);
    let best = ue.max(uo);
    let worst = ue.min(uo);
    if best < 32 || worst * 4 >= best {
        return None;
    }
    let parity = if ue >= uo { 0usize } else { 1usize };
    let samples: Vec<u8> = buf[2..512]
        .iter()
        .enumerate()
        .filter(|(i, _)| (i + 2) % 2 == parity)
        .map(|(_, &b)| !b)
        .collect();
    Some((samples, parity as u8))
}

/// Первый отсчёт кадра — мусор шины: замер 12.12 ночь (100 кГц, 2 us/дел)
/// ch1[0]=255 при ch1[1]=20, ch2[0]=206 при ch2[1]=14 — «первые точки висят
/// далеко от сигнала и от них тянется линия» (владелец). Правило владельца:
/// первая точка там, где первый настоящий отсчёт. Мусор меняем на второй
/// отсчёт (длину не трогаем — геометрия кадра священна), но только если
/// первый байт рассогласован и со вторым, и с третьим: синус с самым
/// крутым фронтом за один отсчёт >25 counts на наших развёртках не прыгает.
fn despike_head(ch: &mut [u8]) {
    if ch.len() < 4 {
        return;
    }
    let d = |a: u8, b: u8| (a as i16 - b as i16).abs();
    if d(ch[0], ch[1]) > 25 && d(ch[0], ch[2]) > 25 {
        ch[0] = ch[1];
    }
}

/// CH2 дополняется нулём; эталонная трасса уточнит хвост пакета.
pub fn decode_capture(buf: &[u8]) -> Option<(Vec<u8>, Vec<u8>)> {
    if buf.len() < 8192 {
        return None;
    }
    let mut payload = &buf[1..8192]; // [0] = ID пакета, отбрасываем
    // Пара `31 60` иногда переезжает через границу окна: `31` ушёл в хвост
    // прошлого чтения, `60` лежит первым байтом этого. Значит байт [0] — не
    // ID, а начало пары: сдвигаем окно, иначе 0x60 становится мусорным
    // первым отсчётом канала (замер 12.12: именно он рисовал «полосу» слева).
    if buf[0] == crate::stream::STATUS_MARKER
        && payload.first() == Some(&crate::stream::STATUS_IDLE)
    {
        payload = &payload[1..];
    }
    // Пара в НАЧАЛЕ окна = рассинхрон/сдвиг: кадр отбрасываем целиком (None).
    if payload.starts_with(&[crate::stream::STATUS_MARKER, crate::stream::STATUS_IDLE]) {
        return None;
    }
    // Замер 12.12 (прямой дамп шины pyusb): пока прибор вооружён, но строб
    // приходит раньше конца прошлой отдачи, FPGA вставляет статусную пару
    // `31 60` КАЖДЫЕ 64 байта окна — пауза вместо недоставленного отсчёта.
    // Наlibusb-канале это давало «гребёнку» пиков каждые 32 отсчёта, которых
    // нет на сигнале. Пары в кадре много (>8) — это явная вставка, вырезаем
    // все; единичная пара (≤2) вероятнее всего совпадение данных — не трогаем,
    // чтобы не есть отсчёты у честного сигнала. Кадр после вырезки короче
    // штатных 8191 байт: недостающие отсчёты дополняем последним значением.
    const STRIP_MIN: usize = 8;
    let pairs = payload
        .windows(2)
        .filter(|w| w[0] == crate::stream::STATUS_MARKER && w[1] == crate::stream::STATUS_IDLE)
        .count();
    let clean: Vec<u8> = if pairs >= STRIP_MIN {
        let mut out = Vec::with_capacity(payload.len());
        let mut i = 0usize;
        while i < payload.len() {
            if i + 1 < payload.len()
                && payload[i] == crate::stream::STATUS_MARKER
                && payload[i + 1] == crate::stream::STATUS_IDLE
            {
                i += 2;
                continue;
            }
            out.push(payload[i]);
            i += 1;
        }
        out
    } else {
        payload.to_vec()
    };
    // Честная длина: сколько байт окна — столько отсчётов, ничего не
    // дописываем. Нечётный хвостовой байт относится к CH1 (так устроена
    // пересборка: CH1 берёт чётные позиции окна).
    let mut ch1 = Vec::with_capacity(clean.len() / 2 + 1);
    let mut ch2 = Vec::with_capacity(clean.len() / 2);
    for pair in clean.chunks_exact(2) {
        ch1.push(!pair[0]);
        ch2.push(!pair[1]);
    }
    if clean.len() & 1 == 1 {
        ch1.push(!clean[clean.len() - 1]);
    }
    // Первый байт окна — служебный выравнивающий ноль: во всех кадрах он
    // 0x00, а инвертированный даёт фантомный отсчёт 255 у CH1 (замер 12.12,
    // 12 кадров подряд). Заменяем его вторым отсчётом — артефакт исчезает,
    // ничего настоящего не теряется.
    if ch1.len() >= 2 && clean[0] == 0x00 {
        ch1[0] = ch1[1];
    }
    despike_head(&mut ch1);
    despike_head(&mut ch2);
    Some((ch1, ch2))
}

/// Ищет сырую статусную пару `31 60` в потоке (признак рассинхрона окна).
pub fn has_status_pair(payload: &[u8]) -> bool {
    payload
        .windows(2)
        .any(|w| w[0] == crate::stream::STATUS_MARKER && w[1] == crate::stream::STATUS_IDLE)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn despike_head_replaces_bus_junk_first_sample() {
        let mut ch = vec![255u8, 20, 20, 20, 21, 22];
        despike_head(&mut ch);
        assert_eq!(ch[0], 20);
        // крутой, но настоящий старт (255→230→205…) не трогаем:
        let mut ok = vec![255u8, 230, 205, 200, 196];
        despike_head(&mut ok);
        assert_eq!(ok[0], 255);
    }

    fn spec() -> ProtocolSpec {
        ProtocolSpec::default()
    }

    #[test]
    fn register_frame_golden() {
        // write_register(reg=7, data=0x80): word = 0x780
        let f = write_register(&spec(), 7, 0x80);
        assert_eq!(f.len(), 25); // трасса 11.12: FT_Write n=25, хвоста нет
        assert_eq!(f[0], 0xFD);
        assert_eq!(f[23], 0xFB);
        assert_eq!(&f[24..25], &[0xFF]);
        // MSB-first: биты 10..0 слова 0b111_1000_0000
        let bits: Vec<u8> = (0..11).rev().map(|b| (0x780u16 >> b) as u8 & 1).collect();
        for (i, d) in bits.iter().enumerate() {
            assert_eq!(f[1 + i * 2], 0xFC | d);
            assert_eq!(f[2 + i * 2], 0xFE | d);
        }
    }

    /// RUN-слова нашей сборки для панели 50µs/div, CH1 50mV, CH2 20mV,
    /// Trig Off, Src=Ext. 13.12 вечер: маска CH1 &0x5F снята — включённый
    /// канал уходит wire-формой ЦЕЛИКОМ (вендор на панели слал 2C58/6C…
    /// целиком); байты 49/02 золотого слова A27D4902 — это чужая сессия
    /// с ВЫКЛЮЧЕННЫМИ каналами (офф = сброс b5: 69→49), сверять с ними
    /// включённое слово больше нельзя.
    #[test]
    fn golden_vendor_run_words() {
        let sp = spec();
        let s = Settings {
            vdiv1: 5, // 50mV → wire 0x69, в выкл. виде 0x49
            vdiv2: 6, // 20mV → wire 0x42, в выкл. виде 0x02
            time: 10, // 50µs → rate 0x7D (лестница 13.12: 7C это 0.1ms!)
            trgsrc: TrgSource::Ch2, // src=2 on the wire is CH2
            trgon: true,            // b27=0: та сессия была С ВКЛЮЧЁННЫМ
                                    // триггером — сегодня (13.12 вечер) живьём
                                    // видно, что b27=1 ставится только при Off;
                                    // старая метка «Trig Off» была ошибочной
            trgedge: TrgEdge::Positive,
            ..Default::default()
        };
        let [f0, f1] = encode_rearm(&sp, &s).unwrap();
        assert_eq!(f0.len(), 66); // трасса 11.12: FT_Write n=66
        assert_eq!(f1.len(), 66);
        let (low0, high0) = decode_control_word(&sp, &f0).unwrap();
        let (low1, high1) = decode_control_word(&sp, &f1).unwrap();
        // включённые каналы: CH1 0x69, CH2 0x42 целиком; rate 50µs=0x7D
        assert_eq!((high1, low1), (0xA27D, 0x6942), "CW со strobe=1");
        assert_eq!((high0, low0), (0x827D, 0x6942), "CW со strobe=0");
        // пары байтов старшего слова — буквально из трассы: d=1 → FF/FD,
        // d=0 → FE/FC; бит15 (apply)=1 в обоих словах, бит14 (ETS)=0
        assert_eq!(&f1[0..2], &[0xFF, 0xFD]); // b31 apply=1
        assert_eq!(&f1[2..4], &[0xFE, 0xFC]); // b30 ETS=0
    }

    /// ЖИВОЕ золото 13.12 вечер (трасса на бегущем вендоре pid 16196, панель
    /// 2µs/div, CH1 2V, CH2 1V, Src=Ch1, фронт ▼): клик Off → RUN-цикл
    /// B800/9800 (b27=1 — свободный ход), клик On → B000/9000 (b27=0 — ПЛИС
    /// слушает компаратор; при уровне выше верха волны шина молчит, экран
    /// «Waiting for trigger»). Два перехода подряд, всё остальное неизменно.
    #[test]
    fn live_golden_trig_on_off_run_words() {
        let sp = spec();
        let s = Settings {
            vdiv1: 0, // 2V → wire 0x24
            vdiv2: 1, // 1V → wire 0x58
            time: 14, // 2µs → rate 0x00
            trgsrc: TrgSource::Ch1,
            trgedge: TrgEdge::Negative,
            ..Default::default()
        };
        let off = Settings { trgon: false, ..s.clone() };
        let on = Settings { trgon: true, ..s.clone() };
        let [f0, f1] = encode_rearm(&sp, &off).unwrap();
        let (low0, high0) = decode_control_word(&sp, &f0).unwrap();
        let (low1, high1) = decode_control_word(&sp, &f1).unwrap();
        assert_eq!((high0, low0), (0x9800, 0x2458), "Off, strobe=0");
        assert_eq!((high1, low1), (0xB800, 0x2458), "Off, strobe=1");
        let [g0, g1] = encode_rearm(&sp, &on).unwrap();
        let (low0, high0) = decode_control_word(&sp, &g0).unwrap();
        let (low1, high1) = decode_control_word(&sp, &g1).unwrap();
        assert_eq!((high0, low0), (0x9000, 0x2458), "On, strobe=0");
        assert_eq!((high1, low1), (0xB000, 0x2458), "On, strobe=1");
    }

    #[test]
    fn trig_dac_follows_the_screen_not_the_volts() {
        let dac = |lvl: u8, vd: u8, src| {
            trig_dac(&Settings {
                trglevel: lvl,
                vdiv1: vd,
                vdiv2: vd,
                trgsrc: src,
                ..Settings::default()
            })
        };
        for vd in 0..9 {
            for src in [TrgSource::Ch1, TrgSource::Ch2] {
                assert_eq!(dac(127, vd, src), 90);
                assert_eq!(dac(32, vd, src), 134); // lower level, higher DAC
                assert_eq!(dac(223, vd, src), 46);
            }
        }
    }

    #[test]
    fn ch_byte_masks_and_off_flags() {
        let sp = spec();
        // 13.12 вечер: включённый канал = wire-форма ЦЕЛИКОМ, без всяких
        // &0x5F (вендор на панели: 2C58, 2458, 6C… целиком во всех CW).
        assert_eq!(ch_byte(&sp, 0, 5), 0x69);
        assert_eq!(ch_byte(&sp, 1, 6), 0x42);
        // выключенный: сброс b5 (прогон On/Off 12.12 + трасса 111672 мс:
        // 2C→0C, 6A→4A)
        let mut off = sp.clone();
        off.ch_on = [false, false];
        assert_eq!(ch_byte(&off, 0, 5), 0x69 & 0xDF); // 0x49
        assert_eq!(ch_byte(&off, 1, 6), 0x42 & 0xDF); // 0x02
        // CH2 В/дел прогон 12.12 (подтвердил таблицу из кода 1:1)
        assert_eq!(ch_byte(&sp, 1, 0), 0x48); // 2V
        assert_eq!(ch_byte(&sp, 1, 8), 0x53); // 5mV
        assert_eq!(ch_byte(&sp, 0, 0), 0x24); // CH1 2V — wire целиком
    }

    #[test]
    fn control_word_golden_1v_1ms_ch1() {
        // 1V/div (0x1B), 1ms (rate 0x78), CH1 (src=0), уровень вкл, apply=1
        let f = control_word(
            &spec(),
            &CwParams {
                ch1_byte: 0x1B,
                ch2_byte: 0x1B,
                rate: 0x78,
                src_bits: 0,
                free_run: true,
                edge_bit: false,
                ets: false,
            ets_ch2_only: false,
            ets_high_only: false,
                strobe: false,
                apply: true,
            },
        );
        assert_eq!(f.len(), 66);
        assert_eq!(f[64], 0xF7);
        assert_eq!(f[65], 0xFF);
        let (low, high) = decode_control_word(&spec(), &f).expect("разбор собственного кадра");
        assert_eq!(low, 0x1B1B);
        assert_eq!(high, 0x78 | (1 << 11) | (1 << 15)); // rate|lvl|apply
        assert_eq!(&f[32..34], &[0xFE, 0xFC]); // MSB(low16)=0 → FE/FC
    }

    #[test]
    fn ets_flag_sets_b30_and_or_0x80() {
        let f = control_word(
            &spec(),
            &CwParams {
                ch1_byte: 0x01,
                ch2_byte: 0x01,
                rate: 0x00,
                src_bits: 2,
                free_run: false,
                edge_bit: false,
                ets: true,
            ets_ch2_only: false,
            ets_high_only: false,
                strobe: true,
                apply: true,
            },
        );
        let (low, high) = decode_control_word(&spec(), &f).unwrap();
        assert_eq!(high >> 14 & 1, 1); // b30 ETS
        assert_eq!(high & 0xFF, 0x80); // код развёртки |= 0x80
        assert_eq!(low & 0xFF, 0x81); // CH2 |= 0x80
    }

    #[test]
    fn edge_bit_inverts_for_ext_source() {
        assert!(!edge_bit(&spec(), TrgEdge::Positive, TrgSource::Ch2)); // measured
        assert!(edge_bit(&spec(), TrgEdge::Negative, TrgSource::Ch2)); // measured
        assert!(edge_bit(&spec(), TrgEdge::Positive, TrgSource::Ext)); // vendor program
        assert!(!edge_bit(&spec(), TrgEdge::Negative, TrgSource::Ext));
    }

    #[test]
    fn apply_settings_sequence_order() {
        let s = Settings::default(); // trglevel 127, src Ext → reg0; ypos 0 → 0x80
        let frames = encode_apply_settings(&spec(), &s).unwrap();
        assert_eq!(frames.len(), 5);
        assert!(frames.iter().all(|f| f.len() == 25 || f.len() == 66));
        assert_eq!(frames[0].len(), 25); // reg(level)
        assert_eq!(frames[0][0], 0xFD);
        // reg(7,pos1), reg(5,pos2)
        let reg_of = |f: &[u8]| (f[1] & 1) << 2 | (f[3] & 1) << 1 | (f[5] & 1);
        assert_eq!(reg_of(&frames[1]), 7);
        assert_eq!(reg_of(&frames[2]), 5);
        // два CW: apply=0 затем apply=1
        let (_, h0) = decode_control_word(&spec(), &frames[3]).unwrap();
        let (_, h1) = decode_control_word(&spec(), &frames[4]).unwrap();
        assert_eq!(h0 >> 15, 0);
        assert_eq!(h1 >> 15, 1);
        // золотая пара вендора 0878→A878: во втором слове И apply, И строб b13(b29)
        assert_eq!((h0 >> 13) & 1, 0);
        assert_eq!((h1 >> 13) & 1, 1, "apply=1 слово обязано нести строб оцифровки");
    }

    #[test]
    fn ets_indices_accepted_as_rate_zero() {
        // 13.12: ETS оживил — все четыре кнопки дают rate=0x00 (трасса 898 с)
        let s = Settings {
            time: 16,
            ..Default::default()
        };
        assert!(encode_apply_settings(&spec(), &s).is_ok());
        assert_eq!(time_rate(&spec(), 16).unwrap(), 0x00);
        assert!(time_rate(&spec(), 14).is_ok());
    }

    #[test]
    fn vdiv_table_exact_order() {
        let sp = spec();
        assert_eq!(
            sp.vdiv_codes,
            [0x01, 0x1B, 0x0B, 0x1D, 0x0D, 0x1E, 0x0E, 0x16, 0x06]
        );
        assert_eq!(vdiv_code(&sp, 0, 0), 0x01); // 2V
        assert_eq!(vdiv_code(&sp, 1, 8), 0x06); // 5mV
    }

    #[test]
    fn rate_ladder_live_confirmed() {
        let sp = spec();
        // лестница 13.12 (разбор switch(e722) + метки mem.bin + полный
        // раскод 18 807 CW-кадров fp9256b.log): хвост был сдвинут на шаг.
        assert_eq!(time_rate(&sp, 9).unwrap(), 0x7C); // 0.1ms — живая кнопка!
        assert_eq!(time_rate(&sp, 10).unwrap(), 0x7D); // 50µs
        assert_eq!(time_rate(&sp, 11).unwrap(), 0x7E); // 20µs
        assert_eq!(time_rate(&sp, 12).unwrap(), 0x40); // 10µs
        assert_eq!(time_rate(&sp, 13).unwrap(), 0x20); // 5µs
        assert_eq!(time_rate(&sp, 14).unwrap(), 0x00); // 2µs = 50 MS/s
        // хендлеры кнопок WinDso (FUN_004a92d0/004a93a4/004a947c → FUN_004b1764):
        assert_eq!(time_rate(&sp, 1).unwrap(), 0x61); // 50ms
        assert_eq!(time_rate(&sp, 2).unwrap(), 0x62); // 20ms
        assert_eq!(time_rate(&sp, 3).unwrap(), 0x70); // 10ms
    }

    #[test]
    fn trg_source_bit_mapping() {
        let sp = spec();
        assert_eq!(trg_src_bits(&sp, TrgSource::Ch1), 0);
        assert_eq!(trg_src_bits(&sp, TrgSource::Ch2), 2);
        assert_eq!(trg_src_bits(&sp, TrgSource::Ext), 1);
    }

    #[test]
    fn ypos_centered_at_0x80() {
        let sp = spec();
        assert_eq!(ypos_byte(&sp, 0), 0x80);
        // байты ровно как в трассе (STARTUP.md): CH1 2В=0x78, 1В=0x77, 500м=0x75
        assert_eq!(ypos_cal_byte(&sp, 0, 0, false), 0x78);
        assert_eq!(ypos_cal_byte(&sp, 0, 1, false), 0x77);
        assert_eq!(ypos_cal_byte(&sp, 0, 2, false), 0x75);
        // CH2: 2В=0x78, 1В=0x7A (121+2−1), 500м=0x7D (+5)
        assert_eq!(ypos_cal_byte(&sp, 0, 0, true), 0x78);
        assert_eq!(ypos_cal_byte(&sp, 0, 1, true), 0x7A);
        assert_eq!(ypos_cal_byte(&sp, 0, 2, true), 0x7D);
        assert_eq!(ypos_byte(&sp, 127), 0xFF);
        assert_eq!(ypos_byte(&sp, -128), 0x00);
    }

    #[test]
    fn rearm_frames_toggle_strobe() {
        let [f0, f1] = encode_rearm(&spec(), &Settings::default()).unwrap();
        let (_, h0) = decode_control_word(&spec(), &f0).unwrap();
        let (_, h1) = decode_control_word(&spec(), &f1).unwrap();
        assert_eq!(h0 >> 13 & 1, 0); // CW(strobe=0) — пауза/ID-байт
        assert_eq!(h1 >> 13 & 1, 1); // CW(strobe=1) — идёт кадр
        assert_eq!(h1 >> 15, 1); // apply=1 на обеих фазах
    }

    #[test]
    fn vendor_init_ritual_exact_bytes() {
        // эталонная трасса 11.12: однобайтовые FF FF FD F7 в одной BB-сессии
        // (DONE-проверки между ними — GetBitMode, не записи; после FD DONE=0,
        // после F7 DONE=1)
        let frames = encode_vendor_init(&spec());
        assert_eq!(frames, vec![vec![0xFFu8], vec![0xFF], vec![0xFD], vec![0xF7]]);
        assert!(frames.iter().all(|f| f.len() == 1));
    }

    #[test]
    fn cw_image_lsb_first_pairs() {
        // FUN_004bbd68: LSB-first; бит=1 → FE FF, бит=0 → FA FB
        assert_eq!(
            encode_cw_image(&[0b0000_0001]),
            vec![
                0xFE, 0xFF, // бит0=1
                0xFA, 0xFB, 0xFA, 0xFB, 0xFA, 0xFB, 0xFA, 0xFB, 0xFA, 0xFB, 0xFA, 0xFB, 0xFA,
                0xFB, // биты1..7=0
            ]
        );
        let enc = encode_cw_image(&[0x80]);
        for i in 0..7 {
            assert_eq!(&enc[i * 2..i * 2 + 2], &[0xFA, 0xFB]); // биты0..6=0
        }
        assert_eq!(&enc[14..16], &[0xFE, 0xFF]); // бит7=1
    }

    #[test]
    fn cw_image_expands_16_bytes_per_byte() {
        assert_eq!(encode_cw_image(&[0u8; 100]).len(), 1600);
    }

    #[test]
    fn status_pair_is_normal_stream_content() {
        // `31 60` ВНУТРИ окна кадр не отбраковывает (вендор декодирует вслепую);
        // после правильной загрузки пар в потоке нет вовсе, а в НАЧАЛЕ — это
        // рассинхрон (см. leading_status_pair_is_desync_now).
        let mut good = vec![0x5Au8];
        for k in 0..4095u32 {
            good.push(k as u8);
            good.push((k as u8) ^ 0x10);
        }
        good.resize(8192, 0xFF); // ff-филлер в хвосте окна легален как данные
        assert!(decode_capture(&good).is_some());

        let mut bad = good.clone();
        let at = 4000;
        bad[1 + at] = 0x31;
        bad[1 + at + 1] = 0x60;
        assert!(decode_capture(&bad).is_some(), "31 60 внутри — нормальный кадр");
        assert!(has_status_pair(&bad[1..]));
    }

    #[test]
    fn capture_decode_inverts_and_deinterleaves() {
        let mut buf = vec![0x5Au8];
        for k in 0..4095u32 {
            buf.push(k as u8); // сырой chA (декодер сам инвертирует)
            buf.push((k as u8) ^ 0x10); // сырой chB
        }
        buf.resize(8192, 0x00);
        let (ch1, ch2) = decode_capture(&buf).unwrap();
        // нечётное окно: лишний байт достаётся CH1, хвостовых фантомов нет
        assert_eq!(ch1.len(), 4096);
        assert_eq!(ch2.len(), 4095);
        // первый байт окна — выравнивающий ноль, отсчёт 0 заменяется вторым
        assert_eq!(ch1[0], ch1[1]);
        assert_eq!(ch1[100], !(100u8));
        assert_eq!(ch2[100], !((100u8) ^ 0x10));
        // последнего полного отсчёта CH2 нет — массив ровно из реальных пар
        assert_eq!(ch2.len(), 4095);
    }

    #[test]
    fn periodic_status_pairs_are_stripped() {
        // кадр с вставкой `31 60` каждые 64 байта (наблюдение 12.12, дамп
        // шины pyusb при стробах раньше конца прошлой отдачи)
        let mut buf = vec![0x5Au8];
        for blk in 0..127u32 {
            for j in 0..62u32 {
                let v = if blk == 3 && j == 10 { 7 } else { 100 };
                buf.push(v as u8);
                buf.push(v as u8);
            }
            buf.push(0x31);
            buf.push(0x60);
        }
        while buf.len() < 8192 {
            buf.push(100);
        }
        let (ch1, _ch2) = decode_capture(&buf).unwrap();
        assert_eq!(ch1[0], !100u8);
        // ни одного отсчёта от пары (!0x31=206) не осталось
        assert!(!ch1.contains(&!0x31u8));
        assert!(!ch1.contains(&!0x60u8));
        // единственный реальный отсчёт-выброс сохранён
        assert_eq!(ch1.iter().filter(|&&v| v == !7u8).count(), 1);
    }

    #[test]
    fn run_stop_single_frames() {
        let s = Settings::default();
        let r = encode_run(&spec(), &s).unwrap();
        let st = encode_stop(&spec(), &s).unwrap();
        assert_eq!(r.len(), 66);
        assert_eq!(st.len(), 66);
        let (_, hr) = decode_control_word(&spec(), &r).unwrap();
        let (_, hs) = decode_control_word(&spec(), &st).unwrap();
        assert_eq!(hr >> 15, 1);
        assert_eq!(hs >> 15, 0);
    }

    // ---------------- новая модель 11.12: прошивка и дефолтная панель ----

    /// Компактный MD5 для самопроверки эталона (тесты не тянут внешних crates).
    /// Каноническая форма FF/GG/HH/II; сверена с RFC 1321 векторами в тесте.
    fn md5_hex(data: &[u8]) -> String {
        const K: [u32; 64] = [
            0xd76a_a478, 0xe8c7_b756, 0x2420_70db, 0xc1bd_ceee, 0xf57c_0faf, 0x4787_c62a,
            0xa830_4613, 0xfd46_9501, 0x6980_98d8, 0x8b44_f7af, 0xffff_5bb1, 0x895c_d7be,
            0x6b90_1122, 0xfd98_7193, 0xa679_438e, 0x49b4_0821, 0xf61e_2562, 0xc040_b340,
            0x265e_5a51, 0xe9b6_c7aa, 0xd62f_105d, 0x0244_1453, 0xd8a1_e681, 0xe7d3_fbc8,
            0x21e1_cde6, 0xc337_07d6, 0xf4d5_0d87, 0x455a_14ed, 0xa9e3_e905, 0xfcef_a3f8,
            0x676f_02d9, 0x8d2a_4c8a, 0xfffa_3942, 0x8771_f681, 0x6d9d_6122, 0xfde5_380c,
            0xa4be_ea44, 0x4bde_cfa9, 0xf6bb_4b60, 0xbebf_bc70, 0x289b_7ec6, 0xeaa1_27fa,
            0xd4ef_3085, 0x0488_1d05, 0xd9d4_d039, 0xe6db_99e5, 0x1fa2_7cf8, 0xc4ac_5665,
            0xf429_2244, 0x432a_ff97, 0xab94_23a7, 0xfc93_a039, 0x655b_59c3, 0x8f0c_cc92,
            0xffef_f47d, 0x8584_5dd1, 0x6fa8_7e4f, 0xfe2c_e6e0, 0xa301_4314, 0x4e08_11a1,
            0xf753_7e82, 0xbd3a_f235, 0x2ad7_d2bb, 0xeb86_d391,
        ];
        const ORD: [[usize; 16]; 4] = [
            [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15],
            [1, 6, 11, 0, 5, 10, 15, 4, 9, 14, 3, 8, 13, 2, 7, 12],
            [5, 8, 11, 14, 1, 4, 7, 10, 13, 0, 3, 6, 9, 12, 15, 2],
            [0, 7, 14, 5, 12, 3, 10, 1, 8, 15, 6, 13, 4, 11, 2, 9],
        ];
        const SH: [[u32; 16]; 4] = [
            [7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22],
            [5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20],
            [4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23],
            [6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21],
        ];
        // Цикл целей FF(a,b,c,d)→FF(d,a,b,c)→FF(c,d,a,b)→FF(b,c,d,a): a,d,c,b;
        // args=(x,y,z) для F/G/H/I и регистр, к которому прибавляется результат
        fn ff(x: u32, y: u32, z: u32) -> u32 { (x & y) | (!x & z) }
        fn gg(x: u32, y: u32, z: u32) -> u32 { (x & z) | (!z & y) }
        fn hh(x: u32, y: u32, z: u32) -> u32 { x ^ y ^ z }
        fn ii(x: u32, y: u32, z: u32) -> u32 { y ^ (x | !z) }
        let fns: [fn(u32, u32, u32) -> u32; 4] = [ff, gg, hh, ii];
        let mut r = [0x6745_2301u32, 0xefcd_ab89, 0x98ba_dcfe, 0x1032_5476];
        let bit_len = (data.len() as u64).wrapping_mul(8);
        let mut msg = data.to_vec();
        msg.push(0x80);
        while msg.len() % 64 != 56 {
            msg.push(0);
        }
        msg.extend_from_slice(&bit_len.to_le_bytes());
        for chunk in msg.chunks(64) {
            let mut m = [0u32; 16];
            for i in 0..16 {
                m[i] = u32::from_le_bytes(chunk[i * 4..i * 4 + 4].try_into().unwrap());
            }
            let mut q = r;
            for rnd in 0..4 {
                for j in 0..16 {
                    let tgt = [0usize, 3, 2, 1][j % 4];
                    let args = match tgt {
                        0 => (1, 2, 3), // a: x=b y=c z=d
                        3 => (0, 1, 2), // d: x=a y=b z=c
                        2 => (3, 0, 1), // c: x=d y=a z=b
                        _ => (2, 3, 0), // b: x=c y=d z=a
                    };
                    let nv = q[tgt]
                        .wrapping_add(fns[rnd](q[args.0], q[args.1], q[args.2]))
                        .wrapping_add(m[ORD[rnd][j]])
                        .wrapping_add(K[rnd * 16 + j])
                        .rotate_left(SH[rnd][j]);
                    q[tgt] = nv.wrapping_add(q[args.0]);
                }
            }
            for k in 0..4 {
                r[k] = r[k].wrapping_add(q[k]);
            }
        }
        let mut s = String::new();
        for w in r {
            for byte in w.to_le_bytes() {
                s.push_str(&format!("{byte:02x}"));
            }
        }
        s
    }

    #[test]
    fn md5_helper_selfcheck() {
        assert_eq!(md5_hex(b""), "d41d8cd98f00b204e9800998ecf8427e");
        assert_eq!(md5_hex(b"abc"), "900150983cd24fb0d6963f7d28e17f72");
    }

    /// ГЛАВНЫЙ GOLDEN прошивки: gen_cw_image(st_m.bit) == дампу ОЗУ вендора
    /// st_m_golden.cw (md5 bdf75f191c8604dcc1be837991921e2e) байт-в-байт.
    #[test]
    fn cw_image_gen_matches_golden_ram_dump() {
        let gen = gen_cw_image();
        assert_eq!(gen.len(), CW_IMAGE_LEN);
        // Xilinx PROM-поток: преамбула FF×4 + команда program 55 99 AA 66
        assert_eq!(&gen[..8], &[0xFF, 0xFF, 0xFF, 0xFF, 0x55, 0x99, 0xAA, 0x66]);
        assert_eq!(
            md5_hex(&gen),
            "bdf75f191c8604dcc1be837991921e2e",
            "gen_cw_image != ожидаемый md5 эталонного CONVERTED"
        );
        // полный побайтовый свер с файлом, если он на месте (env — тот же
        // PCSU_FIRMWARE_CW, что читает драйвер)
        let path = std::env::var("PCSU_FIRMWARE_CW")
            .unwrap_or_else(|_| "st_m_golden.cw".into());
        match std::fs::read(&path) {
            Ok(gold) => {
                assert_eq!(gold.len(), CW_IMAGE_LEN);
                assert_eq!(gen, gold, "gen_cw_image != {path} байт-в-байт");
            }
            Err(_) => eprintln!("cw_image_gen_matches_golden_ram_dump: файла {path} нет — сверка по md5-константе"),
        }
    }

    #[test]
    fn cw_image_encode_head_matches_trace() {
        // первые 78 байт шины из первого FT_Write(n=32768) эталонной трассы
        const TRACE_HEAD: [u8; 78] = [
            0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF,
            0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF,
            0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF,
            0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF,
            0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFE, 0xFF, 0xFA, 0xFB, 0xFE, 0xFF,
            0xFA, 0xFB, 0xFE, 0xFF, 0xFA, 0xFB, 0xFE, 0xFF,
        ];
        let enc = encode_cw_image(&gen_cw_image());
        assert_eq!(&enc[..78], &TRACE_HEAD[..], "голова потока != трасса");
        // весь поток = чанки трассы 26×32768 + 26592 = 878 560 байт шины
        assert_eq!(enc.len(), 878_560);
    }

    /// Golden дефолтной панели WinDso.ini из трассы: build_settings(1V,1ms,Ch1)
    /// → low 0x2C58, high 0xA878/0x8878; регистры reg0=0x00, reg7=0x77, reg5=0x7A.
    #[test]
    fn cold_panel_default_golden_words() {
        let s = build_settings(PANEL_DEFAULT_VDIV, PANEL_DEFAULT_TIME, TrgSource::Ch1);
        let sp = ProtocolSpec::cold_start();
        assert_eq!(ch_byte(&sp, 0, s.vdiv1), 0x2C, "CH1 1V без маскирования");
        assert_eq!(ch_byte(&sp, 1, s.vdiv2), 0x58, "CH2 1V без маскирования");
        let frames = encode_apply_settings(&sp, &s).unwrap();
        // слово 11-битной регистровой команды (reg<<8|data), MSB-first
        let word_of = |f: &[u8]| {
            let mut w = 0u16;
            for i in 0..11usize {
                w |= ((f[1 + i * 2] & 1) as u16) << (10 - i);
            }
            w
        };
        assert_eq!(
            word_of(&frames[0]),
            0x094,
            "reg0 (level CH1) = DAC 148, bottom of the screen"
        );
        assert_eq!(word_of(&frames[1]), 0x777, "reg7 data = 0x77");
        assert_eq!(word_of(&frames[2]), 0x57A, "reg5 data = 0x7A");
        // CW группы конфигурации: apply=0 без строба, затем apply=1 СО стробом
        // (золотое A878; без b29 FPGA глохнет после смены настроек на лету)
        assert_eq!(decode_control_word(&sp, &frames[3]), Some((0x2C58, 0x0878)));
        assert_eq!(decode_control_word(&sp, &frames[4]), Some((0x2C58, 0xA878)));
        // RUN-пара — золотые A878/8878 из трассы (54× и 51× кадров)
        let [f_off, f_on] = encode_rearm(&sp, &s).unwrap();
        assert_eq!(decode_control_word(&sp, &f_off), Some((0x2C58, 0x8878)));
        assert_eq!(decode_control_word(&sp, &f_on), Some((0x2C58, 0xA878)));
    }

    #[test]
    fn leading_status_pair_is_desync_now() {
        // после загрузки образа `31 60` в начале окна = рассинхрон (None);
        // внутри окна по-прежнему не фильтруем
        let mut good = vec![0x5Au8];
        for k in 0..4095u32 {
            good.push(k as u8);
            good.push((k as u8) ^ 0x10);
        }
        good.resize(8192, 0xFF);
        assert!(decode_capture(&good).is_some());
        let mut shifted = good.clone();
        shifted[1] = 0x31;
        shifted[2] = 0x60;
        assert!(decode_capture(&shifted).is_none(), "31 60 в начале — None");
    }

    #[test]
    fn vendor_run_blocks_1212_byte_exact() {
        // Эталон 12.12 ночь (fp_9256.log, t≈5.4 c): живой прибор на 1V/1ms,
        // каналы включены, Trig Off (lvl=1 по умолчанию панели), src=Ch1.
        // Два подряд FT_Write n=66 — фазы строба 1 и 0; совпадение байт в байт.
        let golden: [[u8; 66]; 2] = [
            [0xff, 0xfd, 0xfe, 0xfc, 0xff, 0xfd, 0xfe, 0xfc, 0xff, 0xfd, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xff, 0xfd, 0xff, 0xfd, 0xff, 0xfd, 0xff, 0xfd, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xff, 0xfd, 0xfe, 0xfc, 0xff, 0xfd, 0xff, 0xfd, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xff, 0xfd, 0xfe, 0xfc, 0xff, 0xfd, 0xff, 0xfd, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xf7, 0xff],
            [0xff, 0xfd, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xff, 0xfd, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xff, 0xfd, 0xff, 0xfd, 0xff, 0xfd, 0xff, 0xfd, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xff, 0xfd, 0xfe, 0xfc, 0xff, 0xfd, 0xff, 0xfd, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xff, 0xfd, 0xfe, 0xfc, 0xff, 0xfd, 0xff, 0xfd, 0xfe, 0xfc, 0xfe, 0xfc, 0xfe, 0xfc, 0xf7, 0xff],
        ];
        for (strobe, block) in [(true, 0usize), (false, 1)] {
            let f = control_word(
                &spec(),
                &CwParams {
                    ch1_byte: 0x2C,
                    ch2_byte: 0x58,
                    rate: 0x78,
                    src_bits: 0,
                    free_run: true,
                    edge_bit: false,
                    ets: false,
            ets_ch2_only: false,
            ets_high_only: false,
                    strobe,
                    apply: true,
                },
            );
            assert_eq!(f.len(), 66);
            assert_eq!(&f[..], &golden[block][..], "блок строб={strobe} не совпал с вендором");
        }
    }

    #[test]
    fn coupling_and_sources_match_vendor_program() {
        use crate::config::Coupling::*;
        let sp = spec();
        // 1 V/div: CH1 0x2C, CH2 0x58
        assert_eq!(ch_byte_coupled(&sp, 0, 1, Dc), 0x2C);
        assert_eq!(ch_byte_coupled(&sp, 0, 1, Ac), 0x0C);
        assert_eq!(ch_byte_coupled(&sp, 0, 1, Gnd), 0x38);
        assert_eq!(ch_byte_coupled(&sp, 1, 1, Dc), 0x58);
        assert_eq!(ch_byte_coupled(&sp, 1, 1, Ac), 0x18);
        assert_eq!(ch_byte_coupled(&sp, 1, 1, Gnd), 0x70);
        assert_eq!(trg_src_bits(&sp, TrgSource::Ch2), 2);
        assert_eq!(trg_src_bits(&sp, TrgSource::Ext), 1);
        assert_eq!(level_reg(&sp, TrgSource::Ch2), 0);
        assert!(!edge_bit(&sp, TrgEdge::Positive, TrgSource::Ch2));
        assert!(edge_bit(&sp, TrgEdge::Positive, TrgSource::Ext));
    }
}
