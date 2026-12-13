//! Эталонное проигрывание: загрузка CONVERTED-образа + дословная пачка слов и
//! цикл чтения кадров из золотой трассы вендора (golden-trace-1212.log),
//! без нашей логики вовсе. Если ПЛИС выдаёт настоящие кадры — протокол
//! воспроизведён точно, и дальше чиним инкапсулятор под этот эталон.
use std::time::{Duration, Instant};
use pcsu_core::{protocol, usbraw::Usb};

const REG0: &[u8] = &[0xFD, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFB, 0xFF];
const REG1: &[u8] = &[0xFD, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFB, 0xFF];
const REG2: &[u8] = &[0xFD, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFB, 0xFF];
const REG3: &[u8] = &[0xFD, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFC, 0xFE, 0xFB, 0xFF];
const REG4: &[u8] = &[0xFD, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFB, 0xFF];
const REG5: &[u8] = &[0xFD, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFC, 0xFE, 0xFD, 0xFF, 0xFD, 0xFF, 0xFB, 0xFF];
const W_STROBE0: &[u8] = &[0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xF7, 0xFF];
const W_STROBE1: &[u8] = &[0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xFF, 0xFD, 0xFE, 0xFC, 0xFF, 0xFD, 0xFF, 0xFD, 0xFE, 0xFC, 0xFE, 0xFC, 0xFE, 0xFC, 0xF7, 0xFF];

fn read_exact(ft: &mut Usb, buf: &mut [u8]) -> Result<(), Box<dyn std::error::Error>> {
    let mut off = 0;
    while off < buf.len() {
        let n = ft.read(&mut buf[off..])?;
        if n == 0 { return Err("поток оборвался".into()); }
        off += n;
    }
    Ok(())
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut ft = Usb::open_d2xx("YEL952TL")?;
    ft.reset_channel()?;
    ft.bitmode_set(0x07, true)?;
    for b in [0xFFu8, 0xFF, 0xFD, 0xF7] {
        ft.write_all(&[b])?;
        std::thread::sleep(Duration::from_millis(15));
        match ft.get_bit_mode() {
            Ok(v) => println!("init {b:02X} -> GBM={v:02X}"),
            Err(e) => println!("init {b:02X} -> GBM: {e}"),
        }
    }
    let cw = protocol::gen_cw_image();
    let bus = protocol::encode_cw_image(&cw);
    println!("образ {} Б -> шина {} Б", cw.len(), bus.len());
    for (i, ch) in bus.chunks(32768).enumerate() {
        ft.write_all(ch)?;
        if i % 8 == 0 { println!("чанк {i}"); }
    }
    ft.bitmode_off()?;
    ft.purge_tx()?;
    ft.reset_channel()?;
    ft.retry_count(1000)?;
    ft.latency_ms(44)?;
    ft.usb_params(8512, 256)?;
    println!("загрузка+post готовы; пауза, затем одна пачка как у вендора");
    std::thread::sleep(Duration::from_secs(3));
    for w in [REG0, REG1, REG2, W_STROBE0, W_STROBE1, W_STROBE0] {
        ft.write_all(w)?;
    }
    // дренаж всего мусора загрузчика до полной тишины
    let mut junk = vec![0u8; 4096];
    let mut drained = 0usize;
    let t0 = Instant::now();
    let mut last_growth = Instant::now();
    loop {
        if t0.elapsed() > Duration::from_secs(25) { break; }
        let qs = ft.queue_status()?;
        if qs > 0 {
            // читаем РОВНО столько, сколько лежит: FT_Read ждёт весь буфер до таймаута
            let want = qs.min(junk.len());
            let n = ft.read(&mut junk[..want])?;
            drained += n;
            last_growth = Instant::now();
        } else if last_growth.elapsed() > Duration::from_millis(1200) {
            break;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    println!("выпито мусора {drained} Б, переходим к стробам");
    // СВОБОДНЫЙ ПРОБЕГ: после стартовой пачки ничего не пишем ровно 120 с,
    // только читаем окна. Проверяем гипотезу накопления фазы эквивалентной
    // оцифровки (вендорская программа показывает плавный синус, ничего лишнего
    // не дёргая).
    let t_stop = Instant::now() + Duration::from_secs(120);
    let mut fno = 0u32;
    let mut buf = vec![0u8; 8192];
    while Instant::now() < t_stop {
        let qs = loop {
            let qs = ft.queue_status()?;
            if qs >= 8192 || Instant::now() > t_stop { break qs }
            std::thread::sleep(Duration::from_millis(5));
        };
        if qs < 8192 { println!("кадр {fno}: таймаут QS={qs} — свободного потока нет"); break }
        read_exact(&mut ft, &mut buf)?;
        let x: Vec<f64> = buf.iter().map(|&v| (!v) as f64).collect();
        let mean = x.iter().sum::<f64>() / x.len() as f64;
        let up: Vec<usize> = (1..x.len()).filter(|&i| x[i-1] < mean && x[i] >= mean).collect();
        let mut per: Vec<f64> = up.windows(2).map(|w| (w[1]-w[0]) as f64).filter(|v| *v>1.0 && *v<3000.0).collect();
        per.sort_by(|a,b| a.partial_cmp(b).unwrap());
        let mn = x.iter().cloned().fold(f64::MAX,f64::min);
        let mx = x.iter().cloned().fold(f64::MIN,f64::max);
        println!("кадр {fno}: QS={qs} фронтов={} медиана периода={:.1} ptp={:.0}", up.len(), if per.len()>5 {per[per.len()/2]} else {f64::NAN}, mx-mn);
        use std::io::Write as _W;
        let mut fo = std::fs::OpenOptions::new().create(true).append(true).open("/tmp/free_frames.bin").unwrap();
        fo.write_all(&buf).unwrap();
        fno += 1;
    }
    println!("свободный прогон завершён, кадров {fno}");
    Ok(())
}
