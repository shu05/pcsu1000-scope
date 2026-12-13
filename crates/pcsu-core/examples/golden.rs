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
    for fno in 0..12u32 {
        // гипотеза: новая волна поднимается только полной пачкой панели
        if fno > 0 {
            for w in [REG0, REG1, REG2, W_STROBE0, W_STROBE1] {
                ft.write_all(w)?;
            }
        }
        ft.write_all(W_STROBE0)?;
        let t1 = Instant::now();
        let mut qs = 0usize;
        loop {
            qs = ft.queue_status()?;
            if qs >= 8193 || t1.elapsed() > Duration::from_secs(6) { break; }
            std::thread::sleep(Duration::from_millis(1));
        }
        println!("кадр {fno}: окно поднялось за {:?} (QS={qs})", t1.elapsed());
        if qs < 8193 { println!("  тишина"); continue; }
        if qs > 8193 {
            let extra = qs - 8193;
            let mut e = vec![0u8; extra];
            read_exact(&mut ft, &mut e)?;
            println!("кадр {fno}: выброшено хвоста {extra} Б");
        }
        let mut buf = vec![0u8; 8192];
        read_exact(&mut ft, &mut buf)?;
        ft.write_all(W_STROBE1)?;
        let mut id = [0u8; 1];
        read_exact(&mut ft, &mut id)?;
        let stats = |off: usize| -> (i32, i32, i32) {
            let v: Vec<i32> = buf[off..].iter().step_by(2).map(|&x| (!x) as u8 as i32).collect();
            let mn = *v.iter().min().unwrap();
            let mx = *v.iter().max().unwrap();
            (mn, mx, v.iter().sum::<i32>() / v.len() as i32)
        };
        let a = stats(0);
        let b = stats(1);
        println!("кадр {fno}: id={:02X} чётные[{off0}] min={} max={} ptp={} mean={} | нечётные min={} max={} ptp={} mean={}",
            id[0], a.0, a.1, a.1 - a.0, a.2, b.0, b.1, b.1 - b.0, b.2, off0 = 0);
    }
    Ok(())
}
