//! Зонд D2XX: ритуал, CW(b13), queue_status, чтение. Запуск:
//! cargo run -p pcsu-core --features usb --example probe
use std::time::{Duration, Instant};

use libftd2xx::{BitMode, Ftdi, FtdiCommon};

fn ctl_frame(low: u16, high: u16) -> Vec<u8> {
    let mut f = Vec::with_capacity(68);
    for w in [high, low] {
        for i in (0..16).rev() {
            let b = (w >> i) & 1;
            f.push(0xFE | b as u8);
            f.push(0xFC | b as u8);
        }
    }
    f.extend([0xF7, 0xFF, 0xFF]);
    f
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    libftd2xx::set_vid_pid(0x10CF, 0x1000)?;
    let mut ft = Ftdi::with_serial_number("YEL952TL")?;
    println!("открыт; latency={:?}", ft.latency_timer()?);
    ft.set_latency_timer(Duration::from_millis(1))?;
    println!("DONE(bit3)={}, bit_mode=0x{:02X}", (ft.bit_mode()? & 8) != 0, ft.bit_mode()?);

    // BB-сессия как в xfer()
    ft.set_bit_mode(0x07, BitMode::AsyncBitbang)?;
    ft.write_all(&[0xFFu8])?;
    std::thread::sleep(Duration::from_millis(10));
    let frame = ctl_frame(0x2A13, 0xA278);
    println!("пишу CW {} байт…", frame.len());
    let t0 = Instant::now();
    ft.write_all(&frame)?;
    println!("write_all вернулся за {:?}", t0.elapsed());
    ft.set_bit_mode(0x07, BitMode::Reset)?;
    std::thread::sleep(Duration::from_millis(150));

    for i in 0..12 {
        let qs = ft.queue_status()?;
        print!("[{i}] qs={qs} ");
        if qs > 0 {
            let mut buf = vec![0u8; qs.min(4096)];
            let got = ft.read(&mut buf)?;
            print!("прочитано {got}, первые: {:02X?}", &buf[..16.min(got)]);
        }
        println!();
        std::thread::sleep(Duration::from_millis(300));
    }
    Ok(())
}
