//! Тест авто-реабилитации «прибор оглох намертво»: посреди Run дёргаем мягкое
//! перeоткрытие (ступень 1), при неудаче — полный USB-сброс ядром (ступень 2),
//! и проверяем, что кадры идут дальше БЕЗ участия человека. Запуск:
//! cargo run -p pcsu-core --features usb --example recover_test
use std::time::Duration;

use pcsu_core::device::{Device, RunState};
use pcsu_core::ftdi::PcsuUsb;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut dev = PcsuUsb::open()?;
    println!("открыт; состояние {:?}", dev.state());
    dev.run()?;
    let f1 = dev.read_frame(Duration::from_secs(5))?;
    println!(
        "до реабилитации: кадр жив, fs={:.0} Гц, ch1[2048]={}",
        f1.sample_rate_hz, f1.ch1[2048]
    );

    let t0 = std::time::Instant::now();
    let stage = match dev.soft_reopen() {
        Ok(()) => "мягкое перeоткрытие",
        Err(e) => {
            println!("ступень 1 не удалась ({e}) — жёсткий сброс");
            dev.hard_recover()?;
            "полный USB-сброс"
        }
    };
    println!("реабилитация ({stage}) заняла {:.1} с", t0.elapsed().as_secs_f64());

    // после реабилитации armed=false — read_frame сам перевооружит OFF→ON
    let f2 = dev.read_frame(Duration::from_secs(8))?;
    println!(
        "после реабилитации: кадр жив, fs={:.0} Гц, ch1[2048]={}, состояние {:?}",
        f2.sample_rate_hz,
        f2.ch1[2048],
        dev.state()
    );
    if dev.state() != RunState::Running {
        return Err("состояние Run потеряно после реабилитации".into());
    }
    println!("OK: прибор ожил сам");
    Ok(())
}
