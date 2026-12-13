use std::time::Duration;
use libftd2xx::{Ftdi, FtdiCommon};
fn main() -> Result<(), Box<dyn std::error::Error>> {
    libftd2xx::set_vid_pid(0x10CF, 0x1000)?;
    let mut ft = Ftdi::with_serial_number("YEL952TL")?;
    ft.set_timeouts(Duration::from_secs(3), Duration::from_secs(3))?;
    println!("QS={}", ft.queue_status()?);
    std::thread::sleep(Duration::from_millis(300));
    println!("QS через 300мс={}", ft.queue_status()?);
    let w = ft.write_all(&[0xFFu8;66]);
    println!("write_all(66) -> {w:?}");
    println!("QS после записи={}", ft.queue_status()?);
    Ok(())
}
