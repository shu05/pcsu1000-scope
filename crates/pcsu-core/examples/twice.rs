use std::time::Duration;
use libftd2xx::{Ftdi, FtdiCommon};
fn main() -> Result<(), Box<dyn std::error::Error>> {
    libftd2xx::set_vid_pid(0x10CF, 0x1000)?;
    let mut a = Ftdi::with_serial_number("YEL952TL")?;
    a.set_timeouts(Duration::from_secs(3), Duration::from_secs(3))?;
    println!("первый открыт, QS={}", a.queue_status()?);
    match Ftdi::with_serial_number("YEL952TL") {
        Ok(mut b) => {
            b.set_timeouts(Duration::from_secs(3), Duration::from_secs(3))?;
            println!("второй открыт, QS={}", b.queue_status()?);
            println!("запись во второй: {:?}", b.write_all(&[0xFFu8;66]));
            println!("запись в первый после открытия второго: {:?}", a.write_all(&[0xEEu8;66]));
            drop(b);
            println!("после drop(b) запись в первый: {:?}", a.write_all(&[0xEFu8;66]));
        }
        Err(e) => println!("второй open не удался: {e:?}"),
    }
    Ok(())
}
