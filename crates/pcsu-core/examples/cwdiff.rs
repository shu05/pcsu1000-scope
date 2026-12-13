use pcsu_core::protocol::{self, ProtocolSpec};
use pcsu_core::config::TrgSource;
fn main() {
    let spec = ProtocolSpec::cold_start();
    for t in [0u8,1,3,6,9,11,12,13,14] {
        let s = protocol::build_settings(1, t, TrgSource::Ch1);
        let pair = protocol::encode_rearm(&spec, &s).unwrap();
        for (i,w) in pair.iter().enumerate() {
            let mut u: u32 = 0; let mut bit = 0usize;
            for p in w.chunks(2) {
                if p[0] == 0xFF { u |= 1 << bit; }
                bit += 1;
            }
            println!("time={:2} слово{} = {:08X} (б16-23={:02X})", t, i, u, (u>>16)&0xFF);
        }
    }
}
