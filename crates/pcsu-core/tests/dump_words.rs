#[test]
fn dump_live_words() {
    let spec = pcsu_core::protocol::ProtocolSpec::default();
    let mut s = pcsu_core::config::Settings::default();
    s.time = 14;
    s.vdiv1 = 1;
    s.trgon = true;
    s.trgsrc = pcsu_core::config::TrgSource::Ch1;
    println!("== НАШИ (trgon=true, src=CH1, level=127) ==");
    for f in pcsu_core::protocol::encode_apply_live(&spec, &s).unwrap() {
        if let Some((h, l)) = pcsu_core::protocol::decode_control_word(&spec, &f) {
            println!("CW {:04X}/{:04X}", h, l);
        } else {
            println!("REG b0={:02X} b1={} b2={:02X}", f[0], f[1], f[2]);
        }
    }
    println!("REARM:");
    for f in pcsu_core::protocol::encode_rearm(&spec, &s).unwrap().iter() {
        if let Some((h, l)) = pcsu_core::protocol::decode_control_word(&spec, f) {
            println!("  CW {:04X}/{:04X}", h, l);
        }
    }
    println!("== ВЕНДОР (его RUN-пара весь трек) ==");
    println!("REG0=00 REG7=78 REG5=7A");
    println!("  CW A878/2C58 + CW A878/2C58 (ap=1 str=1)");
}
