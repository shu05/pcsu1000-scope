//! Сверка пачки смены 1В→2В с золотой вендоровской трассой (t=78968):
//! CW hi=2878 lo=2458 (ap=0) затем CW hi=a878 lo=2458 (ap=1);
//! внутри: rate=0x78 (1 ms/div — время в момент вендоровского клика),
//! ch1=0x24 (2V), ch2=0x58 (1V). decode_control_word возвращает (low, high).
#[test]
fn click_packet_matches_vendor_golden() {
    let spec = pcsu_core::protocol::ProtocolSpec::default();
    let mut s = pcsu_core::config::Settings::default();
    s.time = 6;           // 1 ms/div → rate 0x78 (как в трассе в момент клика)
    s.vdiv1 = 0;          // 2 V/div  → ch1 0x24
    s.vdiv2 = 1;          // 1 V/div  → ch2 0x58
    s.trgon = false;        // трасса клика снята при Trig Off (A878 имеет b27=1)
    s.trgsrc = pcsu_core::config::TrgSource::Ch1;
    let pairs: Vec<(u16, u16)> = pcsu_core::protocol::encode_apply_live(&spec, &s).unwrap()
        .iter()
        .filter_map(|f| pcsu_core::protocol::decode_control_word(&spec, f))
        .collect();
    println!("наши CW (lo/hi): {}", pairs.iter().map(|(l,h)| format!("{l:04X}/{h:04X}")).collect::<Vec<_>>().join(" "));
    assert!(pairs.iter().all(|&(l, _)| l == 0x2458), "low16 != 2458: {pairs:?}");
    assert!(pairs.iter().any(|&(_, h)| h == 0x2878), "нет hi=2878 (apply=0): {pairs:?}");
    assert!(pairs.iter().any(|&(_, h)| h == 0xA878), "нет hi=a878 (apply=1): {pairs:?}");
}
