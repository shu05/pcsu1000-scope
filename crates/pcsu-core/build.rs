// Вендорная статическая D2XX (vendor/linux/*/build/libftd2xx.a из libftd2xx-ffi)
// ссылается на libusb-1.0 и pthread — добавляем их при линковке на Linux.
fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    let usb = std::env::var("CARGO_FEATURE_USB").is_ok();
    if target_os == "linux" && usb {
        println!("cargo:rustc-link-lib=dylib=usb-1.0");
        println!("cargo:rustc-link-lib=dylib=pthread");
    }
}
