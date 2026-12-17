//! Build script: runs on the host before compiling the firmware.
//! Copies `memory.x` where the linker can find it; cortex-m-rt's `link.x`
//! (passed in .cargo/config.toml) includes it.
use std::{env, fs, path::PathBuf};

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::write(out.join("memory.x"), include_bytes!("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
}
