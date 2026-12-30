//! Exports the linker scripts of the board (its memory layout `memory.x` and the `link.x` of the
//! runtime) to the build script of the final binary, and refuses what the board does not have

fn main() {
    if std::env::var_os("CARGO_FEATURE_ODYSSEY_STM32MP135D").is_none() {
        panic!("Odyssey: select the board, `odyssey_stm32mp135d`, alone or with its usual options (`odyssey_stm32mp135d_base`)");
    }
    let manifest_dir = std::path::PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap());
    println!("cargo::metadata=MEMORY_X={}", manifest_dir.join("memory.x").display());
    println!("cargo::metadata=LINK_X={}", std::env::var("DEP_EMBASSY_STM32MP13_LINK_X").unwrap());
    println!("cargo::rerun-if-changed=memory.x");
    println!("cargo::rerun-if-changed=build.rs");
    println!("cargo::rerun-if-env-changed=NUM_EXTRUDERS");
    let extruders = std::env::var("NUM_EXTRUDERS").ok().and_then(|v| v.trim().parse::<usize>().ok());
    if let Some(n) = extruders.filter(|n| *n > 1) {
        panic!("NUM_EXTRUDERS = {n}: the pinout of the Odyssey drives one extruder");
    }
}
