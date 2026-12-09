//! Build script: embeds the application icon and version info into Windows
//! executables. Linux has no executable icons; packaging installs
//! `assets/icon-256.png` with `assets/linux/layerforge.desktop` instead.

use std::env;
use std::io;

const ICON_PATH: &str = "../../assets/icon.ico";

fn main() -> io::Result<()> {
    println!("cargo:rerun-if-changed={ICON_PATH}");

    // `cfg!(windows)` would describe the machine running this script; the
    // CARGO_CFG_TARGET_OS variable describes the machine the binary is for.
    if env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        winresource::WindowsResource::new()
            .set_icon(ICON_PATH)
            .set("ProductName", "LayerForge")
            .set("FileDescription", "LayerForge 3D print slicer")
            .compile()?;
    }
    Ok(())
}
