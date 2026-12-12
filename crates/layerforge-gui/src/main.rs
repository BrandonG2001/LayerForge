//! `layerforge-gui`: the LayerForge desktop window.

// On Windows, build as a GUI program so no console window opens with it.
#![cfg_attr(windows, windows_subsystem = "windows")]

use std::path::PathBuf;

use anyhow::{Context as _, Result, anyhow};
use clap::Parser;
use eframe::egui::ViewportBuilder;
use layerforge_gui::LayerForgeApp;

/// The window icon, built into the executable.
const ICON_PNG: &[u8] = include_bytes!("../../../assets/icon-256.png");

/// Command-line arguments.
#[derive(Debug, Parser)]
#[command(name = "layerforge-gui", version, about = "LayerForge 3D print slicer")]
struct Arguments {
    /// A model or project to open: 3MF, STL, OBJ or STEP.
    file: Option<PathBuf>,
}

fn main() -> Result<()> {
    let arguments = Arguments::parse();
    let icon = eframe::icon_data::from_png_bytes(ICON_PNG).context("decoding the window icon")?;
    let options = eframe::NativeOptions {
        viewport: ViewportBuilder::default()
            .with_title("LayerForge")
            .with_inner_size([1280.0, 800.0])
            .with_min_inner_size([640.0, 400.0])
            .with_icon(icon)
            .with_drag_and_drop(true),
        renderer: eframe::Renderer::Wgpu,
        ..eframe::NativeOptions::default()
    };
    // eframe owns the event loop until the window closes; the closure
    // builds the app once the wgpu device exists.
    eframe::run_native(
        "LayerForge",
        options,
        Box::new(|creation| {
            let mut app = LayerForgeApp::new(creation.wgpu_render_state.as_ref());
            if let Some(file) = arguments.file {
                app.open(file, &creation.egui_ctx);
            }
            Ok(Box::new(app))
        }),
    )
    .map_err(|error| anyhow!("the window failed: {error}"))
}
