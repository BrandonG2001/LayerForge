//! The LayerForge desktop interface, built on egui with a wgpu 3D view.
//!
//! [`LayerForgeApp`] is the whole window; the binary hands it to eframe,
//! and tests drive it with `egui_kittest`.

pub mod app;
pub mod arrange;
pub mod camera;
pub mod document;
pub mod gizmo;
pub mod gpu;
pub mod loader;
pub mod orient;
pub mod pick;
pub mod placement;
pub mod preview;
pub mod scene;
pub mod settings_panel;
pub mod slicing;
pub mod theme;
pub mod worker;

pub use app::LayerForgeApp;
