//! Toolpaths and G-code for the LayerForge slicer: the order everything on
//! a layer prints in, and the G-code that prints it.
//!
//! [`plan_layer`] puts a layer's skirt, brims, supports, walls and infill
//! in printing order, keeping travel short with [`order_pieces`].
//! [`write_gcode`] then writes the planned layers out, formatting batches
//! of layers in parallel and streaming them through a buffer, and
//! retracting, wiping and lifting the nozzle between lines as
//! [`RetractionSettings`] say, cooling as [`CoolingSettings`] say and
//! accelerating as [`MotionSettings`] say. It also estimates how long the
//! print takes, and [`render_thumbnail`] draws the plate for the file's
//! thumbnails. [`read_toolpaths`] reads G-code back into the lines it
//! prints, for the layer preview.

mod arc;
mod avoid;
mod cooling;
mod error;
mod motion;
mod order;
mod overhang;
mod plan;
mod preview;
mod scarf;
mod template;
mod thumbnail;
mod tower;
mod travel;
mod writer;

pub use avoid::DetourLimit;
pub use cooling::CoolingSettings;
pub use error::GcodeError;
pub use motion::{MachineLimits, MotionSettings};
pub use order::{Piece, Visit, order_pieces};
pub use overhang::OverhangBand;
pub use plan::{Extrusion, Feature, FlushInto, LayerContent, ObjectLayer, WallOrder, plan_layer};
pub use preview::{LineKind, PreviewLayer, PrintedMove, Toolpaths, read_toolpaths};
pub use scarf::{ScarfSettings, ScarfSpeed};
pub use template::{GcodeTemplates, fill_template, placeholders};
pub use thumbnail::{Thumbnail, ThumbnailFormat, render_thumbnail};
pub use tower::{FlushVolumes, PrimeTower, Purges};
pub use travel::{RetractionMethod, RetractionSettings, ZHop};
pub use writer::{
    Filament, Flavor, GcodeSettings, GcodeSummary, PerFeature, PlannedLayer, Temperatures,
    write_gcode,
};
