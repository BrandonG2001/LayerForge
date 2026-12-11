//! Toolpaths and G-code for the LayerForge slicer: the order everything on
//! a layer prints in, and the G-code that prints it.
//!
//! [`plan_layer`] puts a layer's skirt, brims, supports, walls and infill
//! in printing order, keeping travel short with [`order_pieces`].
//! [`write_gcode`] then writes the planned layers out, formatting batches
//! of layers in parallel and streaming them through a buffer, and
//! retracting, wiping and lifting the nozzle between lines as
//! [`RetractionSettings`] say.

mod cooling;
mod error;
mod order;
mod plan;
mod template;
mod travel;
mod writer;

pub use cooling::CoolingSettings;
pub use error::GcodeError;
pub use order::{Piece, Visit, order_pieces};
pub use plan::{Extrusion, Feature, LayerContent, ObjectLayer, WallOrder, plan_layer};
pub use template::{GcodeTemplates, fill_template, placeholders};
pub use travel::{RetractionSettings, ZHop};
pub use writer::{
    FeatureSpeeds, Flavor, GcodeSettings, GcodeSummary, PlannedLayer, Temperatures, write_gcode,
};
