//! Toolpaths and G-code for the LayerForge slicer: the order everything on
//! a layer prints in, and the G-code that prints it.
//!
//! [`plan_layer`] puts a layer's skirt, brims, supports, walls and infill
//! in printing order, keeping travel short with [`order_pieces`].
//! [`write_gcode`] then writes the planned layers out, formatting batches
//! of layers in parallel and streaming them through a buffer.

mod error;
mod order;
mod plan;
mod writer;

pub use error::GcodeError;
pub use order::{Piece, Visit, order_pieces};
pub use plan::{Extrusion, Feature, LayerContent, ObjectLayer, WallOrder, plan_layer};
pub use writer::{FeatureSpeeds, GcodeSettings, GcodeSummary, PlannedLayer, write_gcode};
