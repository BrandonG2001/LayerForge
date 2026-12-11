//! Extrusion paths for the LayerForge slicer: the walls around each layer's
//! regions, where their seams go, inside them the infill, and the supports
//! under their overhangs.
//!
//! Everything works in the fixed-point coordinates of `layerforge-core`.

mod arachne;
mod bridge;
mod error;
mod flow;
mod fuzzy;
mod graded;
mod gyroid;
mod honeycomb;
mod infill;
mod ironing;
mod lightning;
mod medial;
mod noise;
mod seams;
mod support;
mod walls;

pub use error::PathError;
pub use flow::Flow;
pub use fuzzy::{FuzzyMode, FuzzyNoise, FuzzySkinSettings, FuzzyWalls, apply_fuzzy_skin};
pub use infill::{
    BridgeFill, ExtrusionPath, InfillPattern, InfillRole, InfillSettings, LayerPlace, SurfaceFill,
    fill_lines, fill_surfaces, generate_layer_infill,
};
pub use ironing::{IroningSettings, IroningType};
pub use medial::VariableWidthLine;
pub use seams::{SeamPosition, SeamSettings, place_layer_seams};
pub use support::{SupportFill, SupportLayer, SupportSettings, generate_supports};
pub use walls::{
    ThinSettings, WallGenerator, WallLine, WallLoop, WallSettings, Walls, generate_layer_walls,
    generate_walls,
};
