//! Extrusion paths for the LayerForge slicer: the walls around each layer's
//! regions and, inside them, the infill.
//!
//! Everything works in the fixed-point coordinates of `layerforge-core`.

mod error;
mod flow;
mod walls;

pub use error::PathError;
pub use flow::Flow;
pub use walls::{WallLoop, WallSettings, Walls, generate_layer_walls, generate_walls};
