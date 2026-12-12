//! Extrusion paths for the LayerForge slicer: the walls around each layer's
//! regions, where their seams go, inside them the infill, the supports
//! under their overhangs, and the skirt and brims on the first layer.
//!
//! Everything works in the fixed-point coordinates of `layerforge-core`.

/// Implement `FromStr` for a settings enum, parsing each option by the name
/// project files use for it. Defined before the modules so they can all
/// use it: a `macro_rules!` macro is only visible after its definition.
macro_rules! named {
    ($type:ty, $setting:literal, $($name:literal => $value:expr),+ $(,)?) => {
        impl std::str::FromStr for $type {
            type Err = $crate::PathError;

            /// Parse the option by the name a project file uses for it.
            ///
            /// # Errors
            ///
            /// Returns [`PathError::UnknownSettingValue`](crate::PathError)
            /// for any other name.
            fn from_str(name: &str) -> Result<Self, Self::Err> {
                match name.trim() {
                    $($name => Ok($value),)+
                    other => Err($crate::PathError::UnknownSettingValue {
                        setting: $setting,
                        name: other.to_owned(),
                    }),
                }
            }
        }
    };
}

mod adhesion;
mod arachne;
mod bridge;
mod curves;
mod error;
mod flow;
mod fuzzy;
mod graded;
mod gyroid;
mod honeycomb;
mod honeycomb3d;
mod infill;
mod ironing;
mod lightning;
mod medial;
mod noise;
mod seams;
mod support;
mod tree;
mod walls;

pub use adhesion::{
    Brim, BrimSettings, BrimType, RaftSettings, generate_raft, plate_brims, skirt_loops,
};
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
pub use support::{
    SupportFill, SupportLayer, SupportSettings, SupportStyle, SupportVolumes, generate_supports,
};
pub use tree::TreeSettings;
pub use walls::{
    ThinSettings, WallGenerator, WallLine, WallLoop, WallSettings, Walls, generate_layer_walls,
    generate_walls, keep_exposed_gap_fill,
};
