//! Core geometry types shared by every LayerForge crate.
//!
//! Meshes ([`TriangleMesh`]) hold `f32` millimetre vertices as loaded from
//! files. Slicing works in fixed-point integer coordinates ([`Coord`]) so
//! polygon clipping and offsetting are exact and repeatable.

pub mod catalogue;
mod coord;
mod cut;
mod error;
mod expolygon;
mod mesh;
mod model;
mod overrides;
mod polygon;
mod regions;
mod repair;
mod slice;

// `pub use` re-exports items so callers write `layerforge_core::Coord`
// instead of `layerforge_core::coord::Coord` (like `from .coord import Coord`
// in a package's `__init__.py`).
pub use coord::{Coord, MAX_ABS_MM, Point2, UNITS_PER_MM};
pub use error::CoreError;
pub use expolygon::{
    ExPolygon, OffsetJoin, Polygon, clip_polylines, difference, intersection, offset, union,
    union_each, union_regions,
};
/// Re-exported so every crate uses the same `glam` version as the mesh API.
pub use glam;
pub use mesh::{Aabb, EdgeReport, FaceAdjacency, TriangleMesh};
pub use model::{
    DEFAULT_BED, Model, ModelObject, ObjectPart, PartKind, Plate, SettingValue, Settings,
    plate_origin,
};
pub use overrides::{SlicedObject, slice_object_regions};
pub use regions::{
    LayerSurfaces, ShellSettings, classify_layers, classify_regions, overhang_areas,
    unsupported_areas,
};
pub use repair::RepairReport;
pub use slice::{
    AdaptiveLayerSettings, Layer, adaptive_layers, fixed_layers, slice_mesh, slice_object,
    slice_parts,
};
