//! Core geometry types shared by every LayerForge crate.
//!
//! Slicing works in fixed-point integer coordinates ([`Coord`]) rather than
//! floating point, so polygon clipping and offsetting are exact and repeatable.

mod coord;
mod error;

// `pub use` re-exports items so callers write `layerforge_core::Coord`
// instead of `layerforge_core::coord::Coord` (like `from .coord import Coord`
// in a package's `__init__.py`).
pub use coord::{Coord, MAX_ABS_MM, Point2, UNITS_PER_MM};
pub use error::CoreError;
