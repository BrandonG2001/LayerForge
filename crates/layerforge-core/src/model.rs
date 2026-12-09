//! Multi-object models, as loaded from a file.

use crate::TriangleMesh;

/// One named object in a model, positioned in build-plate coordinates.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ModelObject {
    /// Display name, from the file or its file name.
    pub name: String,
    /// Geometry, in millimetres, with any placement transform applied.
    pub mesh: TriangleMesh,
}

/// Everything loaded from one model file.
///
/// STL and OBJ files load as a single object; 3MF files keep each build
/// item as its own object.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Model {
    /// Objects in file order.
    pub objects: Vec<ModelObject>,
}
