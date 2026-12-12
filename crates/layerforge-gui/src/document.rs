//! The open model: its objects as loaded, where each now stands, and the
//! edits that can be undone.

use std::path::{Path, PathBuf};

use layerforge_core::glam::{Affine3A, Vec3};
use layerforge_core::{Aabb, Model};
use layerforge_io::{IoError, write_model};

use crate::loader::{Loaded, ObjectSummary};
use crate::placement::{Edit, History, Placement, pivot, placed_model, transformed_bounds};

/// A model being arranged on the bed.
#[derive(Debug)]
pub struct Document {
    path: PathBuf,
    model: Model,
    objects: Vec<ObjectSummary>,
    placements: Vec<Placement>,
    /// Each object's pivot, from its loaded box; the origin for an object
    /// with no vertices.
    pivots: Vec<Vec3>,
    history: History,
}

impl Document {
    /// A freshly loaded model, every object where it loaded.
    ///
    /// # Arguments
    ///
    /// * `path` - The file it came from.
    /// * `loaded` - The model and its summaries from the loader.
    ///
    /// # Returns
    ///
    /// The document, with nothing to undo.
    #[must_use]
    pub fn new(path: PathBuf, loaded: Loaded) -> Self {
        let pivots = loaded
            .objects
            .iter()
            .map(|object| object.bounds.as_ref().map_or(Vec3::ZERO, pivot))
            .collect();
        Self {
            path,
            placements: vec![Placement::default(); loaded.objects.len()],
            pivots,
            objects: loaded.objects,
            model: loaded.model,
            history: History::default(),
        }
    }

    /// The file the model came from.
    #[must_use]
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// The model as loaded, before any placement.
    #[must_use]
    pub fn model(&self) -> &Model {
        &self.model
    }

    /// One summary per object.
    #[must_use]
    pub fn objects(&self) -> &[ObjectSummary] {
        &self.objects
    }

    /// An object's placement.
    ///
    /// # Arguments
    ///
    /// * `object` - The object's index.
    ///
    /// # Returns
    ///
    /// The placement, or `None` for an index past the last object.
    #[must_use]
    pub fn placement(&self, object: usize) -> Option<Placement> {
        self.placements.get(object).copied()
    }

    /// The transform from where an object loaded to where it stands with a
    /// placement.
    ///
    /// # Arguments
    ///
    /// * `object` - The object's index.
    /// * `placement` - The placement to measure, not necessarily its own.
    ///
    /// # Returns
    ///
    /// The transform; the identity for an index past the last object.
    #[must_use]
    pub fn transform_with(&self, object: usize, placement: &Placement) -> Affine3A {
        self.pivots
            .get(object)
            .map_or(Affine3A::IDENTITY, |&pivot| placement.transform(pivot))
    }

    /// Every object's transform, in order.
    #[must_use]
    pub fn transforms(&self) -> Vec<Affine3A> {
        self.placements
            .iter()
            .enumerate()
            .map(|(object, placement)| self.transform_with(object, placement))
            .collect()
    }

    /// The box round an object where it stands.
    ///
    /// # Arguments
    ///
    /// * `object` - The object's index.
    ///
    /// # Returns
    ///
    /// The box, or `None` for an object with no vertices.
    #[must_use]
    pub fn placed_bounds(&self, object: usize) -> Option<Aabb> {
        let bounds = self.objects.get(object)?.bounds?;
        let placement = self.placements.get(object)?;
        Some(transformed_bounds(
            &bounds,
            &self.transform_with(object, placement),
        ))
    }

    /// The box round every object where it stands.
    ///
    /// # Returns
    ///
    /// The box, or `None` when no object has vertices.
    #[must_use]
    pub fn bounds(&self) -> Option<Aabb> {
        (0..self.objects.len())
            .filter_map(|object| self.placed_bounds(object))
            .reduce(Aabb::union)
    }

    /// Give an object a new placement, as one edit that can be undone.
    ///
    /// # Arguments
    ///
    /// * `object` - The object's index; an index past the last object is
    ///   ignored.
    /// * `placement` - Its new placement.
    pub fn place(&mut self, object: usize, placement: Placement) {
        if let Some(slot) = self.placements.get_mut(object) {
            self.history.record(Edit {
                object,
                before: *slot,
                after: placement,
            });
            *slot = placement;
        }
    }

    /// Take back the last placement change.
    ///
    /// # Returns
    ///
    /// The object that moved back, or `None` when there was nothing to undo.
    pub fn undo(&mut self) -> Option<usize> {
        let edit = self.history.undo()?;
        self.placements[edit.object] = edit.before;
        Some(edit.object)
    }

    /// Make the last undone placement change again.
    ///
    /// # Returns
    ///
    /// The object that moved, or `None` when there was nothing to redo.
    pub fn redo(&mut self) -> Option<usize> {
        let edit = self.history.redo()?;
        self.placements[edit.object] = edit.after;
        Some(edit.object)
    }

    /// The undo and redo lists.
    #[must_use]
    pub fn history(&self) -> &History {
        &self.history
    }

    /// Save the model with every object where it now stands.
    ///
    /// # Arguments
    ///
    /// * `path` - Where to write; `3mf` keeps the objects, plates and
    ///   settings, `stl` merges the meshes.
    ///
    /// # Errors
    ///
    /// Returns the [`IoError`] from `write_model`.
    pub fn save(&self, path: &Path) -> Result<(), IoError> {
        write_model(path, &placed_model(&self.model, &self.transforms()))
    }
}

#[cfg(test)]
mod tests {
    use layerforge_core::{ModelObject, TriangleMesh};

    use super::*;
    use crate::scene::{model_bounds, model_vertices};

    fn document() -> Document {
        let mesh = TriangleMesh::new(
            vec![
                Vec3::ZERO,
                Vec3::new(10.0, 0.0, 0.0),
                Vec3::new(0.0, 10.0, 4.0),
            ],
            vec![[0, 1, 2]],
        )
        .expect("valid triangle");
        let model = Model {
            objects: vec![ModelObject::from_mesh("a", mesh)],
            ..Model::default()
        };
        Document::new(
            PathBuf::from("a.3mf"),
            Loaded {
                objects: model.objects.iter().map(ObjectSummary::new).collect(),
                vertices: model_vertices(&model, &[]),
                bounds: model_bounds(&model),
                model,
            },
        )
    }

    fn moved(x: f32) -> Placement {
        Placement {
            offset: Vec3::new(x, 0.0, 0.0),
            ..Placement::default()
        }
    }

    #[test]
    fn a_placed_object_moves_its_bounds_and_can_be_undone() {
        let mut document = document();

        document.place(0, moved(20.0));

        let bounds = document.placed_bounds(0).expect("the object has vertices");
        assert_eq!(bounds.min, Vec3::new(20.0, 0.0, 0.0));
        assert_eq!(document.bounds(), Some(bounds));
        assert_eq!(document.undo(), Some(0));
        assert_eq!(document.placement(0), Some(Placement::default()));
        assert_eq!(document.redo(), Some(0));
        assert_eq!(document.placement(0), Some(moved(20.0)));
        assert_eq!(document.redo(), None);
    }

    #[test]
    fn a_scale_keeps_the_object_on_the_bed() {
        let mut document = document();

        document.place(
            0,
            Placement {
                scale: 2.0,
                ..Placement::default()
            },
        );

        let bounds = document.placed_bounds(0).expect("the object has vertices");
        assert!(bounds.min.z.abs() < 1e-5);
        assert!((bounds.size().x - 20.0).abs() < 1e-4);
    }

    #[test]
    fn saving_writes_the_placed_meshes() {
        let mut document = document();
        document.place(0, moved(20.0));
        let path = std::env::temp_dir().join("layerforge-gui-document-save.stl");

        document.save(&path).expect("the STL saves");
        let saved = layerforge_io::read_model(&path).expect("the STL reads back");
        std::fs::remove_file(&path).expect("temporary file is removable");

        let bounds = model_bounds(&saved).expect("the saved mesh has vertices");
        assert_eq!(bounds.min.x, 20.0);
        assert_eq!(
            document.model().objects[0].parts[0].mesh.vertices()[0],
            Vec3::ZERO
        );
    }
}
