//! The open model: its objects as loaded, where each now stands, and the
//! edits that can be undone.

use std::path::{Path, PathBuf};

use layerforge_core::glam::{Affine3A, Vec2};
use layerforge_core::{Aabb, Model, PartKind, TriangleMesh};
use layerforge_io::{IoError, write_model};
use rayon::prelude::{IntoParallelRefIterator, ParallelIterator};

use crate::arrange::{SPACING, arrange};
use crate::loader::{Loaded, ObjectSummary};
use crate::orient::best_tilt;
use crate::placement::{Change, Edit, History, Placement, placed_model};

/// How far, in mm, an object may sit off the bed's surface or past its
/// edge and still count as on the bed.
const ON_BED_TOLERANCE: f32 = 0.01;

/// A model being arranged on the bed.
#[derive(Debug)]
pub struct Document {
    path: PathBuf,
    model: Model,
    objects: Vec<ObjectSummary>,
    placements: Vec<Placement>,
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
        let placements = loaded
            .objects
            .iter()
            .map(|object| {
                object
                    .bounds
                    .map_or_else(Placement::default, Placement::new)
            })
            .collect();
        Self {
            path,
            placements,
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

    /// Every object's transform, in order.
    #[must_use]
    pub fn transforms(&self) -> Vec<Affine3A> {
        self.placements.iter().map(Placement::transform).collect()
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
        self.objects.get(object)?.bounds?;
        Some(self.placements.get(object)?.bounds())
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

    /// Whether every object stands on the bed: bottom at Z = 0 and its
    /// footprint inside the bed.
    ///
    /// # Arguments
    ///
    /// * `bed` - The bed's `[low_x, low_y, high_x, high_y]` in mm.
    ///
    /// # Returns
    ///
    /// `true` when nothing needs arranging to be printable.
    #[must_use]
    pub fn is_on_bed(&self, bed: [f64; 4]) -> bool {
        // A bed is at most a few metres across, well inside f32's precision.
        #[allow(clippy::cast_possible_truncation)]
        let [low_x, low_y, high_x, high_y] = bed.map(|side| side as f32);
        (0..self.objects.len())
            .filter_map(|object| self.placed_bounds(object))
            .all(|bounds| {
                bounds.min.z.abs() <= ON_BED_TOLERANCE
                    && bounds.min.x >= low_x - ON_BED_TOLERANCE
                    && bounds.min.y >= low_y - ON_BED_TOLERANCE
                    && bounds.max.x <= high_x + ON_BED_TOLERANCE
                    && bounds.max.y <= high_y + ON_BED_TOLERANCE
            })
    }

    /// Give an object a new placement, as one edit that can be undone.
    ///
    /// # Arguments
    ///
    /// * `object` - The object's index; an index past the last object is
    ///   ignored.
    /// * `placement` - Its new placement.
    pub fn place(&mut self, object: usize, placement: Placement) {
        self.apply(vec![(object, placement)]);
    }

    /// Lay every object out on the bed without overlaps, standing on it,
    /// as one edit that can be undone.
    ///
    /// # Arguments
    ///
    /// * `bed` - The bed's `[low_x, low_y, high_x, high_y]` in mm.
    ///
    /// # Returns
    ///
    /// Whether everything fit on the bed.
    pub fn arrange(&mut self, bed: [f64; 4]) -> bool {
        let (placements, fits) = self.arranged(bed);
        self.apply(placements);
        fits
    }

    /// Arrange the objects as [`Document::arrange`] does, but as part of
    /// loading: with nothing to undo.
    ///
    /// # Arguments
    ///
    /// * `bed` - The bed's `[low_x, low_y, high_x, high_y]` in mm.
    ///
    /// # Returns
    ///
    /// Whether everything fit on the bed.
    pub fn settle(&mut self, bed: [f64; 4]) -> bool {
        let (placements, fits) = self.arranged(bed);
        for (object, placement) in placements {
            self.placements[object] = placement;
        }
        fits
    }

    /// Turn objects the way up that prints best (least overhang, most on
    /// the bed), keeping each where it stands on the bed, as one edit.
    ///
    /// # Arguments
    ///
    /// * `objects` - The objects to orient; indexes past the last object
    ///   are ignored.
    ///
    /// # Returns
    ///
    /// How many objects changed their tilt.
    pub fn orient(&mut self, objects: &[usize]) -> usize {
        let placements: Vec<(usize, Placement)> = objects
            .iter()
            .filter_map(|&object| Some((object, self.oriented(object)?)))
            .filter(|(object, placement)| self.placements[*object].tilt != placement.tilt)
            .collect();
        let turned = placements.len();
        self.apply(placements);
        turned
    }

    /// Take back the last edit.
    ///
    /// # Returns
    ///
    /// The first object the edit changed, or `None` when there was nothing
    /// to undo.
    pub fn undo(&mut self) -> Option<usize> {
        let edit = self.history.undo()?;
        for change in &edit.changes {
            self.placements[change.object] = change.before;
        }
        edit.changes.first().map(|change| change.object)
    }

    /// Make the last undone edit again.
    ///
    /// # Returns
    ///
    /// The first object the edit changed, or `None` when there was nothing
    /// to redo.
    pub fn redo(&mut self) -> Option<usize> {
        let edit = self.history.redo()?;
        for change in &edit.changes {
            self.placements[change.object] = change.after;
        }
        edit.changes.first().map(|change| change.object)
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

    /// Set placements and record them as one edit.
    fn apply(&mut self, placements: Vec<(usize, Placement)>) {
        let changes = placements
            .into_iter()
            .filter_map(|(object, after)| {
                let slot = self.placements.get_mut(object)?;
                let before = std::mem::replace(slot, after);
                Some(Change {
                    object,
                    before,
                    after,
                })
            })
            .collect();
        self.history.record(Edit { changes });
    }

    /// Every object with vertices moved to its packed spot, on the bed.
    fn arranged(&self, bed: [f64; 4]) -> (Vec<(usize, Placement)>, bool) {
        let placed: Vec<(usize, Aabb)> = (0..self.objects.len())
            .filter_map(|object| Some((object, self.placed_bounds(object)?)))
            .collect();
        let sizes: Vec<Vec2> = placed
            .iter()
            .map(|(_, bounds)| bounds.size().truncate())
            .collect();
        let layout = arrange(&sizes, bed, SPACING);
        let placements = placed
            .iter()
            .zip(&layout.corners)
            .map(|(&(object, bounds), corner)| {
                let mut placement = self.placements[object];
                placement.offset += (*corner - bounds.min.truncate()).extend(0.0);
                (object, placement.on_bed())
            })
            .collect();
        (placements, layout.fits)
    }

    /// An object's placement turned the best way up, standing where its
    /// pivot stands now.
    fn oriented(&self, object: usize) -> Option<Placement> {
        let meshes: Vec<&TriangleMesh> = self
            .model
            .objects
            .get(object)?
            .parts
            .iter()
            .filter(|part| part.kind == PartKind::Normal)
            .map(|part| &part.mesh)
            .collect();
        let current = self.placements[object];
        let tilt = best_tilt(&meshes, current.tilt);
        let base = meshes
            .par_iter()
            .filter_map(|mesh| {
                mesh.vertices()
                    .par_iter()
                    .map(|&vertex| {
                        let turned = tilt * vertex;
                        Aabb {
                            min: turned,
                            max: turned,
                        }
                    })
                    .reduce_with(Aabb::union)
            })
            .reduce_with(Aabb::union)?;
        let standing = current.pivot() + current.offset;
        let mut placement = Placement {
            tilt,
            base,
            ..current
        };
        placement.offset = standing - placement.pivot();
        Some(placement.on_bed())
    }
}

#[cfg(test)]
mod tests {
    use layerforge_core::ModelObject;
    use layerforge_core::glam::{Quat, Vec3};

    use super::*;
    use crate::scene::{model_bounds, model_vertices};

    const BED: [f64; 4] = [0.0, 0.0, 220.0, 220.0];

    fn cuboid(origin: Vec3, size: Vec3) -> TriangleMesh {
        let corners: Vec<Vec3> = (0..8_u8)
            .map(|corner| {
                origin
                    + size
                        * Vec3::new(
                            f32::from(corner & 1),
                            f32::from((corner >> 1) & 1),
                            f32::from((corner >> 2) & 1),
                        )
            })
            .collect();
        let triangles = vec![
            [0, 2, 1],
            [1, 2, 3],
            [4, 5, 6],
            [5, 7, 6],
            [0, 1, 4],
            [1, 5, 4],
            [2, 6, 3],
            [3, 6, 7],
            [0, 4, 2],
            [2, 4, 6],
            [1, 3, 5],
            [3, 7, 5],
        ];
        TriangleMesh::new(corners, triangles).expect("valid cuboid")
    }

    fn document(meshes: Vec<TriangleMesh>) -> Document {
        let model = Model {
            objects: meshes
                .into_iter()
                .enumerate()
                .map(|(index, mesh)| ModelObject::from_mesh(format!("{index}"), mesh))
                .collect(),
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

    fn cube_at(x: f32) -> TriangleMesh {
        cuboid(Vec3::new(x, 0.0, 0.0), Vec3::splat(10.0))
    }

    fn moved(placement: Placement, x: f32) -> Placement {
        Placement {
            offset: Vec3::new(x, 0.0, 0.0),
            ..placement
        }
    }

    #[test]
    fn a_placed_object_moves_its_bounds_and_can_be_undone() {
        let mut document = document(vec![cube_at(0.0)]);
        let start = document.placement(0).expect("one object");

        document.place(0, moved(start, 20.0));

        let bounds = document.placed_bounds(0).expect("the object has vertices");
        assert_eq!(bounds.min, Vec3::new(20.0, 0.0, 0.0));
        assert_eq!(document.bounds(), Some(bounds));
        assert_eq!(document.undo(), Some(0));
        assert_eq!(document.placement(0), Some(start));
        assert_eq!(document.redo(), Some(0));
        assert_eq!(document.placement(0), Some(moved(start, 20.0)));
        assert_eq!(document.redo(), None);
    }

    #[test]
    fn a_scale_keeps_the_object_on_the_bed() {
        let mut document = document(vec![cube_at(0.0)]);
        let start = document.placement(0).expect("one object");

        document.place(
            0,
            Placement {
                scale: 2.0,
                ..start
            },
        );

        let bounds = document.placed_bounds(0).expect("the object has vertices");
        assert!(bounds.min.z.abs() < 1e-5);
        assert!((bounds.size().x - 20.0).abs() < 1e-4);
    }

    #[test]
    fn arranging_spreads_overlapping_objects_over_the_bed_in_one_undo() {
        // Three cubes in the same spot, floating 5 mm up and off the bed.
        let floating = || cuboid(Vec3::new(-50.0, -50.0, 5.0), Vec3::splat(10.0));
        let mut document = document(vec![floating(), floating(), floating()]);
        assert!(!document.is_on_bed(BED));

        assert!(document.arrange(BED));

        assert!(document.is_on_bed(BED));
        let boxes: Vec<Aabb> = (0..3)
            .filter_map(|object| document.placed_bounds(object))
            .collect();
        for (index, a) in boxes.iter().enumerate() {
            for b in &boxes[index + 1..] {
                assert!(
                    a.max.x <= b.min.x
                        || b.max.x <= a.min.x
                        || a.max.y <= b.min.y
                        || b.max.y <= a.min.y
                );
            }
        }
        assert_eq!(document.undo(), Some(0));
        assert!(!document.is_on_bed(BED));
        assert!(!document.history().can_undo());
    }

    #[test]
    fn settling_on_load_leaves_nothing_to_undo() {
        let mut document = document(vec![cube_at(-500.0)]);

        assert!(document.settle(BED));

        assert!(document.is_on_bed(BED));
        assert!(!document.history().can_undo());
    }

    #[test]
    fn orienting_lays_a_post_down_where_it_stood() {
        let post = cuboid(Vec3::new(100.0, 100.0, 0.0), Vec3::new(5.0, 30.0, 40.0));
        let mut document = document(vec![post]);
        let centre_before = document.placed_bounds(0).expect("vertices").center();

        assert_eq!(document.orient(&[0]), 1);

        let bounds = document.placed_bounds(0).expect("vertices");
        assert!(
            (bounds.size().z - 5.0).abs() < 1e-3,
            "now {} tall",
            bounds.size().z
        );
        assert!(bounds.min.z.abs() < 1e-4);
        assert!(
            bounds
                .center()
                .truncate()
                .distance(centre_before.truncate())
                < 1e-3
        );
        // The placed mesh agrees with the box.
        let placed = placed_model(document.model(), &document.transforms());
        let mesh_bounds = model_bounds(&placed).expect("vertices");
        assert!(mesh_bounds.min.distance(bounds.min) < 1e-3);
        assert_ne!(
            document.placement(0).map(|placement| placement.tilt),
            Some(Quat::IDENTITY)
        );
        assert_eq!(document.orient(&[0]), 0);
    }

    #[test]
    fn saving_writes_the_placed_meshes() {
        let mut document = document(vec![cube_at(0.0)]);
        let start = document.placement(0).expect("one object");
        document.place(0, moved(start, 20.0));
        let path = std::env::temp_dir().join("layerforge-gui-document-save.stl");

        document.save(&path).expect("the STL saves");
        let saved = layerforge_io::read_model(&path).expect("the STL reads back");
        std::fs::remove_file(&path).expect("temporary file is removable");

        let bounds = model_bounds(&saved).expect("the saved mesh has vertices");
        assert!((bounds.min.x - 20.0).abs() < 1e-5);
        assert_eq!(
            document.model().objects[0].parts[0].mesh.vertices()[0],
            Vec3::ZERO
        );
    }
}
