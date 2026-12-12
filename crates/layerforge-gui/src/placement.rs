//! Where each object stands on the bed: a move, a turn about the vertical
//! and a uniform scale on top of the mesh as loaded, with undo and redo.
//!
//! Keeping the loaded mesh and the placement apart makes undo exact (no
//! rounding builds up from applying and reversing transforms) and lets the
//! GPU show a drag by changing one matrix.

use layerforge_core::glam::{Affine3A, Quat, Vec3};
use layerforge_core::{Aabb, Model};

/// The smallest and largest scale a drag may reach.
pub const SCALE_RANGE: (f32, f32) = (0.01, 100.0);

/// How an object is moved, turned and scaled from where it loaded.
///
/// The turn and the scale are about the object's pivot, the middle of the
/// bottom of its loaded box, so the object stays standing on the bed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placement {
    /// Movement in mm.
    pub offset: Vec3,
    /// Turn about the vertical through the pivot, in radians,
    /// anticlockwise seen from above.
    pub angle: f32,
    /// Uniform scale factor.
    pub scale: f32,
}

impl Default for Placement {
    /// Where the object loaded: no move, no turn, full size.
    fn default() -> Self {
        Self {
            offset: Vec3::ZERO,
            angle: 0.0,
            scale: 1.0,
        }
    }
}

impl Placement {
    /// The transform from loaded to placed positions.
    ///
    /// # Arguments
    ///
    /// * `pivot` - The object's pivot, from [`pivot`].
    ///
    /// # Returns
    ///
    /// Scale and turn about the pivot, then the move.
    #[must_use]
    pub fn transform(&self, pivot: Vec3) -> Affine3A {
        Affine3A::from_scale_rotation_translation(
            Vec3::splat(self.scale),
            Quat::from_rotation_z(self.angle),
            pivot + self.offset,
        ) * Affine3A::from_translation(-pivot)
    }
}

/// The point an object turns and scales about: the middle of the bottom
/// of its box.
///
/// # Arguments
///
/// * `bounds` - The object's box as loaded.
///
/// # Returns
///
/// The pivot in mm.
#[must_use]
pub fn pivot(bounds: &Aabb) -> Vec3 {
    let centre = bounds.center();
    Vec3::new(centre.x, centre.y, bounds.min.z)
}

/// The box round a box after a transform.
///
/// # Arguments
///
/// * `bounds` - The box before.
/// * `transform` - The transform.
///
/// # Returns
///
/// The smallest axis-aligned box holding all eight moved corners.
#[must_use]
pub fn transformed_bounds(bounds: &Aabb, transform: &Affine3A) -> Aabb {
    (0..8_u8)
        .map(|corner| {
            let point = Vec3::new(
                if corner & 1 == 0 {
                    bounds.min.x
                } else {
                    bounds.max.x
                },
                if corner & 2 == 0 {
                    bounds.min.y
                } else {
                    bounds.max.y
                },
                if corner & 4 == 0 {
                    bounds.min.z
                } else {
                    bounds.max.z
                },
            );
            let moved = transform.transform_point3(point);
            Aabb {
                min: moved,
                max: moved,
            }
        })
        .reduce(Aabb::union)
        .unwrap_or(*bounds)
}

/// A copy of the model with every object's meshes moved to where its
/// placement puts it, for saving or slicing.
///
/// # Arguments
///
/// * `model` - The model as loaded.
/// * `transforms` - One transform per object, from
///   [`Placement::transform`].
///
/// # Returns
///
/// The placed model; objects without a transform are copied unchanged.
#[must_use]
pub fn placed_model(model: &Model, transforms: &[Affine3A]) -> Model {
    let mut placed = model.clone();
    for (object, transform) in placed.objects.iter_mut().zip(transforms) {
        if *transform != Affine3A::IDENTITY {
            for part in &mut object.parts {
                part.mesh.apply_transform(transform);
            }
        }
    }
    placed
}

/// One change of one object's placement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Edit {
    /// The object's index.
    pub object: usize,
    /// Its placement before the change.
    pub before: Placement,
    /// Its placement after.
    pub after: Placement,
}

/// The edits that can be undone, and those undone that can be redone.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct History {
    undo: Vec<Edit>,
    redo: Vec<Edit>,
}

impl History {
    /// Record an edit that has been made; it clears what could be redone.
    /// An edit that changes nothing is not recorded.
    ///
    /// # Arguments
    ///
    /// * `edit` - The edit.
    pub fn record(&mut self, edit: Edit) {
        if edit.before != edit.after {
            self.undo.push(edit);
            self.redo.clear();
        }
    }

    /// Take back the last edit.
    ///
    /// # Returns
    ///
    /// The edit whose `before` placement to restore, or `None` when there
    /// is nothing to undo.
    pub fn undo(&mut self) -> Option<Edit> {
        let edit = self.undo.pop()?;
        self.redo.push(edit);
        Some(edit)
    }

    /// Make the last undone edit again.
    ///
    /// # Returns
    ///
    /// The edit whose `after` placement to restore, or `None` when there
    /// is nothing to redo.
    pub fn redo(&mut self) -> Option<Edit> {
        let edit = self.redo.pop()?;
        self.undo.push(edit);
        Some(edit)
    }

    /// Whether there is an edit to undo.
    #[must_use]
    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    /// Whether there is an edit to redo.
    #[must_use]
    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use layerforge_core::{ModelObject, TriangleMesh};

    use super::*;

    fn close(a: Vec3, b: Vec3) -> bool {
        a.distance(b) < 1e-4
    }

    fn bounds() -> Aabb {
        Aabb {
            min: Vec3::new(10.0, 20.0, 0.0),
            max: Vec3::new(30.0, 40.0, 10.0),
        }
    }

    #[test]
    fn the_pivot_is_the_middle_of_the_bottom() {
        assert_eq!(pivot(&bounds()), Vec3::new(20.0, 30.0, 0.0));
    }

    #[test]
    fn a_placement_turns_and_scales_about_the_pivot_then_moves() {
        let centre = pivot(&bounds());
        let placement = Placement {
            offset: Vec3::new(5.0, 0.0, 0.0),
            angle: std::f32::consts::FRAC_PI_2,
            scale: 2.0,
        };

        let transform = placement.transform(centre);

        // The pivot only moves; a point 10 mm in +X turns to +Y, twice as far.
        assert!(close(
            transform.transform_point3(centre),
            centre + placement.offset
        ));
        let east = centre + Vec3::new(10.0, 0.0, 0.0);
        assert!(close(
            transform.transform_point3(east),
            centre + Vec3::new(5.0, 20.0, 0.0)
        ));
        assert_eq!(Placement::default().transform(centre), Affine3A::IDENTITY);
    }

    #[test]
    fn a_turned_box_grows_to_hold_its_corners() {
        let quarter = Placement {
            angle: std::f32::consts::FRAC_PI_4,
            ..Placement::default()
        };

        let turned = transformed_bounds(&bounds(), &quarter.transform(pivot(&bounds())));

        let half_diagonal = 10.0 * std::f32::consts::SQRT_2;
        assert!(close(
            turned.min,
            Vec3::new(20.0 - half_diagonal, 30.0 - half_diagonal, 0.0)
        ));
        assert!((turned.max.z - 10.0).abs() < 1e-4);
    }

    #[test]
    fn the_placed_model_has_moved_meshes_and_the_loaded_one_does_not() {
        let mesh = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]])
            .expect("valid triangle");
        let model = Model {
            objects: vec![ModelObject::from_mesh("a", mesh)],
            ..Model::default()
        };
        let moved = Affine3A::from_translation(Vec3::new(0.0, 0.0, 5.0));

        let placed = placed_model(&model, &[moved]);

        assert_eq!(
            placed.objects[0].parts[0].mesh.vertices()[0],
            Vec3::new(0.0, 0.0, 5.0)
        );
        assert_eq!(model.objects[0].parts[0].mesh.vertices()[0], Vec3::ZERO);
    }

    #[test]
    fn undo_and_redo_walk_the_edits_and_a_new_edit_drops_the_redo() {
        let mut history = History::default();
        let moved = Placement {
            offset: Vec3::X,
            ..Placement::default()
        };
        let first = Edit {
            object: 0,
            before: Placement::default(),
            after: moved,
        };
        history.record(first);
        history.record(Edit {
            object: 1,
            before: moved,
            after: moved,
        });

        assert!(history.can_undo());
        assert_eq!(history.undo(), Some(first));
        assert_eq!(history.undo(), None);
        assert_eq!(history.redo(), Some(first));
        history.undo();
        history.record(Edit { object: 2, ..first });
        assert!(!history.can_redo());
        assert_eq!(history.redo(), None);
    }
}
