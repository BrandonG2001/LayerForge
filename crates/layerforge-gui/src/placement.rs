//! Where each object stands on the bed: a tilt (from orienting), then a
//! move, a turn about the vertical and a uniform scale on top of the mesh
//! as loaded, with undo and redo.
//!
//! Keeping the loaded mesh and the placement apart makes undo exact (no
//! rounding builds up from applying and reversing transforms) and lets the
//! GPU show a drag by changing one matrix.

use layerforge_core::glam::{Affine3A, Quat, Vec3};
use layerforge_core::{Aabb, Model, Plate, SettingValue};

/// The smallest and largest scale a drag may reach.
pub const SCALE_RANGE: (f32, f32) = (0.01, 100.0);

/// How an object is tilted, moved, turned and scaled from where it loaded.
///
/// The tilt applies first, about the origin; `base` is the box round the
/// tilted mesh. The turn and the scale are about the pivot, the middle of
/// the bottom of `base`, so the object keeps standing where it stands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placement {
    /// The rotation that orients the object, before anything else.
    pub tilt: Quat,
    /// The box round the mesh once tilted, before the move, turn and scale.
    pub base: Aabb,
    /// Movement in mm.
    pub offset: Vec3,
    /// Turn about the vertical through the pivot, in radians,
    /// anticlockwise seen from above.
    pub angle: f32,
    /// Uniform scale factor.
    pub scale: f32,
}

impl Default for Placement {
    /// No tilt, move, turn or scale, about the origin.
    fn default() -> Self {
        Self::new(Aabb {
            min: Vec3::ZERO,
            max: Vec3::ZERO,
        })
    }
}

impl Placement {
    /// An object where it loaded.
    ///
    /// # Arguments
    ///
    /// * `bounds` - The box round the object as loaded.
    ///
    /// # Returns
    ///
    /// The placement that leaves the object as it is.
    #[must_use]
    pub fn new(bounds: Aabb) -> Self {
        Self {
            tilt: Quat::IDENTITY,
            base: bounds,
            offset: Vec3::ZERO,
            angle: 0.0,
            scale: 1.0,
        }
    }

    /// The point the object turns and scales about: the middle of the
    /// bottom of the tilted box, before the move.
    #[must_use]
    pub fn pivot(&self) -> Vec3 {
        let centre = self.base.center();
        Vec3::new(centre.x, centre.y, self.base.min.z)
    }

    /// The transform from loaded to placed positions.
    ///
    /// # Returns
    ///
    /// The tilt, then scale and turn about the pivot, then the move.
    #[must_use]
    pub fn transform(&self) -> Affine3A {
        self.upright_transform() * Affine3A::from_quat(self.tilt)
    }

    /// The box round the placed object.
    ///
    /// # Returns
    ///
    /// The tilted box moved, turned and scaled: exact for an object only
    /// moved and scaled, a little loose once turned.
    #[must_use]
    pub fn bounds(&self) -> Aabb {
        transformed_bounds(&self.base, &self.upright_transform())
    }

    /// The same placement with the object's bottom on the bed (Z = 0).
    #[must_use]
    pub fn on_bed(mut self) -> Self {
        self.offset.z = -self.base.min.z;
        self
    }

    /// Scale and turn about the pivot, then move: everything after the
    /// tilt.
    fn upright_transform(&self) -> Affine3A {
        let pivot = self.pivot();
        Affine3A::from_scale_rotation_translation(
            Vec3::splat(self.scale),
            Quat::from_rotation_z(self.angle),
            pivot + self.offset,
        ) * Affine3A::from_translation(-pivot)
    }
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

/// One object's placement before and after an edit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Change {
    /// The object's index.
    pub object: usize,
    /// Its placement before.
    pub before: Placement,
    /// Its placement after.
    pub after: Placement,
}

/// The plates, and which objects each holds, before and after an edit.
#[derive(Debug, Clone, PartialEq)]
pub struct PlateChange {
    /// The plates before.
    pub before: Vec<Plate>,
    /// The plates after.
    pub after: Vec<Plate>,
}

/// One project setting before and after an edit; `None` is unset.
#[derive(Debug, Clone, PartialEq)]
pub struct SettingChange {
    /// The setting's key.
    pub key: String,
    /// Its value before.
    pub before: Option<SettingValue>,
    /// Its value after.
    pub after: Option<SettingValue>,
}

/// Changes made together, undone and redone together: one drag, every
/// object an arrange moved and the plates it added, a plate added, or a
/// setting changed.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Edit {
    /// The placement changes, at most one per object.
    pub changes: Vec<Change>,
    /// The plates' change, if they changed.
    pub plates: Option<PlateChange>,
    /// The setting's change, if one changed.
    pub setting: Option<SettingChange>,
}

impl Edit {
    /// The setting change, when that is all the edit is.
    fn only_setting(&self) -> Option<&SettingChange> {
        self.setting
            .as_ref()
            .filter(|_| self.changes.is_empty() && self.plates.is_none())
    }
}

/// The edits that can be undone, and those undone that can be redone.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct History {
    undo: Vec<Edit>,
    redo: Vec<Edit>,
}

impl History {
    /// Record an edit that has been made; it clears what could be redone.
    /// Changes that change nothing are dropped, and an edit left empty is
    /// not recorded.
    ///
    /// # Arguments
    ///
    /// * `edit` - The edit.
    ///
    /// Changes to one setting in a row join into one edit, so typing a
    /// value or dragging it undoes in one step.
    pub fn record(&mut self, mut edit: Edit) {
        edit.changes.retain(|change| change.before != change.after);
        // `take_if` empties the option when the closure says so, like
        // popping a value that turns out to be a no-op.
        edit.plates.take_if(|plates| plates.before == plates.after);
        edit.setting
            .take_if(|setting| setting.before == setting.after);
        if edit.changes.is_empty() && edit.plates.is_none() && edit.setting.is_none() {
            return;
        }
        self.redo.clear();
        let joins = self.undo.last().is_some_and(|last| {
            last.only_setting()
                .zip(edit.only_setting())
                .is_some_and(|(last, new)| last.key == new.key)
        });
        if !joins {
            self.undo.push(edit);
            return;
        }
        if let (Some(joined), Some(new)) = (
            self.undo.last_mut().and_then(|last| last.setting.as_mut()),
            edit.setting,
        ) {
            joined.after = new.after;
            if joined.before == joined.after {
                self.undo.pop();
            }
        }
    }

    /// Take back the last edit.
    ///
    /// # Returns
    ///
    /// The edit whose `before` placements and plates to restore, or `None` when there
    /// is nothing to undo.
    pub fn undo(&mut self) -> Option<&Edit> {
        let edit = self.undo.pop()?;
        self.redo.push(edit);
        self.redo.last()
    }

    /// Make the last undone edit again.
    ///
    /// # Returns
    ///
    /// The edit whose `after` placements and plates to restore, or `None` when there
    /// is nothing to redo.
    pub fn redo(&mut self) -> Option<&Edit> {
        let edit = self.redo.pop()?;
        self.undo.push(edit);
        self.undo.last()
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

    fn placement() -> Placement {
        Placement::new(Aabb {
            min: Vec3::new(10.0, 20.0, 0.0),
            max: Vec3::new(30.0, 40.0, 10.0),
        })
    }

    #[test]
    fn the_pivot_is_the_middle_of_the_bottom() {
        assert_eq!(placement().pivot(), Vec3::new(20.0, 30.0, 0.0));
    }

    #[test]
    fn a_placement_turns_and_scales_about_the_pivot_then_moves() {
        let centre = placement().pivot();
        let placed = Placement {
            offset: Vec3::new(5.0, 0.0, 0.0),
            angle: std::f32::consts::FRAC_PI_2,
            scale: 2.0,
            ..placement()
        };

        let transform = placed.transform();

        // The pivot only moves; a point 10 mm in +X turns to +Y, twice as far.
        assert!(close(
            transform.transform_point3(centre),
            centre + placed.offset
        ));
        let east = centre + Vec3::new(10.0, 0.0, 0.0);
        assert!(close(
            transform.transform_point3(east),
            centre + Vec3::new(5.0, 20.0, 0.0)
        ));
        assert_eq!(placement().transform(), Affine3A::IDENTITY);
    }

    #[test]
    fn the_tilt_comes_first_and_the_base_box_is_its_frame() {
        let tilt = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
        // A point at the top of a 10 mm tall box at the origin tilts to
        // y = -10; the tilted box spans y -10 to 0 and z 0 to 10.
        let tilted = Placement {
            tilt,
            ..Placement::new(Aabb {
                min: Vec3::new(0.0, -10.0, 0.0),
                max: Vec3::new(10.0, 0.0, 10.0),
            })
        };

        let point = tilted
            .transform()
            .transform_point3(Vec3::new(0.0, 0.0, 10.0));

        assert!(close(point, Vec3::new(0.0, -10.0, 0.0)));
        assert_eq!(tilted.bounds(), tilted.base);
    }

    #[test]
    fn a_turned_box_grows_to_hold_its_corners_and_drops_onto_the_bed() {
        let quarter = Placement {
            angle: std::f32::consts::FRAC_PI_4,
            offset: Vec3::new(0.0, 0.0, 7.0),
            ..placement()
        };

        let turned = quarter.bounds();

        let half_diagonal = 10.0 * std::f32::consts::SQRT_2;
        assert!(close(
            turned.min,
            Vec3::new(20.0 - half_diagonal, 30.0 - half_diagonal, 7.0)
        ));
        assert!(quarter.on_bed().bounds().min.z.abs() < 1e-5);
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
    fn edits_of_one_setting_in_a_row_join_and_cancel_out() {
        let value = |text: &str| Some(SettingValue::Single(text.into()));
        let set = |key: &str, before, after| Edit {
            setting: Some(SettingChange {
                key: key.into(),
                before,
                after,
            }),
            ..Edit::default()
        };
        let mut history = History::default();

        history.record(set("wall_loops", None, value("3")));
        history.record(set("wall_loops", value("3"), value("4")));
        history.record(set("layer_height", None, value("0.1")));

        assert_eq!(
            history.undo(),
            Some(&set("layer_height", None, value("0.1")))
        );
        assert_eq!(history.undo(), Some(&set("wall_loops", None, value("4"))));
        assert!(!history.can_undo());
        // Back where it started: the joined edit drops out.
        history.redo();
        history.record(set("wall_loops", value("4"), None));
        assert!(!history.can_undo());
    }

    #[test]
    fn undo_and_redo_walk_whole_edits_and_a_new_edit_drops_the_redo() {
        let mut history = History::default();
        let moved = Placement {
            offset: Vec3::X,
            ..Placement::default()
        };
        let change = |object| Change {
            object,
            before: Placement::default(),
            after: moved,
        };
        let both = Edit {
            changes: vec![change(0), change(1)],
            ..Edit::default()
        };
        history.record(both.clone());
        // Nothing changes: not recorded.
        history.record(Edit {
            changes: vec![Change {
                object: 1,
                before: moved,
                after: moved,
            }],
            plates: Some(PlateChange {
                before: vec![Plate::default()],
                after: vec![Plate::default()],
            }),
            setting: None,
        });

        assert!(history.can_undo());
        assert_eq!(history.undo(), Some(&both));
        assert_eq!(history.undo(), None);
        assert_eq!(history.redo(), Some(&both));
        history.undo();
        // Adding a plate is an edit of its own.
        let added = Edit {
            plates: Some(PlateChange {
                before: vec![Plate::default()],
                after: vec![Plate::default(); 2],
            }),
            ..Edit::default()
        };
        history.record(added.clone());
        assert!(!history.can_redo());
        assert_eq!(history.redo(), None);
        assert_eq!(history.undo(), Some(&added));
    }
}
