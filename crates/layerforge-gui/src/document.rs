//! The open model: its objects as loaded, the plates they sit on, where
//! each now stands, and the edits that can be undone.
//!
//! Placements are in bed coordinates: every plate's objects stand on the
//! same bed, as the model holds them. The 3D view shows the plates in a
//! grid as a project file keeps them ([`plate_origin`]), so drawing and
//! picking use world transforms that add each plate's shift.

use std::path::{Path, PathBuf};

use layerforge_core::catalogue::with_defaults;
use layerforge_core::glam::{Affine3A, Vec2, Vec3};
use layerforge_core::{
    Aabb, Model, ModelObject, PartKind, Plate, SettingValue, Settings, TriangleMesh, plate_origin,
};
use layerforge_io::{IoError, write_model};
use rayon::prelude::{IntoParallelRefIterator, ParallelIterator};

use crate::arrange::{SPACING, arrange};
use crate::loader::{Loaded, ObjectSummary};
use crate::orient::best_tilt;
use crate::placement::{
    Change, Edit, History, Placement, PlateChange, SettingChange, placed_model,
};

/// How far, in mm, an object may sit off the bed's surface or past its
/// edge and still count as on the bed.
const ON_BED_TOLERANCE: f32 = 0.01;

/// How an arrange went.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Arranged {
    /// How many plates the objects now cover: the one arranged and any
    /// added for what did not fit on it.
    pub plates: usize,
    /// Whether every object lies on its bed.
    pub fits: bool,
}

/// A model being arranged on its plates.
#[derive(Debug)]
pub struct Document {
    path: PathBuf,
    model: Model,
    objects: Vec<ObjectSummary>,
    placements: Vec<Placement>,
    /// Always at least one; every object is on exactly one.
    plates: Vec<Plate>,
    bed: [f64; 4],
    history: History,
    /// Counts changes, so a slice can tell whether it is still current.
    revision: u64,
}

impl Document {
    /// A freshly loaded model, every object where it loaded.
    ///
    /// Objects keep the plates the file gives them; one on no plate goes
    /// on the first, and a file without plates has one holding everything.
    ///
    /// # Arguments
    ///
    /// * `path` - The file it came from.
    /// * `loaded` - The model and its summaries from the loader.
    ///
    /// # Returns
    ///
    /// The document, on the bed the project's settings give, with nothing
    /// to undo.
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
            plates: plates_of(&loaded.model),
            bed: loaded.model.settings.bed_bounds(),
            objects: loaded.objects,
            model: loaded.model,
            history: History::default(),
            revision: 0,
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

    /// The project's print settings.
    #[must_use]
    pub fn settings(&self) -> &Settings {
        &self.model.settings
    }

    /// Set or unset a project setting, as an edit; edits of one setting in
    /// a row undo together. Changing the bed's shape moves the plates.
    ///
    /// # Arguments
    ///
    /// * `key` - The setting's key.
    /// * `value` - Its new value, or `None` to unset it so the default
    ///   applies.
    pub fn set_setting(&mut self, key: &str, value: Option<SettingValue>) {
        let before = self.write_setting(key, value.clone());
        self.history.record(Edit {
            setting: Some(SettingChange {
                key: key.to_owned(),
                before,
                after: value,
            }),
            ..Edit::default()
        });
    }

    /// The bed every plate has, `[low_x, low_y, high_x, high_y]` in mm.
    #[must_use]
    pub fn bed(&self) -> [f64; 4] {
        self.bed
    }

    /// The plates, in order, each with the objects on it.
    #[must_use]
    pub fn plates(&self) -> &[Plate] {
        &self.plates
    }

    /// The plate an object is on.
    ///
    /// # Arguments
    ///
    /// * `object` - The object's index.
    ///
    /// # Returns
    ///
    /// The plate's index, or `None` for an index past the last object.
    #[must_use]
    pub fn plate_of(&self, object: usize) -> Option<usize> {
        self.plates
            .iter()
            .position(|plate| plate.objects.contains(&object))
    }

    /// Where a plate's bed lies in the 3D view.
    ///
    /// # Arguments
    ///
    /// * `plate` - The plate's index; plates sit in a grid.
    ///
    /// # Returns
    ///
    /// The bed's `[low_x, low_y, high_x, high_y]` in view mm.
    #[must_use]
    pub fn plate_bed(&self, plate: usize) -> [f64; 4] {
        let shift = self.plate_shift(plate);
        let (x, y) = (f64::from(shift.x), f64::from(shift.y));
        let [low_x, low_y, high_x, high_y] = self.bed;
        [low_x + x, low_y + y, high_x + x, high_y + y]
    }

    /// The plate whose bed, in the 3D view, holds a point.
    ///
    /// # Arguments
    ///
    /// * `point` - A point in view mm; only X and Y count.
    ///
    /// # Returns
    ///
    /// The plate's index, or `None` off every bed.
    #[must_use]
    pub fn plate_at(&self, point: Vec3) -> Option<usize> {
        let (x, y) = (f64::from(point.x), f64::from(point.y));
        (0..self.plates.len()).find(|&plate| {
            let [low_x, low_y, high_x, high_y] = self.plate_bed(plate);
            (low_x..=high_x).contains(&x) && (low_y..=high_y).contains(&y)
        })
    }

    /// An object's placement on its bed.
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

    /// How far an object's plate sits from the first in the 3D view.
    ///
    /// # Arguments
    ///
    /// * `object` - The object's index.
    ///
    /// # Returns
    ///
    /// The shift in view mm; zero for an index past the last object.
    #[must_use]
    pub fn shift_of(&self, object: usize) -> Vec3 {
        self.plate_of(object)
            .map_or(Vec3::ZERO, |plate| self.plate_shift(plate))
    }

    /// A number that changes with every edit, undo and redo.
    ///
    /// # Returns
    ///
    /// The revision; equal revisions mean the same plates, placements and
    /// settings.
    #[must_use]
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// One plate's objects where they stand on its bed, ready to slice.
    ///
    /// # Arguments
    ///
    /// * `plate` - The plate, from 0.
    ///
    /// # Returns
    ///
    /// A model of the plate's objects with their placements applied, one
    /// plate holding them all, and the project's settings with every unset
    /// one filled in from the catalogue. Empty for a plate that does not
    /// exist.
    #[must_use]
    pub fn plate_model(&self, plate: usize) -> Model {
        let Some(chosen) = self.plates.get(plate) else {
            return Model::default();
        };
        // Each object's meshes are copied and moved on its own thread.
        let objects: Vec<ModelObject> = chosen
            .objects
            .par_iter()
            .filter_map(|&object| {
                let mut placed = self.model.objects.get(object)?.clone();
                let transform = self.placements.get(object)?.transform();
                for part in &mut placed.parts {
                    part.mesh.apply_transform(&transform);
                }
                Some(placed)
            })
            .collect();
        Model {
            plates: vec![Plate {
                objects: (0..objects.len()).collect(),
                ..chosen.clone()
            }],
            objects,
            settings: with_defaults(&self.model.settings),
        }
    }

    /// Every object's transform into the 3D view, in order: its placement
    /// on the bed, then its plate's shift.
    #[must_use]
    pub fn transforms(&self) -> Vec<Affine3A> {
        let mut shifts = vec![Vec3::ZERO; self.placements.len()];
        for (index, plate) in self.plates.iter().enumerate() {
            let shift = self.plate_shift(index);
            for &object in &plate.objects {
                shifts[object] = shift;
            }
        }
        self.placements
            .iter()
            .zip(shifts)
            .map(|(placement, shift)| Affine3A::from_translation(shift) * placement.transform())
            .collect()
    }

    /// The box round an object where it stands in the 3D view.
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
        let bounds = self.bed_bounds(object)?;
        let shift = self.shift_of(object);
        Some(Aabb {
            min: bounds.min + shift,
            max: bounds.max + shift,
        })
    }

    /// The box round a plate's objects in the 3D view.
    ///
    /// # Arguments
    ///
    /// * `plate` - The plate's index.
    ///
    /// # Returns
    ///
    /// The box, or `None` when the plate holds nothing with vertices.
    #[must_use]
    pub fn plate_bounds(&self, plate: usize) -> Option<Aabb> {
        self.plates
            .get(plate)?
            .objects
            .iter()
            .filter_map(|&object| self.placed_bounds(object))
            .reduce(Aabb::union)
    }

    /// The box round every object in the 3D view.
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
    /// # Returns
    ///
    /// `true` when nothing needs arranging to be printable.
    #[must_use]
    pub fn is_on_bed(&self) -> bool {
        (0..self.objects.len()).all(|object| self.stands_on_bed(object))
    }

    /// Give an object a new placement, as one edit that can be undone.
    ///
    /// # Arguments
    ///
    /// * `object` - The object's index; an index past the last object is
    ///   ignored.
    /// * `placement` - Its new placement.
    pub fn place(&mut self, object: usize, placement: Placement) {
        self.apply(vec![(object, placement)], None);
    }

    /// Lay a plate's objects out on the bed without overlaps, standing on
    /// it, as one edit that can be undone. What does not fit goes onto new
    /// plates after the last.
    ///
    /// # Arguments
    ///
    /// * `plate` - The plate's index.
    ///
    /// # Returns
    ///
    /// How it went, or `None` for a locked plate or one past the last.
    pub fn arrange(&mut self, plate: usize) -> Option<Arranged> {
        if self.plates.get(plate)?.locked {
            return None;
        }
        let (placements, plates, arranged) = self.arranged(plate);
        self.apply(placements, Some(plates));
        Some(arranged)
    }

    /// Bring every plate whose objects do not all stand on the bed onto
    /// it, as part of loading: with nothing to undo.
    ///
    /// A plate's objects move together, keeping their layout, when they fit
    /// on the bed that way; otherwise they are arranged, spilling onto new
    /// plates if need be.
    ///
    /// # Returns
    ///
    /// `None` when everything already stood on the bed; otherwise whether
    /// everything fits now.
    pub fn settle(&mut self) -> Option<bool> {
        let mut settled = None;
        // Plates an arrange adds below are laid out already.
        for plate in 0..self.plates.len() {
            let objects = &self.plates[plate].objects;
            if objects.iter().all(|&object| self.stands_on_bed(object)) {
                continue;
            }
            let group = objects
                .iter()
                .filter_map(|&object| self.bed_bounds(object))
                .reduce(Aabb::union);
            if let Some(group) = group {
                let [low_x, low_y, high_x, high_y] = self.bed;
                // Bed sizes are well inside f32's precision.
                #[allow(clippy::cast_possible_truncation)]
                let middle = Vec2::new(
                    f64::midpoint(low_x, high_x) as f32,
                    f64::midpoint(low_y, high_y) as f32,
                );
                let shift = (middle - group.center().truncate()).extend(0.0);
                for &object in objects {
                    let placement = &mut self.placements[object];
                    placement.offset += shift;
                    *placement = placement.on_bed();
                }
            }
            let mut fits = true;
            if !self.plates[plate]
                .objects
                .iter()
                .all(|&object| self.stands_on_bed(object))
            {
                let (placements, plates, arranged) = self.arranged(plate);
                for (object, placement) in placements {
                    self.placements[object] = placement;
                }
                self.plates = plates;
                fits = arranged.fits;
            }
            settled = Some(settled.unwrap_or(true) && fits);
        }
        settled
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
        self.apply(placements, None);
        turned
    }

    /// Add an empty plate after the last, as one edit.
    ///
    /// # Returns
    ///
    /// The new plate's index.
    pub fn add_plate(&mut self) -> usize {
        let mut plates = self.plates.clone();
        plates.push(Plate::default());
        self.apply(Vec::new(), Some(plates));
        self.plates.len() - 1
    }

    /// Remove an empty plate, as one edit. The last plate left stays.
    ///
    /// # Arguments
    ///
    /// * `plate` - The plate's index.
    ///
    /// # Returns
    ///
    /// Whether it was removed: `false` for a plate with objects on it, the
    /// only plate, or an index past the last.
    pub fn remove_plate(&mut self, plate: usize) -> bool {
        if self.plates.len() < 2 || !self.plates.get(plate).is_some_and(|p| p.objects.is_empty()) {
            return false;
        }
        let mut plates = self.plates.clone();
        plates.remove(plate);
        self.apply(Vec::new(), Some(plates));
        true
    }

    /// Lock a plate against arranging, or unlock it, as one edit.
    ///
    /// # Arguments
    ///
    /// * `plate` - The plate's index; one past the last is ignored.
    /// * `locked` - Whether to lock it.
    pub fn set_locked(&mut self, plate: usize, locked: bool) {
        let mut plates = self.plates.clone();
        if let Some(changed) = plates.get_mut(plate) {
            changed.locked = locked;
            self.apply(Vec::new(), Some(plates));
        }
    }

    /// Put an object on another plate, standing where it stood on the
    /// bed, as one edit.
    ///
    /// # Arguments
    ///
    /// * `object` - The object's index.
    /// * `plate` - The plate's index; one past the last adds a plate.
    ///
    /// # Returns
    ///
    /// Whether it moved: `false` for an index out of range or the plate
    /// it is on.
    pub fn move_to_plate(&mut self, object: usize, plate: usize) -> bool {
        let Some(from) = self.plate_of(object) else {
            return false;
        };
        if from == plate || plate > self.plates.len() {
            return false;
        }
        let mut plates = self.plates.clone();
        if plate == plates.len() {
            plates.push(Plate::default());
        }
        plates[from].objects.retain(|&other| other != object);
        let objects = &mut plates[plate].objects;
        // Kept in order: `partition_point` is a binary search for where
        // the index belongs.
        objects.insert(objects.partition_point(|&other| other < object), object);
        self.apply(Vec::new(), Some(plates));
        true
    }

    /// Take back the last edit.
    ///
    /// # Returns
    ///
    /// The first object whose placement the edit changed. `None` when
    /// there was nothing to undo, or the edit changed only plates or a
    /// setting.
    pub fn undo(&mut self) -> Option<usize> {
        let edit = self.history.undo()?;
        self.revision += 1;
        for change in &edit.changes {
            self.placements[change.object] = change.before;
        }
        if let Some(plates) = &edit.plates {
            self.plates.clone_from(&plates.before);
        }
        let first = edit.changes.first().map(|change| change.object);
        if let Some(setting) = edit.setting.clone() {
            self.write_setting(&setting.key, setting.before);
        }
        first
    }

    /// Make the last undone edit again.
    ///
    /// # Returns
    ///
    /// The first object whose placement the edit changed. `None` when
    /// there was nothing to redo, or the edit changed only plates or a
    /// setting.
    pub fn redo(&mut self) -> Option<usize> {
        let edit = self.history.redo()?;
        self.revision += 1;
        for change in &edit.changes {
            self.placements[change.object] = change.after;
        }
        if let Some(plates) = &edit.plates {
            self.plates.clone_from(&plates.after);
        }
        let first = edit.changes.first().map(|change| change.object);
        if let Some(setting) = edit.setting.clone() {
            self.write_setting(&setting.key, setting.after);
        }
        first
    }

    /// The undo and redo lists.
    #[must_use]
    pub fn history(&self) -> &History {
        &self.history
    }

    /// Save the model with every object where it now stands on its bed,
    /// and the plates.
    ///
    /// # Arguments
    ///
    /// * `path` - Where to write; `3mf` keeps the objects, plates and
    ///   settings, `stl` merges the meshes of every plate.
    ///
    /// # Errors
    ///
    /// Returns the [`IoError`] from `write_model`.
    pub fn save(&self, path: &Path) -> Result<(), IoError> {
        let transforms: Vec<Affine3A> = self.placements.iter().map(Placement::transform).collect();
        let mut placed = placed_model(&self.model, &transforms);
        placed.plates.clone_from(&self.plates);
        write_model(path, &placed)
    }

    /// Set or unset a setting without recording it, keeping the bed in
    /// step; returns the value it had.
    fn write_setting(&mut self, key: &str, value: Option<SettingValue>) -> Option<SettingValue> {
        self.revision += 1;
        let settings = &mut self.model.settings;
        let before = match value {
            Some(value) => settings.insert(key, value),
            None => settings.remove(key),
        };
        self.bed = settings.bed_bounds();
        before
    }

    /// Where a plate sits in the 3D view, from the first.
    ///
    /// # Arguments
    ///
    /// * `plate` - The plate, from 0.
    ///
    /// # Returns
    ///
    /// The shift in view mm from bed coordinates.
    #[must_use]
    pub fn plate_shift(&self, plate: usize) -> Vec3 {
        plate_origin(self.bed, plate, self.plates.len())
    }

    /// The box round an object where it stands on its bed.
    fn bed_bounds(&self, object: usize) -> Option<Aabb> {
        self.objects.get(object)?.bounds?;
        Some(self.placements.get(object)?.bounds())
    }

    /// Whether an object stands on the bed; one with no vertices does.
    fn stands_on_bed(&self, object: usize) -> bool {
        // A bed is at most a few metres across, well inside f32's precision.
        #[allow(clippy::cast_possible_truncation)]
        let [low_x, low_y, high_x, high_y] = self.bed.map(|side| side as f32);
        self.bed_bounds(object).is_none_or(|bounds| {
            bounds.min.z.abs() <= ON_BED_TOLERANCE
                && bounds.min.x >= low_x - ON_BED_TOLERANCE
                && bounds.min.y >= low_y - ON_BED_TOLERANCE
                && bounds.max.x <= high_x + ON_BED_TOLERANCE
                && bounds.max.y <= high_y + ON_BED_TOLERANCE
        })
    }

    /// Set placements and plates, and record them as one edit.
    fn apply(&mut self, placements: Vec<(usize, Placement)>, plates: Option<Vec<Plate>>) {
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
        let plates = plates.map(|after| PlateChange {
            before: std::mem::replace(&mut self.plates, after.clone()),
            after,
        });
        self.revision += 1;
        self.history.record(Edit {
            changes,
            plates,
            setting: None,
        });
    }

    /// A plate's objects with vertices moved to their packed spots on the
    /// bed, and the plates with what did not fit moved onto new ones.
    fn arranged(&self, plate: usize) -> (Vec<(usize, Placement)>, Vec<Plate>, Arranged) {
        let placed: Vec<(usize, Aabb)> = self.plates[plate]
            .objects
            .iter()
            .filter_map(|&object| Some((object, self.bed_bounds(object)?)))
            .collect();
        let sizes: Vec<Vec2> = placed
            .iter()
            .map(|(_, bounds)| bounds.size().truncate())
            .collect();
        let layout = arrange(&sizes, self.bed, SPACING);
        let placements = placed
            .iter()
            .zip(&layout.corners)
            .map(|(&(object, bounds), corner)| {
                let mut placement = self.placements[object];
                placement.offset += (*corner - bounds.min.truncate()).extend(0.0);
                (object, placement.on_bed())
            })
            .collect();
        let added = layout.plates.iter().max().copied().unwrap_or(0);
        let mut plates = self.plates.clone();
        let first_new = plates.len();
        plates.resize_with(first_new + added, Plate::default);
        for (&(object, _), &spill) in placed.iter().zip(&layout.plates) {
            if spill > 0 {
                plates[plate].objects.retain(|&other| other != object);
                plates[first_new + spill - 1].objects.push(object);
            }
        }
        (
            placements,
            plates,
            Arranged {
                plates: added + 1,
                fits: layout.fits,
            },
        )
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

/// The model's plates with every object on exactly one: the first plate
/// that lists it, else the first plate. Indexes past the last object and
/// repeats are dropped.
fn plates_of(model: &Model) -> Vec<Plate> {
    let mut home: Vec<Option<usize>> = vec![None; model.objects.len()];
    for (index, plate) in model.plates.iter().enumerate() {
        for &object in &plate.objects {
            if let Some(slot) = home.get_mut(object)
                && slot.is_none()
            {
                *slot = Some(index);
            }
        }
    }
    let mut plates: Vec<Plate> = model
        .plates
        .iter()
        .map(|plate| Plate {
            objects: Vec::new(),
            ..plate.clone()
        })
        .collect();
    if plates.is_empty() {
        plates.push(Plate::default());
    }
    for (object, plate) in home.into_iter().enumerate() {
        plates[plate.unwrap_or(0)].objects.push(object);
    }
    plates
}

#[cfg(test)]
mod tests {
    use layerforge_core::ModelObject;
    use layerforge_core::glam::{Quat, Vec3};

    use super::*;
    use crate::scene::{model_bounds, model_vertices};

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
        document_with_plates(meshes, Vec::new())
    }

    /// The default bed is 220 mm square.
    fn document_with_plates(meshes: Vec<TriangleMesh>, plates: Vec<Plate>) -> Document {
        let model = Model {
            objects: meshes
                .into_iter()
                .enumerate()
                .map(|(index, mesh)| ModelObject::from_mesh(format!("{index}"), mesh))
                .collect(),
            plates,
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
        assert!(!document.is_on_bed());

        assert_eq!(
            document.arrange(0),
            Some(Arranged {
                plates: 1,
                fits: true
            })
        );

        assert!(document.is_on_bed());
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
        assert!(!document.is_on_bed());
        assert!(!document.history().can_undo());
    }

    #[test]
    fn what_does_not_fit_is_arranged_onto_new_plates_in_one_undo() {
        // Five 100 mm cubes: four fit on a 220 mm bed.
        let big = || cuboid(Vec3::ZERO, Vec3::splat(100.0));
        let mut document = document((0..5).map(|_| big()).collect());

        assert_eq!(
            document.arrange(0),
            Some(Arranged {
                plates: 2,
                fits: true
            })
        );

        assert_eq!(document.plates().len(), 2);
        assert_eq!(document.plates()[0].objects.len(), 4);
        assert_eq!(document.plates()[1].objects.len(), 1);
        assert!(document.is_on_bed());
        // The spilled cube shows on the second plate, 264 mm along.
        let spilled = document.plates()[1].objects[0];
        let shown = document.placed_bounds(spilled).expect("vertices");
        assert_eq!(document.plate_at(shown.center()), Some(1));
        document.undo();
        assert_eq!(document.plates().len(), 1);
        assert_eq!(document.plates()[0].objects, [0, 1, 2, 3, 4]);
    }

    #[test]
    fn a_locked_plate_is_not_arranged() {
        let mut document = document(vec![cube_at(-50.0)]);
        document.set_locked(0, true);

        assert_eq!(document.arrange(0), None);
        document.undo();
        assert!(document.arrange(0).is_some());
    }

    #[test]
    fn settling_on_load_leaves_nothing_to_undo() {
        let mut document = document(vec![cube_at(-500.0)]);

        assert_eq!(document.settle(), Some(true));

        assert!(document.is_on_bed());
        assert!(!document.history().can_undo());
        assert_eq!(document.settle(), None);
    }

    #[test]
    fn settling_moves_a_plate_as_one_keeping_its_layout() {
        // Two cubes 20 mm apart, both off the bed.
        let mut document = document(vec![cube_at(-500.0), cube_at(-480.0)]);

        assert_eq!(document.settle(), Some(true));

        let [a, b] = [0, 1].map(|object| document.placed_bounds(object).expect("vertices"));
        assert!((b.min.x - a.min.x - 20.0).abs() < 1e-4);
        assert!((a.min.x + b.max.x - 220.0).abs() < 1e-4, "centred");
    }

    #[test]
    fn objects_keep_their_plates_and_strays_go_on_the_first() {
        let plates = vec![
            Plate {
                objects: vec![1, 7],
                ..Plate::default()
            },
            Plate {
                objects: vec![1, 2],
                ..Plate::default()
            },
        ];

        let document = document_with_plates(vec![cube_at(0.0), cube_at(0.0), cube_at(0.0)], plates);

        let lists: Vec<&[usize]> = document
            .plates()
            .iter()
            .map(|p| p.objects.as_slice())
            .collect();
        assert_eq!(lists, [&[0, 1][..], &[2][..]]);
        assert_eq!(document.plate_of(2), Some(1));
        assert_eq!(document.shift_of(2), Vec3::new(264.0, 0.0, 0.0));
        assert_eq!(
            document.transforms()[2],
            Affine3A::from_translation(Vec3::new(264.0, 0.0, 0.0))
        );
    }

    #[test]
    fn four_plates_lie_in_a_two_by_two_grid() {
        let plates = (0..4)
            .map(|object| Plate {
                objects: vec![object],
                ..Plate::default()
            })
            .collect();
        let document = document_with_plates((0..4).map(|_| cube_at(0.0)).collect(), plates);

        // 1.2 beds of 220 mm apart, the second row below the first.
        assert_eq!(document.plate_bed(3), [264.0, -264.0, 484.0, -44.0]);
        assert_eq!(document.plate_at(Vec3::new(10.0, -200.0, 0.0)), Some(2));
        assert_eq!(document.plate_at(Vec3::new(240.0, 100.0, 0.0)), None);
        let shown = document.placed_bounds(3).expect("vertices");
        assert_eq!(document.plate_at(shown.center()), Some(3));
    }

    #[test]
    fn plates_are_added_moved_to_and_removed_with_undo() {
        let mut document = document(vec![cube_at(0.0), cube_at(20.0)]);

        assert_eq!(document.add_plate(), 1);
        assert!(!document.remove_plate(0), "plate 1 has objects");
        assert!(document.move_to_plate(1, 1));
        assert!(!document.move_to_plate(1, 1));
        // One past the last makes a plate.
        assert!(document.move_to_plate(0, 2));
        assert_eq!(document.plates().len(), 3);
        assert!(document.remove_plate(0));
        assert_eq!(document.plate_of(1), Some(0));
        assert_eq!(document.plate_of(0), Some(1));

        for _ in 0..4 {
            assert_eq!(document.undo(), None);
        }
        assert_eq!(document.plates().len(), 1);
        assert_eq!(document.plates()[0].objects, [0, 1]);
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
    fn saving_keeps_plates_and_reads_back_on_the_bed() {
        let mut document = document(vec![cube_at(0.0), cube_at(30.0)]);
        document.move_to_plate(1, 1);
        let path = std::env::temp_dir().join("layerforge-gui-document-plates.3mf");

        document.save(&path).expect("the 3MF saves");
        let saved = layerforge_io::read_model(&path).expect("the 3MF reads back");
        std::fs::remove_file(&path).expect("temporary file is removable");

        assert_eq!(saved.plates.len(), 2);
        assert_eq!(saved.plates[1].objects, [1]);
        let corner = saved.objects[1].parts[0].mesh.vertices()[0];
        assert!(corner.distance(Vec3::new(30.0, 0.0, 0.0)) < 1e-4);
    }

    #[test]
    fn a_setting_edit_undoes_and_a_new_bed_moves_the_plates() {
        let mut document = document(vec![cube_at(0.0)]);
        let single = |text: &str| Some(SettingValue::Single(text.into()));
        let bed = |size: &str| {
            Some(SettingValue::List(
                [
                    "0x0",
                    &format!("{size}x0"),
                    &format!("{size}x{size}"),
                    &format!("0x{size}"),
                ]
                .map(str::to_owned)
                .to_vec(),
            ))
        };

        document.set_setting("wall_loops", single("3"));
        document.set_setting("wall_loops", single("4"));
        document.set_setting("printable_area", bed("300"));

        assert_eq!(document.bed(), [0.0, 0.0, 300.0, 300.0]);
        assert_eq!(document.plate_bed(0)[2], 300.0);
        assert_eq!(document.undo(), None);
        assert_eq!(document.bed(), [0.0, 0.0, 220.0, 220.0]);
        document.undo();
        assert_eq!(document.settings().first("wall_loops"), None);
        assert!(!document.history().can_undo());
        document.redo();
        assert_eq!(document.settings().first("wall_loops"), Some("4"));
        document.set_setting("wall_loops", None);
        assert_eq!(document.settings().first("wall_loops"), None);
    }

    #[test]
    fn a_plate_model_holds_that_plates_objects_where_they_stand_and_slices() {
        let plates = vec![
            Plate {
                objects: vec![0],
                ..Plate::default()
            },
            Plate {
                objects: vec![1],
                ..Plate::default()
            },
        ];
        let mut document = document_with_plates(vec![cube_at(0.0), cube_at(50.0)], plates);
        let start = document.placement(1).expect("two objects");
        let before = document.revision();
        document.place(1, moved(start, 100.0));
        assert_ne!(document.revision(), before);

        let model = document.plate_model(1);

        assert_eq!(model.objects.len(), 1);
        assert_eq!(model.plates[0].objects, [0]);
        let bounds = model_bounds(&model).expect("the cube has vertices");
        // Placements move objects from where they loaded.
        assert_eq!(bounds.min.x, 150.0);
        assert_eq!(model.settings.first("layer_height"), Some("0.2"));
        assert_eq!(document.plate_model(2), Model::default());

        let sliced = crate::slicing::slice(&model, &layerforge_slicer::SliceMonitor::default())
            .expect("the cube slices");
        // 10 mm of 0.2 mm layers.
        assert_eq!(sliced.toolpaths.layers.len(), 50);
        assert_eq!(sliced.summary.layers, 50);
        let printed = &sliced.toolpaths.moves;
        assert!(
            printed
                .iter()
                .all(|line| line.to.x >= 149.0 && line.to.x <= 161.0)
        );
        assert!(sliced.gcode[printed[0].offset..].starts_with("G1 "));
        // Every feature the writer labels reads back as itself.
        assert!(
            printed
                .iter()
                .all(|line| line.kind != layerforge_gcode::LineKind::Custom)
        );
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
