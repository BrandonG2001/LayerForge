//! Multi-object models, as loaded from a file: objects made of parts, the
//! plates they sit on, and the print settings saved with a project.

use std::collections::BTreeMap;

use glam::Vec3;

use crate::{CoreError, TriangleMesh};

/// One print setting's value, kept as text until the slicer interprets it.
///
/// Settings that differ per extruder or filament are lists.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SettingValue {
    /// A single value, such as `"0.2"` or `"15%"`.
    Single(String),
    /// One value per extruder or filament slot.
    List(Vec<String>),
}

/// The bed's lowest and highest X and Y in mm when a project does not give
/// `printable_area`: a 220 mm square.
pub const DEFAULT_BED: [f64; 4] = [0.0, 0.0, 220.0, 220.0];

/// How far apart plates sit in a project's shared coordinates, as a
/// multiple of the bed's width (across) and depth (down). Observed in
/// Creality Print projects on a 260 mm bed: plates 312 mm apart.
const PLATE_PITCH: f64 = 1.2;

/// Where a plate's bed sits in a project file's shared coordinates.
///
/// Creality Print saves every plate's objects in one coordinate system,
/// with the plates in a square-ish grid: as many columns as the square root
/// of the plate count, rounded up, filled along +X, rows going down -Y.
/// Observed with two plates (one row) and four (two by two).
///
/// # Arguments
///
/// * `bed` - The bed's `[low_x, low_y, high_x, high_y]` in mm.
/// * `plate` - The plate's index, 0 for the first.
/// * `plates` - How many plates the project has.
///
/// # Returns
///
/// The shift from bed coordinates to the plate's, in mm.
///
/// # Examples
///
/// ```
/// use layerforge_core::glam::Vec3;
/// use layerforge_core::plate_origin;
///
/// let bed = [0.0, 0.0, 260.0, 260.0];
/// // Four plates: two columns, so the third starts the second row.
/// assert_eq!(plate_origin(bed, 1, 4), Vec3::new(312.0, 0.0, 0.0));
/// assert_eq!(plate_origin(bed, 2, 4), Vec3::new(0.0, -312.0, 0.0));
/// ```
#[must_use]
pub fn plate_origin(bed: [f64; 4], plate: usize, plates: usize) -> Vec3 {
    let plates = plates.max(1);
    // The smallest column count whose square holds every plate.
    let root = plates.isqrt();
    let columns = if root * root < plates { root + 1 } else { root };
    // Plate counts and bed sizes are small; the casts lose nothing.
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    let step = |index: usize, size: f64| (size * PLATE_PITCH * index as f64) as f32;
    Vec3::new(
        step(plate % columns, bed[2] - bed[0]),
        // `0.0 - y` rather than `-y`: negating 0.0 gives -0.0, which
        // files would print as "-0".
        0.0 - step(plate / columns, bed[3] - bed[1]),
        0.0,
    )
}

/// Named print settings, in key order.
///
/// Used for a project's full settings and for per-object or per-part
/// overrides.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Settings {
    // `BTreeMap` (a sorted map) keeps iteration and saved files in key
    // order, so output is the same on every run.
    values: BTreeMap<String, SettingValue>,
}

impl Settings {
    /// Look up a setting.
    ///
    /// # Arguments
    ///
    /// * `key` - Setting name, such as `"layer_height"`.
    ///
    /// # Returns
    ///
    /// The value, or `None` if the setting is not present.
    #[must_use]
    pub fn get(&self, key: &str) -> Option<&SettingValue> {
        self.values.get(key)
    }

    /// The setting's value if it is a single value, or the first entry of a
    /// list.
    ///
    /// # Arguments
    ///
    /// * `key` - Setting name.
    ///
    /// # Returns
    ///
    /// The text, or `None` if the setting is absent or an empty list.
    #[must_use]
    pub fn first(&self, key: &str) -> Option<&str> {
        match self.values.get(key)? {
            SettingValue::Single(value) => Some(value),
            SettingValue::List(values) => values.first().map(String::as_str),
        }
    }

    /// Add or replace a setting.
    ///
    /// # Arguments
    ///
    /// * `key` - Setting name.
    /// * `value` - The new value.
    ///
    /// # Returns
    ///
    /// The previous value, if there was one.
    pub fn insert(&mut self, key: impl Into<String>, value: SettingValue) -> Option<SettingValue> {
        self.values.insert(key.into(), value)
    }

    /// Remove a setting.
    ///
    /// # Arguments
    ///
    /// * `key` - Setting name.
    ///
    /// # Returns
    ///
    /// The value it had, if it was present.
    pub fn remove(&mut self, key: &str) -> Option<SettingValue> {
        self.values.remove(key)
    }

    /// Add or replace every setting of `overrides`.
    ///
    /// # Arguments
    ///
    /// * `overrides` - Settings that win over these.
    pub fn apply(&mut self, overrides: &Settings) {
        for (key, value) in &overrides.values {
            self.values.insert(key.clone(), value.clone());
        }
    }

    /// Every setting, in key order.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &SettingValue)> {
        self.values.iter().map(|(key, value)| (key.as_str(), value))
    }

    /// Number of settings.
    #[must_use]
    pub fn len(&self) -> usize {
        self.values.len()
    }

    /// Whether there are no settings.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// The bed's lowest and highest X and Y in mm, from the corners listed
    /// in `printable_area` (`0x0`, `220x0` and so on).
    ///
    /// # Returns
    ///
    /// `[low_x, low_y, high_x, high_y]`, or [`DEFAULT_BED`] when the setting
    /// is missing or names fewer than three readable corners.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::{SettingValue, Settings};
    ///
    /// let mut settings = Settings::default();
    /// let corners = ["0x0", "300x0", "300x250", "0x250"].map(String::from);
    /// settings.insert("printable_area", SettingValue::List(corners.to_vec()));
    /// assert_eq!(settings.bed_bounds(), [0.0, 0.0, 300.0, 250.0]);
    /// ```
    #[must_use]
    pub fn bed_bounds(&self) -> [f64; 4] {
        let corners: Vec<(f64, f64)> = match self.get("printable_area") {
            Some(SettingValue::List(corners)) => corners
                .iter()
                .filter_map(|corner| {
                    let (x, y) = corner.split_once('x')?;
                    Some((x.trim().parse().ok()?, y.trim().parse().ok()?))
                })
                .collect(),
            _ => Vec::new(),
        };
        if corners.len() < 3 {
            return DEFAULT_BED;
        }
        corners.iter().fold(
            [f64::MAX, f64::MAX, f64::MIN, f64::MIN],
            |[low_x, low_y, high_x, high_y], &(x, y)| {
                [low_x.min(x), low_y.min(y), high_x.max(x), high_y.max(y)]
            },
        )
    }
}

/// What a part of an object does when slicing.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub enum PartKind {
    /// Printed geometry.
    #[default]
    Normal,
    /// Removed from the object's normal parts.
    NegativeVolume,
    /// Not printed; applies its settings to the region it covers.
    Modifier,
    /// Not printed; no supports are generated inside it.
    SupportBlocker,
    /// Not printed; supports are always generated inside it.
    SupportEnforcer,
}

/// One part of an object, positioned in build-plate coordinates.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ObjectPart {
    /// Display name.
    pub name: String,
    /// What the part does.
    pub kind: PartKind,
    /// Geometry in millimetres, with any placement transform applied.
    pub mesh: TriangleMesh,
    /// Settings that override the object's for this part.
    pub settings: Settings,
}

/// One named object in a model, made of one or more parts.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ModelObject {
    /// Display name, from the file or its file name.
    pub name: String,
    /// Parts in file order.
    pub parts: Vec<ObjectPart>,
    /// Settings that override the project's for this object.
    pub settings: Settings,
}

impl ModelObject {
    /// An object with one normal part holding `mesh`, named like the object.
    ///
    /// # Arguments
    ///
    /// * `name` - Object (and part) name.
    /// * `mesh` - The geometry, in plate millimetres.
    ///
    /// # Returns
    ///
    /// The object, with no settings.
    #[must_use]
    pub fn from_mesh(name: impl Into<String>, mesh: TriangleMesh) -> Self {
        let name = name.into();
        Self {
            parts: vec![ObjectPart {
                name: name.clone(),
                kind: PartKind::Normal,
                mesh,
                settings: Settings::default(),
            }],
            name,
            settings: Settings::default(),
        }
    }

    /// The settings in force where some of this object's parts apply:
    /// the project's, then the object's, then each part's in turn.
    ///
    /// # Arguments
    ///
    /// * `project` - The project's settings.
    /// * `parts` - Indices of the parts whose settings apply, in order, such
    ///   as a region from [`crate::SlicedObject::regions`]. Indices out of
    ///   range are skipped.
    ///
    /// # Returns
    ///
    /// The combined settings.
    #[must_use]
    pub fn region_settings(&self, project: &Settings, parts: &[usize]) -> Settings {
        let mut settings = project.clone();
        settings.apply(&self.settings);
        for part in parts.iter().filter_map(|&index| self.parts.get(index)) {
            settings.apply(&part.settings);
        }
        settings
    }

    /// All normal parts merged into one mesh: the geometry that prints.
    /// Negative volumes are not subtracted.
    ///
    /// # Returns
    ///
    /// The merged mesh.
    ///
    /// # Errors
    ///
    /// Returns [`CoreError::MeshTooLarge`] if the merged mesh would have more
    /// than `u32::MAX` vertices or corners.
    pub fn printable_mesh(&self) -> Result<TriangleMesh, CoreError> {
        let mut merged = TriangleMesh::default();
        for part in self
            .parts
            .iter()
            .filter(|part| part.kind == PartKind::Normal)
        {
            merged.append(&part.mesh)?;
        }
        Ok(merged)
    }
}

/// A build plate and the objects placed on it.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Plate {
    /// Display name; may be empty.
    pub name: String,
    /// Whether the plate is locked against arranging.
    pub locked: bool,
    /// Indices into [`Model::objects`] of the objects on this plate.
    pub objects: Vec<usize>,
}

/// Everything loaded from one model file.
///
/// STL, OBJ and STEP files load as a single object. 3MF files keep each
/// build item as its own object, and slicer project files add plates and
/// settings.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Model {
    /// Objects in file order.
    pub objects: Vec<ModelObject>,
    /// Build plates; empty when the file has none.
    pub plates: Vec<Plate>,
    /// The project's print settings (printer, process and filament);
    /// empty when the file has none.
    pub settings: Settings,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plates_fill_a_square_grid_row_by_row() {
        let bed = [0.0, 0.0, 100.0, 50.0];
        let spots: Vec<Vec3> = (0..5).map(|plate| plate_origin(bed, plate, 5)).collect();

        // Five plates: three columns, two rows.
        assert_eq!(
            spots,
            [
                Vec3::ZERO,
                Vec3::new(120.0, 0.0, 0.0),
                Vec3::new(240.0, 0.0, 0.0),
                Vec3::new(0.0, -60.0, 0.0),
                Vec3::new(120.0, -60.0, 0.0),
            ]
        );
        assert_eq!(plate_origin(bed, 1, 2), Vec3::new(120.0, 0.0, 0.0));
        assert_eq!(plate_origin(bed, 0, 0), Vec3::ZERO);
        assert!(plate_origin(bed, 1, 2).y.is_sign_positive());
    }

    fn tetrahedron() -> TriangleMesh {
        TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        )
        .expect("valid tetrahedron")
    }

    #[test]
    fn a_bed_without_three_corners_is_the_default() {
        let mut settings = Settings::default();
        assert_eq!(settings.bed_bounds(), DEFAULT_BED);

        settings.insert(
            "printable_area",
            SettingValue::List(vec!["0x0".into(), "bad".into(), "300x250".into()]),
        );

        assert_eq!(settings.bed_bounds(), DEFAULT_BED);
    }

    #[test]
    fn settings_first_reads_single_and_list_values() {
        let mut settings = Settings::default();
        settings.insert("layer_height", SettingValue::Single("0.2".into()));
        settings.insert(
            "nozzle",
            SettingValue::List(vec!["0.4".into(), "0.6".into()]),
        );
        settings.insert("empty", SettingValue::List(Vec::new()));

        assert_eq!(settings.first("layer_height"), Some("0.2"));
        assert_eq!(settings.first("nozzle"), Some("0.4"));
        assert_eq!(settings.first("empty"), None);
        assert_eq!(settings.first("missing"), None);
        assert_eq!(settings.len(), 3);
    }

    #[test]
    fn settings_iterate_in_key_order() {
        let mut settings = Settings::default();
        for key in ["b", "c", "a"] {
            settings.insert(key, SettingValue::Single(String::new()));
        }

        let keys: Vec<&str> = settings.iter().map(|(key, _)| key).collect();

        assert_eq!(keys, ["a", "b", "c"]);
    }

    #[test]
    fn insert_returns_previous_value() {
        let mut settings = Settings::default();

        let first = settings.insert("k", SettingValue::Single("1".into()));
        let second = settings.insert("k", SettingValue::Single("2".into()));

        assert_eq!(first, None);
        assert_eq!(second, Some(SettingValue::Single("1".into())));
    }

    #[test]
    fn from_mesh_makes_one_normal_part() {
        let object = ModelObject::from_mesh("cube", tetrahedron());

        assert_eq!(object.parts.len(), 1);
        assert_eq!(object.parts[0].name, "cube");
        assert_eq!(object.parts[0].kind, PartKind::Normal);
    }

    #[test]
    fn printable_mesh_merges_only_normal_parts() {
        let mut object = ModelObject::from_mesh("cube", tetrahedron());
        object.parts.push(ObjectPart {
            kind: PartKind::Modifier,
            mesh: tetrahedron(),
            ..ObjectPart::default()
        });
        object.parts.push(object.parts[0].clone());

        let mesh = object.printable_mesh().expect("small meshes fit");

        assert_eq!(mesh.triangle_count(), 8);
    }

    #[test]
    fn region_settings_layer_project_object_then_parts() {
        let single = |value: &str| SettingValue::Single(value.into());
        let mut project = Settings::default();
        project.insert("wall_loops", single("2"));
        project.insert("layer_height", single("0.2"));
        let mut object = ModelObject::from_mesh("tet", tetrahedron());
        object.settings.insert("wall_loops", single("3"));
        for (name, loops) in [("a", "4"), ("b", "5")] {
            let mut settings = Settings::default();
            settings.insert("wall_loops", single(loops));
            object.parts.push(ObjectPart {
                name: name.into(),
                kind: PartKind::Modifier,
                mesh: tetrahedron(),
                settings,
            });
        }

        let object_only = object.region_settings(&project, &[]);
        let stacked = object.region_settings(&project, &[2, 1, 99]);

        assert_eq!(object_only.first("wall_loops"), Some("3"));
        assert_eq!(object_only.first("layer_height"), Some("0.2"));
        assert_eq!(stacked.first("wall_loops"), Some("4"));
        assert_eq!(project.first("wall_loops"), Some("2"));
    }
}
