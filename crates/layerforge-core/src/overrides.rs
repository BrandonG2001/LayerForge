//! Splitting each layer of an object by the settings that apply to it.
//!
//! An object's own settings apply everywhere in it. A normal part with
//! settings of its own overrides them inside that part, and a modifier part
//! overrides them inside its volume without being printed. Where several
//! overlap, all of their settings apply, later ones winning: parts before
//! modifiers, each in file order.

use rayon::prelude::*;

use crate::expolygon::{difference, intersection, union_each, union_regions};
use crate::{Coord, CoreError, ExPolygon, Layer, ModelObject, PartKind, slice_mesh, slice_object};

/// An object's layers, split into regions that share settings.
///
/// Region 0 always has no overrides beyond the object's own settings.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SlicedObject {
    /// The whole printed area of each layer.
    outline: Vec<Vec<ExPolygon>>,
    /// For each region, the parts whose settings apply, in the order they
    /// apply.
    regions: Vec<Vec<usize>>,
    /// The area of each region on each layer, `[layer][region]`. Empty when
    /// there is only region 0, whose area is then the outline.
    areas: Vec<Vec<Vec<ExPolygon>>>,
}

impl SlicedObject {
    /// The whole printed area of each layer, in layer order.
    #[must_use]
    pub fn outline(&self) -> &[Vec<ExPolygon>] {
        &self.outline
    }

    /// For each region, the indices of the object's parts whose settings
    /// apply there, in the order they apply. Region 0 has none.
    #[must_use]
    pub fn regions(&self) -> &[Vec<usize>] {
        &self.regions
    }

    /// The area of one region on one layer.
    ///
    /// # Arguments
    ///
    /// * `layer` - Layer index.
    /// * `region` - Region index, as in [`SlicedObject::regions`].
    ///
    /// # Returns
    ///
    /// The region's area, or nothing if either index is out of range.
    #[must_use]
    pub fn area(&self, layer: usize, region: usize) -> &[ExPolygon] {
        let area = if self.areas.is_empty() {
            (region == 0).then(|| self.outline.get(layer)).flatten()
        } else {
            self.areas.get(layer).and_then(|areas| areas.get(region))
        };
        area.map_or(&[], Vec::as_slice)
    }

    /// The area of every layer covered by some of the regions, merged.
    ///
    /// # Arguments
    ///
    /// * `keep` - Whether a region, by its index in
    ///   [`SlicedObject::regions`], is taken.
    ///
    /// # Returns
    ///
    /// Each layer's merged area, bottom up.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::{Coord, ModelObject, TriangleMesh, fixed_layers, slice_object_regions};
    /// use layerforge_core::glam::Vec3;
    ///
    /// let mesh = TriangleMesh::new(
    ///     vec![Vec3::ZERO, Vec3::X * 6.0, Vec3::Y * 6.0, Vec3::Z * 6.0],
    ///     vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]],
    /// )?;
    /// let object = ModelObject::from_mesh("tet", mesh);
    /// let mm = |value| Coord::from_mm(value).expect("in range");
    /// let layers = fixed_layers(mm(6.0), mm(0.2), mm(0.2))?;
    /// let sliced = slice_object_regions(&object, &layers, mm(0.0))?;
    ///
    /// assert_eq!(sliced.merged_areas(|_| true), sliced.outline());
    /// assert!(sliced.merged_areas(|_| false).iter().all(Vec::is_empty));
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    #[must_use]
    pub fn merged_areas(&self, keep: impl Fn(usize) -> bool) -> Vec<Vec<ExPolygon>> {
        let picked: Vec<usize> = (0..self.regions.len())
            .filter(|&index| keep(index))
            .collect();
        if picked.len() == self.regions.len() {
            return self.outline.clone();
        }
        (0..self.outline.len())
            .into_par_iter()
            .map(|layer| {
                picked.iter().fold(Vec::new(), |merged, &region| {
                    union_regions(&merged, self.area(layer, region))
                })
            })
            .collect()
    }
}

/// Slice an object and split every layer into regions by the settings of
/// its parts and modifiers.
///
/// # Arguments
///
/// * `object` - The object, in plate coordinates.
/// * `layers` - Layers from the bottom up.
/// * `resolution` - Largest distance outlines may move when simplified, as
///   for [`slice_mesh`].
///
/// # Returns
///
/// The outline of each layer and its setting regions. Only regions that
/// cover some area are listed.
///
/// # Errors
///
/// Returns [`CoreError::CoordinateOutOfRange`] if a part lies outside the
/// supported coordinate range.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, ModelObject, TriangleMesh, fixed_layers, slice_object_regions};
/// use layerforge_core::glam::Vec3;
///
/// // A tetrahedron 6 mm tall, with no parts that override settings.
/// let mesh = TriangleMesh::new(
///     vec![Vec3::ZERO, Vec3::X * 6.0, Vec3::Y * 6.0, Vec3::Z * 6.0],
///     vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]],
/// )?;
/// let object = ModelObject::from_mesh("tet", mesh);
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let layers = fixed_layers(mm(6.0), mm(0.2), mm(0.2))?;
///
/// let sliced = slice_object_regions(&object, &layers, mm(0.0))?;
///
/// assert_eq!(sliced.regions(), [Vec::<usize>::new()]);
/// assert_eq!(sliced.area(0, 0), sliced.outline()[0]);
/// # Ok::<(), layerforge_core::CoreError>(())
/// ```
pub fn slice_object_regions(
    object: &ModelObject,
    layers: &[Layer],
    resolution: Coord,
) -> Result<SlicedObject, CoreError> {
    let outline = slice_object(object, layers, resolution)?;
    let overriding = overriding_parts(object);
    let override_areas: Vec<(usize, Vec<Vec<ExPolygon>>)> = overriding
        .iter()
        .map(|&index| {
            let loops = slice_mesh(&object.parts[index].mesh, layers, resolution)?;
            Ok((index, union_each(&loops)))
        })
        .collect::<Result<_, CoreError>>()?;
    let mut sliced = SlicedObject {
        outline,
        regions: vec![Vec::new()],
        areas: Vec::new(),
    };
    if override_areas.is_empty() {
        return Ok(sliced);
    }

    let painted: Vec<Vec<(Vec<usize>, Vec<ExPolygon>)>> = sliced
        .outline
        .par_iter()
        .enumerate()
        .map(|(layer, outline)| paint_layer(outline, layer, &override_areas))
        .collect();
    // Number the regions in the order they first appear, then file each
    // layer's areas under those numbers.
    for (chain, _) in painted.iter().flatten() {
        if !sliced.regions.contains(chain) {
            sliced.regions.push(chain.clone());
        }
    }
    let region_count = sliced.regions.len();
    sliced.areas = painted
        .into_iter()
        .map(|layer| {
            let mut areas = vec![Vec::new(); region_count];
            for (chain, area) in layer {
                if let Some(region) = sliced.regions.iter().position(|known| *known == chain) {
                    areas[region] = area;
                }
            }
            areas
        })
        .collect();
    Ok(sliced)
}

/// Parts whose settings override the object's: normal parts with settings,
/// then modifiers with settings, each in file order.
fn overriding_parts(object: &ModelObject) -> Vec<usize> {
    [PartKind::Normal, PartKind::Modifier]
        .iter()
        .flat_map(|&kind| {
            object
                .parts
                .iter()
                .enumerate()
                .filter(move |(_, part)| part.kind == kind && !part.settings.is_empty())
                .map(|(index, _)| index)
        })
        .collect()
}

/// Split one layer's outline by every overriding part in turn: each region
/// is cut into the piece inside the part, which gains its settings, and the
/// piece outside, which keeps its own.
fn paint_layer(
    outline: &[ExPolygon],
    layer: usize,
    override_areas: &[(usize, Vec<Vec<ExPolygon>>)],
) -> Vec<(Vec<usize>, Vec<ExPolygon>)> {
    let mut painted = vec![(Vec::new(), outline.to_vec())];
    for (part, areas) in override_areas {
        let area = &areas[layer];
        if area.is_empty() {
            continue;
        }
        let mut split = Vec::with_capacity(painted.len() * 2);
        for (chain, region) in painted {
            let inside = intersection(&region, area);
            if inside.is_empty() {
                split.push((chain, region));
                continue;
            }
            let outside = difference(&region, area);
            if !outside.is_empty() {
                split.push((chain.clone(), outside));
            }
            let mut inner_chain = chain;
            inner_chain.push(*part);
            split.push((inner_chain, inside));
        }
        painted = split;
    }
    painted.retain(|(_, area)| !area.is_empty());
    painted
}

#[cfg(test)]
mod tests {
    use glam::Vec3;

    use super::*;
    use crate::slice::tests::cuboid;
    use crate::{Coord, ObjectPart, SettingValue, Settings, fixed_layers};

    fn area(regions: &[ExPolygon]) -> f64 {
        regions.iter().map(ExPolygon::area_mm2).sum()
    }

    fn settings(key: &str, value: &str) -> Settings {
        let mut settings = Settings::default();
        settings.insert(key, SettingValue::Single(value.into()));
        settings
    }

    fn part(kind: PartKind, min: Vec3, max: Vec3, overrides: Settings) -> ObjectPart {
        ObjectPart {
            name: format!("{kind:?}"),
            kind,
            mesh: cuboid(min, max, false),
            settings: overrides,
        }
    }

    /// A 10 x 10 x 2 mm block and its ten 0.2 mm layers.
    fn block() -> (ModelObject, Vec<Layer>) {
        let object = ModelObject::from_mesh(
            "block",
            cuboid(Vec3::ZERO, Vec3::new(10.0, 10.0, 2.0), false),
        );
        let mm = |value| Coord::from_mm(value).expect("in range");
        let layers = fixed_layers(mm(2.0), mm(0.2), mm(0.2)).expect("valid heights");
        (object, layers)
    }

    #[test]
    fn modifier_splits_layers_it_reaches() {
        let (mut object, layers) = block();
        object.parts.push(part(
            PartKind::Modifier,
            Vec3::new(5.0, -1.0, 1.0),
            Vec3::new(11.0, 11.0, 3.0),
            settings("sparse_infill_density", "50%"),
        ));

        let sliced = slice_object_regions(&object, &layers, Coord::default()).expect("in range");

        assert_eq!(sliced.regions(), [vec![], vec![1]]);
        assert!((area(sliced.area(0, 0)) - 100.0).abs() < 1e-9);
        assert_eq!(sliced.area(0, 1), &[] as &[ExPolygon]);
        assert!((area(sliced.area(9, 0)) - 50.0).abs() < 1e-9);
        assert!((area(sliced.area(9, 1)) - 50.0).abs() < 1e-9);
        // The modifier is not printed: the outline is the block's.
        assert!((area(&sliced.outline()[9]) - 100.0).abs() < 1e-9);
    }

    #[test]
    fn overlapping_overrides_stack_parts_before_modifiers() {
        let (mut object, layers) = block();
        object.parts.push(part(
            PartKind::Modifier,
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(6.0, 11.0, 3.0),
            settings("wall_loops", "4"),
        ));
        object.parts[0].settings = settings("wall_loops", "2");

        let sliced = slice_object_regions(&object, &layers, Coord::default()).expect("in range");

        // The base part's settings cover it all; the modifier stacks on top.
        assert_eq!(sliced.regions(), [vec![], vec![0], vec![0, 1]]);
        assert_eq!(sliced.area(4, 0), &[] as &[ExPolygon]);
        assert!((area(sliced.area(4, 1)) - 40.0).abs() < 1e-9);
        assert!((area(sliced.area(4, 2)) - 60.0).abs() < 1e-9);
    }

    #[test]
    fn regions_merge_into_one_area_without_seams() {
        let (mut object, layers) = block();
        object.parts.push(part(
            PartKind::Modifier,
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(6.0, 11.0, 3.0),
            settings("wall_loops", "4"),
        ));
        object.parts[0].settings = settings("wall_loops", "2");
        let sliced = slice_object_regions(&object, &layers, Coord::default()).expect("in range");

        let merged = sliced.merged_areas(|region| region > 0);

        // Both halves of the block, as one square.
        assert_eq!(merged[4].len(), 1);
        assert_eq!(merged[4][0].holes, Vec::<crate::Polygon>::new());
        assert!((area(&merged[4]) - 100.0).abs() < 1e-9);
    }

    #[test]
    fn modifiers_without_settings_or_outside_change_nothing() {
        let (mut object, layers) = block();
        object.parts.push(part(
            PartKind::Modifier,
            Vec3::ZERO,
            Vec3::splat(5.0),
            Settings::default(),
        ));
        object.parts.push(part(
            PartKind::Modifier,
            Vec3::splat(20.0),
            Vec3::splat(30.0),
            settings("wall_loops", "4"),
        ));

        let sliced = slice_object_regions(&object, &layers, Coord::default()).expect("in range");

        assert_eq!(sliced.regions(), [Vec::<usize>::new()]);
        assert!((area(sliced.area(3, 0)) - 100.0).abs() < 1e-9);
        assert_eq!(sliced.area(3, 1), &[] as &[ExPolygon]);
        assert_eq!(sliced.area(99, 0), &[] as &[ExPolygon]);
    }

    #[test]
    fn negative_volumes_cut_every_region() {
        let (mut object, layers) = block();
        object.parts.push(part(
            PartKind::Modifier,
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(5.0, 11.0, 3.0),
            settings("wall_loops", "4"),
        ));
        object.parts.push(part(
            PartKind::NegativeVolume,
            Vec3::new(4.0, 4.0, -1.0),
            Vec3::new(6.0, 6.0, 3.0),
            Settings::default(),
        ));

        let sliced = slice_object_regions(&object, &layers, Coord::default()).expect("in range");

        assert!((area(sliced.area(2, 0)) - 48.0).abs() < 1e-9);
        assert!((area(sliced.area(2, 1)) - 48.0).abs() < 1e-9);
    }
}
