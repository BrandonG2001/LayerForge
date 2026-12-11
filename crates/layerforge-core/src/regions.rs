//! Sorting each layer's area by how it must be printed: exposed top and
//! bottom skins, bridges over air, solid shells under and over them, and
//! sparse infill everywhere else. Overhangs, the parts that stick out too
//! far past the layer below to print unsupported, are found as well.

use rayon::prelude::*;

use crate::expolygon::{difference, intersection, offset};
use crate::{Coord, CoreError, ExPolygon, Layer, OffsetJoin, SlicedObject};

/// How thick the solid shells under top surfaces and over bottom surfaces
/// are.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ShellSettings {
    /// Solid layers under every top surface, counting the surface itself.
    pub top_layers: usize,
    /// Least total thickness of those layers; more layers are added until
    /// it is reached. Zero to count layers only.
    pub top_thickness: Coord,
    /// Solid layers over every bottom surface, counting the surface itself.
    pub bottom_layers: usize,
    /// Least total thickness of the bottom shell. Zero to count layers only.
    pub bottom_thickness: Coord,
}

/// One layer's area, sorted by how it is printed.
///
/// `top`, `bottom`, `bridge`, `internal_solid` and `sparse` do not overlap
/// and together make up the whole layer. `overhang` is extra information
/// that overlaps them (usually `bridge`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LayerSurfaces {
    /// Seen from above: nothing is printed on it.
    pub top: Vec<ExPolygon>,
    /// On the bed: the exposed underside of the first layer.
    pub bottom: Vec<ExPolygon>,
    /// Seen from below, above the bed: printed over air or sparse infill.
    pub bridge: Vec<ExPolygon>,
    /// Inside the top or bottom shells, but not exposed.
    pub internal_solid: Vec<ExPolygon>,
    /// Everything else: filled with sparse infill.
    pub sparse: Vec<ExPolygon>,
    /// Parts that stick out past the layer below by more than the allowed
    /// overhang.
    pub overhang: Vec<ExPolygon>,
}

/// Sort the regions of every layer of one object into surfaces, in
/// parallel.
///
/// # Arguments
///
/// * `layers` - The object's layers, bottom up.
/// * `regions` - The regions of each layer, as made by
///   [`crate::slice_object`].
/// * `shells` - Shell thicknesses.
/// * `max_overhang_angle_deg` - Steepest overhang, in degrees from
///   vertical, that prints without support: each layer may stick out
///   `height * tan(angle)` past the layer below. 90 disables overhang
///   detection.
///
/// # Returns
///
/// The surfaces of each layer, in layer order.
///
/// # Errors
///
/// Returns [`CoreError::InvalidOverhangAngle`] if the overhang angle is not
/// between 0 and 90 degrees.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, ShellSettings, classify_layers, fixed_layers, union};
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let corner = |x, y| Point2::from_mm(x, y).expect("in range");
/// // Three 0.2 mm layers of the same 10 x 10 mm square.
/// let layers = fixed_layers(mm(0.6), mm(0.2), mm(0.2))?;
/// let square = union(&[Polygon::new(vec![
///     corner(0.0, 0.0), corner(10.0, 0.0), corner(10.0, 10.0), corner(0.0, 10.0),
/// ])]);
/// let regions = vec![square; layers.len()];
/// let shells = ShellSettings {
///     top_layers: 1,
///     top_thickness: Coord::default(),
///     bottom_layers: 1,
///     bottom_thickness: Coord::default(),
/// };
///
/// let surfaces = classify_layers(&layers, &regions, &shells, 45.0)?;
///
/// assert_eq!(surfaces[0].bottom.len(), 1);
/// assert_eq!(surfaces[1].sparse.len(), 1);
/// assert_eq!(surfaces[2].top.len(), 1);
/// # Ok::<(), layerforge_core::CoreError>(())
/// ```
pub fn classify_layers(
    layers: &[Layer],
    regions: &[Vec<ExPolygon>],
    shells: &ShellSettings,
    max_overhang_angle_deg: f64,
) -> Result<Vec<LayerSurfaces>, CoreError> {
    let classified = classify(
        layers,
        regions,
        None,
        std::slice::from_ref(shells),
        max_overhang_angle_deg,
    )?;
    // Each layer holds exactly one region's surfaces; unwrap that list.
    Ok(classified.into_iter().flatten().collect())
}

/// Sort every setting region of an object into surfaces, each with its
/// own shell settings, in parallel.
///
/// Exposed surfaces and overhangs are found from the whole object, so a
/// region's top is only where the object itself is exposed, and then split
/// between the regions. Only the solid shells depend on a region's
/// settings.
///
/// # Arguments
///
/// * `layers` - The object's layers, bottom up.
/// * `sliced` - The object's setting regions, from
///   [`crate::slice_object_regions`].
/// * `shells` - Shell settings of each region, in region order.
/// * `max_overhang_angle_deg` - Steepest overhang that prints without
///   support, as for [`classify_layers`].
///
/// # Returns
///
/// The surfaces of each region on each layer, `[layer][region]`.
///
/// # Errors
///
/// Returns [`CoreError::RegionCountMismatch`] if `shells` does not have one
/// entry per region, and [`CoreError::InvalidOverhangAngle`] for an overhang
/// angle outside 0 to 90 degrees.
pub fn classify_regions(
    layers: &[Layer],
    sliced: &SlicedObject,
    shells: &[ShellSettings],
    max_overhang_angle_deg: f64,
) -> Result<Vec<Vec<LayerSurfaces>>, CoreError> {
    let region_count = sliced.regions().len();
    if shells.len() != region_count {
        return Err(CoreError::RegionCountMismatch {
            expected: region_count,
            found: shells.len(),
        });
    }
    // With one region its area is the whole outline: no splitting needed.
    let split = (region_count > 1).then_some(sliced);
    classify(
        layers,
        sliced.outline(),
        split,
        shells,
        max_overhang_angle_deg,
    )
}

/// Shared work of [`classify_layers`] and [`classify_regions`]: surfaces of
/// each region of each layer, `[layer][region]`. `split` gives the
/// regions' areas; without it there is one region, the whole outline.
fn classify(
    layers: &[Layer],
    outline: &[Vec<ExPolygon>],
    split: Option<&SlicedObject>,
    shells: &[ShellSettings],
    max_overhang_angle_deg: f64,
) -> Result<Vec<Vec<LayerSurfaces>>, CoreError> {
    let overhangs = overhang_areas(layers, outline, max_overhang_angle_deg)?;
    let empty = Vec::new();
    let layer_area =
        |index: Option<usize>| index.and_then(|index| outline.get(index)).unwrap_or(&empty);
    // Area of each layer not covered by the layer above, and by the one below.
    let exposed_up: Vec<Vec<ExPolygon>> = (0..outline.len())
        .into_par_iter()
        .map(|index| difference(&outline[index], layer_area(Some(index + 1))))
        .collect();
    let exposed_down: Vec<Vec<ExPolygon>> = (0..outline.len())
        .into_par_iter()
        .map(|index| difference(&outline[index], layer_area(index.checked_sub(1))))
        .collect();

    Ok((0..outline.len())
        .into_par_iter()
        .map(|index| {
            let layer = &outline[index];
            let down = &exposed_down[index];
            // A surface exposed both ways is printed as a bottom or bridge.
            let top = difference(&exposed_up[index], down);
            let exposed: Vec<ExPolygon> = top.iter().chain(down).cloned().collect();
            let overhang = &overhangs[index];

            shells
                .iter()
                .enumerate()
                .map(|(region, shell)| {
                    let area = split.map_or(layer.as_slice(), |sliced| sliced.area(index, region));
                    if area.is_empty() {
                        return LayerSurfaces::default();
                    }
                    // The part of a whole-layer surface in this region.
                    let within = |surface: &[ExPolygon]| match split {
                        Some(_) => intersection(surface, area),
                        None => surface.to_vec(),
                    };
                    let shell_sources: Vec<ExPolygon> = shell_above(layers, index, shell)
                        .flat_map(|above| exposed_up[above].iter().cloned())
                        .chain(
                            shell_below(layers, index, shell)
                                .flat_map(|below| exposed_down[below].iter().cloned()),
                        )
                        .collect();
                    let inside = difference(area, &exposed);
                    // The sources overlap; the non-zero fill rule merges them as clips.
                    let internal_solid = intersection(&inside, &shell_sources);
                    let sparse = difference(&inside, &internal_solid);
                    let (bottom, bridge) = if index == 0 {
                        (within(down), Vec::new())
                    } else {
                        (Vec::new(), within(down))
                    };
                    LayerSurfaces {
                        top: within(&top),
                        bottom,
                        bridge,
                        internal_solid,
                        sparse,
                        overhang: within(overhang),
                    }
                })
                .collect()
        })
        .collect())
}

/// Find the overhangs of every layer of an object, in parallel: the parts
/// of each layer that stick out further past the layer below than an
/// overhang of the given angle would.
///
/// The first layer rests on the bed and has no overhangs.
///
/// # Arguments
///
/// * `layers` - The object's layers, bottom up.
/// * `outline` - The object's area on each layer.
/// * `max_overhang_angle_deg` - Steepest overhang, in degrees from
///   vertical, that prints without support: each layer may stick out
///   `height * tan(angle)` past the layer below. 90 finds no overhangs.
///
/// # Returns
///
/// The overhanging area of each layer, in layer order.
///
/// # Errors
///
/// Returns [`CoreError::InvalidOverhangAngle`] if the angle is not between
/// 0 and 90 degrees.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, fixed_layers, overhang_areas, union};
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let square = |size: f64| {
///     let corner = |x, y| Point2::from_mm(x, y).expect("in range");
///     union(&[Polygon::new(vec![
///         corner(0.0, 0.0), corner(size, 0.0), corner(size, size), corner(0.0, size),
///     ])])
/// };
/// // A 2 mm square carrying a 10 mm one.
/// let layers = fixed_layers(mm(0.4), mm(0.2), mm(0.2))?;
/// let outline = vec![square(2.0), square(10.0)];
///
/// let overhangs = overhang_areas(&layers, &outline, 45.0)?;
///
/// assert!(overhangs[0].is_empty());
/// // All but the 2.2 mm square the 0.2 mm reach still holds up.
/// let area: f64 = overhangs[1].iter().map(|region| region.area_mm2()).sum();
/// assert!((area - (100.0 - 2.2 * 2.2)).abs() < 1e-6);
/// # Ok::<(), layerforge_core::CoreError>(())
/// ```
pub fn overhang_areas(
    layers: &[Layer],
    outline: &[Vec<ExPolygon>],
    max_overhang_angle_deg: f64,
) -> Result<Vec<Vec<ExPolygon>>, CoreError> {
    let angle = max_overhang_angle_deg;
    if !(0.0..=90.0).contains(&angle) {
        return Err(CoreError::InvalidOverhangAngle { value_deg: angle });
    }
    if angle >= 90.0 {
        return Ok(vec![Vec::new(); outline.len()]);
    }
    let tan = angle.to_radians().tan();
    let reach: Vec<Coord> = layers
        .iter()
        // Under a layer height times tan(90 deg), so in range.
        .map(|layer| Coord::from_mm(layer.height().to_mm() * tan).unwrap_or_default())
        .collect();
    Ok(unsupported_areas(outline, &reach))
}

/// The parts of each layer more than `reach` past the layer below: what
/// the layer below does not hold up. The first layer rests on the bed,
/// so none of it is unsupported.
///
/// # Arguments
///
/// * `outline` - The area of each layer, bottom up.
/// * `reach` - How far each layer may stick out past the one below and
///   still be held up; negative to count lines whose edge is held up but
///   whose middle is over air. Layers past its end are wholly held up.
///
/// # Returns
///
/// The unsupported area of each layer, in layer order.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, union, unsupported_areas};
///
/// let square = |side: f64| {
///     let corner = |x, y| Point2::from_mm(x, y).expect("in range");
///     union(&[Polygon::new(vec![
///         corner(0.0, 0.0),
///         corner(side, 0.0),
///         corner(side, side),
///         corner(0.0, side),
///     ])])
/// };
/// let reach = Coord::from_mm(0.5)?;
///
/// let unsupported = unsupported_areas(&[square(4.0), square(10.0)], &[reach, reach]);
///
/// assert!(unsupported[0].is_empty());
/// // All but the 4.5 mm square the layer below holds up.
/// let area: f64 = unsupported[1].iter().map(|region| region.area_mm2()).sum();
/// assert!((area - (100.0 - 4.5 * 4.5)).abs() < 1e-6);
/// # Ok::<(), layerforge_core::CoreError>(())
/// ```
#[must_use]
pub fn unsupported_areas(outline: &[Vec<ExPolygon>], reach: &[Coord]) -> Vec<Vec<ExPolygon>> {
    // Each layer is compared with the one below on its own rayon thread.
    (0..outline.len())
        .into_par_iter()
        .map(|index| match (index.checked_sub(1), reach.get(index)) {
            (Some(below), Some(&reach)) => {
                let supported = offset(&outline[below], reach, OffsetJoin::Miter);
                difference(&outline[index], &supported)
            }
            _ => Vec::new(),
        })
        .collect()
}

/// Layers above `index` whose top surfaces make `index` part of their
/// shell: within `top_layers` of it, or less than `top_thickness` above it.
fn shell_above<'a>(
    layers: &'a [Layer],
    index: usize,
    settings: &'a ShellSettings,
) -> impl Iterator<Item = usize> + 'a {
    let base = layers.get(index).map_or(0, |layer| layer.bottom.units());
    (index + 1..layers.len()).take_while(move |&above| {
        above - index < settings.top_layers
            || layers[above].bottom.units() - base < settings.top_thickness.units()
    })
}

/// Layers below `index` whose bottom surfaces make `index` part of their
/// shell: within `bottom_layers` of it, or less than `bottom_thickness`
/// below it.
fn shell_below<'a>(
    layers: &'a [Layer],
    index: usize,
    settings: &'a ShellSettings,
) -> impl Iterator<Item = usize> + 'a {
    let roof = layers.get(index).map_or(0, |layer| layer.top.units());
    (0..index).rev().take_while(move |&below| {
        index - below < settings.bottom_layers
            || roof - layers[below].top.units() < settings.bottom_thickness.units()
    })
}

#[cfg(test)]
mod tests {
    use glam::Vec3;

    use super::*;
    use crate::{Point2, Polygon, fixed_layers, union};

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<ExPolygon> {
        let p = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            p(x0, y0),
            p(x1, y0),
            p(x1, y1),
            p(x0, y1),
        ])])
    }

    fn area(regions: &[ExPolygon]) -> f64 {
        regions.iter().map(ExPolygon::area_mm2).sum()
    }

    fn settings(top_layers: usize, bottom_layers: usize) -> ShellSettings {
        ShellSettings {
            top_layers,
            top_thickness: mm(0.0),
            bottom_layers,
            bottom_thickness: mm(0.0),
        }
    }

    /// Layers of 0.2 mm and the same 10 x 10 mm square on each.
    fn block(layer_count: usize) -> (Vec<Layer>, Vec<Vec<ExPolygon>>) {
        #[allow(clippy::cast_precision_loss)]
        let height = mm(0.2 * layer_count as f64);
        let layers = fixed_layers(height, mm(0.2), mm(0.2)).expect("valid heights");
        let regions = vec![rectangle(0.0, 0.0, 10.0, 10.0); layers.len()];
        (layers, regions)
    }

    #[test]
    fn block_has_bottom_and_top_shells_around_sparse_infill() {
        let (layers, regions) = block(10);

        let surfaces = classify_layers(&layers, &regions, &settings(3, 3), 45.0).expect("valid");

        let kinds: Vec<&str> = surfaces
            .iter()
            .map(|layer| {
                let kinds = [
                    ("bottom", &layer.bottom),
                    ("solid", &layer.internal_solid),
                    ("sparse", &layer.sparse),
                    ("top", &layer.top),
                ];
                let found: Vec<&str> = kinds
                    .iter()
                    .filter(|(_, regions)| (area(regions) - 100.0).abs() < 1e-9)
                    .map(|(name, _)| *name)
                    .collect();
                assert_eq!(found.len(), 1, "each layer is one kind");
                found[0]
            })
            .collect();
        assert_eq!(
            kinds,
            [
                "bottom", "solid", "solid", "sparse", "sparse", "sparse", "sparse", "solid",
                "solid", "top"
            ]
        );
        assert!(
            surfaces
                .iter()
                .all(|layer| layer.bridge.is_empty() && layer.overhang.is_empty())
        );
    }

    #[test]
    fn shell_thickness_adds_layers_beyond_the_count() {
        let (layers, regions) = block(10);
        let thick = ShellSettings {
            top_thickness: mm(0.6),
            ..settings(1, 1)
        };

        let surfaces = classify_layers(&layers, &regions, &thick, 45.0).expect("valid");

        // Top surface on layer 9, solid on the two below it to reach 0.6 mm.
        assert!((area(&surfaces[7].internal_solid) - 100.0).abs() < 1e-9);
        assert!((area(&surfaces[6].sparse) - 100.0).abs() < 1e-9);
        assert!((area(&surfaces[1].sparse) - 100.0).abs() < 1e-9);
    }

    #[test]
    fn step_exposes_a_partial_top_with_solid_below() {
        // 10 x 10 base five layers tall, then a 5 x 10 tower five more.
        let (layers, mut regions) = block(10);
        for layer in &mut regions[5..] {
            *layer = rectangle(0.0, 0.0, 5.0, 10.0);
        }

        let surfaces = classify_layers(&layers, &regions, &settings(2, 2), 45.0).expect("valid");

        assert!((area(&surfaces[4].top) - 50.0).abs() < 1e-9);
        assert!((area(&surfaces[4].internal_solid) - 0.0).abs() < 1e-9);
        assert!((area(&surfaces[3].internal_solid) - 50.0).abs() < 1e-9);
        assert!((area(&surfaces[3].sparse) - 50.0).abs() < 1e-9);
    }

    #[test]
    fn plate_on_a_pillar_bridges_and_overhangs() {
        // A 2 mm wide pillar five layers tall carries a 10 mm plate.
        let (layers, mut regions) = block(10);
        for layer in &mut regions[..5] {
            *layer = rectangle(4.0, 0.0, 6.0, 10.0);
        }

        let surfaces = classify_layers(&layers, &regions, &settings(2, 2), 45.0).expect("valid");

        let first_plate = &surfaces[5];
        assert!((area(&first_plate.bridge) - 80.0).abs() < 1e-9);
        // At 45 degrees a 0.2 mm layer may stick out 0.2 mm each side.
        assert!((area(&first_plate.overhang) - 76.0).abs() < 1e-6);
        // Above the bridge the plate is solid; over the pillar it stays sparse.
        assert!((area(&surfaces[6].internal_solid) - 80.0).abs() < 1e-9);
        assert!((area(&surfaces[6].sparse) - 20.0).abs() < 1e-9);
        assert!(surfaces[5..].iter().all(|layer| layer.bottom.is_empty()));
    }

    #[test]
    fn overhang_detection_can_be_disabled() {
        let (layers, mut regions) = block(4);
        regions[0] = rectangle(4.0, 4.0, 6.0, 6.0);
        let surfaces = classify_layers(&layers, &regions, &settings(1, 1), 90.0).expect("valid");

        assert!(surfaces.iter().all(|layer| layer.overhang.is_empty()));
    }

    #[test]
    fn regions_get_their_own_shells() {
        // A 10 x 10 x 2 mm block whose right half has a modifier asking for
        // three top layers instead of one.
        let mut object = crate::ModelObject::from_mesh(
            "block",
            crate::slice::tests::cuboid(Vec3::ZERO, Vec3::new(10.0, 10.0, 2.0), false),
        );
        let mut thick = crate::Settings::default();
        thick.insert("top_shell_layers", crate::SettingValue::Single("3".into()));
        object.parts.push(crate::ObjectPart {
            name: "modifier".into(),
            kind: crate::PartKind::Modifier,
            mesh: crate::slice::tests::cuboid(
                Vec3::new(5.0, -1.0, -1.0),
                Vec3::new(11.0, 11.0, 3.0),
                false,
            ),
            settings: thick,
        });
        let layers = fixed_layers(mm(2.0), mm(0.2), mm(0.2)).expect("valid heights");
        let sliced =
            crate::slice_object_regions(&object, &layers, Coord::default()).expect("in range");
        let shells = [settings(1, 1), settings(3, 1)];

        let surfaces = classify_regions(&layers, &sliced, &shells, 45.0).expect("valid");

        // Two layers under the top: sparse on the left, solid on the right.
        assert!((area(&surfaces[8][0].sparse) - 50.0).abs() < 1e-9);
        assert!((area(&surfaces[8][1].internal_solid) - 50.0).abs() < 1e-9);
        assert!((area(&surfaces[9][0].top) - 50.0).abs() < 1e-9);
        assert!((area(&surfaces[9][1].top) - 50.0).abs() < 1e-9);
        assert!(matches!(
            classify_regions(&layers, &sliced, &shells[..1], 45.0),
            Err(CoreError::RegionCountMismatch {
                expected: 2,
                found: 1
            })
        ));
    }

    #[test]
    fn one_region_is_classified_whole() {
        let (layers, regions) = block(3);
        let object = crate::ModelObject::from_mesh(
            "block",
            crate::slice::tests::cuboid(Vec3::ZERO, Vec3::new(10.0, 10.0, 0.6), false),
        );
        let sliced =
            crate::slice_object_regions(&object, &layers, Coord::default()).expect("in range");

        let surfaces = classify_regions(&layers, &sliced, &[settings(1, 1)], 45.0).expect("valid");

        let whole = classify_layers(&layers, &regions, &settings(1, 1), 45.0).expect("valid");
        assert_eq!(surfaces.len(), 3);
        assert!(
            surfaces
                .iter()
                .zip(&whole)
                .all(|(split, whole)| (area(&split[0].sparse) - area(&whole.sparse)).abs() < 1e-9)
        );
    }

    #[test]
    fn invalid_overhang_angles_are_rejected() {
        let (layers, regions) = block(2);
        for angle in [-1.0, 91.0, f64::NAN] {
            assert!(matches!(
                classify_layers(&layers, &regions, &settings(1, 1), angle),
                Err(CoreError::InvalidOverhangAngle { .. })
            ));
        }
    }
}
