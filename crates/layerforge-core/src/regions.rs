//! Sorting each layer's area by how it must be printed: exposed top and
//! bottom skins, bridges over air, solid shells under and over them, and
//! sparse infill everywhere else. Overhangs, the parts that stick out too
//! far past the layer below to print unsupported, are found as well.

use rayon::prelude::*;

use crate::expolygon::{difference, intersection, offset};
use crate::{Coord, CoreError, ExPolygon, Layer, OffsetJoin};

/// How thick the solid shells are and how steep an overhang may be.
#[derive(Debug, Clone, Copy, PartialEq)]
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
    /// Steepest overhang, in degrees from vertical, that prints without
    /// support: each layer may stick out `height * tan(angle)` past the
    /// layer below. 90 disables overhang detection.
    pub max_overhang_angle_deg: f64,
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
/// * `settings` - Shell thicknesses and the overhang limit.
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
/// let settings = ShellSettings {
///     top_layers: 1,
///     top_thickness: Coord::default(),
///     bottom_layers: 1,
///     bottom_thickness: Coord::default(),
///     max_overhang_angle_deg: 45.0,
/// };
///
/// let surfaces = classify_layers(&layers, &regions, &settings)?;
///
/// assert_eq!(surfaces[0].bottom.len(), 1);
/// assert_eq!(surfaces[1].sparse.len(), 1);
/// assert_eq!(surfaces[2].top.len(), 1);
/// # Ok::<(), layerforge_core::CoreError>(())
/// ```
pub fn classify_layers(
    layers: &[Layer],
    regions: &[Vec<ExPolygon>],
    settings: &ShellSettings,
) -> Result<Vec<LayerSurfaces>, CoreError> {
    let angle = settings.max_overhang_angle_deg;
    if !(0.0..=90.0).contains(&angle) {
        return Err(CoreError::InvalidOverhangAngle { value_deg: angle });
    }
    let empty = Vec::new();
    let region =
        |index: Option<usize>| index.and_then(|index| regions.get(index)).unwrap_or(&empty);
    // Area of each layer not covered by the layer above, and by the one below.
    let exposed_up: Vec<Vec<ExPolygon>> = (0..regions.len())
        .into_par_iter()
        .map(|index| difference(&regions[index], region(Some(index + 1))))
        .collect();
    let exposed_down: Vec<Vec<ExPolygon>> = (0..regions.len())
        .into_par_iter()
        .map(|index| difference(&regions[index], region(index.checked_sub(1))))
        .collect();

    Ok((0..regions.len())
        .into_par_iter()
        .map(|index| {
            let layer = &regions[index];
            let down = &exposed_down[index];
            // A surface exposed both ways is printed as a bottom or bridge.
            let top = difference(&exposed_up[index], down);
            let (bottom, bridge) = if index == 0 {
                (down.clone(), Vec::new())
            } else {
                (Vec::new(), down.clone())
            };

            let shell_sources: Vec<ExPolygon> = shell_above(layers, index, settings)
                .flat_map(|above| exposed_up[above].iter().cloned())
                .chain(
                    shell_below(layers, index, settings)
                        .flat_map(|below| exposed_down[below].iter().cloned()),
                )
                .collect();
            let exposed: Vec<ExPolygon> = top.iter().chain(down).cloned().collect();
            let inside = difference(layer, &exposed);
            // The sources overlap; the non-zero fill rule merges them as clips.
            let internal_solid = intersection(&inside, &shell_sources);
            let sparse = difference(&inside, &internal_solid);

            let overhang = match index.checked_sub(1) {
                Some(below) if angle < 90.0 => {
                    let reach = layers[index].height().to_mm() * angle.to_radians().tan();
                    // `reach` is under a layer height times tan(90 deg), so in range.
                    let supported = Coord::from_mm(reach)
                        .map(|reach| offset(&regions[below], reach, OffsetJoin::Miter))
                        .unwrap_or_default();
                    difference(layer, &supported)
                }
                _ => Vec::new(),
            };
            LayerSurfaces {
                top,
                bottom,
                bridge,
                internal_solid,
                sparse,
                overhang,
            }
        })
        .collect())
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
            max_overhang_angle_deg: 45.0,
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

        let surfaces = classify_layers(&layers, &regions, &settings(3, 3)).expect("valid");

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

        let surfaces = classify_layers(&layers, &regions, &thick).expect("valid");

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

        let surfaces = classify_layers(&layers, &regions, &settings(2, 2)).expect("valid");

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

        let surfaces = classify_layers(&layers, &regions, &settings(2, 2)).expect("valid");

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
        let mut vertical = settings(1, 1);
        vertical.max_overhang_angle_deg = 90.0;

        let surfaces = classify_layers(&layers, &regions, &vertical).expect("valid");

        assert!(surfaces.iter().all(|layer| layer.overhang.is_empty()));
    }

    #[test]
    fn invalid_overhang_angles_are_rejected() {
        let (layers, regions) = block(2);
        for angle in [-1.0, 91.0, f64::NAN] {
            let mut bad = settings(1, 1);
            bad.max_overhang_angle_deg = angle;

            assert!(matches!(
                classify_layers(&layers, &regions, &bad),
                Err(CoreError::InvalidOverhangAngle { .. })
            ));
        }
    }
}
