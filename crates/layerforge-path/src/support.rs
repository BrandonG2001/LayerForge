//! Normal supports: columns standing under every overhang, down to the bed
//! or to the part below, kept clear of the part and capped with denser
//! interface layers where they touch it.
//!
//! The support uses the object's own layers. Each overhang becomes a
//! contact area on the highest layer that leaves the top gap free under
//! it; from there a column is carried straight down, layer by layer, and
//! stops where the part (widened by the side gap, and raised by the bottom
//! gap) is in the way.
//!
//! Support blockers take away the overhangs inside them; support enforcers
//! add every unsupported area inside them, however gentle its slope.
//!
//! Tree supports start from the same contact areas and interface layers,
//! then carry them on branches instead of columns: see [`TreeSettings`].

use layerforge_core::{
    Coord, ExPolygon, Layer, OffsetJoin, difference, intersection, offset, overhang_areas,
    union_regions,
};
use rayon::prelude::*;

use crate::tree::tree_support;
use crate::{
    ExtrusionPath, Flow, InfillPattern, InfillRole, InfillSettings, LayerPlace, PathError,
    TreeSettings, fill_lines,
};

/// What carries the support up to its contact areas.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum SupportStyle {
    /// Columns straight down under every contact area.
    #[default]
    Normal,
    /// Branches that lean together on their way down.
    Tree(TreeSettings),
}

/// How the lines of one part of the support are laid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SupportFill {
    /// How the lines are laid.
    pub pattern: InfillPattern,
    /// Gap between neighbouring lines, edge to edge. Zero lays them solid.
    pub spacing: Coord,
    /// Direction of the lines in degrees, anticlockwise from +X.
    pub angle_deg: f64,
    /// Turn the lines by 90 degrees on every other layer.
    pub alternate: bool,
}

impl SupportFill {
    /// The infill settings that lay these lines with `flow`.
    fn infill(&self, flow: Flow) -> InfillSettings {
        #[allow(clippy::cast_precision_loss)]
        let (line, gap) = (
            flow.spacing().units() as f64,
            self.spacing.units().max(0) as f64,
        );
        InfillSettings {
            pattern: self.pattern,
            density: line / (line + gap),
            angle_deg: self.angle_deg,
            alternate: self.alternate,
            flow,
            wall_overlap: 0.0,
        }
    }
}

/// Where supports go and how they are filled.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SupportSettings {
    /// Columns or branches.
    pub style: SupportStyle,
    /// Find overhangs by their angle. Off, only enforcers place support.
    pub automatic: bool,
    /// Steepest overhang, in degrees from vertical, that prints without
    /// support, as for [`layerforge_core::overhang_areas`].
    pub max_overhang_angle_deg: f64,
    /// Gap left between the top of the support and the part it holds up.
    pub top_z_distance: Coord,
    /// Gap left between the part and support standing on it.
    pub bottom_z_distance: Coord,
    /// Gap left beside the part, all round.
    pub xy_distance: Coord,
    /// How far each contact area is grown past its overhang.
    pub expansion: Coord,
    /// Only support what a column can reach from the bed: columns that
    /// would stand on the part are left out.
    pub on_build_plate_only: bool,
    /// Layers under each contact filled as interface.
    pub top_interface_layers: usize,
    /// Layers over the part, where support stands on it, filled as
    /// interface.
    pub bottom_interface_layers: usize,
    /// Lines of the support body.
    pub base: SupportFill,
    /// Lines of the interface layers.
    pub interface: SupportFill,
}

impl Default for SupportSettings {
    /// Creality Print's defaults: support under overhangs flatter than 30
    /// degrees, 0.2 mm gaps over and under it and 0.35 mm beside it, two
    /// interface layers each way, base lines 2.5 mm apart and interface
    /// lines 0.5 mm apart across them.
    fn default() -> Self {
        let mm = |units| Coord::from_units(units);
        Self {
            style: SupportStyle::Normal,
            automatic: true,
            max_overhang_angle_deg: 60.0,
            top_z_distance: mm(200_000),
            bottom_z_distance: mm(200_000),
            xy_distance: mm(350_000),
            expansion: Coord::default(),
            on_build_plate_only: false,
            top_interface_layers: 2,
            bottom_interface_layers: 2,
            base: SupportFill {
                pattern: InfillPattern::Rectilinear,
                spacing: mm(2_500_000),
                angle_deg: 0.0,
                alternate: false,
            },
            interface: SupportFill {
                pattern: InfillPattern::Rectilinear,
                spacing: mm(500_000),
                angle_deg: 90.0,
                alternate: false,
            },
        }
    }
}

/// Volumes that change where supports go: each object's support blockers
/// and enforcers, sliced on its layers.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SupportVolumes {
    /// On each layer, where overhangs get no support. Missing layers have
    /// none.
    pub blockers: Vec<Vec<ExPolygon>>,
    /// On each layer, where everything unsupported gets support. Missing
    /// layers have none.
    pub enforcers: Vec<Vec<ExPolygon>>,
}

/// The support printed on one layer.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SupportLayer {
    /// Area of the support body.
    pub base: Vec<ExPolygon>,
    /// Area of the interface layers, next to the part. It does not overlap
    /// `base`.
    pub interface: Vec<ExPolygon>,
    /// The lines: an outline round each body island, its sparse lines, then
    /// the interface lines.
    pub paths: Vec<ExtrusionPath>,
}

/// Generate supports for one object, layers in parallel where they do not
/// depend on each other.
///
/// A normal support column runs down until it would land on the part, and on each layer
/// keeps the side gap from the part beside it; where a sloping part falls
/// away underneath, the column carries on below it.
///
/// Where a layer overhangs, its whole part not over the layer below is
/// supported, not just the part past the allowed overhang, so the strips
/// of neighbouring layers on a shallow slope join into one column.
///
/// Tree supports hang the same interface layers under each contact area,
/// then hold them up on branches that keep the same gaps from the part.
///
/// # Arguments
///
/// * `layers` - The object's layers, bottom up.
/// * `outline` - The object's area on each layer.
/// * `settings` - Where supports go and how they are filled.
/// * `flows` - The support line's flow on each layer.
/// * `volumes` - Support blockers and enforcers; the default has none.
///
/// # Returns
///
/// The support of each layer, in layer order: as many as there are
/// layers, outlines and flows, whichever are fewest.
///
/// # Errors
///
/// Returns [`PathError::Geometry`] if the overhang angle is not between 0
/// and 90 degrees.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, fixed_layers, union};
/// use layerforge_path::{Flow, SupportSettings, SupportVolumes, generate_supports};
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let rectangle = |x0: f64, x1: f64| {
///     let corner = |x, y| Point2::from_mm(x, y).expect("in range");
///     union(&[Polygon::new(vec![
///         corner(x0, 0.0), corner(x1, 0.0), corner(x1, 10.0), corner(x0, 10.0),
///     ])])
/// };
/// // A 2 mm wide wall 1 mm tall carrying a 10 mm wide shelf.
/// let layers = fixed_layers(mm(1.4), mm(0.2), mm(0.2))?;
/// let mut outline = vec![rectangle(4.0, 6.0); 5];
/// outline.extend(vec![rectangle(0.0, 10.0); 2]);
/// let flows = vec![Flow::new(mm(0.4), mm(0.2))?; layers.len()];
///
/// let settings = SupportSettings::default();
/// let support = generate_supports(&layers, &outline, &settings, &flows, &SupportVolumes::default())?;
///
/// // Columns stand on the bed either side of the wall, up to a 0.2 mm gap
/// // under the shelf.
/// assert!(!support[0].base.is_empty());
/// assert_ne!(support[3].interface, []);
/// assert!(support[4].interface.is_empty() && support[4].base.is_empty());
/// # Ok::<(), layerforge_path::PathError>(())
/// ```
pub fn generate_supports(
    layers: &[Layer],
    outline: &[Vec<ExPolygon>],
    settings: &SupportSettings,
    flows: &[Flow],
    volumes: &SupportVolumes,
) -> Result<Vec<SupportLayer>, PathError> {
    let count = layers.len().min(outline.len()).min(flows.len());
    let (layers, outline, flows) = (&layers[..count], &outline[..count], &flows[..count]);
    // The first layer a column coming down to each layer would land on:
    // the part there, or within the bottom gap under it.
    let landing: Vec<usize> = (0..count)
        .map(|index| {
            let limit = layers[index].bottom.units() - settings.bottom_z_distance.units();
            layers[..index].partition_point(|layer| layer.slice_z().units() <= limit)
        })
        .collect();
    let mut contacts = contacts(layers, outline, settings, volumes)?;
    // A new column must not start on the part.
    contacts
        .par_iter_mut()
        .enumerate()
        .filter(|(_, contact)| !contact.is_empty())
        .for_each(|(index, contact)| {
            *contact = difference(contact, &gather(&outline[landing[index]..=index]));
        });
    let footing = Footing {
        outline,
        contacts,
        landing,
    };
    let areas = match &settings.style {
        SupportStyle::Normal => columns(&footing)
            .into_par_iter()
            .enumerate()
            .map(|(index, column)| match column.as_slice() {
                [] => column,
                _ => difference(&column, &widen(&outline[index], settings.xy_distance)),
            })
            .collect(),
        SupportStyle::Tree(tree) => tree_support(layers, &footing, settings, tree),
    };
    Ok(areas
        .into_par_iter()
        .enumerate()
        .map(|(index, support)| {
            let interface = interface(&support, &footing, index, settings);
            let base = if interface.is_empty() {
                support
            } else {
                difference(&support, &interface)
            };
            let place = LayerPlace {
                index,
                z: layers[index].top,
                last: false,
            };
            let fills = [&settings.base, &settings.interface];
            let paths = fill(&base, &interface, place, fills, flows[index]);
            SupportLayer {
                base,
                interface,
                paths,
            }
        })
        .collect())
}

/// The contact areas each layer's support column starts from, indexed by
/// the layer the column's top is on: around every overhang outside the
/// blockers, and inside the enforcers, the part of its layer not over the
/// layer below, grown by the expansion and placed on the highest layer
/// that leaves the top gap under it.
fn contacts(
    layers: &[Layer],
    outline: &[Vec<ExPolygon>],
    settings: &SupportSettings,
    volumes: &SupportVolumes,
) -> Result<Vec<Vec<ExPolygon>>, PathError> {
    let angle = settings.max_overhang_angle_deg;
    let overhangs = if settings.automatic {
        overhang_areas(layers, outline, angle)?
    } else {
        vec![Vec::new(); outline.len()]
    };
    let tan = angle.to_radians().tan();
    let found: Vec<Vec<ExPolygon>> = overhangs
        .par_iter()
        .enumerate()
        .map(|(index, overhang)| {
            let enforcer = on_layer(&volumes.enforcers, index);
            // Only layers over another one have overhangs.
            if index == 0 || (overhang.is_empty() && enforcer.is_empty()) {
                return Vec::new();
            }
            let unsupported = difference(&outline[index], &outline[index - 1]);
            let mut contact = if overhang.is_empty() {
                Vec::new()
            } else {
                // The overhang starts `reach` out from the layer below;
                // growing it as far takes in the rest of the layer's new
                // part there.
                #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
                let reach = (layers[index].height().units() as f64 * tan).round() as i64;
                let near = offset(overhang, Coord::from_units(reach), OffsetJoin::Miter);
                let found = intersection(&unsupported, &near);
                match on_layer(&volumes.blockers, index) {
                    [] => found,
                    blocker => difference(&found, blocker),
                }
            };
            if !enforcer.is_empty() {
                contact = union_regions(&contact, &intersection(&unsupported, enforcer));
            }
            widen(&contact, settings.expansion)
        })
        .collect();
    let mut by_top = vec![Vec::new(); layers.len()];
    for (index, contact) in found.into_iter().enumerate() {
        if let Some(top) = column_top(layers, index, settings.top_z_distance) {
            by_top[top].extend(contact);
        }
    }
    if settings.on_build_plate_only {
        // Everything of the part at or below each layer: a column must
        // miss all of it to reach the bed. The side gap does not count,
        // or no column could stand under a shallow slope.
        let mut below = Vec::new();
        let shadows: Vec<Vec<ExPolygon>> = outline
            .iter()
            .map(|area| {
                below = union_regions(&below, area);
                below.clone()
            })
            .collect();
        by_top
            .par_iter_mut()
            .zip(&shadows)
            .filter(|(contact, _)| !contact.is_empty())
            .for_each(|(contact, shadow)| {
                *contact = difference(contact, shadow);
            });
    }
    Ok(by_top)
}

/// Where an object's support starts and lands.
pub(crate) struct Footing<'a> {
    /// The object's area on each layer.
    pub(crate) outline: &'a [Vec<ExPolygon>],
    /// The contact areas, indexed by the layer of the support's top, clear
    /// of the part they would land on there.
    pub(crate) contacts: Vec<Vec<ExPolygon>>,
    /// The first layer of the part support coming down to each layer
    /// would land on: the part there, or within the bottom gap under it.
    pub(crate) landing: Vec<usize>,
}

/// A volume's regions on one layer; none past its last layer.
fn on_layer(regions: &[Vec<ExPolygon>], index: usize) -> &[ExPolygon] {
    regions.get(index).map_or(&[], Vec::as_slice)
}

/// The highest layer under layer `index` whose top leaves a gap of about
/// `gap` (to the nearest half layer) under it, if any.
fn column_top(layers: &[Layer], index: usize, gap: Coord) -> Option<usize> {
    let limit = layers[index].bottom.units() - gap.units();
    // Layers are in height order, so those low enough come first; like
    // Python's `bisect`.
    layers[..index]
        .partition_point(|layer| layer.slice_z().units() <= limit)
        .checked_sub(1)
}

/// The regions of several layers in one list. They may overlap, which is
/// fine as a clip: clipping merges them.
pub(crate) fn gather(layers: &[Vec<ExPolygon>]) -> Vec<ExPolygon> {
    layers.iter().flatten().cloned().collect()
}

/// `regions` grown by `distance`, or as they are if it is not positive.
pub(crate) fn widen(regions: &[ExPolygon], distance: Coord) -> Vec<ExPolygon> {
    if distance.units() > 0 {
        offset(regions, distance, OffsetJoin::Miter)
    } else {
        regions.to_vec()
    }
}

/// Carry the contact areas straight down from the top layer, each column
/// stopping for good where it would land on the part. Each layer depends
/// on the one above, so this runs in order.
///
/// The contacts are already clear of the part. What comes down from the layer above is already clear of the
/// layers it would land on there, so only the layers that newly come
/// within the bottom gap are cut away.
fn columns(footing: &Footing) -> Vec<Vec<ExPolygon>> {
    let Footing {
        outline,
        contacts,
        landing,
    } = footing;
    let mut columns = vec![Vec::new(); contacts.len()];
    let mut carried: Vec<ExPolygon> = Vec::new();
    for index in (0..contacts.len()).rev() {
        let entering = landing[index]..landing.get(index + 1).map_or(index + 1, |&next| next);
        if !carried.is_empty() && !entering.is_empty() {
            carried = difference(&carried, &gather(&outline[entering]));
        }
        if !contacts[index].is_empty() {
            carried = if carried.is_empty() {
                contacts[index].clone()
            } else {
                union_regions(&carried, &contacts[index])
            };
        }
        columns[index].clone_from(&carried);
    }
    columns
}

/// The interface part of layer `index`'s support `area`: what lies under a
/// contact within the top interface layers, and what stands on the part
/// within the bottom interface layers. Support on the bed has no bottom
/// interface.
fn interface(
    area: &[ExPolygon],
    footing: &Footing,
    index: usize,
    settings: &SupportSettings,
) -> Vec<ExPolygon> {
    let Footing {
        outline,
        contacts,
        landing,
    } = footing;
    if area.is_empty() {
        return Vec::new();
    }
    let end = (index + settings.top_interface_layers).min(contacts.len());
    let above = gather(&contacts[index..end]);
    let top = if above.is_empty() {
        Vec::new()
    } else {
        intersection(area, &above)
    };
    // The layers of the part a column going down the next few layers would
    // land on; the support over them is what stands on the part.
    let depth = settings.bottom_interface_layers.min(index);
    let under = &outline[landing[index - depth]..landing[index]];
    if under.is_empty() {
        return top;
    }
    let bottom = intersection(area, &gather(under));
    match (top.is_empty(), bottom.is_empty()) {
        (_, true) => top,
        (true, false) => bottom,
        (false, false) => union_regions(&top, &bottom),
    }
}

/// The lines of one layer's support: an outline round each body island so
/// narrow columns still carry something, sparse lines inside it, then the
/// interface lines.
pub(crate) fn fill(
    base: &[ExPolygon],
    interface: &[ExPolygon],
    place: LayerPlace,
    [base_fill, interface_fill]: [&SupportFill; 2],
    flow: Flow,
) -> Vec<ExtrusionPath> {
    let inset = Coord::from_units(-flow.width().units() / 2);
    let centres = offset(base, inset, OffsetJoin::Miter);
    let outlines = centres
        .iter()
        .flat_map(|region| std::iter::once(&region.contour).chain(&region.holes))
        .map(|polygon| ExtrusionPath {
            // Closed by repeating the first point.
            points: polygon
                .points()
                .iter()
                .chain(polygon.points().first())
                .copied()
                .collect(),
            flow,
            role: InfillRole::Support,
            flow_ratio: 1.0,
        });
    let inside = offset(
        &centres,
        Coord::from_units(-flow.spacing().units()),
        OffsetJoin::Miter,
    );
    let mut paths: Vec<ExtrusionPath> = outlines.collect();
    paths.extend(fill_lines(
        &inside,
        &base_fill.infill(flow),
        place,
        InfillRole::Support,
    ));
    paths.extend(fill_lines(
        &offset(interface, inset, OffsetJoin::Miter),
        &interface_fill.infill(flow),
        place,
        InfillRole::SupportInterface,
    ));
    paths
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Point2, Polygon, fixed_layers, union};

    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn rectangle(x0: f64, x1: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(x0, 0.0),
            corner(x1, 0.0),
            corner(x1, 10.0),
            corner(x0, 10.0),
        ])])
    }

    fn area(regions: &[ExPolygon]) -> f64 {
        regions.iter().map(ExPolygon::area_mm2).sum()
    }

    /// 0.2 mm layers of the given outlines, with 0.4 mm support lines.
    fn support_for(
        outline: &[Vec<ExPolygon>],
        settings: &SupportSettings,
    ) -> Result<Vec<SupportLayer>, PathError> {
        #[allow(clippy::cast_precision_loss)]
        let height = mm(0.2 * outline.len() as f64);
        let layers = fixed_layers(height, mm(0.2), mm(0.2)).expect("valid heights");
        let flows = vec![Flow::new(mm(0.4), mm(0.2)).expect("valid"); layers.len()];
        generate_supports(
            &layers,
            outline,
            settings,
            &flows,
            &SupportVolumes::default(),
        )
    }

    /// A 2 mm wide wall five layers tall carrying a 10 mm shelf two layers
    /// thick.
    fn shelf_on_a_wall() -> Vec<Vec<ExPolygon>> {
        let mut outline = vec![rectangle(4.0, 6.0); 5];
        outline.extend(vec![rectangle(0.0, 10.0); 2]);
        outline
    }

    /// A 10 mm block five layers tall, a 2 mm tower on it five more, then a
    /// 10 mm roof two layers thick: the roof overhangs the block.
    fn roof_over_a_block() -> Vec<Vec<ExPolygon>> {
        let mut outline = vec![rectangle(0.0, 10.0); 5];
        outline.extend(vec![rectangle(0.0, 2.0); 5]);
        outline.extend(vec![rectangle(0.0, 10.0); 2]);
        outline
    }

    #[test]
    fn columns_stand_beside_the_part_up_to_the_top_gap() {
        let support = support_for(&shelf_on_a_wall(), &SupportSettings::default()).expect("valid");

        // The shelf overhangs from 0.35 mm (0.2 mm x tan 60) out from the
        // wall; the 0.35 mm side gap leaves 3.65 mm of each 4 mm side.
        let whole = |layer: &SupportLayer| area(&layer.base) + area(&layer.interface);
        for layer in &support[..4] {
            assert!((whole(layer) - 73.0).abs() < 0.02, "{}", whole(layer));
        }
        // The layer under the shelf is the top gap; the shelf has none.
        assert!(support[4..].iter().all(|layer| whole(layer) == 0.0));
        // Two interface layers under the contact, the body under them, and
        // no bottom interface on the bed.
        assert!(support[2..4].iter().all(|layer| layer.base.is_empty()));
        assert!(support[..2].iter().all(|layer| layer.interface.is_empty()));
    }

    #[test]
    fn support_stands_on_the_part_with_interfaces_both_ends() {
        let support =
            support_for(&roof_over_a_block(), &SupportSettings::default()).expect("valid");

        // Layer 4 is the block's top, 5 the bottom gap, 9 the top gap; the
        // column fills layers 6 to 8, all interface.
        let present: Vec<usize> = support
            .iter()
            .enumerate()
            .filter(|(_, layer)| !layer.base.is_empty() || !layer.interface.is_empty())
            .map(|(index, _)| index)
            .collect();
        assert_eq!(present, [6, 7, 8]);
        assert!(support[6..9].iter().all(|layer| layer.base.is_empty()));
        // Between the tower's side gap and the roof's edge.
        assert!((area(&support[6].interface) - (10.0 - 2.35) * 10.0).abs() < 0.02);
    }

    #[test]
    fn build_plate_only_leaves_out_support_on_the_part() {
        let settings = SupportSettings {
            on_build_plate_only: true,
            ..SupportSettings::default()
        };

        let support = support_for(&roof_over_a_block(), &settings).expect("valid");
        let kept = support_for(&shelf_on_a_wall(), &settings).expect("valid");

        assert!(support.iter().all(|layer| layer.paths.is_empty()));
        assert_ne!(kept[0].paths, []);
    }

    #[test]
    fn layers_get_an_outline_sparse_lines_and_dense_interface() {
        let support = support_for(&shelf_on_a_wall(), &SupportSettings::default()).expect("valid");

        let base = &support[0].paths;
        let closed = |path: &&ExtrusionPath| path.points.first() == path.points.last();
        assert_eq!(base.iter().filter(closed).count(), 2);
        assert!(base.iter().all(|path| path.role == InfillRole::Support));
        // Lines across X, 2.9 mm apart, inside each 3.65 mm side.
        assert!(base.len() > 2);
        let interface = &support[3].paths;
        assert!(
            interface
                .iter()
                .all(|path| path.role == InfillRole::SupportInterface)
        );
        // Lines along Y, 0.86 mm apart across each 3.25 mm side.
        assert!(interface.len() >= 6, "{}", interface.len());
    }

    /// Layers 0.2 mm tall, each `step` mm wider than the one below.
    fn slope(step: f64) -> Vec<Vec<ExPolygon>> {
        (0..20)
            .map(|index| rectangle(0.0, 5.0 + step * f64::from(index)))
            .collect()
    }

    #[test]
    fn steep_slopes_get_no_support() {
        // 0.3 mm a layer is under the 0.35 mm a 60 degree overhang may reach.
        let support = support_for(&slope(0.3), &SupportSettings::default()).expect("valid");

        assert!(support.iter().all(|layer| layer.paths.is_empty()));
    }

    #[test]
    fn shallow_slopes_get_one_column_under_the_whole_slope() {
        // 0.4 mm a layer: each layer overhangs by only 0.05 mm past the
        // allowed reach, but needs its whole 0.4 mm strip held up.
        let support = support_for(&slope(0.4), &SupportSettings::default()).expect("valid");

        // On the bed: one column out to the last layer's edge, 5 + 19 x 0.4
        // = 12.6 mm.
        assert_eq!(support[0].base.len(), 1);
        // Layer 1's strip has no room for a column under its top gap, so
        // the support starts 5.4 mm out; the top 0.8 mm under layers 2 and 3
        // is interface.
        assert!((area(&support[0].base) - (12.6 - 6.2) * 10.0).abs() < 0.02);
        assert!((area(&support[0].interface) - 8.0).abs() < 0.02);
        assert_ne!(support[0].paths, []);
    }

    #[test]
    fn columns_keep_clear_of_a_slope_and_carry_on_under_it() {
        // A 1 mm side gap is wider than the 0.8 mm two layers of the slope
        // step out between each strip and its column's top.
        let settings = SupportSettings {
            xy_distance: mm(1.0),
            ..SupportSettings::default()
        };

        let support = support_for(&slope(0.4), &settings).expect("valid");

        let whole = |layer: &SupportLayer| area(&layer.base) + area(&layer.interface);
        // On the bed from 1 mm beside the first layer out to 12.6 mm, and on
        // layer 10 from 1 mm beside its 9 mm edge.
        assert!((whole(&support[0]) - (12.6 - 6.0) * 10.0).abs() < 0.02);
        assert!((whole(&support[10]) - (12.6 - 10.0) * 10.0).abs() < 0.02);
    }

    #[test]
    fn a_zero_top_gap_puts_the_column_right_under_the_part() {
        let settings = SupportSettings {
            top_z_distance: Coord::default(),
            ..SupportSettings::default()
        };

        let support = support_for(&shelf_on_a_wall(), &settings).expect("valid");

        assert_ne!(support[4].interface, []);
    }

    /// Volumes covering the given x range on every layer of the shelf.
    fn volume(x0: f64, x1: f64) -> Vec<Vec<ExPolygon>> {
        vec![rectangle(x0, x1); shelf_on_a_wall().len()]
    }

    /// Supports for the shelf on a wall with some volumes.
    fn shelf_support(settings: &SupportSettings, volumes: &SupportVolumes) -> Vec<SupportLayer> {
        let outline = shelf_on_a_wall();
        let layers = fixed_layers(mm(1.4), mm(0.2), mm(0.2)).expect("valid heights");
        let flows = vec![Flow::new(mm(0.4), mm(0.2)).expect("valid"); layers.len()];
        generate_supports(&layers, &outline, settings, &flows, volumes).expect("valid")
    }

    fn whole(layer: &SupportLayer) -> f64 {
        area(&layer.base) + area(&layer.interface)
    }

    #[test]
    fn blockers_take_away_the_overhangs_inside_them() {
        // Over the whole left side and the wall.
        let volumes = SupportVolumes {
            blockers: volume(-1.0, 5.0),
            enforcers: Vec::new(),
        };

        let support = shelf_support(&SupportSettings::default(), &volumes);

        // Only the right side, 6.35 to 10 mm, keeps its column.
        assert!(
            (whole(&support[0]) - 36.5).abs() < 0.02,
            "{}",
            whole(&support[0])
        );
    }

    #[test]
    fn enforcers_support_what_is_inside_them_whatever_the_angle() {
        // A 60 degree limit is never reached when nothing may overhang
        // less than vertical, so only the enforced left side is supported.
        let settings = SupportSettings {
            automatic: false,
            ..SupportSettings::default()
        };
        let volumes = SupportVolumes {
            blockers: Vec::new(),
            enforcers: volume(-1.0, 3.0),
        };

        let support = shelf_support(&settings, &volumes);

        // 0 to 3 mm of the shelf's left side, all clear of the wall.
        assert!(
            (whole(&support[0]) - 30.0).abs() < 0.02,
            "{}",
            whole(&support[0])
        );
        assert_eq!(
            shelf_support(&settings, &SupportVolumes::default())[0].paths,
            []
        );
    }

    #[test]
    fn enforcers_reach_slopes_too_steep_for_automatic_support() {
        let volumes = SupportVolumes {
            blockers: Vec::new(),
            enforcers: vec![rectangle(0.0, 20.0); 20],
        };
        let layers = fixed_layers(mm(4.0), mm(0.2), mm(0.2)).expect("valid heights");
        let flows = vec![Flow::new(mm(0.4), mm(0.2)).expect("valid"); layers.len()];
        let settings = SupportSettings::default();

        let support =
            generate_supports(&layers, &slope(0.3), &settings, &flows, &volumes).expect("valid");

        assert_ne!(support[0].paths, []);
    }

    fn tree() -> SupportSettings {
        SupportSettings {
            style: SupportStyle::Tree(TreeSettings::default()),
            ..SupportSettings::default()
        }
    }

    #[test]
    fn trees_hang_the_interface_and_stand_on_thin_branches() {
        let normal = support_for(&shelf_on_a_wall(), &SupportSettings::default()).expect("valid");
        let support = support_for(&shelf_on_a_wall(), &tree()).expect("valid");

        // The two interface layers under the shelf are the same as for
        // columns; under them, branches take much less room.
        for index in 2..4 {
            assert!(
                (area(&support[index].interface) - area(&normal[index].interface)).abs() < 0.02
            );
        }
        assert!(support[..2].iter().all(|layer| layer.interface.is_empty()));
        assert!(whole(&support[0]) > 0.0);
        assert!(
            whole(&support[0]) < whole(&normal[0]) / 4.0,
            "{}",
            whole(&support[0])
        );
        assert!(support[4..].iter().all(|layer| whole(layer) == 0.0));
    }

    #[test]
    fn tree_branches_merge_on_the_way_down() {
        // A 20 mm table top on a 2 mm leg, 8 mm up.
        let leg = |side: f64| {
            let corner = |x, y| Point2::from_mm(x, y).expect("in range");
            let low = 10.0 - side / 2.0;
            union(&[Polygon::new(vec![
                corner(low, low),
                corner(low + side, low),
                corner(low + side, low + side),
                corner(low, low + side),
            ])])
        };
        let mut outline = vec![leg(2.0); 40];
        outline.extend(vec![leg(20.0); 2]);

        let support = support_for(&outline, &tree()).expect("valid");

        // Tips just under the interface, few trunks on the bed.
        let tips = support[36].base.len();
        assert!(tips > 8, "{tips}");
        assert!(
            support[0].base.len() * 2 < tips,
            "{}",
            support[0].base.len()
        );
    }

    #[test]
    fn tree_branches_end_on_the_part() {
        let support = support_for(&roof_over_a_block(), &tree()).expect("valid");

        let present: Vec<usize> = support
            .iter()
            .enumerate()
            .filter(|(_, layer)| whole(layer) > 0.0)
            .map(|(index, _)| index)
            .collect();
        assert_eq!(present, [6, 7, 8]);
    }

    #[test]
    fn invalid_angles_are_rejected() {
        let settings = SupportSettings {
            max_overhang_angle_deg: 95.0,
            ..SupportSettings::default()
        };

        assert!(matches!(
            support_for(&shelf_on_a_wall(), &settings),
            Err(PathError::Geometry(_))
        ));
    }
}
