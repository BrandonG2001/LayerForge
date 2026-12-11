//! Bed adhesion: brims round each object's first layer (outside it,
//! inside its holes, or as mouse ears at its sharp corners only), a skirt
//! round everything on the plate, and rafts to build objects on.

use std::f64::consts::TAU;

use layerforge_core::{
    Coord, ExPolygon, OffsetJoin, Point2, Polygon, difference, intersection, offset, union,
};
use rayon::prelude::*;

use crate::support::fill;
use crate::{
    ExtrusionPath, Flow, InfillPattern, InfillRole, InfillSettings, LayerPlace, SupportFill,
    SupportLayer, fill_lines,
};

/// Corners of a mouse ear's disc.
const EAR_SIDES: u32 = 32;

/// Where a brim goes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum BrimType {
    /// No brim.
    #[default]
    None,
    /// Round the outside of the object.
    Outer,
    /// Inside the object's holes.
    Inner,
    /// Round the outside and inside the holes.
    OuterAndInner,
    /// A disc at each sharp outside corner only.
    Ears,
}

named!(BrimType, "brim_type",
    "no_brim" => Self::None,
    "outer_only" => Self::Outer,
    "inner_only" => Self::Inner,
    "outer_and_inner" => Self::OuterAndInner,
    "brim_ears" => Self::Ears,
);

/// One object's brim.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrimSettings {
    /// Where the brim goes.
    pub kind: BrimType,
    /// How far the brim reaches from the gap round the object; the radius
    /// of mouse ears.
    pub width: Coord,
    /// Gap left between the object and its brim, so the brim peels off.
    pub object_gap: Coord,
    /// Outside corners sharper than this, in degrees, get mouse ears.
    pub ear_max_angle_deg: f64,
    /// How far along the outline either side of a point its corner angle
    /// is measured, so a corner rounded by many short edges still counts.
    pub ear_detection_length: Coord,
}

impl Default for BrimSettings {
    /// No brim; when one is chosen, 5 mm wide, 0.1 mm from the object,
    /// with ears at corners sharper than 125 degrees measured over 1 mm.
    fn default() -> Self {
        Self {
            kind: BrimType::None,
            width: Coord::from_units(5_000_000),
            object_gap: Coord::from_units(100_000),
            ear_max_angle_deg: 125.0,
            ear_detection_length: Coord::from_units(1_000_000),
        }
    }
}

/// One object's brim.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Brim {
    /// The area it covers.
    pub area: Vec<ExPolygon>,
    /// Its loops, closed by repeating their first point.
    pub loops: Vec<ExtrusionPath>,
}

/// Brims for every object on a plate, objects in parallel.
///
/// Each brim keeps its object's gap from every other object, and where two
/// brims would overlap the earlier object's keeps the area.
///
/// # Arguments
///
/// * `footprints` - Each object's first layer.
/// * `settings` - Each object's brim.
/// * `flows` - Each object's first-layer line flow.
///
/// # Returns
///
/// Each object's brim, as many as there are footprints, settings and
/// flows, whichever are fewest.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, union};
/// use layerforge_path::{BrimSettings, BrimType, Flow, plate_brims};
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let corner = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = union(&[Polygon::new(vec![
///     corner(0.0, 0.0), corner(10.0, 0.0), corner(10.0, 10.0), corner(0.0, 10.0),
/// ])]);
/// let brim = BrimSettings { kind: BrimType::Outer, width: mm(2.0), ..BrimSettings::default() };
///
/// let loops = plate_brims(&[square], &[brim], &[Flow::new(mm(0.4), mm(0.2))?]);
///
/// // Loops about 0.36 mm apart fill the 2 mm round the square.
/// assert_eq!(loops[0].loops.len(), 6);
/// # Ok::<(), layerforge_path::PathError>(())
/// ```
#[must_use]
pub fn plate_brims(
    footprints: &[Vec<ExPolygon>],
    settings: &[BrimSettings],
    flows: &[Flow],
) -> Vec<Brim> {
    let count = footprints.len().min(settings.len()).min(flows.len());
    let areas: Vec<Vec<ExPolygon>> = (0..count)
        .into_par_iter()
        .map(|index| brim_area(&footprints[index], &settings[index]))
        .collect();
    (0..count)
        .into_par_iter()
        .map(|index| {
            if areas[index].is_empty() {
                return Brim::default();
            }
            // Every other object with its own gap, and earlier brims.
            let others: Vec<ExPolygon> = (0..count)
                .filter(|&other| other != index)
                .flat_map(|other| {
                    let kept = offset(
                        &footprints[other],
                        settings[other].object_gap,
                        OffsetJoin::Miter,
                    );
                    let earlier = if other < index {
                        areas[other].clone()
                    } else {
                        Vec::new()
                    };
                    kept.into_iter().chain(earlier)
                })
                .collect();
            let area = if others.is_empty() {
                areas[index].clone()
            } else {
                difference(&areas[index], &others)
            };
            let loops = loops_in(&area, flows[index], InfillRole::Brim);
            Brim { area, loops }
        })
        .collect()
}

/// The area one object's brim covers.
fn brim_area(footprint: &[ExPolygon], settings: &BrimSettings) -> Vec<ExPolygon> {
    if footprint.is_empty() || settings.width.units() <= 0 {
        return Vec::new();
    }
    let near = offset(footprint, settings.object_gap, OffsetJoin::Miter);
    let reach = Coord::from_units(settings.object_gap.units() + settings.width.units());
    // The outlines without their holes: outside them is outer brim.
    let filled: Vec<ExPolygon> = footprint
        .iter()
        .map(|region| ExPolygon {
            contour: region.contour.clone(),
            holes: Vec::new(),
        })
        .collect();
    let ring = || difference(&offset(footprint, reach, OffsetJoin::Miter), &near);
    match settings.kind {
        BrimType::None => Vec::new(),
        BrimType::Outer => difference(&ring(), &filled),
        BrimType::Inner => intersection(&ring(), &filled),
        BrimType::OuterAndInner => ring(),
        BrimType::Ears => {
            let discs: Vec<Polygon> = footprint
                .iter()
                .flat_map(|region| ear_centres(&region.contour, settings))
                .map(|centre| disc(centre, settings.width, EAR_SIDES))
                .collect();
            if discs.is_empty() {
                return Vec::new();
            }
            difference(
                &union(&discs),
                &offset(&filled, settings.object_gap, OffsetJoin::Miter),
            )
        }
    }
}

/// Where mouse ears go on an anticlockwise outline: at outside corners
/// sharper than the limit, measured between the points the detection
/// length away either side, sharpest first and at least an ear's radius
/// apart.
fn ear_centres(contour: &Polygon, settings: &BrimSettings) -> Vec<Point2> {
    let points = contour.points();
    let count = points.len();
    if count < 3 {
        return Vec::new();
    }
    let xy = |point: Point2| {
        #[allow(clippy::cast_precision_loss)]
        let pair = (point.x.units() as f64, point.y.units() as f64);
        pair
    };
    let at = |index: usize| xy(points[index % count]);
    // Distance along the outline to each point, three times round so a
    // window never runs off either end.
    let mut along: Vec<f64> = Vec::with_capacity(3 * count + 1);
    along.push(0.0);
    for index in 0..3 * count {
        let ((x0, y0), (x1, y1)) = (at(index), at(index + 1));
        along.push(along[index] + (x1 - x0).hypot(y1 - y0));
    }
    if along[count] < 4.0 {
        return Vec::new();
    }
    #[allow(clippy::cast_precision_loss)]
    let length = (settings.ear_detection_length.units() as f64)
        .min(along[count] / 4.0)
        .max(1.0);
    let limit = settings.ear_max_angle_deg.to_radians();
    let (mut back, mut ahead) = (0, count);
    let mut corners: Vec<(f64, usize)> = Vec::new();
    for index in count..2 * count {
        // Both windows only move forwards as the point does, like two
        // fingers walking along the outline.
        while along[index] - along[back + 1] >= length {
            back += 1;
        }
        ahead = ahead.max(index);
        while along[ahead] - along[index] < length {
            ahead += 1;
        }
        let ((bx, by), (x, y), (ax, ay)) = (at(back), at(index), at(ahead));
        let (inward, outward) = ((x - bx, y - by), (ax - x, ay - y));
        let turn = inward.0 * outward.1 - inward.1 * outward.0;
        if turn <= 0.0 {
            // Straight or turning inwards: not an outside corner.
            continue;
        }
        // The angle inside the corner, between the ways back and ahead.
        let angle = turn.atan2(-(inward.0 * outward.0 + inward.1 * outward.1));
        if angle <= limit {
            corners.push((angle, index - count));
        }
    }
    corners.sort_by(|a, b| a.0.total_cmp(&b.0));
    #[allow(clippy::cast_precision_loss)]
    let spacing = settings.width.units() as f64;
    let mut centres: Vec<(f64, f64)> = Vec::new();
    for &(_, index) in &corners {
        let (x, y) = at(index);
        if centres
            .iter()
            .all(|&(cx, cy)| (x - cx).hypot(y - cy) >= spacing)
        {
            centres.push((x, y));
        }
    }
    centres
        .into_iter()
        .map(|(x, y)| {
            #[allow(clippy::cast_possible_truncation)]
            let point = Point2::new(
                Coord::from_units(x.round() as i64),
                Coord::from_units(y.round() as i64),
            );
            point
        })
        .collect()
}

/// A disc of `radius` round `centre` with `sides` corners, as an
/// anticlockwise polygon.
pub(crate) fn disc(centre: Point2, radius: Coord, sides: u32) -> Polygon {
    #[allow(clippy::cast_precision_loss)]
    let radius = radius.units() as f64;
    Polygon::new(
        (0..sides)
            .map(|side| {
                let angle = TAU * f64::from(side) / f64::from(sides);
                #[allow(clippy::cast_possible_truncation)]
                let point = Point2::new(
                    Coord::from_units(centre.x.units() + (radius * angle.cos()).round() as i64),
                    Coord::from_units(centre.y.units() + (radius * angle.sin()).round() as i64),
                );
                point
            })
            .collect(),
    )
}

/// Loops filling an area, a flow's spacing apart, the first along its
/// edge.
fn loops_in(area: &[ExPolygon], flow: Flow, role: InfillRole) -> Vec<ExtrusionPath> {
    let centres = offset(
        area,
        Coord::from_units(-flow.width().units() / 2),
        OffsetJoin::Miter,
    );
    let settings = InfillSettings {
        pattern: InfillPattern::Concentric,
        density: 1.0,
        angle_deg: 0.0,
        alternate: false,
        flow,
        wall_overlap: 0.0,
    };
    fill_lines(&centres, &settings, LayerPlace::default(), role)
}

/// A raft under one object: a few layers of support material wider than
/// the object's first layer, sparse below and dense on top.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RaftSettings {
    /// How far the raft reaches past the object's first layer.
    pub expansion: Coord,
    /// How much further the raft's first layer reaches, to hold it down.
    pub first_layer_expansion: Coord,
    /// Fraction of the raft's first layer covered with lines.
    pub first_layer_density: f64,
    /// Dense layers on top, under the object; at most all but the first.
    pub interface_layers: usize,
    /// Lines of the layers below the interface. They turn on alternate
    /// layers when `alternate` is set, so the layers cross.
    pub base: SupportFill,
    /// Lines of the interface layers.
    pub interface: SupportFill,
}

/// Generate a raft under one object, layers in parallel.
///
/// The raft covers the object's first layer and anything else standing on
/// it, such as supports, grown by the expansion; its first layer reaches
/// further still.
///
/// # Arguments
///
/// * `footprint` - What stands on the raft.
/// * `settings` - The raft's size and lines.
/// * `flows` - The line's flow on each raft layer, bottom up: one per
///   layer.
///
/// # Returns
///
/// Each raft layer, bottom up: the area of the layers under the interface
/// as `base`, of the interface layers as `interface`, and their lines.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, union};
/// use layerforge_path::{Flow, RaftSettings, SupportSettings, generate_raft};
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let corner = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = union(&[Polygon::new(vec![
///     corner(0.0, 0.0), corner(10.0, 0.0), corner(10.0, 10.0), corner(0.0, 10.0),
/// ])]);
/// let support = SupportSettings::default();
/// let settings = RaftSettings {
///     expansion: mm(1.5),
///     first_layer_expansion: mm(2.0),
///     first_layer_density: 0.9,
///     interface_layers: 2,
///     base: support.base,
///     interface: support.interface,
/// };
///
/// let raft = generate_raft(&square, &settings, &[Flow::new(mm(0.4), mm(0.2))?; 3]);
///
/// // One base layer under two interface layers.
/// assert_eq!(raft.len(), 3);
/// assert_eq!(raft[0].interface, []);
/// assert_eq!(raft[2].base, []);
/// # Ok::<(), layerforge_path::PathError>(())
/// ```
#[must_use]
pub fn generate_raft(
    footprint: &[ExPolygon],
    settings: &RaftSettings,
    flows: &[Flow],
) -> Vec<SupportLayer> {
    if footprint.is_empty() {
        return vec![SupportLayer::default(); flows.len()];
    }
    let area = offset(footprint, settings.expansion, OffsetJoin::Round);
    let first_area = offset(&area, settings.first_layer_expansion, OffsetJoin::Round);
    let interface_from = flows.len().saturating_sub(settings.interface_layers).max(1);
    flows
        .par_iter()
        .enumerate()
        .map(|(index, &flow)| {
            let place = LayerPlace {
                index,
                z: Coord::default(),
                last: false,
            };
            let (base, interface, base_fill) = if index == 0 {
                // Lines this far apart edge to edge cover the density.
                #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
                let gap = (flow.spacing().units() as f64
                    * (1.0 / settings.first_layer_density.clamp(0.01, 1.0) - 1.0))
                    .round() as i64;
                let first = SupportFill {
                    spacing: Coord::from_units(gap),
                    ..settings.base
                };
                (first_area.clone(), Vec::new(), first)
            } else if index < interface_from {
                (area.clone(), Vec::new(), settings.base)
            } else {
                (Vec::new(), area.clone(), settings.base)
            };
            let paths = fill(
                &base,
                &interface,
                place,
                [&base_fill, &settings.interface],
                flow,
            );
            SupportLayer {
                base,
                interface,
                paths,
            }
        })
        .collect()
}

/// Skirt loops round everything on the first layer: round the convex hull
/// of `footprint`, `distance` from it, outermost first.
///
/// # Arguments
///
/// * `footprint` - What the skirt goes round: objects, their brims and
///   supports.
/// * `loops` - How many loops.
/// * `distance` - Gap between the hull and the innermost loop's edge.
/// * `flow` - The skirt line's flow.
///
/// # Returns
///
/// The loops, closed by repeating their first point; none if there is
/// nothing to go round.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, union};
/// use layerforge_path::{Flow, skirt_loops};
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let corner = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = union(&[Polygon::new(vec![
///     corner(0.0, 0.0), corner(10.0, 0.0), corner(10.0, 10.0), corner(0.0, 10.0),
/// ])]);
///
/// let skirt = skirt_loops(&square, 2, mm(3.0), Flow::new(mm(0.4), mm(0.2))?);
///
/// assert_eq!(skirt.len(), 2);
/// # Ok::<(), layerforge_path::PathError>(())
/// ```
#[must_use]
pub fn skirt_loops(
    footprint: &[ExPolygon],
    loops: usize,
    distance: Coord,
    flow: Flow,
) -> Vec<ExtrusionPath> {
    let Some(hull) = convex_hull(footprint.iter().flat_map(|region| region.contour.points()))
    else {
        return Vec::new();
    };
    let hull = [ExPolygon {
        contour: hull,
        holes: Vec::new(),
    }];
    let first = distance.units() + flow.width().units() / 2;
    (0..loops)
        .rev()
        .flat_map(|step| {
            let reach = i64::try_from(step)
                .map_or(i64::MAX, |step| step.saturating_mul(flow.spacing().units()));
            offset(
                &hull,
                Coord::from_units(first.saturating_add(reach)),
                OffsetJoin::Round,
            )
        })
        .map(|region| {
            let points = region.contour.points();
            ExtrusionPath {
                points: points.iter().chain(points.first()).copied().collect(),
                flow,
                role: InfillRole::Skirt,
                flow_ratio: 1.0,
            }
        })
        .collect()
}

/// The convex hull of some points, anticlockwise, by Andrew's monotone
/// chain; `None` for fewer than three points not all in a line.
fn convex_hull<'a>(points: impl Iterator<Item = &'a Point2>) -> Option<Polygon> {
    let mut sorted: Vec<(i64, i64)> = points
        .map(|point| (point.x.units(), point.y.units()))
        .collect();
    sorted.sort_unstable();
    sorted.dedup();
    // Whether `c` turns left from the line `a` to `b`; i128 so the product
    // of two nanometre lengths cannot overflow.
    let left = |a: (i64, i64), b: (i64, i64), c: (i64, i64)| {
        i128::from(b.0 - a.0) * i128::from(c.1 - a.1)
            - i128::from(b.1 - a.1) * i128::from(c.0 - a.0)
            > 0
    };
    let mut hull: Vec<(i64, i64)> = Vec::with_capacity(sorted.len() + 1);
    // The lower chain left to right, then the upper chain back.
    for &point in &sorted {
        while hull.len() >= 2 && !left(hull[hull.len() - 2], hull[hull.len() - 1], point) {
            hull.pop();
        }
        hull.push(point);
    }
    let lower = hull.len() + 1;
    for &point in sorted.iter().rev().skip(1) {
        while hull.len() >= lower && !left(hull[hull.len() - 2], hull[hull.len() - 1], point) {
            hull.pop();
        }
        hull.push(point);
    }
    // The last point is the first again.
    hull.pop();
    (hull.len() >= 3).then(|| {
        Polygon::new(
            hull.into_iter()
                .map(|(x, y)| Point2::new(Coord::from_units(x), Coord::from_units(y)))
                .collect(),
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn polygon(points: &[(f64, f64)]) -> Polygon {
        Polygon::new(
            points
                .iter()
                .map(|&(x, y)| Point2::from_mm(x, y).expect("in range"))
                .collect(),
        )
    }

    fn square(x0: f64, y0: f64, size: f64) -> Vec<ExPolygon> {
        union(&[polygon(&[
            (x0, y0),
            (x0 + size, y0),
            (x0 + size, y0 + size),
            (x0, y0 + size),
        ])])
    }

    /// A 20 mm square with a 10 mm square hole.
    fn frame() -> Vec<ExPolygon> {
        let mut hole = polygon(&[(5.0, 5.0), (15.0, 5.0), (15.0, 15.0), (5.0, 15.0)]).into_points();
        hole.reverse();
        union(&[
            polygon(&[(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0)]),
            Polygon::new(hole),
        ])
    }

    fn area(regions: &[ExPolygon]) -> f64 {
        regions.iter().map(ExPolygon::area_mm2).sum()
    }

    fn brim(kind: BrimType) -> BrimSettings {
        BrimSettings {
            kind,
            width: mm(2.0),
            ..BrimSettings::default()
        }
    }

    fn flow() -> Flow {
        Flow::new(mm(0.4), mm(0.2)).expect("valid")
    }

    #[test]
    fn brim_types_cover_the_outside_the_holes_or_both() {
        let outer = brim_area(&frame(), &brim(BrimType::Outer));
        let inner = brim_area(&frame(), &brim(BrimType::Inner));
        let both = brim_area(&frame(), &brim(BrimType::OuterAndInner));

        // Outside: a 2 mm band from 20.2 to 24.2 mm wide, its corners
        // mitred square.
        assert!((area(&outer) - (24.2 * 24.2 - 20.2 * 20.2)).abs() < 1e-6);
        // Inside the hole: from 9.8 down to 5.8 mm.
        assert!((area(&inner) - (9.8 * 9.8 - 5.8 * 5.8)).abs() < 1e-6);
        assert!((area(&both) - area(&outer) - area(&inner)).abs() < 1e-6);
        assert_eq!(brim_area(&frame(), &brim(BrimType::None)), []);
    }

    #[test]
    fn mouse_ears_sit_on_sharp_corners_only() {
        // A square's four right-angled corners and a triangle's three;
        // an octagon's corners are too blunt at 135 degrees.
        let octagon: Vec<(f64, f64)> = (0..8)
            .map(|side| {
                let angle = TAU * f64::from(side) / 8.0;
                (20.0 * angle.cos(), 20.0 * angle.sin())
            })
            .collect();
        let settings = brim(BrimType::Ears);

        let count = |outline: &Polygon| ear_centres(outline, &settings).len();

        assert_eq!(count(&square(0.0, 0.0, 10.0)[0].contour), 4);
        assert_eq!(count(&polygon(&[(0.0, 0.0), (10.0, 0.0), (5.0, 8.0)])), 3);
        assert_eq!(count(&polygon(&octagon)), 0);
        // Each ear is a disc less the quarter, and the 0.1 mm strips
        // along two sides, within the gap of the square.
        let ears = brim_area(&square(0.0, 0.0, 10.0), &settings);
        let disc_area = area(&union(&[disc(Point2::default(), mm(2.0), EAR_SIDES)]));
        let expected = disc_area * 0.75 - 2.0 * 0.1 * 2.0;
        assert_eq!(ears.len(), 4);
        for ear in &ears {
            assert!(
                (ear.area_mm2() - expected).abs() < 0.05,
                "{}",
                ear.area_mm2()
            );
        }
    }

    #[test]
    fn a_rounded_corner_counts_as_one_corner() {
        // A square whose corner at the origin is rounded by 0.5 mm in ten
        // short edges.
        let mut points: Vec<(f64, f64)> = (0..=10)
            .map(|step| {
                let angle = TAU / 2.0 + TAU / 4.0 * f64::from(step) / 10.0;
                (0.5 + 0.5 * angle.cos(), 0.5 + 0.5 * angle.sin())
            })
            .collect();
        points.extend([(10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]);

        let centres = ear_centres(&polygon(&points), &brim(BrimType::Ears));

        assert_eq!(centres.len(), 4);
    }

    #[test]
    fn brims_keep_clear_of_other_objects_and_each_other() {
        // Two 10 mm squares 3 mm apart, each with a 2 mm brim.
        let footprints = [square(0.0, 0.0, 10.0), square(13.0, 0.0, 10.0)];
        let settings = [brim(BrimType::Outer); 2];

        let brims = plate_brims(&footprints, &settings, &[flow(); 2]);
        let loops: Vec<&Vec<ExtrusionPath>> = brims.iter().map(|brim| &brim.loops).collect();

        // No loop of either crosses into the other square or its gap.
        for (index, object) in loops.iter().enumerate() {
            let other = &footprints[1 - index];
            let near = offset(other, mm(0.1), OffsetJoin::Miter);
            for line in *object {
                let inside =
                    layerforge_core::clip_polylines(std::slice::from_ref(&line.points), &near);
                assert!(
                    inside
                        .iter()
                        .all(|piece| piece.len() < 2 || piece[0] == piece[1])
                );
            }
        }
        // The first keeps its whole ring; the second gives up the gap
        // between them, so its brim is a C and has fewer loops.
        assert_eq!(loops[0].len(), 6);
        assert!((3..6).contains(&loops[1].len()), "{}", loops[1].len());
    }

    #[test]
    fn the_skirt_goes_round_the_hull_outermost_first() {
        // Two squares far apart: the skirt runs round both together.
        let footprint: Vec<ExPolygon> = square(0.0, 0.0, 10.0)
            .into_iter()
            .chain(square(30.0, 0.0, 10.0))
            .collect();

        let skirt = skirt_loops(&footprint, 3, mm(2.0), flow());

        assert_eq!(skirt.len(), 3);
        assert!(skirt.iter().all(|line| line.role == InfillRole::Skirt));
        let lengths: Vec<f64> = skirt.iter().map(ExtrusionPath::length_mm).collect();
        // Round a 40 x 10 mm hull, 2.2 mm out: 2 x 50 + 2 pi x 2.2.
        let expected = 100.0 + TAU * 2.2;
        assert!((lengths[2] - expected).abs() < 0.05, "{lengths:?}");
        assert!(lengths[0] > lengths[1] && lengths[1] > lengths[2]);
        assert_eq!(skirt_loops(&[], 3, mm(2.0), flow()), []);
    }

    fn raft_settings() -> RaftSettings {
        let support = crate::SupportSettings::default();
        RaftSettings {
            expansion: mm(1.5),
            first_layer_expansion: mm(2.0),
            first_layer_density: 0.9,
            interface_layers: 2,
            base: SupportFill {
                alternate: true,
                ..support.base
            },
            interface: support.interface,
        }
    }

    #[test]
    fn a_raft_is_wider_than_the_object_and_dense_on_top() {
        let raft = generate_raft(&square(0.0, 0.0, 10.0), &raft_settings(), &[flow(); 4]);

        // 1.5 mm round the square, rounded at the corners, and 2 mm more
        // on the first layer.
        let rounded = |reach: f64| 100.0 + 40.0 * reach + std::f64::consts::PI * reach * reach;
        assert!((area(&raft[0].base) - rounded(3.5)).abs() < 0.05);
        assert!((area(&raft[1].base) - rounded(1.5)).abs() < 0.05);
        assert_eq!(raft[1].interface, []);
        assert!(raft[2..].iter().all(|layer| layer.base.is_empty()));
        assert!((area(&raft[3].interface) - rounded(1.5)).abs() < 0.05);
        // The dense first layer has more line than the sparse one over it.
        let length = |layer: &SupportLayer| -> f64 {
            layer.paths.iter().map(ExtrusionPath::length_mm).sum()
        };
        assert!(length(&raft[0]) > 3.0 * length(&raft[1]));
        assert!(
            raft[3]
                .paths
                .iter()
                .all(|path| path.role == InfillRole::SupportInterface)
        );
    }

    #[test]
    fn a_raft_keeps_its_first_layer_out_of_the_interface() {
        let raft = generate_raft(&square(0.0, 0.0, 10.0), &raft_settings(), &[flow(); 2]);

        assert_ne!(raft[0].base, []);
        assert_ne!(raft[1].interface, []);
        assert_eq!(
            generate_raft(&[], &raft_settings(), &[flow(); 2])[0],
            SupportLayer::default()
        );
    }

    #[test]
    fn brim_types_parse_by_project_names() {
        assert_eq!("brim_ears".parse(), Ok(BrimType::Ears));
        assert_eq!("no_brim".parse(), Ok(BrimType::None));
        assert!("auto_brim".parse::<BrimType>().is_err());
    }
}
