//! Tree supports: thin branches that start under each contact area and
//! lean together on their way down, merging into trunks, so a few columns
//! carry what normal supports would fill solid.
//!
//! The contact areas and their top interface layers are the same as for
//! normal supports. Under the interface, branch tips sit along the edge of
//! each contact area and on a grid inside it. Going down a layer, each
//! branch leans towards its neighbours by at most the branch angle, steps
//! aside from the part to keep the side gap, and thickens by the diameter
//! angle; branches that meet merge into one, and a branch that finds the
//! part under it ends there. This follows the general idea of Vanek,
//! Galicia and Benes, "Clever Support" (2014), not any slicer's code.

use std::iter::once;
use std::ops::Range;

use layerforge_core::{
    Coord, ExPolygon, Layer, OffsetJoin, Point2, Polygon, difference, offset, union, union_regions,
};
use rayon::prelude::*;

use crate::SupportSettings;
use crate::adhesion::disc;
use crate::support::{Footing, gather, widen};

/// Corners of a branch's cross-section.
const BRANCH_SIDES: u32 = 16;

/// Steepest angle, in degrees from vertical, a branch may lean or widen
/// at; larger settings are cut back to it.
const STEEPEST_DEG: f64 = 85.0;

/// Branches lean towards the others within this many branch distances.
const REACH: f64 = 2.0;

/// Cells along the longer side of the grid that finds the part's edges.
const GRID_CELLS: f64 = 256.0;

/// Smallest cell of that grid, in coordinate units (1 mm).
const MIN_CELL: f64 = 1e6;

/// How tree supports branch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TreeSettings {
    /// Steepest a branch leans, in degrees from vertical.
    pub branch_angle_deg: f64,
    /// Distance between branch tips under a contact area; branches lean
    /// towards the others within twice this.
    pub branch_distance: Coord,
    /// Diameter of a branch at its tip.
    pub tip_diameter: Coord,
    /// How fast a branch thickens on its way down, in degrees from
    /// vertical on each side.
    pub diameter_angle_deg: f64,
}

impl Default for TreeSettings {
    /// Creality Print's defaults: branches leaning up to 40 degrees, tips
    /// 0.8 mm across and 5 mm apart, thickening at 5 degrees.
    fn default() -> Self {
        Self {
            branch_angle_deg: 40.0,
            branch_distance: Coord::from_units(5_000_000),
            tip_diameter: Coord::from_units(800_000),
            diameter_angle_deg: 5.0,
        }
    }
}

/// One branch on one layer: the middle of its cross-section and its
/// radius.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Node {
    centre: Point2,
    radius: Coord,
}

/// The area of tree support on each layer, clear of the part: the top
/// interface layers under each contact area, then the branches under
/// them.
///
/// # Arguments
///
/// * `layers` - The object's layers, bottom up.
/// * `footing` - Where the support starts and lands, as for normal
///   supports.
/// * `settings` - The gaps and interface layers.
/// * `tree` - How the branches grow.
///
/// # Returns
///
/// One list of regions for each layer.
pub(crate) fn tree_support(
    layers: &[Layer],
    footing: &Footing,
    settings: &SupportSettings,
    tree: &TreeSettings,
) -> Vec<Vec<ExPolygon>> {
    let count = footing.contacts.len();
    let Some(top) = footing
        .contacts
        .iter()
        .rposition(|contact| !contact.is_empty())
    else {
        return vec![Vec::new(); count];
    };
    // What a branch on each layer must keep clear of: the part beside it
    // and within the bottom gap under it, widened by the side gap. Layers
    // above the highest contact never carry a branch.
    let obstacles: Vec<Vec<ExPolygon>> = (0..count)
        .into_par_iter()
        .map(|index| {
            if index > top {
                return Vec::new();
            }
            match &footing.outline[footing.landing[index]..=index] {
                [one] => widen(one, settings.xy_distance),
                // Offsetting merges the layers; with no gap to offset by,
                // a union does. The edge grid needs them not to overlap.
                near if settings.xy_distance.units() > 0 => {
                    widen(&gather(near), settings.xy_distance)
                }
                near => union_regions(&gather(near), &[]),
            }
        })
        .collect();
    let depth = settings.top_interface_layers;
    let hanging = hanging(footing, &obstacles, depth);
    // The tips go under the lowest interface layer of each contact.
    let tip_radius = Coord::from_units((tree.tip_diameter.units() / 2).max(1));
    let spacing = Coord::from_units(tree.branch_distance.units().max(2 * tip_radius.units()));
    let tips: Vec<Vec<Point2>> = (0..count)
        .into_par_iter()
        .map(|index| match footing.contacts.get(index + depth) {
            Some(contact) => tip_points(contact, tip_radius, spacing),
            None => Vec::new(),
        })
        .collect();
    let branches = grow(layers, &tips, &obstacles, tree, settings.xy_distance);
    branches
        .into_par_iter()
        .zip(hanging)
        .zip(&obstacles)
        .map(|((nodes, hang), obstacle)| {
            if nodes.is_empty() {
                return hang;
            }
            let discs: Vec<Polygon> = nodes
                .iter()
                .map(|node| disc(node.centre, node.radius, BRANCH_SIDES))
                .collect();
            let area = difference(&union(&discs), obstacle);
            if hang.is_empty() {
                area
            } else {
                union_regions(&hang, &area)
            }
        })
        .collect()
}

/// The top interface layers under each contact area: each contact carried
/// down `depth` layers like a normal support column, stopping where it
/// would land on the part, and kept clear of the obstacles.
fn hanging(footing: &Footing, obstacles: &[Vec<ExPolygon>], depth: usize) -> Vec<Vec<ExPolygon>> {
    let Footing {
        outline,
        contacts,
        landing,
    } = footing;
    (0..contacts.len())
        .into_par_iter()
        .map(|index| {
            let end = (index + depth).min(contacts.len());
            // Each contact is already clear of the part it would land on
            // at its own layer; on the way down to this one it must also
            // miss what comes within the bottom gap in between.
            let carried: Vec<ExPolygon> = (index..end)
                .filter(|&top| !contacts[top].is_empty())
                .flat_map(|top| match &outline[landing[index]..landing[top]] {
                    [] => contacts[top].clone(),
                    between => difference(&contacts[top], &gather(between)),
                })
                .collect();
            if carried.is_empty() {
                carried
            } else {
                difference(&carried, &obstacles[index])
            }
        })
        .collect()
}

/// Where the branch tips under `regions` go: along the edge of each region
/// shrunk by the tip's radius (or along the region itself when it is too
/// thin to shrink), `spacing` apart, and on a grid `spacing` apart inside
/// it, at least half a spacing in from its edge.
fn tip_points(regions: &[ExPolygon], radius: Coord, spacing: Coord) -> Vec<Point2> {
    regions
        .iter()
        .flat_map(|region| {
            let single = std::slice::from_ref(region);
            let inset = offset(
                single,
                Coord::from_units(-radius.units()),
                OffsetJoin::Miter,
            );
            let edges = if inset.is_empty() {
                single.to_vec()
            } else {
                inset
            };
            let mut points: Vec<Point2> = edges
                .iter()
                .flat_map(rings)
                .flat_map(|ring| along(ring, spacing))
                .collect();
            let core = offset(
                single,
                Coord::from_units(-spacing.units() / 2),
                OffsetJoin::Miter,
            );
            points.extend(core.iter().flat_map(|region| grid_inside(region, spacing)));
            points
        })
        .collect()
}

/// A region's outer contour, then its holes.
fn rings(region: &ExPolygon) -> impl Iterator<Item = &Polygon> {
    once(&region.contour).chain(&region.holes)
}

/// Points round a closed ring `spacing` apart, starting at its first
/// corner.
fn along(ring: &Polygon, spacing: Coord) -> Vec<Point2> {
    let points = ring.points();
    #[allow(clippy::cast_precision_loss)]
    let spacing = spacing.units() as f64;
    let mut found = Vec::new();
    // How far along the current edge the next point is.
    let mut next = 0.0;
    for (index, &start) in points.iter().enumerate() {
        let (from, to) = (xy(start), xy(points[(index + 1) % points.len()]));
        let length = (to[0] - from[0]).hypot(to[1] - from[1]);
        while next <= length {
            let share = if length > 0.0 { next / length } else { 0.0 };
            found.push(point([
                from[0] + (to[0] - from[0]) * share,
                from[1] + (to[1] - from[1]) * share,
            ]));
            next += spacing;
        }
        next -= length;
    }
    found
}

/// The points of a grid `spacing` apart, lined up with the origin, inside
/// `region`.
fn grid_inside(region: &ExPolygon, spacing: Coord) -> Vec<Point2> {
    let step = spacing.units();
    let points = region.contour.points();
    let (Some(low), Some(high)) = (
        points.iter().copied().reduce(|a, b| {
            Point2::new(
                Coord::from_units(a.x.units().min(b.x.units())),
                Coord::from_units(a.y.units().min(b.y.units())),
            )
        }),
        points.iter().copied().reduce(|a, b| {
            Point2::new(
                Coord::from_units(a.x.units().max(b.x.units())),
                Coord::from_units(a.y.units().max(b.y.units())),
            )
        }),
    ) else {
        return Vec::new();
    };
    // The grid lines inside the bounds; `div_euclid` rounds down for
    // negative numbers too, unlike `/`.
    let lines = |low: Coord, high: Coord| {
        let first = (low.units() + step - 1).div_euclid(step);
        (first..=high.units().div_euclid(step)).map(move |line| line * step)
    };
    lines(low.y, high.y)
        .flat_map(|y| lines(low.x, high.x).map(move |x| [x, y]))
        .map(|[x, y]| Point2::new(Coord::from_units(x), Coord::from_units(y)))
        .filter(|&candidate| {
            let at = xy(candidate);
            // Inside the contour and out of every hole: an odd number of
            // ring crossings in all.
            rings(region).fold(false, |inside, ring| inside ^ crosses_odd(ring, at))
        })
        .collect()
}

/// Whether a ray from `at` towards +X crosses `ring` an odd number of
/// times.
fn crosses_odd(ring: &Polygon, at: [f64; 2]) -> bool {
    let points = ring.points();
    (0..points.len()).fold(false, |odd, index| {
        let edge = [xy(points[index]), xy(points[(index + 1) % points.len()])];
        odd ^ crossing_x(edge, at).is_some_and(|x| x > at[0])
    })
}

/// Where `edge` crosses the horizontal line through `at`, if it does. An
/// edge counts its lower end and not its upper one, so a ray through a
/// corner counts once.
fn crossing_x([from, to]: [[f64; 2]; 2], at: [f64; 2]) -> Option<f64> {
    ((from[1] > at[1]) != (to[1] > at[1]))
        .then(|| from[0] + (at[1] - from[1]) * (to[0] - from[0]) / (to[1] - from[1]))
}

/// Grow the branches down from their tips, layer by layer from the top:
/// each layer depends on the one above, so this runs in order, with the
/// branches of each layer moved in parallel.
///
/// Returns the branches on each layer.
fn grow(
    layers: &[Layer],
    tips: &[Vec<Point2>],
    obstacles: &[Vec<ExPolygon>],
    tree: &TreeSettings,
    xy_distance: Coord,
) -> Vec<Vec<Node>> {
    let slope = |degrees: f64| degrees.clamp(0.0, STEEPEST_DEG).to_radians().tan();
    let (lean, thicken) = (slope(tree.branch_angle_deg), slope(tree.diameter_angle_deg));
    let tip_radius = Coord::from_units((tree.tip_diameter.units() / 2).max(1));
    #[allow(clippy::cast_precision_loss)]
    let (reach, side_gap) = (
        REACH * tree.branch_distance.units().max(1) as f64,
        xy_distance.units().max(0) as f64,
    );
    #[allow(clippy::cast_precision_loss)]
    let height = |index: usize| layers[index].height().units() as f64;
    let mut placed = vec![Vec::new(); tips.len()];
    let mut nodes: Vec<Node> = Vec::new();
    for index in (0..tips.len()).rev() {
        nodes.extend(tips[index].iter().map(|&centre| Node {
            centre,
            radius: tip_radius,
        }));
        if nodes.is_empty() {
            continue;
        }
        let max_move = height(index) * lean;
        let grid = EdgeGrid::new(&obstacles[index]);
        let clearance = Clearance {
            max_move,
            land_depth: side_gap + max_move,
        };
        nodes = nodes
            .into_par_iter()
            .filter_map(|node| match &grid {
                Some(grid) => grid.settle(node, clearance),
                None => Some(node),
            })
            .collect();
        nodes = merge(nodes);
        placed[index].clone_from(&nodes);
        if let Some(below) = index.checked_sub(1) {
            nodes = attract(nodes, reach, height(below) * lean);
            #[allow(clippy::cast_possible_truncation)]
            let growth = (height(below) * thicken).round() as i64;
            for node in &mut nodes {
                node.radius = Coord::from_units(node.radius.units() + growth);
            }
        }
    }
    placed
}

/// Move each branch towards the middle of those within `reach` of it,
/// itself included, by at most `max_move`.
fn attract(mut nodes: Vec<Node>, reach: f64, max_move: f64) -> Vec<Node> {
    nodes.sort_unstable_by_key(|node| node.centre.x.units());
    let xs: Vec<f64> = nodes.iter().map(|node| xy(node.centre)[0]).collect();
    nodes
        .par_iter()
        .map(|node| {
            let at = xy(node.centre);
            // The nodes are sorted by X, so the candidates are one run;
            // `partition_point` is Python's `bisect_left`.
            let near = xs.partition_point(|&x| x < at[0] - reach)
                ..xs.partition_point(|&x| x <= at[0] + reach);
            let (sum, count) = nodes[near]
                .iter()
                .map(|other| xy(other.centre))
                .filter(|other| (other[0] - at[0]).hypot(other[1] - at[1]) <= reach)
                .fold(([0.0, 0.0], 0.0), |(sum, count), other| {
                    ([sum[0] + other[0], sum[1] + other[1]], count + 1.0)
                });
            let toward = [sum[0] / count - at[0], sum[1] / count - at[1]];
            let distance = toward[0].hypot(toward[1]);
            let share = if distance > max_move {
                max_move / distance
            } else {
                1.0
            };
            Node {
                centre: point([at[0] + toward[0] * share, at[1] + toward[1] * share]),
                radius: node.radius,
            }
        })
        .collect()
}

/// Merge each branch with those whose middle lies inside it, or inside
/// which its middle lies. The merged branch sits at their area-weighted
/// middle with their areas added up.
fn merge(mut nodes: Vec<Node>) -> Vec<Node> {
    nodes.sort_unstable_by_key(|node| node.centre.x.units());
    let widest = nodes
        .iter()
        .map(|node| node.radius.units())
        .max()
        .unwrap_or_default();
    let mut taken = vec![false; nodes.len()];
    let mut merged = Vec::with_capacity(nodes.len());
    for first in 0..nodes.len() {
        if taken[first] {
            continue;
        }
        let mut node = nodes[first];
        for second in first + 1..nodes.len() {
            let other = nodes[second];
            if other.centre.x.units() - nodes[first].centre.x.units() > widest {
                break;
            }
            let (at, there) = (xy(node.centre), xy(other.centre));
            let reach = node.radius.units().max(other.radius.units());
            #[allow(clippy::cast_precision_loss)]
            if !taken[second] && (there[0] - at[0]).hypot(there[1] - at[1]) <= reach as f64 {
                taken[second] = true;
                node = combine(node, other);
            }
        }
        merged.push(node);
    }
    merged
}

/// One branch carrying two: at their area-weighted middle, with their
/// areas added up.
fn combine(first: Node, second: Node) -> Node {
    #[allow(clippy::cast_precision_loss)]
    let weight = |node: Node| (node.radius.units() as f64).powi(2);
    let (a, b) = (weight(first), weight(second));
    let (at, there) = (xy(first.centre), xy(second.centre));
    let total = a + b;
    #[allow(clippy::cast_possible_truncation)]
    let radius = Coord::from_units(total.sqrt().round() as i64);
    Node {
        centre: point([
            (at[0] * a + there[0] * b) / total,
            (at[1] * a + there[1] * b) / total,
        ]),
        radius,
    }
}

/// A point's coordinates as floating point, in coordinate units.
#[allow(clippy::cast_precision_loss)]
fn xy(point: Point2) -> [f64; 2] {
    [point.x.units() as f64, point.y.units() as f64]
}

/// The nearest point to floating-point coordinates.
#[allow(clippy::cast_possible_truncation)]
fn point([x, y]: [f64; 2]) -> Point2 {
    Point2::new(
        Coord::from_units(x.round() as i64),
        Coord::from_units(y.round() as i64),
    )
}

/// How far a branch may move to keep clear of the part on one layer.
#[derive(Debug, Clone, Copy)]
struct Clearance {
    /// Farthest a branch may step aside.
    max_move: f64,
    /// A branch whose middle is deeper than this inside the obstacles has
    /// landed on the part.
    land_depth: f64,
}

/// The edges of one layer's obstacles, sorted into a grid of square cells
/// so the ones near a point are found without looking at all of them.
#[derive(Debug)]
struct EdgeGrid {
    edges: Vec<[[f64; 2]; 2]>,
    origin: [f64; 2],
    cell: f64,
    size: [usize; 2],
    /// Where each cell's edge numbers start in `items`, row by row, with
    /// the end of the last one at the end: like a sparse matrix's rows.
    starts: Vec<usize>,
    items: Vec<u32>,
}

impl EdgeGrid {
    /// The grid of `regions`' edges, if they have any.
    fn new(regions: &[ExPolygon]) -> Option<Self> {
        let edges: Vec<[[f64; 2]; 2]> = regions
            .iter()
            .flat_map(rings)
            .flat_map(|ring| {
                let points = ring.points();
                (0..points.len())
                    .map(move |index| [xy(points[index]), xy(points[(index + 1) % points.len()])])
            })
            .collect();
        let (low, high) =
            edges
                .iter()
                .flatten()
                .fold(([f64::MAX; 2], [f64::MIN; 2]), |(low, high), corner| {
                    (
                        [low[0].min(corner[0]), low[1].min(corner[1])],
                        [high[0].max(corner[0]), high[1].max(corner[1])],
                    )
                });
        if edges.is_empty() {
            return None;
        }
        let cell = ((high[0] - low[0]).max(high[1] - low[1]) / GRID_CELLS).max(MIN_CELL);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let size = [0, 1].map(|axis| ((high[axis] - low[axis]) / cell) as usize + 1);
        let mut grid = Self {
            edges,
            origin: low,
            cell,
            size,
            starts: vec![0; size[0] * size[1] + 1],
            items: Vec::new(),
        };
        // Count each cell's edges, then add them up into start positions,
        // then put every edge number in place.
        let spans: Vec<[Range<usize>; 2]> = grid
            .edges
            .iter()
            .map(|&[from, to]| {
                [0, 1]
                    .map(|axis| grid.span(from[axis].min(to[axis]), from[axis].max(to[axis]), axis))
            })
            .collect();
        for [columns, rows] in &spans {
            for row in rows.clone() {
                for column in columns.clone() {
                    grid.starts[row * size[0] + column + 1] += 1;
                }
            }
        }
        for index in 1..grid.starts.len() {
            grid.starts[index] += grid.starts[index - 1];
        }
        let mut next = grid.starts.clone();
        grid.items = vec![0; grid.starts[grid.starts.len() - 1]];
        for (edge, [columns, rows]) in (0_u32..).zip(&spans) {
            for row in rows.clone() {
                for column in columns.clone() {
                    let slot = &mut next[row * size[0] + column];
                    grid.items[*slot] = edge;
                    *slot += 1;
                }
            }
        }
        Some(grid)
    }

    /// The cells along `axis` that coordinates `low` to `high` cover,
    /// clamped to the grid.
    fn span(&self, low: f64, high: f64, axis: usize) -> Range<usize> {
        let cell_of = |value: f64| {
            #[allow(clippy::cast_possible_truncation)]
            let cell = ((value - self.origin[axis]) / self.cell).floor() as i64;
            let last = i64::try_from(self.size[axis]).unwrap_or(i64::MAX) - 1;
            usize::try_from(cell.clamp(0, last)).unwrap_or_default()
        };
        if high < self.origin[axis] {
            return 0..0;
        }
        cell_of(low)..cell_of(high) + 1
    }

    /// The edges listed in one cell.
    fn cell(&self, column: usize, row: usize) -> &[u32] {
        let index = row * self.size[0] + column;
        &self.items[self.starts[index]..self.starts[index + 1]]
    }

    /// Whether `at` is inside the regions: an odd number of edges cross the
    /// ray from it towards +X. Each crossing is counted only in the cell it
    /// lies in, though its edge is listed in every cell it passes.
    fn inside(&self, at: [f64; 2]) -> bool {
        let rows = self.span(at[1], at[1], 1);
        if rows.is_empty() || at[1] > self.origin[1] + self.cell * self.size_f64(1) {
            return false;
        }
        let row = rows.start;
        let columns = self.span(at[0], at[0], 0).start..self.size[0];
        let mut inside = false;
        for column in columns {
            for &edge in self.cell(column, row) {
                if let Some(x) = crossing_x(self.edges[edge as usize], at) {
                    if x > at[0] && self.span(x, x, 0).start == column {
                        inside = !inside;
                    }
                }
            }
        }
        inside
    }

    /// The grid's size along `axis` as a float.
    #[allow(clippy::cast_precision_loss)]
    fn size_f64(&self, axis: usize) -> f64 {
        self.size[axis] as f64
    }

    /// The nearest point on an edge within `reach` of `at`, and how far it
    /// is, if there is one.
    fn nearest(&self, at: [f64; 2], reach: f64) -> Option<(f64, [f64; 2])> {
        let columns = self.span(at[0] - reach, at[0] + reach, 0);
        let rows = self.span(at[1] - reach, at[1] + reach, 1);
        let mut best: Option<(f64, [f64; 2])> = None;
        for row in rows {
            for column in columns.clone() {
                for &edge in self.cell(column, row) {
                    let closest = closest_on(self.edges[edge as usize], at);
                    let distance = (closest[0] - at[0]).hypot(closest[1] - at[1]);
                    if distance <= reach && best.is_none_or(|(least, _)| distance < least) {
                        best = Some((distance, closest));
                    }
                }
            }
        }
        best
    }

    /// Keep a branch clear of the obstacles: step it out of them if it is
    /// only just inside, or away from their edge if it overlaps it, by at
    /// most the clearance's move. A branch deeper inside has landed on
    /// the part, and ends.
    fn settle(&self, node: Node, clearance: Clearance) -> Option<Node> {
        let at = xy(node.centre);
        #[allow(clippy::cast_precision_loss)]
        let radius = node.radius.units() as f64;
        let inside = self.inside(at);
        let reach = if inside { clearance.land_depth } else { radius };
        let Some((distance, closest)) = self.nearest(at, reach) else {
            return (!inside).then_some(node);
        };
        if distance < 1.0 {
            return Some(node);
        }
        // From the edge to the branch's middle.
        let away = [
            (at[0] - closest[0]) / distance,
            (at[1] - closest[1]) / distance,
        ];
        let target = if inside {
            let clear = radius.min(clearance.max_move);
            [closest[0] - away[0] * clear, closest[1] - away[1] * clear]
        } else {
            let push = (radius - distance).min(clearance.max_move);
            [at[0] + away[0] * push, at[1] + away[1] * push]
        };
        Some(Node {
            centre: point(target),
            radius: node.radius,
        })
    }
}

/// The point of `edge` nearest to `at`.
fn closest_on([from, to]: [[f64; 2]; 2], at: [f64; 2]) -> [f64; 2] {
    let direction = [to[0] - from[0], to[1] - from[1]];
    let length2 = direction[0] * direction[0] + direction[1] * direction[1];
    let share = if length2 > 0.0 {
        (((at[0] - from[0]) * direction[0] + (at[1] - from[1]) * direction[1]) / length2)
            .clamp(0.0, 1.0)
    } else {
        0.0
    };
    [
        from[0] + direction[0] * share,
        from[1] + direction[1] * share,
    ]
}

#[cfg(test)]
mod tests {
    use layerforge_core::union;

    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn square(x0: f64, y0: f64, side: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(x0, y0),
            corner(x0 + side, y0),
            corner(x0 + side, y0 + side),
            corner(x0, y0 + side),
        ])])
    }

    #[test]
    fn tips_go_round_the_edge_and_on_a_grid_inside() {
        let tips = tip_points(&square(0.0, 0.0, 20.0), mm(0.4), mm(5.0));

        // 19.2 mm sides round the inset edge, a point every 5 mm: 16; the
        // grid inside 2.5 mm in: 5, 10 and 15 mm each way, 9.
        assert_eq!(tips.len(), 16 + 9);
    }

    #[test]
    fn thin_regions_still_get_a_tip() {
        let tips = tip_points(&square(0.0, 0.0, 0.5), mm(0.4), mm(5.0));

        assert_eq!(tips.len(), 1);
    }

    #[test]
    fn the_edge_grid_knows_inside_from_outside_and_finds_the_edge() {
        let mut regions = square(0.0, 0.0, 10.0);
        regions = difference(&regions, &square(4.0, 4.0, 2.0));
        let grid = EdgeGrid::new(&regions).expect("has edges");
        let at = |x: f64, y: f64| [x * 1e6, y * 1e6];

        assert!(grid.inside(at(1.0, 1.0)));
        assert!(!grid.inside(at(5.0, 5.0)));
        assert!(!grid.inside(at(11.0, 5.0)));
        assert!(!grid.inside(at(-1.0, 5.0)));
        let (distance, closest) = grid.nearest(at(1.0, 5.0), 2e6).expect("near the edge");
        assert!((distance - 1e6).abs() < 1.0);
        assert!((closest[0]).abs() < 1.0);
        assert_eq!(grid.nearest(at(2.5, 5.0), 1e6), None);
    }

    #[test]
    fn branches_step_out_beside_the_part_and_end_on_it() {
        let grid = EdgeGrid::new(&square(0.0, 0.0, 10.0)).expect("has edges");
        let clearance = Clearance {
            max_move: 0.2e6,
            land_depth: 0.5e6,
        };
        let node = |x: f64| Node {
            centre: Point2::from_mm(x, 5.0).expect("in range"),
            radius: mm(0.4),
        };

        // Just inside: out past the edge by the most it may move.
        let out = grid.settle(node(9.9), clearance).expect("still standing");
        assert!((out.centre.x.to_mm() - 10.2).abs() < 1e-6);
        // Overlapping from outside: pushed away.
        let away = grid.settle(node(10.3), clearance).expect("still standing");
        assert!((away.centre.x.to_mm() - 10.4).abs() < 1e-6);
        // Well inside: it has landed.
        assert_eq!(grid.settle(node(5.0), clearance), None);
        // Far away: left alone.
        assert_eq!(grid.settle(node(20.0), clearance), Some(node(20.0)));
    }

    #[test]
    fn neighbours_lean_together_and_merge() {
        let node = |x: f64| Node {
            centre: Point2::from_mm(x, 0.0).expect("in range"),
            radius: mm(0.4),
        };

        let leaned = attract(vec![node(0.0), node(2.0)], 5e6, 0.3e6);
        let merged = merge(vec![node(0.0), node(0.3), node(9.0)]);

        assert!((leaned[0].centre.x.to_mm() - 0.3).abs() < 1e-6);
        assert!((leaned[1].centre.x.to_mm() - 1.7).abs() < 1e-6);
        assert_eq!(merged.len(), 2);
        assert!((merged[0].centre.x.to_mm() - 0.15).abs() < 1e-6);
        // Twice the area: the radius grows by the square root of 2.
        assert!((merged[0].radius.to_mm() - 0.4 * 2.0_f64.sqrt()).abs() < 1e-6);
    }
}
