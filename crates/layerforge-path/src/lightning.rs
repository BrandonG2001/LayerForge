//! Lightning infill: trees of lines that hold up only the top surfaces.
//!
//! The trees are grown from the top layer down. On each layer, the solid
//! surfaces of the layer above that lie over the sparse area are sampled
//! on a lattice. Every sample not already within reach of a tree is joined
//! to the nearest tree, or to the nearest point of the area's edge (the
//! walls) if that is closer, which starts a new tree there. Going down a
//! layer, every branch tip is cut back by the layer's height, so each
//! branch is held up by the one below it at a 45 degree overhang, and the
//! trees shrink towards their roots on the walls until they vanish.

use layerforge_core::{Coord, ExPolygon, Layer, Point2, intersection};
use rayon::prelude::*;

use crate::infill::{Frame, sweeps};

/// A position in units.
type Spot = (i64, i64);

/// How far branch tips are cut back per unit of layer height: 1 for a
/// 45 degree overhang.
const PRUNE_PER_HEIGHT: f64 = 1.0;

/// Lightning trees on every layer.
///
/// # Arguments
///
/// * `areas` - The lightning sparse area of each layer, bottom up.
/// * `solid` - Everything filled solid on each layer: what the trees hold
///   up.
/// * `layers` - The layers, bottom up.
/// * `pitch` - Line pitch in units: every point of a surface to hold up
///   ends within half of it of a line.
///
/// # Returns
///
/// The polylines of each layer's trees, which may stray outside its area
/// where the area narrows: clip them to it.
pub(crate) fn lightning_trees(
    areas: &[Vec<ExPolygon>],
    solid: &[Vec<ExPolygon>],
    layers: &[Layer],
    pitch: i64,
) -> Vec<Vec<Vec<Point2>>> {
    let count = areas.len().min(solid.len()).min(layers.len());
    let step = (pitch / 2).max(1);
    // The points each layer must hold up, for every layer at once.
    let demand: Vec<Vec<Spot>> = (0..count)
        .into_par_iter()
        .map(|index| {
            if index + 1 == count {
                return Vec::new();
            }
            lattice_points(&intersection(&solid[index + 1], &areas[index]), step)
        })
        .collect();
    // Each layer's trees grow from those of the layer above, so this part
    // runs top-down, one layer at a time.
    let mut forest = Forest::default();
    let mut trees = vec![Vec::new(); count];
    for index in (0..count).rev() {
        if index + 1 < count {
            #[allow(clippy::cast_precision_loss)]
            let fall = layers[index + 1].height().units() as f64;
            forest.prune(fall * PRUNE_PER_HEIGHT);
        }
        let Some(area_bounds) = bounds(
            areas[index]
                .iter()
                .flat_map(|region| std::iter::once(&region.contour).chain(&region.holes))
                .flat_map(|polygon| polygon.points().iter().map(|point| spot(*point))),
        ) else {
            forest = Forest::default();
            continue;
        };
        let reach = bounds(forest.nodes.iter().map(|node| node.at))
            .map_or(area_bounds, |nodes| merge_bounds(area_bounds, nodes));
        let outline = Outline::new(&areas[index], reach, pitch);
        forest.anchor(&outline, pitch);
        if !demand[index].is_empty() {
            forest.grow(&demand[index], &outline, reach, step);
        }
        trees[index] = forest.polylines();
    }
    trees
}

/// The lattice points `step` apart inside an area.
fn lattice_points(area: &[ExPolygon], step: i64) -> Vec<Spot> {
    let frame = Frame::new(0.0);
    let mut points = Vec::new();
    for sweep in sweeps(area, &frame, step, 0, false) {
        for (y, stretches) in sweep.rows(&sweep.crossings()) {
            for (start, end) in stretches {
                // Round the start up: `div_euclid` rounds down, also for
                // negative values.
                let first = -(-start).div_euclid(step);
                let last = end.div_euclid(step);
                points.extend((first..=last).map(|column| (column * step, y)));
            }
        }
    }
    points
}

/// One point of a tree.
#[derive(Debug, Clone, Copy)]
struct Node {
    at: Spot,
    /// The next node towards the root; none for a root, on the walls.
    parent: Option<usize>,
}

/// The trees of one layer, as nodes pointing to their parents.
#[derive(Debug, Default)]
struct Forest {
    nodes: Vec<Node>,
}

impl Forest {
    /// Cut every branch tip back by `length` units: a tip shorter than
    /// that goes, and the cut carries on into its parent unless another
    /// branch still grows from there.
    fn prune(&mut self, length: f64) {
        let mut children = self.child_counts();
        let mut alive = vec![true; self.nodes.len()];
        let tips: Vec<usize> = (0..self.nodes.len())
            .filter(|&index| children[index] == 0)
            .collect();
        for tip in tips {
            let mut node = tip;
            let mut left = length;
            loop {
                let Some(parent) = self.nodes[node].parent else {
                    // The whole tree is cut away.
                    alive[node] = false;
                    break;
                };
                let (from, to) = (self.nodes[node].at, self.nodes[parent].at);
                let span = distance(from, to);
                if span > left {
                    self.nodes[node].at = toward(from, to, left / span);
                    break;
                }
                left -= span;
                alive[node] = false;
                children[parent] -= 1;
                if children[parent] > 0 {
                    break;
                }
                node = parent;
            }
        }
        self.keep(&alive);
    }

    /// Move every root onto the nearest point of the outline, if that is
    /// within `snap` units. A root further away is dropped and its
    /// children become roots, until every tree is anchored or gone.
    fn anchor(&mut self, outline: &Outline, snap: i64) {
        #[allow(clippy::cast_precision_loss)]
        let snap = snap as f64;
        loop {
            let mut alive = vec![true; self.nodes.len()];
            let mut dropped = false;
            for (index, node) in self.nodes.iter_mut().enumerate() {
                if node.parent.is_some() {
                    continue;
                }
                match outline.nearest(node.at) {
                    Some((at, gap)) if gap <= snap => node.at = at,
                    _ => {
                        alive[index] = false;
                        dropped = true;
                    }
                }
            }
            if !dropped {
                return;
            }
            self.keep(&alive);
        }
    }

    /// Join every demand point not yet within `step` units of a tree to
    /// the nearest tree, or to the outline where that is nearer.
    ///
    /// Points nearest the walls go first, so trees grow inwards from the
    /// walls and later points branch off them.
    fn grow(&mut self, demand: &[Spot], outline: &Outline, reach: (Spot, Spot), step: i64) {
        #[allow(clippy::cast_precision_loss)]
        let radius = step as f64;
        let mut held = Lattice::new(demand, step);
        for node in &self.nodes {
            if let Some(parent) = node.parent {
                held.mark(node.at, self.nodes[parent].at, radius);
            }
        }
        let mut wanted: Vec<(f64, Spot, Spot)> = demand
            .iter()
            .filter(|&&point| !held.is_marked(point))
            .filter_map(|&point| {
                let (edge, gap) = outline.nearest(point)?;
                Some((gap, point, edge))
            })
            .collect();
        wanted.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut grid = Grid::new(reach, step.saturating_mul(2));
        for (index, node) in self.nodes.iter().enumerate() {
            grid.insert(node.at, node.at, index);
        }
        for (gap, point, edge) in wanted {
            if held.is_marked(point) {
                continue;
            }
            let nearest = grid.nearest(point, gap, |index| distance(self.nodes[index].at, point));
            let parent = if let Some((index, _)) = nearest {
                index
            } else {
                self.nodes.push(Node {
                    at: edge,
                    parent: None,
                });
                grid.insert(edge, edge, self.nodes.len() - 1);
                self.nodes.len() - 1
            };
            self.nodes.push(Node {
                at: point,
                parent: Some(parent),
            });
            grid.insert(point, point, self.nodes.len() - 1);
            held.mark(point, self.nodes[parent].at, radius);
        }
    }

    /// The trees as polylines: each runs from a root or a fork out along
    /// first children until a tip.
    fn polylines(&self) -> Vec<Vec<Point2>> {
        let mut children = vec![Vec::new(); self.nodes.len()];
        for (index, node) in self.nodes.iter().enumerate() {
            if let Some(parent) = node.parent {
                children[parent].push(index);
            }
        }
        let point = |index: usize| {
            let (x, y) = self.nodes[index].at;
            Point2::new(Coord::from_units(x), Coord::from_units(y))
        };
        // Branches still to trace, as their first segment.
        let mut branches: Vec<(usize, usize)> = (0..self.nodes.len())
            .filter(|&index| self.nodes[index].parent.is_none())
            .flat_map(|root| children[root].iter().map(move |&child| (root, child)))
            .collect();
        let mut lines = Vec::new();
        while let Some((from, to)) = branches.pop() {
            let mut line = vec![point(from), point(to)];
            let mut current = to;
            while let Some((&next, others)) = children[current].split_first() {
                branches.extend(others.iter().map(|&other| (current, other)));
                line.push(point(next));
                current = next;
            }
            lines.push(line);
        }
        lines
    }

    /// How many children each node has.
    fn child_counts(&self) -> Vec<u32> {
        let mut counts = vec![0; self.nodes.len()];
        for node in &self.nodes {
            if let Some(parent) = node.parent {
                counts[parent] += 1;
            }
        }
        counts
    }

    /// Keep the nodes marked alive. A node whose parent goes becomes a
    /// root.
    fn keep(&mut self, alive: &[bool]) {
        let mut renumbered = vec![None; self.nodes.len()];
        let mut kept = Vec::with_capacity(self.nodes.len());
        for (index, node) in self.nodes.iter().enumerate() {
            if alive[index] {
                renumbered[index] = Some(kept.len());
                kept.push(*node);
            }
        }
        for node in &mut kept {
            node.parent = node.parent.and_then(|parent| renumbered[parent]);
        }
        self.nodes = kept;
    }
}

/// The edges of an area, bucketed for nearest-point searches.
struct Outline {
    edges: Vec<(Spot, Spot)>,
    grid: Grid<usize>,
}

impl Outline {
    /// Index the edges of `area` in cells of `cell` units over `reach`.
    fn new(area: &[ExPolygon], reach: (Spot, Spot), cell: i64) -> Self {
        let mut edges = Vec::new();
        for polygon in area
            .iter()
            .flat_map(|region| std::iter::once(&region.contour).chain(&region.holes))
        {
            let points = polygon.points();
            // Each point paired with the next, the last with the first.
            let pairs = points.iter().zip(points.iter().cycle().skip(1));
            edges.extend(pairs.map(|(&start, &end)| (spot(start), spot(end))));
        }
        let mut grid = Grid::new(reach, cell);
        #[allow(clippy::cast_precision_loss)]
        let piece = cell as f64;
        for (index, &(start, end)) in edges.iter().enumerate() {
            // Long edges go in piece by piece, so each piece's box covers
            // at most two cells each way, not a whole diagonal block.
            let length = distance(start, end);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let pieces = (length / piece).ceil().max(1.0) as usize;
            let mut from = start;
            for part in 1..=pieces {
                #[allow(clippy::cast_precision_loss)]
                let to = toward(start, end, part as f64 / pieces as f64);
                grid.insert(from, to, index);
                from = to;
            }
        }
        Self { edges, grid }
    }

    /// The nearest point of the outline to `point`, and its distance.
    fn nearest(&self, point: Spot) -> Option<(Spot, f64)> {
        let (index, gap) = self.grid.nearest(point, f64::INFINITY, |index| {
            let (start, end) = self.edges[index];
            distance(closest_on_segment(point, start, end), point)
        })?;
        let (start, end) = self.edges[index];
        Some((closest_on_segment(point, start, end), gap))
    }
}

/// Items bucketed by the square cells their boxes touch.
struct Grid<T> {
    low: Spot,
    cell: i64,
    columns: usize,
    rows: usize,
    buckets: Vec<Vec<T>>,
}

impl<T: Copy + PartialEq> Grid<T> {
    /// An empty grid of `cell`-unit cells over `reach`.
    fn new(reach: (Spot, Spot), cell: i64) -> Self {
        let (low, high) = reach;
        let cell = cell.max(1);
        let span = |from: i64, to: i64| usize::try_from((to - from) / cell + 1).unwrap_or(1);
        let (columns, rows) = (span(low.0, high.0), span(low.1, high.1));
        Self {
            low,
            cell,
            columns,
            rows,
            buckets: vec![Vec::new(); columns * rows],
        }
    }

    /// The cell holding a point; points outside go in the nearest cell.
    fn cell_of(&self, point: Spot) -> (usize, usize) {
        let along = |value: i64, low: i64, count: usize| {
            usize::try_from((value - low) / self.cell)
                .unwrap_or(0)
                .min(count - 1)
        };
        (
            along(point.0, self.low.0, self.columns),
            along(point.1, self.low.1, self.rows),
        )
    }

    /// Add an item to every cell of the box with corners `a` and `b`.
    fn insert(&mut self, a: Spot, b: Spot, item: T) {
        let (x0, y0) = self.cell_of((a.0.min(b.0), a.1.min(b.1)));
        let (x1, y1) = self.cell_of((a.0.max(b.0), a.1.max(b.1)));
        for y in y0..=y1 {
            for x in x0..=x1 {
                let bucket = &mut self.buckets[y * self.columns + x];
                // A long edge's pieces share cells; keep one copy.
                if bucket.last() != Some(&item) {
                    bucket.push(item);
                }
            }
        }
    }

    /// The item nearest `point` by `distance`, if any is nearer than
    /// `limit`.
    ///
    /// Cells are searched in square rings outwards. Anything in ring `r`
    /// is at least `r - 1` cells away, so the search stops once that is
    /// no nearer than the best found.
    fn nearest(
        &self,
        point: Spot,
        limit: f64,
        mut distance: impl FnMut(T) -> f64,
    ) -> Option<(T, f64)> {
        let (column, row) = self.cell_of(point);
        let mut best: Option<(T, f64)> = None;
        #[allow(clippy::cast_precision_loss)]
        let cell = self.cell as f64;
        for ring in 0..=self.columns.max(self.rows) {
            #[allow(clippy::cast_precision_loss)]
            let floor = ring.saturating_sub(1) as f64 * cell;
            if floor >= best.map_or(limit, |(_, gap)| gap) {
                break;
            }
            for (x, y) in ring_cells(column, row, ring) {
                if x >= self.columns || y >= self.rows {
                    continue;
                }
                for &item in &self.buckets[y * self.columns + x] {
                    let gap = distance(item);
                    if gap < best.map_or(limit, |(_, best)| best) {
                        best = Some((item, gap));
                    }
                }
            }
        }
        best
    }
}

/// The cells at Chebyshev distance `ring` from a cell, skipping those
/// left of or below the grid.
#[allow(clippy::cast_possible_wrap)] // Grid sizes are far below `isize::MAX`.
fn ring_cells(column: usize, row: usize, ring: usize) -> impl Iterator<Item = (usize, usize)> {
    let (column, row, ring) = (column as isize, row as isize, ring as isize);
    let (left, right, bottom, top) = (column - ring, column + ring, row - ring, row + ring);
    // The top and bottom rows in full, then the sides between them.
    let rows = (left..=right).flat_map(move |x| [(x, bottom), (x, top)]);
    let sides = (bottom + 1..top).flat_map(move |y| [(left, y), (right, y)]);
    rows.chain(sides)
        .take(if ring == 0 { 1 } else { usize::MAX })
        .filter_map(|(x, y)| Some((usize::try_from(x).ok()?, usize::try_from(y).ok()?)))
}

/// Which demand points some tree already holds up.
struct Lattice {
    low: Spot,
    step: i64,
    columns: usize,
    rows: usize,
    marked: Vec<bool>,
}

impl Lattice {
    /// A lattice `step` apart over the box of `points`, which lie on it.
    fn new(points: &[Spot], step: i64) -> Self {
        let (low, high) = bounds(points.iter().copied()).unwrap_or_default();
        let span = |from: i64, to: i64| usize::try_from((to - from) / step + 1).unwrap_or(1);
        let (columns, rows) = (span(low.0, high.0), span(low.1, high.1));
        Self {
            low,
            step,
            columns,
            rows,
            marked: vec![false; columns * rows],
        }
    }

    fn index(&self, column: i64, row: i64) -> Option<usize> {
        let column = usize::try_from(column)
            .ok()
            .filter(|&column| column < self.columns)?;
        let row = usize::try_from(row).ok().filter(|&row| row < self.rows)?;
        Some(row * self.columns + column)
    }

    fn is_marked(&self, point: Spot) -> bool {
        self.index(
            (point.0 - self.low.0) / self.step,
            (point.1 - self.low.1) / self.step,
        )
        .is_some_and(|index| self.marked[index])
    }

    /// Mark every lattice point within `radius` of the segment from `a`
    /// to `b`.
    fn mark(&mut self, a: Spot, b: Spot, radius: f64) {
        #[allow(clippy::cast_possible_truncation)]
        let margin = radius.ceil() as i64;
        let column = |x: i64| (x - self.low.0).div_euclid(self.step);
        let row = |y: i64| (y - self.low.1).div_euclid(self.step);
        for y in row(a.1.min(b.1) - margin)..=row(a.1.max(b.1) + margin) + 1 {
            for x in column(a.0.min(b.0) - margin)..=column(a.0.max(b.0) + margin) + 1 {
                let Some(index) = self.index(x, y) else {
                    continue;
                };
                let point = (self.low.0 + x * self.step, self.low.1 + y * self.step);
                if distance(closest_on_segment(point, a, b), point) <= radius {
                    self.marked[index] = true;
                }
            }
        }
    }
}

fn spot(point: Point2) -> Spot {
    (point.x.units(), point.y.units())
}

#[allow(clippy::cast_precision_loss)]
fn distance(a: Spot, b: Spot) -> f64 {
    ((a.0 - b.0) as f64).hypot((a.1 - b.1) as f64)
}

/// The point a `fraction` of the way from `from` to `to`.
#[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
fn toward(from: Spot, to: Spot, fraction: f64) -> Spot {
    (
        from.0 + ((to.0 - from.0) as f64 * fraction).round() as i64,
        from.1 + ((to.1 - from.1) as f64 * fraction).round() as i64,
    )
}

/// The point of the segment from `start` to `end` nearest `point`.
#[allow(clippy::cast_precision_loss)]
fn closest_on_segment(point: Spot, start: Spot, end: Spot) -> Spot {
    let (dx, dy) = ((end.0 - start.0) as f64, (end.1 - start.1) as f64);
    let length = dx * dx + dy * dy;
    if length == 0.0 {
        return start;
    }
    let along = ((point.0 - start.0) as f64 * dx + (point.1 - start.1) as f64 * dy) / length;
    toward(start, end, along.clamp(0.0, 1.0))
}

/// The box around some points, as its lowest and highest corners.
fn bounds(points: impl Iterator<Item = Spot>) -> Option<(Spot, Spot)> {
    points.fold(None, |reach, point| {
        Some(reach.map_or((point, point), |(low, high): (Spot, Spot)| {
            merge_bounds((low, high), (point, point))
        }))
    })
}

fn merge_bounds(a: (Spot, Spot), b: (Spot, Spot)) -> (Spot, Spot) {
    (
        (a.0.0.min(b.0.0), a.0.1.min(b.0.1)),
        (a.1.0.max(b.1.0), a.1.1.max(b.1.1)),
    )
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Polygon, fixed_layers, union};

    use super::*;

    const MM: i64 = 1_000_000;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn square(size: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(0.0, 0.0),
            corner(size, 0.0),
            corner(size, size),
            corner(0.0, size),
        ])])
    }

    fn length(lines: &[Vec<Point2>]) -> f64 {
        lines
            .iter()
            .flat_map(|line| line.windows(2))
            .map(|pair| distance(spot(pair[0]), spot(pair[1])))
            .sum()
    }

    /// A 20 mm square column, 10 mm tall: sparse, then solid on its top
    /// five layers.
    fn column() -> (Vec<Layer>, Vec<Vec<ExPolygon>>, Vec<Vec<ExPolygon>>) {
        let layers = fixed_layers(mm(10.0), mm(0.2), mm(0.2)).expect("valid");
        let roof = layers.len() - 5;
        let areas = (0..layers.len())
            .map(|index| {
                if index < roof {
                    square(20.0)
                } else {
                    Vec::new()
                }
            })
            .collect();
        let solid = (0..layers.len())
            .map(|index| {
                if index < roof {
                    Vec::new()
                } else {
                    square(20.0)
                }
            })
            .collect();
        (layers, areas, solid)
    }

    #[test]
    fn trees_hold_up_the_roof_and_shrink_below_it() {
        let (layers, areas, solid) = column();
        let pitch = 2 * MM;

        let trees = lightning_trees(&areas, &solid, &layers, pitch);

        // Under the roof, every point of it is within a millimetre of a
        // line.
        let under = layers.len() - 6;
        let lines = &trees[under];
        for point in lattice_points(&square(20.0), MM) {
            let gap = lines
                .iter()
                .flat_map(|line| line.windows(2))
                .map(|pair| {
                    let (start, end) = (spot(pair[0]), spot(pair[1]));
                    distance(closest_on_segment(point, start, end), point)
                })
                .fold(f64::INFINITY, f64::min);
            #[allow(clippy::cast_precision_loss)]
            let limit = MM as f64 + 1.0;
            assert!(gap <= limit, "{point:?} is {gap} from the trees");
        }
        // Every line stays inside the column, and lower down the trees
        // shrink: each layer has no more line than the one above.
        for (lower, upper) in trees.iter().zip(&trees[1..]).take(under) {
            assert!(length(lower) <= length(upper) + 1.0);
        }
        assert!(length(&trees[0]) < length(&trees[under]) / 2.0);
        for line in trees.iter().flatten() {
            for point in line {
                let (x, y) = (point.x.to_mm(), point.y.to_mm());
                assert!((-1e-6..=20.000_001).contains(&x) && (-1e-6..=20.000_001).contains(&y));
            }
        }
        // Nothing above the roof's underside.
        assert!(trees[under + 1..].iter().all(Vec::is_empty));
    }

    #[test]
    fn nothing_to_hold_up_gives_no_trees() {
        let layers = fixed_layers(mm(2.0), mm(0.2), mm(0.2)).expect("valid");
        let areas = vec![square(20.0); layers.len()];
        let solid = vec![Vec::new(); layers.len()];

        let trees = lightning_trees(&areas, &solid, &layers, 2 * MM);

        assert!(trees.iter().all(Vec::is_empty));
    }

    #[test]
    fn pruning_shortens_tips_back_to_the_root() {
        let mut forest = Forest {
            nodes: vec![
                Node {
                    at: (0, 0),
                    parent: None,
                },
                Node {
                    at: (5 * MM, 0),
                    parent: Some(0),
                },
            ],
        };

        #[allow(clippy::cast_precision_loss)]
        forest.prune((2 * MM) as f64);

        assert_eq!(forest.nodes[1].at, (3 * MM, 0));
        #[allow(clippy::cast_precision_loss)]
        forest.prune((4 * MM) as f64);
        assert!(forest.nodes.is_empty());
    }

    #[test]
    fn ring_search_finds_the_nearest_item() {
        let points: Vec<Spot> = (0..40)
            .map(|index: i64| ((index * 7_919) % 97 * MM, (index * 104_729) % 89 * MM))
            .collect();
        let reach = bounds(points.iter().copied()).expect("points");
        let mut grid = Grid::new(reach, 5 * MM);
        for (index, &point) in points.iter().enumerate() {
            grid.insert(point, point, index);
        }

        for query in [
            (0, 0),
            (50 * MM, 40 * MM),
            (96 * MM, 3 * MM),
            (13 * MM, 77 * MM),
        ] {
            let (found, gap) = grid
                .nearest(query, f64::INFINITY, |index| distance(points[index], query))
                .expect("some point");
            let best = points
                .iter()
                .map(|&point| distance(point, query))
                .fold(f64::INFINITY, f64::min);

            assert!((gap - best).abs() < 1e-6, "{found} at {gap}, best {best}");
        }
    }
}
