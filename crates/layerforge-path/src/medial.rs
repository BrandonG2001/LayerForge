//! Centre lines of thin areas, with the area's width along them.
//!
//! An area is triangulated with its outline as fixed edges (a constrained
//! Delaunay triangulation). In a thin area every triangle spans it, so the
//! edges inside the area, the chords, cross it from side to side. Joining
//! the midpoints of each triangle's chords traces the centre line (the
//! chordal axis); a triangle with three chords is a fork, joined at its
//! centroid. Long outline edges are split first so the chords run roughly
//! straight across.

use std::collections::{HashMap, VecDeque};

use layerforge_core::{Coord, ExPolygon, OffsetJoin, Point2, offset};
use spade::handles::FixedUndirectedEdgeHandle;
use spade::{ConstrainedDelaunayTriangulation, Point2 as Vertex, Triangulation};

/// An open line whose width changes along it. A closed line ends where it
/// starts.
#[derive(Debug, Clone, PartialEq)]
pub struct VariableWidthLine {
    /// The points the nozzle passes through, in printing order.
    pub points: Vec<Point2>,
    /// The bead's width at each point; the width changes evenly between
    /// points.
    pub widths: Vec<Coord>,
}

impl VariableWidthLine {
    /// Length of the line in mm.
    #[must_use]
    pub fn length_mm(&self) -> f64 {
        self.points
            .windows(2)
            .map(|pair| distance(spot(pair[0]), spot(pair[1])))
            .sum::<f64>()
            / 1e6
    }
}

/// Which centre lines to keep.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Limits {
    /// Narrowest width printed: narrower parts are dropped.
    pub(crate) min_width: i64,
    /// Shortest line kept.
    pub(crate) min_length: i64,
    /// Longest outline edge left unsplit before triangulating.
    pub(crate) step: i64,
}

/// A position in units, as floats for the triangulation.
pub(crate) type Spot = (f64, f64);

/// The centre lines of some thin areas, each point carrying the area's
/// width there.
pub(crate) fn centre_lines(pieces: &[ExPolygon], limits: Limits) -> Vec<VariableWidthLine> {
    // Parts narrower than the narrowest line, often slivers a few
    // nanometres wide left by subtracting outlines, would only be dropped
    // after triangulating them: shrinking by half that width and growing
    // back removes them first and leaves wider parts as they were.
    let half = Coord::from_units(limits.min_width / 2);
    let shrunk = offset(pieces, Coord::from_units(-half.units()), OffsetJoin::Miter);
    if shrunk.is_empty() {
        return Vec::new();
    }
    offset(&shrunk, half, OffsetJoin::Miter)
        .iter()
        .flat_map(|piece| piece_lines(piece, limits))
        .collect()
}

/// The centre lines of one area.
fn piece_lines(piece: &ExPolygon, limits: Limits) -> Vec<VariableWidthLine> {
    let outline = Outline::new(piece, limits.step);
    if outline.points.len() < 3 {
        return Vec::new();
    }
    let vertices: Vec<Vertex<f64>> = outline
        .points
        .iter()
        .map(|&(x, y)| Vertex::new(x, y))
        .collect();
    // Outline edges that cross are skipped rather than failing.
    let Ok(cdt) = ConstrainedDelaunayTriangulation::<Vertex<f64>>::try_bulk_load_cdt(
        vertices,
        outline.edges.clone(),
        |_| {},
    ) else {
        return Vec::new();
    };
    let mut graph = Graph::from_cdt(&cdt, &outline);
    graph.prune_spurs();
    graph
        .chains()
        .into_iter()
        .flat_map(|nodes| split_narrow(&graph.with_tips(&nodes), limits))
        .collect()
}

/// An area's outline points, without repeats, and its edges between them.
pub(crate) struct Outline {
    pub(crate) points: Vec<Spot>,
    pub(crate) edges: Vec<[usize; 2]>,
    /// The neighbouring outline points of each point: the one before and
    /// the one after it, going round with the area on the left.
    pub(crate) neighbours: Vec<[usize; 2]>,
}

impl Outline {
    pub(crate) fn new(piece: &ExPolygon, step: i64) -> Self {
        #[allow(clippy::cast_precision_loss)]
        let step = step.max(1) as f64;
        let mut index_of: HashMap<(i64, i64), usize> = HashMap::new();
        let mut outline = Self {
            points: Vec::new(),
            edges: Vec::new(),
            neighbours: Vec::new(),
        };
        for polygon in std::iter::once(&piece.contour).chain(&piece.holes) {
            let corners = polygon.points();
            let mut ring = Vec::new();
            // Each corner paired with the next, the last with the first;
            // long edges gain evenly spaced points.
            for (&start, &end) in corners.iter().zip(corners.iter().cycle().skip(1)) {
                let (from, to) = (spot(start), spot(end));
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let parts = (distance(from, to) / step).ceil().max(1.0) as usize;
                for part in 0..parts {
                    #[allow(clippy::cast_precision_loss)]
                    let along = part as f64 / parts as f64;
                    #[allow(clippy::cast_possible_truncation)]
                    let key = (
                        (from.0 + (to.0 - from.0) * along).round() as i64,
                        (from.1 + (to.1 - from.1) * along).round() as i64,
                    );
                    let index = *index_of.entry(key).or_insert_with(|| {
                        #[allow(clippy::cast_precision_loss)]
                        outline.points.push((key.0 as f64, key.1 as f64));
                        outline.neighbours.push([usize::MAX; 2]);
                        outline.points.len() - 1
                    });
                    if ring.last() != Some(&index) {
                        ring.push(index);
                    }
                }
            }
            if ring.len() > 1 && ring.first() == ring.last() {
                ring.pop();
            }
            if ring.len() < 3 {
                continue;
            }
            for (&from, &to) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                outline.edges.push([from, to]);
                // Points shared by two loops keep their first edges.
                if outline.neighbours[from][1] == usize::MAX {
                    outline.neighbours[from][1] = to;
                }
                if outline.neighbours[to][0] == usize::MAX {
                    outline.neighbours[to][0] = from;
                }
            }
        }
        outline
    }

    /// The area's width across a chord from `a` to `b`: the shortest of
    /// the chord and the distances from each end to the outline edges at
    /// the other.
    fn width(&self, a: usize, b: usize) -> f64 {
        let mut width = distance(self.points[a], self.points[b]);
        for (point, other) in [(a, b), (b, a)] {
            for &neighbour in &self.neighbours[other] {
                if neighbour != usize::MAX {
                    let near = closest_on_segment(
                        self.points[point],
                        self.points[other],
                        self.points[neighbour],
                    );
                    width = width.min(distance(near, self.points[point]));
                }
            }
        }
        width
    }
}

/// The centre line as a graph: a node at each chord's midpoint and at each
/// fork, joined through the triangles.
#[derive(Default)]
pub(crate) struct Graph {
    pub(crate) positions: Vec<Spot>,
    pub(crate) widths: Vec<f64>,
    pub(crate) links: Vec<Vec<usize>>,
    /// For a chord whose triangle ends the line, the far corner the line
    /// heads towards.
    pub(crate) tips: Vec<Option<Spot>>,
}

impl Graph {
    fn from_cdt(cdt: &ConstrainedDelaunayTriangulation<Vertex<f64>>, outline: &Outline) -> Self {
        let inside = inside_faces(cdt);
        let mut graph = Self::default();
        let mut chord_nodes: HashMap<FixedUndirectedEdgeHandle, usize> = HashMap::new();
        for face in cdt.inner_faces() {
            if !inside[face.fix().index()] {
                continue;
            }
            let mut chords = Vec::with_capacity(3);
            for edge in face.adjacent_edges() {
                if edge.is_constraint_edge() {
                    continue;
                }
                let [from, to] = edge.vertices();
                let (a, b) = (from.fix().index(), to.fix().index());
                let key = edge.as_undirected().fix();
                let node = *chord_nodes.entry(key).or_insert_with(|| {
                    let (pa, pb) = (outline.points[a], outline.points[b]);
                    graph.add(
                        (f64::midpoint(pa.0, pb.0), f64::midpoint(pa.1, pb.1)),
                        outline.width(a, b),
                    )
                });
                // The corner across from the chord.
                let far = edge.next().to().fix().index();
                chords.push((node, outline.points[far]));
            }
            match *chords.as_slice() {
                [(node, far)] => graph.tips[node] = Some(far),
                [(first, _), (second, _)] => graph.link(first, second),
                [(first, _), (second, _), (third, _)] => {
                    let [p0, p1, p2] = face.positions();
                    let centroid = ((p0.x + p1.x + p2.x) / 3.0, (p0.y + p1.y + p2.y) / 3.0);
                    let width = graph.widths[first]
                        .max(graph.widths[second])
                        .max(graph.widths[third]);
                    let fork = graph.add(centroid, width);
                    for node in [first, second, third] {
                        graph.link(fork, node);
                    }
                }
                _ => {}
            }
        }
        graph
    }

    /// Remove branches that end within a width of their fork: where the
    /// outline turns a corner, the triangles there fork the line into
    /// stubs that only lead into the corner. A fork left with one branch
    /// becomes an end, heading where its stubs went.
    pub(crate) fn prune_spurs(&mut self) {
        loop {
            // Each short stub as (fork, length, the node next to the
            // fork, the stub's nodes, where the stub heads).
            let mut stubs: Vec<(usize, f64, usize, Vec<usize>, Spot)> = Vec::new();
            for end in 0..self.positions.len() {
                if self.links[end].len() != 1 {
                    continue;
                }
                let mut branch = vec![end];
                let (mut previous, mut current) = (end, self.links[end][0]);
                let mut length = 0.0;
                loop {
                    length += distance(self.positions[previous], self.positions[current]);
                    match self.links[current].as_slice() {
                        &[a, b] => {
                            let next = if a == previous { b } else { a };
                            branch.push(current);
                            (previous, current) = (current, next);
                        }
                        _ => break,
                    }
                }
                if self.links[current].len() >= 3 && length < self.widths[current] {
                    let heading = self.tips[end].unwrap_or(self.positions[end]);
                    stubs.push((current, length, previous, branch, heading));
                }
            }
            if stubs.is_empty() {
                return;
            }
            // Longest stubs first within each fork, so a fork made only of
            // stubs keeps its longest.
            stubs.sort_by(|a, b| a.0.cmp(&b.0).then(b.1.total_cmp(&a.1)));
            for group in stubs.chunk_by(|a, b| a.0 == b.0) {
                let fork = group[0].0;
                let keep = usize::from(group.len() == self.links[fork].len());
                let mut headings = Vec::new();
                for (_, _, next, branch, heading) in &group[keep..] {
                    self.links[fork].retain(|node| node != next);
                    for &node in branch {
                        self.links[node].clear();
                    }
                    headings.push(*heading);
                }
                if self.links[fork].len() == 1 {
                    #[allow(clippy::cast_precision_loss)]
                    let count = headings.len() as f64;
                    let (x, y) = headings
                        .iter()
                        .fold((0.0, 0.0), |(x, y), point| (x + point.0, y + point.1));
                    self.tips[fork] = Some((x / count, y / count));
                }
            }
        }
    }

    pub(crate) fn add(&mut self, position: Spot, width: f64) -> usize {
        self.positions.push(position);
        self.widths.push(width);
        self.links.push(Vec::new());
        self.tips.push(None);
        self.positions.len() - 1
    }

    pub(crate) fn link(&mut self, a: usize, b: usize) {
        self.links[a].push(b);
        self.links[b].push(a);
    }

    /// The graph as chains of nodes: open ones between ends and forks,
    /// then closed loops, each ending where it starts.
    pub(crate) fn chains(&self) -> Vec<Vec<usize>> {
        // Whether each link, by node and place in its list, has been
        // followed, in either direction.
        let mut used: Vec<Vec<bool>> = self
            .links
            .iter()
            .map(|links| vec![false; links.len()])
            .collect();
        let mut lines = Vec::new();
        let starts = (0..self.positions.len()).filter(|&node| self.links[node].len() != 2);
        // Loops have no node of another degree, so they come last.
        let loops = 0..self.positions.len();
        for start in starts.chain(loops) {
            for slot in 0..self.links[start].len() {
                if used[start][slot] {
                    continue;
                }
                let mut nodes = vec![start];
                let (mut previous, mut current) = (start, self.links[start][slot]);
                loop {
                    self.follow(&mut used, previous, current);
                    nodes.push(current);
                    let next = match self.links[current].as_slice() {
                        &[a, b] if current != start => {
                            if a == previous {
                                b
                            } else {
                                a
                            }
                        }
                        _ => break,
                    };
                    if self.unused(&used, current, next).is_none() {
                        break;
                    }
                    (previous, current) = (current, next);
                }
                lines.push(nodes);
            }
        }
        lines
    }

    /// Mark the link from `from` to `to` followed, both ways.
    fn follow(&self, used: &mut [Vec<bool>], from: usize, to: usize) {
        for (a, b) in [(from, to), (to, from)] {
            if let Some(place) = self.unused(used, a, b) {
                used[a][place] = true;
            }
        }
    }

    /// Where in `from`'s list a link to `to` not yet followed is.
    fn unused(&self, used: &[Vec<bool>], from: usize, to: usize) -> Option<usize> {
        self.links[from]
            .iter()
            .zip(&used[from])
            .position(|(&node, &done)| node == to && !done)
    }

    /// The nodes as positions and widths, carried on to the tip at each
    /// end that has one, stopping half a width short so the bead ends at
    /// the outline.
    pub(crate) fn with_tips(&self, nodes: &[usize]) -> Vec<(Spot, f64)> {
        let mut line: Vec<(Spot, f64)> = nodes
            .iter()
            .map(|&node| (self.positions[node], self.widths[node]))
            .collect();
        let tip = |node: usize| {
            let far = self.tips[node]?;
            let (from, width) = (self.positions[node], self.widths[node]);
            let reach = distance(from, far) - width / 2.0;
            (reach > 0.0).then(|| (toward(from, far, reach / distance(from, far)), width))
        };
        let (first, last) = (nodes[0], nodes[nodes.len() - 1]);
        if let Some(end) = tip(last) {
            line.push(end);
        }
        if let Some(start) = tip(first) {
            line.insert(0, start);
        }
        line
    }
}

/// Which triangles lie inside the outline, by face index: crossing an
/// outline edge goes from outside to inside or back, so a search outwards
/// from the hull counts the crossings.
pub(crate) fn inside_faces(cdt: &ConstrainedDelaunayTriangulation<Vertex<f64>>) -> Vec<bool> {
    let mut inside = vec![false; cdt.num_all_faces()];
    let mut seen = vec![false; cdt.num_all_faces()];
    let mut queue = VecDeque::new();
    for edge in cdt.convex_hull() {
        // One side of a hull edge is the outer face, the other a triangle.
        let face = edge
            .face()
            .as_inner()
            .or_else(|| edge.rev().face().as_inner());
        if let Some(face) = face {
            let index = face.fix().index();
            if !seen[index] {
                seen[index] = true;
                inside[index] = edge.is_constraint_edge();
                queue.push_back(face);
            }
        }
    }
    while let Some(face) = queue.pop_front() {
        let here = inside[face.fix().index()];
        for edge in face.adjacent_edges() {
            let Some(next) = edge.rev().face().as_inner() else {
                continue;
            };
            let index = next.fix().index();
            if !seen[index] {
                seen[index] = true;
                inside[index] = here != edge.is_constraint_edge();
                queue.push_back(next);
            }
        }
    }
    inside
}

/// Split a polyline where it is narrower than the narrowest width and turn
/// it into lines, dropping short ones.
fn split_narrow(line: &[(Spot, f64)], limits: Limits) -> Vec<VariableWidthLine> {
    #[allow(clippy::cast_precision_loss)]
    let (min_width, min_length) = (limits.min_width as f64, limits.min_length as f64);
    line.split(|&(_, width)| width < min_width)
        .filter(|run| run.len() >= 2)
        .filter(|run| {
            let length: f64 = run
                .windows(2)
                .map(|pair| distance(pair[0].0, pair[1].0))
                .sum();
            length >= min_length.max(1.0)
        })
        .map(|run| {
            #[allow(clippy::cast_possible_truncation)]
            let units = |value: f64| Coord::from_units(value.round() as i64);
            VariableWidthLine {
                points: run
                    .iter()
                    .map(|&((x, y), _)| Point2::new(units(x), units(y)))
                    .collect(),
                widths: run.iter().map(|&(_, width)| units(width)).collect(),
            }
        })
        .collect()
}

#[allow(clippy::cast_precision_loss)]
pub(crate) fn spot(point: Point2) -> Spot {
    (point.x.units() as f64, point.y.units() as f64)
}

pub(crate) fn distance(a: Spot, b: Spot) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// The point a `fraction` of the way from `from` to `to`.
pub(crate) fn toward(from: Spot, to: Spot, fraction: f64) -> Spot {
    (
        from.0 + (to.0 - from.0) * fraction,
        from.1 + (to.1 - from.1) * fraction,
    )
}

/// The point of the segment from `start` to `end` nearest `point`.
pub(crate) fn closest_on_segment(point: Spot, start: Spot, end: Spot) -> Spot {
    let (dx, dy) = (end.0 - start.0, end.1 - start.1);
    let length = dx * dx + dy * dy;
    if length == 0.0 {
        return start;
    }
    let along = ((point.0 - start.0) * dx + (point.1 - start.1) * dy) / length;
    toward(start, end, along.clamp(0.0, 1.0))
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Polygon, difference, union};

    use super::*;

    const MM: i64 = 1_000_000;

    fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(x0, y0),
            corner(x1, y0),
            corner(x1, y1),
            corner(x0, y1),
        ])])
    }

    fn limits(min_width_mm: f64) -> Limits {
        #[allow(clippy::cast_possible_truncation)]
        let min_width = (min_width_mm * 1e6) as i64;
        Limits {
            min_width,
            min_length: MM / 10,
            step: MM / 5,
        }
    }

    #[test]
    fn a_strip_gets_one_line_down_its_middle() {
        let strip = rectangle(0.0, 0.0, 10.0, 0.3);

        let lines = centre_lines(&strip, limits(0.1));

        assert_eq!(lines.len(), 1);
        let line = &lines[0];
        for (point, width) in line.points.iter().zip(&line.widths) {
            assert!((point.y.to_mm() - 0.15).abs() < 0.02, "{point:?}");
            assert!((width.to_mm() - 0.3).abs() < 0.02, "{width:?}");
        }
        // The ends stop half a width short of the strip's ends.
        assert!((line.length_mm() - 9.7).abs() < 0.1, "{}", line.length_mm());
    }

    #[test]
    fn a_thin_ring_gets_a_closed_loop() {
        let ring = difference(
            &rectangle(0.0, 0.0, 10.0, 10.0),
            &rectangle(0.2, 0.2, 9.8, 9.8),
        );

        let lines = centre_lines(&ring, limits(0.1));

        assert_eq!(lines.len(), 1);
        let line = &lines[0];
        assert_eq!(line.points.first(), line.points.last());
        assert!(
            (line.length_mm() - 4.0 * 9.8).abs() < 0.3,
            "{}",
            line.length_mm()
        );
        let widest = line
            .widths
            .iter()
            .map(|width| width.to_mm())
            .fold(0.0, f64::max);
        assert!(widest < 0.3, "{widest}");
    }

    #[test]
    fn a_fork_joins_three_lines() {
        // A T of 0.3 mm strips.
        let tee = union(&[
            rectangle(0.0, 0.0, 10.0, 0.3)[0].contour.clone(),
            rectangle(4.85, 0.0, 5.15, 5.0)[0].contour.clone(),
        ]);

        let lines = centre_lines(&tee, limits(0.1));

        assert_eq!(lines.len(), 3);
        let total: f64 = lines.iter().map(VariableWidthLine::length_mm).sum();
        assert!((total - (9.7 + 4.85)).abs() < 0.3, "{total}");
    }

    #[test]
    fn too_narrow_or_too_short_gives_nothing() {
        assert_eq!(
            centre_lines(&rectangle(0.0, 0.0, 10.0, 0.05), limits(0.1)),
            []
        );
        let short = Limits {
            min_length: MM / 2,
            ..limits(0.1)
        };
        assert_eq!(centre_lines(&rectangle(0.0, 0.0, 0.3, 0.3), short), []);
    }
}
