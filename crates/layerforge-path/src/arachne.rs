//! Arachne walls: wall lines whose number and width follow the part's
//! thickness, after Kuipers et al., "A framework for adaptive width control
//! of dense contour-parallel toolpaths in fused deposition modeling"
//! (Computer-Aided Design, 2020).
//!
//! Each piece is triangulated with its outline as fixed edges, as for
//! centre lines (see the `medial` module). Every edge inside the piece, a
//! chord, crosses it from outline to outline, and its length, corrected for
//! the angle it meets the outline at, is the piece's thickness there. That
//! thickness picks how many beads fit across the chord and how wide they
//! are: where the piece is wide, the wall count at the nominal widths, the
//! rest left for infill; where it is narrow, fewer beads, stretched or
//! squeezed to fill it exactly. Bead `j` from each end sits at its depth
//! along the chord; an odd count adds one bead at the middle.
//!
//! Inside each triangle the beads of the same depth on its chords are
//! joined, so they run parallel to the outline from chord to chord. Where a
//! chord holds fewer beads than its neighbour the extra bead turns round,
//! or, if the neighbour has a middle bead at that depth, both of its sides
//! join that middle bead. Joined beads become closed loops and open lines.

use std::collections::HashMap;

use layerforge_core::{Coord, ExPolygon, Point2, Polygon};
use spade::{ConstrainedDelaunayTriangulation, Point2 as Vertex, Triangulation};

use crate::medial::{
    Graph, Outline, Spot, VariableWidthLine, closest_on_segment, distance, inside_faces, toward,
};
use crate::walls::{WallLine, WallLoop, WallSettings};
use crate::{Flow, ThinSettings, WallGenerator, generate_walls};

/// How much longer than a chord too thin for a bead the outline it cuts
/// off may be for the bead to look there for corners: a longer one is a
/// large part, whose corners are not the bead's business.
const CUT_OFF_RATIO: f64 = 4.0;

/// Turns sharper than this sine get a corner point in the beads that pass
/// them; gentler ones are left to the chords.
const CORNER_TURN_SINE: f64 = 0.17;

/// The fastest the part's half thickness may change along it, per unit,
/// for its thickness to pick the bead count: the sine of half the 10 degree
/// angle between outline edges past which walls make no transitions.
const CENTRAL_SLOPE: f64 = 0.087_155_742_747_658_17;

/// The largest angle, in radians, between points of the arc a bead
/// follows round a concave corner: 10 degrees.
const ARC_STEP: f64 = 0.174_532_925_199_432_95;

/// The most points one simplified segment may replace.
const SIMPLIFY_RUN: usize = 64;

/// Corners with a smaller sine of half their angle get no corner point:
/// it would lie too far out.
const MITER_LIMIT_SINE: f64 = 0.25;

/// The nominal sizes of the beads, in units, as floats.
#[derive(Debug, Clone, Copy)]
struct Layout {
    outer_width: f64,
    outer_spacing: f64,
    inner_width: f64,
    inner_spacing: f64,
    /// Beads from each side at most.
    loops: usize,
    /// Thinner parts get no bead.
    min_width: f64,
}

impl Layout {
    #[allow(clippy::cast_precision_loss)]
    fn new(settings: &WallSettings) -> Self {
        let units = |length: Coord| length.units() as f64;
        Self {
            outer_width: units(settings.outer.width()),
            outer_spacing: units(settings.outer.spacing()),
            inner_width: units(settings.inner.width()),
            inner_spacing: units(settings.inner.spacing()),
            loops: settings.loops,
            min_width: units(settings.thin.min_width).max(1.0),
        }
    }

    /// The thickness `beads` beads fill at their nominal widths: the outer
    /// beads touch the outline, neighbours overlap as walls do.
    #[allow(clippy::cast_precision_loss)]
    fn span(&self, beads: usize) -> f64 {
        match beads {
            0 => 0.0,
            1 => self.outer_width,
            _ => self.outer_width + self.outer_spacing + (beads - 2) as f64 * self.inner_spacing,
        }
    }

    /// How far bead `index` from one side sits from it, at nominal widths.
    #[allow(clippy::cast_precision_loss)]
    fn depth(&self, index: usize) -> f64 {
        match index {
            0 => self.outer_width / 2.0,
            _ => {
                (self.outer_width + self.outer_spacing + self.inner_spacing) / 2.0
                    + (index - 1) as f64 * self.inner_spacing
            }
        }
    }

    /// The nominal width of bead `index` from one side.
    fn width(&self, index: usize) -> f64 {
        if index == 0 {
            self.outer_width
        } else {
            self.inner_width
        }
    }

    /// How many beads cross a part this thick, and how much they are
    /// scaled to fill it. Wide parts get every wall at its nominal width
    /// and leave the middle for infill.
    fn beading(&self, thickness: f64) -> (usize, f64) {
        let most = 2 * self.loops;
        if thickness < self.min_width {
            return (0, 0.0);
        }
        if thickness >= self.span(most) {
            return (most, 1.0);
        }
        // The count whose nominal thickness is nearest in ratio.
        let beads = (1..=most)
            .min_by(|&a, &b| {
                let off = |count| (thickness / self.span(count)).ln().abs();
                off(a).total_cmp(&off(b))
            })
            .unwrap_or(1);
        (beads, thickness / self.span(beads))
    }

    /// How far infill stays from the outline: the inner edge of the last
    /// wall.
    fn infill_depth(&self) -> f64 {
        self.depth(self.loops - 1) + self.inner_spacing / 2.0
    }
}

/// One chord and the beads across it.
#[derive(Debug, Clone, Copy)]
struct Chord {
    /// Its outline points.
    ends: [usize; 2],
    length: f64,
    /// At each end, how far from the outline a point on the chord lies per
    /// unit along it.
    factors: [f64; 2],
    /// The diameter of the widest circle centred on the chord that touches
    /// the outline at both ends.
    thickness: f64,
    /// Beads from each end.
    sides: usize,
    /// The index of the middle bead, if there is one.
    middle: Option<usize>,
    /// How much the beads are scaled from their nominal sizes.
    scale: f64,
}

impl Chord {
    /// A chord between two outline points, with no beads yet.
    fn new(outline: &Outline, ends: [usize; 2]) -> Self {
        let [a, b] = ends.map(|end| outline.points[end]);
        let length = distance(a, b);
        let factors = [factor(outline, ends[0], b), factor(outline, ends[1], a)];
        let sum = factors[0] + factors[1];
        // Where the depths from each end meet.
        let thickness = if sum > 0.0 && length > 0.0 {
            2.0 * length * factors[0] * factors[1] / sum
        } else {
            0.0
        };
        Self {
            ends,
            length,
            factors,
            thickness,
            sides: 0,
            middle: None,
            scale: 0.0,
        }
    }

    /// Fill the chord with the beads that suit a part `thickness` thick,
    /// keeping those that fit in its own thickness; the middle bead only if
    /// the thickness is its own.
    fn fill(&mut self, thickness: f64, layout: &Layout) {
        let (beads, scale) = layout.beading(thickness);
        self.scale = scale;
        let room = self.thickness / 2.0;
        self.sides = (0..beads / 2)
            .take_while(|&index| scale * layout.depth(index) < room)
            .count();
        // Exact comparison is right here: an inherited thickness is a copy
        // of another chord's, never a result that might round.
        #[allow(clippy::float_cmp)]
        let own = thickness == self.thickness;
        self.middle = (beads % 2 == 1 && own).then_some(beads / 2);
    }

    /// Where the depths from both ends meet, as a fraction of the way from
    /// the first end.
    fn meeting(&self) -> f64 {
        self.factors[1] / (self.factors[0] + self.factors[1])
    }

    /// Which end is at outline point `point`.
    fn end_at(&self, point: usize) -> usize {
        usize::from(self.ends[0] != point)
    }

    /// Bead `index` from end `end`: its position, depth and width.
    fn side_bead(&self, outline: &Outline, end: usize, index: usize, layout: &Layout) -> Bead {
        let depth = self.scale * layout.depth(index);
        let [from, to] = [self.ends[end], self.ends[1 - end]].map(|at| outline.points[at]);
        Bead {
            position: toward(from, to, depth / self.factors[end] / self.length),
            depth,
            width: self.scale * layout.width(index),
            anchor: Some(self.ends[end]),
        }
    }

    /// The middle bead, where the depths from both ends meet.
    fn middle_bead(&self, outline: &Outline, index: usize, layout: &Layout) -> Bead {
        let [a, b] = self.ends.map(|at| outline.points[at]);
        Bead {
            position: toward(a, b, self.meeting()),
            depth: self.thickness / 2.0,
            width: self.scale * layout.width(index),
            anchor: None,
        }
    }
}

/// Give every chord its beads. Where the thickness changes slowly along
/// the part (a central chord, in the paper's terms) it picks the bead count
/// itself; elsewhere, as in corners, where it falls fast, a chord takes the
/// count and sizes of its thickest neighbour, which has its own already,
/// so walls run on into corners unchanged.
fn fill_chords(
    chords: &mut [Chord],
    neighbours: &[Vec<usize>],
    outline: &Outline,
    layout: &Layout,
) {
    let middles: Vec<Spot> = chords
        .iter()
        .map(|chord| {
            let [a, b] = chord.ends.map(|end| outline.points[end]);
            toward(a, b, chord.meeting())
        })
        .collect();
    let noise = layout.outer_width / 40.0;
    let central: Vec<bool> = (0..chords.len())
        .map(|chord| {
            neighbours[chord].iter().all(|&other| {
                let change = (chords[chord].thickness - chords[other].thickness).abs();
                change <= 2.0 * CENTRAL_SLOPE * distance(middles[chord], middles[other]) + noise
            })
        })
        .collect();
    let mut order: Vec<usize> = (0..chords.len()).collect();
    order.sort_by(|&a, &b| chords[b].thickness.total_cmp(&chords[a].thickness));
    let mut effective: Vec<Option<f64>> = vec![None; chords.len()];
    for chord in order {
        let own = chords[chord].thickness;
        let thickness = if central[chord] {
            own
        } else {
            neighbours[chord]
                .iter()
                .filter_map(|&other| effective[other].map(|value| (chords[other].thickness, value)))
                .max_by(|a, b| a.0.total_cmp(&b.0))
                .map_or(own, |(_, value)| value)
        };
        effective[chord] = Some(thickness);
        chords[chord].fill(thickness, layout);
    }
}

/// How far from the outline a point a unit along the direction from
/// outline point `at` towards `toward` lies, judged by the outline edges at
/// `at`: the sine of the angle to the nearer edge, or 1 where the point
/// is nearest `at` itself.
fn factor(outline: &Outline, at: usize, toward: Spot) -> f64 {
    let here = outline.points[at];
    let Some(direction) = unit((toward.0 - here.0, toward.1 - here.1)) else {
        return 0.0;
    };
    outline.neighbours[at]
        .iter()
        .filter(|&&neighbour| neighbour != usize::MAX)
        .filter_map(|&neighbour| {
            let there = outline.points[neighbour];
            unit((there.0 - here.0, there.1 - here.1))
        })
        .map(|edge| {
            if dot(direction, edge) > 0.0 {
                cross(direction, edge).abs()
            } else {
                1.0
            }
        })
        .fold(1.0, f64::min)
}

/// A bead where it crosses a chord or turns a corner.
#[derive(Debug, Clone, Copy)]
struct Bead {
    position: Spot,
    depth: f64,
    width: f64,
    /// The outline point the bead runs along, if any.
    anchor: Option<usize>,
}

/// Which bead of a chord a node is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Slot {
    /// The bead from the chord's first or second end.
    Side(usize),
    /// The middle bead.
    Middle,
}

impl Slot {
    /// The slot's place in [`Level::junctions`].
    fn position(self) -> usize {
        match self {
            Self::Side(end) => end,
            Self::Middle => 2,
        }
    }
}

/// No node yet.
const NO_NODE: usize = usize::MAX;

/// The beads of one depth, joined into a graph.
struct Level {
    graph: Graph,
    /// The outline point each node runs along, if any.
    anchors: Vec<Option<usize>>,
    /// How far each node lies from the outline.
    depths: Vec<f64>,
    /// Where the line ending at a node starts on a bead it branches off,
    /// kept out of the links so loops stay whole.
    joints: HashMap<usize, usize>,
    /// The node of each chord's beads of this depth, by slot: from its
    /// first end, from its second, in the middle.
    junctions: Vec<[usize; 3]>,
}

impl Level {
    fn new(chords: usize) -> Self {
        Self {
            graph: Graph::default(),
            anchors: Vec::new(),
            depths: Vec::new(),
            joints: HashMap::new(),
            junctions: vec![[NO_NODE; 3]; chords],
        }
    }

    fn add(&mut self, bead: Bead) -> usize {
        self.anchors.push(bead.anchor);
        self.depths.push(bead.depth);
        self.graph.add(bead.position, bead.width)
    }

    /// Node `node` as a bead.
    fn bead(&self, node: usize) -> Bead {
        Bead {
            position: self.graph.positions[node],
            depth: self.depths[node],
            width: self.graph.widths[node],
            anchor: self.anchors[node],
        }
    }

    /// A chain of nodes as points and widths, carried on to its tips and
    /// joints.
    fn line(&self, nodes: &[usize]) -> Vec<(Spot, f64)> {
        let mut line = self.graph.with_tips(nodes);
        let joint = |node: &usize| {
            let joint = *self.joints.get(node)?;
            Some((self.graph.positions[joint], self.graph.widths[joint]))
        };
        if let Some(point) = nodes.last().and_then(joint) {
            line.push(point);
        }
        if let Some(point) = nodes.first().and_then(joint) {
            line.insert(0, point);
        }
        line
    }

    /// Join each loose end of a middle bead, such as a thin fin's where it
    /// meets the part, to the nearest bead along the outline within the
    /// two beads' widths, so the line starts on that bead.
    fn attach_ends(&mut self) {
        let graph = &self.graph;
        let ends: Vec<usize> = (0..graph.positions.len())
            .filter(|&node| {
                graph.links[node].len() == 1
                    && self.anchors[node].is_none()
                    && graph.tips[node].is_none()
                    && !self.joints.contains_key(&node)
            })
            .collect();
        for end in ends {
            let position = self.graph.positions[end];
            // The nearest edge with an end along the outline, skipping the
            // middle beads of the end's own line.
            let nearest = (0..self.graph.positions.len())
                .flat_map(|from| self.graph.links[from].iter().map(move |&to| (from, to)))
                .filter(|&(from, to)| {
                    from < to && (self.anchors[from].is_some() || self.anchors[to].is_some())
                })
                .map(|(from, to)| {
                    let near = closest_on_segment(
                        position,
                        self.graph.positions[from],
                        self.graph.positions[to],
                    );
                    (distance(near, position), near, from, to)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0));
            let Some((gap, near, from, to)) = nearest else {
                continue;
            };
            let width = f64::midpoint(self.graph.widths[from], self.graph.widths[to]);
            if gap > self.graph.widths[end] + width {
                continue;
            }
            let node = self.add(Bead {
                position: near,
                depth: f64::midpoint(self.depths[from], self.depths[to]),
                width,
                anchor: None,
            });
            for (here, there) in [(from, to), (to, from)] {
                for link in &mut self.graph.links[here] {
                    if *link == there {
                        *link = node;
                    }
                }
            }
            self.graph.links[node].extend([from, to]);
            self.joints.insert(end, node);
        }
    }
}

/// One triangle: its corners counter-clockwise and, for each edge from a
/// corner to the next, the chord it is, if not an outline edge.
struct Face {
    corners: [usize; 3],
    chords: [Option<usize>; 3],
}

/// Builds the bead graphs of one piece.
struct Builder<'a> {
    outline: &'a Outline,
    layout: &'a Layout,
    chords: Vec<Chord>,
    levels: Vec<Level>,
    /// The shape of the outline at each of its points.
    corners: Vec<Corner>,
    /// Room for the corners a walk passes, reused between walks.
    scratch: Vec<usize>,
}

impl Builder<'_> {
    /// The node of a chord's bead at depth `index`, made on first use.
    fn junction(&mut self, index: usize, chord: usize, slot: Slot) -> usize {
        let known = self.levels[index].junctions[chord][slot.position()];
        if known != NO_NODE {
            return known;
        }
        let data = self.chords[chord];
        let bead = match slot {
            Slot::Side(end) => data.side_bead(self.outline, end, index, self.layout),
            Slot::Middle => data.middle_bead(self.outline, index, self.layout),
        };
        let level = &mut self.levels[index];
        let node = level.add(bead);
        level.junctions[chord][slot.position()] = node;
        node
    }

    /// The node where the bead on edge `edge` of the face crosses it at
    /// depth `index`, on the side of the edge's corner `corner` (0 for its
    /// start, 1 for its end).
    fn edge_junction(&mut self, face: &Face, edge: usize, corner: usize, index: usize) -> usize {
        let chord = face.chords[edge].expect("only chords hold beads");
        let point = face.corners[(edge + corner) % 3];
        let end = self.chords[chord].end_at(point);
        self.junction(index, chord, Slot::Side(end))
    }

    fn face(&mut self, face: &Face) {
        let chord_data = face
            .chords
            .map(|chord| chord.map(|chord| self.chords[chord]));
        let top = chord_data
            .iter()
            .flatten()
            .map(|chord| chord.sides.max(chord.middle.map_or(0, |middle| middle + 1)))
            .max()
            .unwrap_or(0);
        for index in 0..top {
            let arcs = Edges::matching(|edge| chord_data[edge].is_some_and(|c| c.sides > index));
            let middles =
                Edges::matching(|edge| chord_data[edge].is_some_and(|c| c.middle == Some(index)));
            let (arcs, middles) = (arcs.as_slice(), middles.as_slice());
            self.join_middles(face, middles, arcs.is_empty(), index);
            match arcs {
                [] => {}
                &[edge] => {
                    let (entry, exit) = (
                        self.edge_junction(face, edge, 0, index),
                        self.edge_junction(face, edge, 1, index),
                    );
                    if let Some(&middle) = middles.first() {
                        // An even count dropping to an odd one: the
                        // innermost pair turns round at the middle bead,
                        // which starts there.
                        let chord = face.chords[middle].expect("middles are chords");
                        let node = self.junction(index, chord, Slot::Middle);
                        let level = &mut self.levels[index];
                        let turn = level.add(Bead {
                            anchor: None,
                            ..level.bead(node)
                        });
                        level.graph.link(entry, turn);
                        level.graph.link(turn, exit);
                        level.joints.entry(node).or_insert(turn);
                    } else {
                        self.walk(face, index, (edge, exit), (edge, entry));
                    }
                }
                _ => {
                    for (position, &edge) in arcs.iter().enumerate() {
                        let next = arcs[(position + 1) % arcs.len()];
                        let exit = self.edge_junction(face, edge, 1, index);
                        let entry = self.edge_junction(face, next, 0, index);
                        self.walk(face, index, (edge, exit), (next, entry));
                    }
                }
            }
        }
    }

    /// Join the middle beads of depth `index` on the edges `middles`; a
    /// lone one in a triangle with no other bead of its depth and only
    /// one chord heads for the far corner.
    fn join_middles(&mut self, face: &Face, middles: &[usize], alone: bool, index: usize) {
        let mut nodes = [NO_NODE; 3];
        for (node, &edge) in nodes.iter_mut().zip(middles) {
            let chord = face.chords[edge].expect("middles are chords");
            *node = self.junction(index, chord, Slot::Middle);
        }
        let graph = &mut self.levels[index].graph;
        match nodes[..middles.len()] {
            [node] if alone && face.chords.iter().flatten().count() == 1 => {
                let edge = middles[0];
                graph.tips[node] = Some(self.outline.points[face.corners[(edge + 2) % 3]]);
            }
            [a, b] => graph.link(a, b),
            [a, b, c] => {
                let centre = (
                    (graph.positions[a].0 + graph.positions[b].0 + graph.positions[c].0) / 3.0,
                    (graph.positions[a].1 + graph.positions[b].1 + graph.positions[c].1) / 3.0,
                );
                let width = (graph.widths[a] + graph.widths[b] + graph.widths[c]) / 3.0;
                let fork = self.levels[index].add(Bead {
                    position: centre,
                    depth: 0.0,
                    width,
                    anchor: None,
                });
                for node in [a, b, c] {
                    self.levels[index].graph.link(fork, node);
                }
            }
            _ => {}
        }
    }

    /// Join a bead leaving the face across edge `from.0` at node `from.1`
    /// to where it enters across edge `to.0` at node `to.1`, going round
    /// the outline corners between: through the corner point of each sharp
    /// convex one and along the arc round each sharp concave one, where
    /// those lie inside the face. A
    /// corner point closer to the outline than the bead is left out.
    fn walk(&mut self, face: &Face, index: usize, from: (usize, usize), to: (usize, usize)) {
        let level = &self.levels[index];
        let reach = f64::midpoint(level.depths[from.1], level.depths[to.1]);
        let width = f64::midpoint(level.graph.widths[from.1], level.graph.widths[to.1]);
        let triangle = face.corners.map(|corner| self.outline.points[corner]);
        // `mem::take` borrows the reused buffer out of `self` while `self`
        // is changed below; it goes back at the end.
        let mut corners = std::mem::take(&mut self.scratch);
        corners.clear();
        let mut edge = (from.0 + 1) % 3;
        corners.push(face.corners[edge]);
        while edge != to.0 {
            let (start, end) = (face.corners[edge], face.corners[(edge + 1) % 3]);
            if face.chords[edge].is_some() {
                self.cut_off(start, end, &mut corners);
            }
            corners.push(end);
            edge = (edge + 1) % 3;
        }
        let mut previous = from.1;
        for &corner in &corners {
            if self.corners[corner] == Corner::Straight {
                continue;
            }
            let mut points = self.corners[corner].points(self.outline.points[corner], reach);
            points.retain(|&point| {
                inside_triangle(triangle, point)
                    && self.clear_of(point, reach, &corners)
                    && self.clear_of(point, reach, &face.corners)
            });
            let start = self.levels[index].graph.positions[previous];
            if points.len() > 1
                && distance(points[0], start) > distance(points[points.len() - 1], start)
            {
                points.reverse();
            }
            for position in points {
                let node = self.levels[index].add(Bead {
                    position,
                    depth: reach,
                    width,
                    anchor: Some(corner),
                });
                self.levels[index].graph.link(previous, node);
                previous = node;
            }
        }
        self.levels[index].graph.link(previous, to.1);
        self.scratch = corners;
    }

    /// Whether `point` lies at least `depth` from the outline edges at the
    /// outline points `nearby`, give or take a unit.
    fn clear_of(&self, point: Spot, depth: f64, nearby: &[usize]) -> bool {
        let positions = &self.outline.points;
        nearby.iter().all(|&corner| {
            self.outline.neighbours[corner]
                .iter()
                .filter(|&&neighbour| neighbour != usize::MAX)
                .all(|&neighbour| {
                    let near = closest_on_segment(point, positions[corner], positions[neighbour]);
                    distance(near, point) >= depth - 1.0
                })
        })
    }

    /// Add to `points` the outline points between `start` and `end`,
    /// going forwards round the outline, if that way is short.
    fn cut_off(&self, start: usize, end: usize, points: &mut Vec<usize>) {
        let positions = &self.outline.points;
        let limit = CUT_OFF_RATIO * distance(positions[start], positions[end]);
        let kept = points.len();
        let (mut current, mut length) = (start, 0.0);
        loop {
            let next = self.outline.neighbours[current][1];
            if next == usize::MAX || next == end {
                break;
            }
            length += distance(positions[current], positions[next]);
            if length > limit {
                break;
            }
            points.push(next);
            current = next;
        }
        if current == start || self.outline.neighbours[current][1] != end {
            points.truncate(kept);
        }
    }
}

/// The shape of the outline at one of its points, for beads going round
/// it.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Corner {
    /// Too gentle a turn to matter.
    Straight,
    /// A sharp convex corner: beads pass where the offsets of its edges
    /// meet, along `bisector`, `1 / half_sine` times their depth out.
    Convex { bisector: Spot, half_sine: f64 },
    /// A sharp concave corner: beads follow an arc round it, turning right
    /// by `angle` from the inward normal `first` of the edge coming in.
    Concave { first: Spot, angle: f64 },
}

impl Corner {
    /// The corner at an outline point with neighbours `before` and
    /// `after`, the area on the left going from one to the other.
    fn new(before: Spot, here: Spot, after: Spot) -> Self {
        let (Some(incoming), Some(ahead)) = (unit(sub(here, before)), unit(sub(after, here)))
        else {
            return Self::Straight;
        };
        let back = (-incoming.0, -incoming.1);
        // With the area on the left, a convex corner turns left.
        let turn = cross(incoming, ahead);
        if turn >= CORNER_TURN_SINE {
            let Some(bisector) = unit((back.0 + ahead.0, back.1 + ahead.1)) else {
                return Self::Straight;
            };
            let half_sine = cross(back, bisector).abs();
            if half_sine < MITER_LIMIT_SINE {
                return Self::Straight;
            }
            return Self::Convex {
                bisector,
                half_sine,
            };
        }
        if turn > -CORNER_TURN_SINE {
            return Self::Straight;
        }
        let left = |direction: Spot| (-direction.1, direction.0);
        let (first, last) = (left(incoming), left(ahead));
        Self::Concave {
            first,
            angle: cross(first, last).abs().atan2(dot(first, last)),
        }
    }

    /// The points `depth` from the corner at `here` that a bead going round
    /// it passes, in the outline's direction.
    fn points(self, here: Spot, depth: f64) -> Vec<Spot> {
        match self {
            Self::Straight => Vec::new(),
            Self::Convex {
                bisector,
                half_sine,
            } => {
                let reach = depth / half_sine;
                vec![(here.0 + bisector.0 * reach, here.1 + bisector.1 * reach)]
            }
            Self::Concave { first, angle } => {
                // Round a concave corner a bead keeps its depth from the
                // corner itself.
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let steps = (angle / ARC_STEP).ceil().max(1.0) as usize;
                (0..=steps)
                    .map(|step| {
                        #[allow(clippy::cast_precision_loss)]
                        let (sine, cosine) = (-angle * step as f64 / steps as f64).sin_cos();
                        let direction = (
                            first.0 * cosine - first.1 * sine,
                            first.0 * sine + first.1 * cosine,
                        );
                        (here.0 + direction.0 * depth, here.1 + direction.1 * depth)
                    })
                    .collect()
            }
        }
    }
}

/// The corner at each outline point.
fn outline_corners(outline: &Outline) -> Vec<Corner> {
    outline
        .neighbours
        .iter()
        .zip(&outline.points)
        .map(|(&[before, after], &here)| {
            if before == usize::MAX || after == usize::MAX {
                Corner::Straight
            } else {
                Corner::new(outline.points[before], here, outline.points[after])
            }
        })
        .collect()
}

/// Up to three edges of a triangle, without allocating.
struct Edges {
    items: [usize; 3],
    len: usize,
}

impl Edges {
    /// The edges, in order, for which `keep` holds.
    fn matching(keep: impl Fn(usize) -> bool) -> Self {
        let mut edges = Self {
            items: [0; 3],
            len: 0,
        };
        for edge in (0..3).filter(|&edge| keep(edge)) {
            edges.items[edges.len] = edge;
            edges.len += 1;
        }
        edges
    }

    fn as_slice(&self) -> &[usize] {
        &self.items[..self.len]
    }
}

/// Arachne walls of one region of one layer.
///
/// # Arguments
///
/// * `area` - The region, as sliced.
/// * `settings` - Wall count, flows and the narrowest bead.
///
/// # Returns
///
/// The closed wall loops, outermost first, the open wall lines and the
/// infill area.
pub(crate) fn arachne_walls(area: &[ExPolygon], settings: &WallSettings) -> crate::Walls {
    let layout = Layout::new(settings);
    #[allow(clippy::cast_possible_truncation)]
    let infill_depth = Coord::from_units(layout.infill_depth().round() as i64);
    let mut walls = crate::Walls {
        infill_area: crate::walls::inset(area, infill_depth),
        ..crate::Walls::default()
    };
    let step = settings.outer.width().units() / 2;
    for piece in area {
        let outline = Outline::new(piece, step);
        if outline.points.len() < 3 {
            continue;
        }
        let vertices: Vec<Vertex<f64>> = outline
            .points
            .iter()
            .map(|&(x, y)| Vertex::new(x, y))
            .collect();
        let Ok(cdt) = ConstrainedDelaunayTriangulation::<Vertex<f64>>::try_bulk_load_cdt(
            vertices,
            outline.edges.clone(),
            |_| {},
        ) else {
            // Outlines that cross themselves get classic walls.
            let classic = WallSettings {
                generator: WallGenerator::Classic,
                thin: ThinSettings::default(),
                ..*settings
            };
            let fallback = generate_walls(std::slice::from_ref(piece), &classic);
            walls.loops.extend(fallback.loops);
            continue;
        };
        let (loops, lines) = piece_walls(&cdt, &outline, &layout, settings);
        walls.loops.extend(loops);
        walls.open_walls.extend(lines);
    }
    // Outermost first, as the seams expect; `sort_by_key` keeps the order
    // within each depth.
    walls.loops.sort_by_key(|wall| wall.depth);
    walls
}

/// The wall loops and open wall lines of one triangulated piece.
fn piece_walls(
    cdt: &ConstrainedDelaunayTriangulation<Vertex<f64>>,
    outline: &Outline,
    layout: &Layout,
    settings: &WallSettings,
) -> (Vec<WallLoop>, Vec<WallLine>) {
    let inside = inside_faces(cdt);
    let mut chord_of: Vec<Option<usize>> = vec![None; cdt.num_undirected_edges()];
    let mut builder = Builder {
        outline,
        layout,
        chords: Vec::new(),
        levels: Vec::new(),
        corners: outline_corners(outline),
        scratch: Vec::new(),
    };
    let mut faces = Vec::new();
    for face in cdt.inner_faces() {
        if !inside[face.fix().index()] {
            continue;
        }
        let edges = face.adjacent_edges();
        let corners = edges.map(|edge| edge.from().fix().index());
        let chords = edges.map(|edge| {
            if edge.is_constraint_edge() {
                return None;
            }
            let key = edge.as_undirected().fix().index();
            Some(*chord_of[key].get_or_insert_with(|| {
                let ends = [edge.from().fix().index(), edge.to().fix().index()];
                builder.chords.push(Chord::new(outline, ends));
                builder.chords.len() - 1
            }))
        });
        faces.push(Face { corners, chords });
    }
    let mut neighbours = vec![Vec::new(); builder.chords.len()];
    for face in &faces {
        for (position, &chord) in face.chords.iter().enumerate() {
            let Some(chord) = chord else { continue };
            neighbours[chord].extend(
                face.chords
                    .iter()
                    .enumerate()
                    .filter(|&(other, _)| other != position)
                    .filter_map(|(_, &other)| other),
            );
        }
    }
    fill_chords(&mut builder.chords, &neighbours, outline, layout);
    builder.levels = (0..layout.loops)
        .map(|_| Level::new(builder.chords.len()))
        .collect();
    for face in &faces {
        builder.face(face);
    }
    let mut loops = Vec::new();
    let mut lines = Vec::new();
    for (depth, mut level) in builder.levels.into_iter().enumerate() {
        let flow = if depth == 0 {
            settings.outer
        } else {
            settings.inner
        };
        level.attach_ends();
        level.graph.prune_spurs();
        for nodes in level.graph.chains() {
            let closed = nodes.len() > 3 && nodes.first() == nodes.last();
            let tolerance = layout.outer_width / 200.0;
            let mut points = simplify(&level.line(&nodes), tolerance);
            if closed {
                points.pop();
                // The start, kept by simplifying as an end, may lie on the
                // line between its neighbours round the loop.
                if points.len() > 3
                    && off_line(points[points.len() - 1], points[1], points[0]) <= tolerance
                {
                    points.remove(0);
                }
                orient(&mut points, &nodes, &level.anchors, outline);
                if let Some(wall) = wall_loop(&points, depth, flow) {
                    loops.push(wall);
                }
            } else if let Some(line) = wall_line(&points, depth, layout) {
                lines.push(line);
            }
        }
    }
    (loops, lines)
}

/// A closed bead as a wall loop, if it has room for one.
fn wall_loop(points: &[(Spot, f64)], depth: usize, flow: Flow) -> Option<WallLoop> {
    if points.len() < 3 {
        return None;
    }
    let (path, widths) = to_units(points);
    let path = Polygon::new(path);
    (path.signed_area_mm2().abs() > 0.0).then_some(WallLoop {
        path,
        depth,
        flow,
        widths,
    })
}

/// An open bead as a wall line, if it is longer than it is wide.
fn wall_line(points: &[(Spot, f64)], depth: usize, layout: &Layout) -> Option<WallLine> {
    if points.len() < 2 {
        return None;
    }
    let length: f64 = points
        .windows(2)
        .map(|pair| distance(pair[0].0, pair[1].0))
        .sum();
    let widest = points.iter().map(|&(_, width)| width).fold(0.0, f64::max);
    if length < widest.max(layout.min_width) {
        return None;
    }
    let (points, widths) = to_units(points);
    Some(WallLine {
        line: VariableWidthLine { points, widths },
        depth,
    })
}

/// Points and widths in fixed-point units.
fn to_units(points: &[(Spot, f64)]) -> (Vec<Point2>, Vec<Coord>) {
    #[allow(clippy::cast_possible_truncation)]
    let units = |value: f64| Coord::from_units(value.round() as i64);
    points
        .iter()
        .map(|&((x, y), width)| (Point2::new(units(x), units(y)), units(width)))
        .unzip()
}

/// Turn a closed bead to go counter-clockwise round an outline and
/// clockwise round a hole: a hole's outline lies inside its beads.
fn orient(
    points: &mut [(Spot, f64)],
    nodes: &[usize],
    anchors: &[Option<usize>],
    outline: &Outline,
) {
    let Some(anchor) = nodes.iter().find_map(|&node| anchors[node]) else {
        return;
    };
    let around_hole = contains(points, outline.points[anchor]);
    let area: f64 = points
        .iter()
        .zip(points.iter().cycle().skip(1))
        .map(|(&(a, _), &(b, _))| a.0 * b.1 - a.1 * b.0)
        .sum();
    if (area > 0.0) == around_hole {
        points.reverse();
    }
}

/// Whether `point` lies inside a closed line, by counting crossings.
fn contains(points: &[(Spot, f64)], point: Spot) -> bool {
    let mut inside = false;
    for (&(a, _), &(b, _)) in points.iter().zip(points.iter().cycle().skip(1)) {
        if (a.1 > point.1) != (b.1 > point.1) {
            let x = a.0 + (point.1 - a.1) / (b.1 - a.1) * (b.0 - a.0);
            if point.0 < x {
                inside = !inside;
            }
        }
    }
    inside
}

/// Drop points that lie within `tolerance` of the line between the points
/// kept either side, in position and width. Each point is checked against
/// the line from the last point kept to the one after it, so on curves,
/// where points are kept often, this takes linear time; a run of skipped
/// points is cut short at [`SIMPLIFY_RUN`] so long straight lines do too.
fn simplify(points: &[(Spot, f64)], tolerance: f64) -> Vec<(Spot, f64)> {
    let Some((&first, rest)) = points.split_first() else {
        return Vec::new();
    };
    let mut kept = vec![first];
    let mut skipped: Vec<(Spot, f64)> = Vec::new();
    for (position, &candidate) in rest.iter().enumerate() {
        let Some(&next) = rest.get(position + 1) else {
            kept.push(candidate);
            break;
        };
        let anchor = *kept.last().expect("starts with the first point");
        skipped.push(candidate);
        let straight = skipped.len() < SIMPLIFY_RUN
            && skipped
                .iter()
                .all(|&point| off_line(anchor, next, point) <= tolerance);
        if !straight {
            kept.push(candidate);
            skipped.clear();
        }
    }
    // Runs cut short leave points in line with their neighbours: merge
    // those segments, within half the tolerance so the points skipped on
    // either side stay close.
    let mut merged: Vec<(Spot, f64)> = Vec::with_capacity(kept.len());
    for (index, &point) in kept.iter().enumerate() {
        let inline = match (merged.last(), kept.get(index + 1)) {
            (Some(&before), Some(&after)) => off_line(before, after, point) <= tolerance / 2.0,
            _ => false,
        };
        if !inline {
            merged.push(point);
        }
    }
    merged
}

/// How far `point` strays from the line from `start` to `end`, in position
/// or in width.
fn off_line(start: (Spot, f64), end: (Spot, f64), point: (Spot, f64)) -> f64 {
    let along = sub(end.0, start.0);
    let length = dot(along, along);
    let fraction = if length > 0.0 {
        (dot(sub(point.0, start.0), along) / length).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let near = toward(start.0, end.0, fraction);
    let width = start.1 + (end.1 - start.1) * fraction;
    distance(near, point.0).max((width - point.1).abs())
}

/// Whether a point lies in a counter-clockwise triangle, give or take a
/// unit.
fn inside_triangle(triangle: [Spot; 3], point: Spot) -> bool {
    (0..3).all(|index| {
        let (a, b) = (triangle[index], triangle[(index + 1) % 3]);
        let edge = sub(b, a);
        let length = dot(edge, edge).sqrt();
        length == 0.0 || cross(edge, sub(point, a)) >= -length
    })
}

fn sub(a: Spot, b: Spot) -> Spot {
    (a.0 - b.0, a.1 - b.1)
}

fn dot(a: Spot, b: Spot) -> f64 {
    a.0 * b.0 + a.1 * b.1
}

fn cross(a: Spot, b: Spot) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

fn unit(vector: Spot) -> Option<Spot> {
    let length = dot(vector, vector).sqrt();
    (length > 0.0).then(|| (vector.0 / length, vector.1 / length))
}

#[cfg(test)]
mod tests {
    use layerforge_core::union;

    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn rectangle(width: f64, height: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(0.0, 0.0),
            corner(width, 0.0),
            corner(width, height),
            corner(0.0, height),
        ])])
    }

    fn settings(loops: usize) -> WallSettings {
        WallSettings {
            generator: WallGenerator::Arachne,
            loops,
            outer: Flow::new(mm(0.42), mm(0.2)).expect("valid"),
            inner: Flow::new(mm(0.45), mm(0.2)).expect("valid"),
            thin: ThinSettings {
                min_width: mm(0.1),
                ..ThinSettings::default()
            },
        }
    }

    fn classic(loops: usize) -> WallSettings {
        WallSettings {
            generator: WallGenerator::Classic,
            ..settings(loops)
        }
    }

    fn widths_mm(wall: &WallLoop) -> Vec<f64> {
        wall.widths.iter().map(|width| width.to_mm()).collect()
    }

    #[test]
    fn wide_parts_get_classic_walls() {
        let square = rectangle(10.0, 10.0);

        let walls = arachne_walls(&square, &settings(3));
        let expected = generate_walls(&square, &classic(3));

        assert_eq!(walls.loops.len(), 3);
        assert_eq!(walls.open_walls, []);
        for (wall, classic) in walls.loops.iter().zip(&expected.loops) {
            assert_eq!(wall.depth, classic.depth);
            assert!((wall.path.signed_area_mm2() - classic.path.signed_area_mm2()).abs() < 1e-3);
            assert_eq!(wall.path.points().len(), 4, "{:?}", wall.path);
            let nominal = wall.flow.width().to_mm();
            assert!(
                widths_mm(wall)
                    .iter()
                    .all(|&width| (width - nominal).abs() < 1e-6)
            );
        }
        assert_eq!(walls.infill_area, expected.infill_area);
    }

    #[test]
    fn loops_run_clockwise_round_holes() {
        let ring = layerforge_core::difference(&rectangle(10.0, 10.0), &{
            let corner = |x, y| Point2::from_mm(x, y).expect("in range");
            union(&[Polygon::new(vec![
                corner(3.0, 3.0),
                corner(7.0, 3.0),
                corner(7.0, 7.0),
                corner(3.0, 7.0),
            ])])
        });

        let walls = arachne_walls(&ring, &settings(2));

        let areas: Vec<f64> = walls
            .loops
            .iter()
            .map(|wall| wall.path.signed_area_mm2())
            .collect();
        assert_eq!(areas.len(), 4, "{areas:?}");
        assert_eq!(areas.iter().filter(|&&area| area > 0.0).count(), 2);
        // Round the hole: 4 mm, half the outer width further out along
        // each side and round each corner.
        let expected = 16.0 + 16.0 * 0.21 + std::f64::consts::PI * 0.21 * 0.21;
        assert!(
            areas.iter().any(|&area| (area + expected).abs() < 0.02),
            "{areas:?}"
        );
    }

    #[test]
    fn a_narrow_strip_gets_beads_that_fill_it() {
        // Two beads fit a 0.6 mm strip best: 0.316 mm each, overlapping
        // as walls do, the outer edges on the outline.
        let walls = arachne_walls(&rectangle(10.0, 0.6), &settings(3));

        assert_eq!(walls.loops.len(), 1);
        assert_eq!(walls.open_walls, []);
        assert_eq!(walls.infill_area, []);
        let wall = &walls.loops[0];
        let width = widths_mm(wall)[0];
        assert!(
            widths_mm(wall)
                .iter()
                .all(|&each| (each - width).abs() < 1e-6)
        );
        assert!((width - 0.316).abs() < 1e-3, "{width}");
        for point in wall.path.points() {
            let y = point.y.to_mm();
            assert!((y - width / 2.0).abs() < 1e-5 || (y - (0.6 - width / 2.0)).abs() < 1e-5);
        }
    }

    #[test]
    fn an_odd_bead_count_adds_a_middle_line() {
        let walls = arachne_walls(&rectangle(10.0, 1.0), &settings(3));

        assert_eq!(walls.loops.len(), 1);
        assert_eq!(walls.open_walls.len(), 1);
        let middle = &walls.open_walls[0];
        assert_eq!(middle.depth, 1);
        assert!(
            middle
                .line
                .points
                .iter()
                .all(|point| (point.y.to_mm() - 0.5).abs() < 1e-5)
        );
        assert!(middle.line.length_mm() > 9.0, "{}", middle.line.length_mm());
    }

    #[test]
    fn a_thin_fin_gets_one_line_joined_to_the_outer_wall() {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        let shape = union(&[
            rectangle(10.0, 10.0)[0].contour.clone(),
            Polygon::new(vec![
                corner(4.85, 9.0),
                corner(5.15, 9.0),
                corner(5.15, 15.0),
                corner(4.85, 15.0),
            ]),
        ]);

        let walls = arachne_walls(&shape, &settings(2));

        assert_eq!(walls.open_walls.len(), 1);
        let mut fin = walls.open_walls[0].clone();
        assert_eq!(fin.depth, 0);
        // Joint last.
        if fin.line.points[0].y < fin.line.points[1].y {
            fin.line.points.reverse();
            fin.line.widths.reverse();
        }
        // As wide as the fin, except where it joins the outer wall.
        let (joint, rest) = fin.line.widths.split_last().expect("the line has points");
        assert!(rest.iter().all(|width| (width.to_mm() - 0.3).abs() < 0.02));
        assert_eq!(*joint, mm(0.42));
        // From the outer wall to near the tip.
        assert!(
            (fin.line.length_mm() - 5.0).abs() < 0.3,
            "{}",
            fin.line.length_mm()
        );
        let joint = fin.line.points.last().expect("the line has points");
        assert!(walls.loops[0].path.points().contains(joint), "{joint:?}");
    }

    #[test]
    fn parts_thinner_than_the_narrowest_bead_get_nothing() {
        let walls = arachne_walls(&rectangle(10.0, 0.05), &settings(2));

        assert_eq!(walls.loops, []);
        assert_eq!(walls.open_walls, []);
    }

    #[test]
    fn bead_counts_follow_thickness() {
        let layout = Layout::new(&settings(2));
        let mm = |value: f64| value * 1e6;

        assert_eq!(layout.beading(mm(0.05)).0, 0);
        assert_eq!(layout.beading(mm(0.42)), (1, 1.0));
        assert_eq!(layout.beading(mm(5.0)), (4, 1.0));
        let counts: Vec<usize> = (1..40)
            .map(|step| layout.beading(mm(0.05 * f64::from(step))).0)
            .collect();
        assert!(
            counts.windows(2).all(|pair| pair[0] <= pair[1]),
            "{counts:?}"
        );
    }
}
