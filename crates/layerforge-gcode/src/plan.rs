//! Planning one layer: everything printed on it, in printing order.
//!
//! The skirt and brims come first, as they are given; then the supports,
//! ordered for short travel; then each island of the objects in turn. An
//! island is the area inside one outer wall: its walls go in wall order,
//! nearest first at each depth, then its gap fill, then its infill.
//!
//! Infill and support lines are laid out in rows. Consecutive lines that
//! start close to where the line before started or ended form a run,
//! printed together; runs are ordered for short travel and may be printed
//! backwards, last line first, which keeps monotonic lines monotonic.

use layerforge_core::{Coord, Point2, Polygon};
use layerforge_path::{ExtrusionPath, InfillRole, VariableWidthLine, Walls};

use crate::order::{Piece, Visit, order_pieces};
use crate::overhang::{Bands, OverhangBand, split_overhangs};
use crate::scarf::{ScarfSettings, scarf};

/// Farthest, in coordinate units (2 mm), a line may start from the start
/// or end of the line before it and still continue its run.
const RUN_LINK: f64 = 2e6;

/// What a line prints, for its speed and the G-code's feature comments.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Feature {
    /// The outermost wall, the one that shows.
    OuterWall,
    /// Every wall inside the outer one.
    InnerWall,
    /// Lines filling the gaps between walls.
    GapFill,
    /// Sparse infill inside the part.
    Sparse,
    /// Solid infill inside the top and bottom shells.
    InternalSolid,
    /// The underside of the part.
    Bottom,
    /// The exposed top of the part.
    Top,
    /// Solid infill over air or sparse infill.
    Bridge,
    /// Smoothing passes over a top surface.
    Ironing,
    /// The body of a support.
    Support,
    /// The dense layers of a support next to the part.
    SupportInterface,
    /// Loops round an object's first layer.
    Brim,
    /// Loops round everything on the plate.
    Skirt,
    /// The tower filament is purged on after a change.
    PrimeTower,
}

impl Feature {
    /// Every feature, in the order a layer usually prints them.
    pub const ALL: [Self; 14] = [
        Self::Skirt,
        Self::Brim,
        Self::PrimeTower,
        Self::Support,
        Self::SupportInterface,
        Self::OuterWall,
        Self::InnerWall,
        Self::GapFill,
        Self::Sparse,
        Self::InternalSolid,
        Self::Bottom,
        Self::Top,
        Self::Bridge,
        Self::Ironing,
    ];

    /// The name G-code viewers know the feature by, as slicers write it
    /// after `;TYPE:`.
    ///
    /// # Returns
    ///
    /// The feature's name.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::OuterWall => "Outer wall",
            Self::InnerWall => "Inner wall",
            Self::GapFill => "Gap infill",
            Self::Sparse => "Sparse infill",
            Self::InternalSolid => "Internal solid infill",
            Self::Bottom => "Bottom surface",
            Self::Top => "Top surface",
            Self::Bridge => "Bridge",
            Self::Ironing => "Ironing",
            Self::Support => "Support",
            Self::SupportInterface => "Support interface",
            Self::Brim => "Brim",
            Self::Skirt => "Skirt",
            Self::PrimeTower => "Prime tower",
        }
    }

    /// The feature of an infill line.
    fn of(role: InfillRole) -> Self {
        match role {
            InfillRole::Sparse => Self::Sparse,
            InfillRole::InternalSolid => Self::InternalSolid,
            InfillRole::Bottom => Self::Bottom,
            InfillRole::Bridge => Self::Bridge,
            InfillRole::Top => Self::Top,
            InfillRole::Ironing => Self::Ironing,
            InfillRole::Support => Self::Support,
            InfillRole::SupportInterface => Self::SupportInterface,
            InfillRole::Brim => Self::Brim,
            InfillRole::Skirt => Self::Skirt,
        }
    }

    /// The feature of a wall `depth` walls in.
    fn wall(depth: usize) -> Self {
        if depth == 0 {
            Self::OuterWall
        } else {
            Self::InnerWall
        }
    }
}

/// One line printed without stopping, closed loops ending where they
/// start.
#[derive(Debug, Clone, PartialEq)]
pub struct Extrusion {
    /// The points the nozzle passes through, in order; at least two.
    pub points: Vec<Point2>,
    /// The bead's width where `widths` is empty.
    pub width: Coord,
    /// The bead's width at each point, changing evenly between them, or
    /// empty for `width` throughout.
    pub widths: Vec<Coord>,
    /// The bead's height where `heights` is empty: the layer's.
    pub height: Coord,
    /// The bead's height at each point, changing evenly between them, or
    /// empty for `height` throughout; set by scarf seams.
    pub heights: Vec<Coord>,
    /// How far below the layer's top the nozzle is at each point, or empty
    /// for at the top throughout; set by scarf seams.
    pub lowered: Vec<Coord>,
    /// What it prints.
    pub feature: Feature,
    /// Fraction of the bead's full amount of plastic laid: 1 except for
    /// ironing.
    pub flow_ratio: f64,
    /// For a wall over area the layer below does not hold up, the least
    /// share of its width hanging out (see [`OverhangBand`]): it may get
    /// the overhang fan and an overhang speed. `None` when held up.
    pub overhang: Option<f64>,
    /// The filament it prints with, from 0.
    pub filament: usize,
    /// Whether it may print with the plastic purged after a filament
    /// change, in whatever filament was loaded (see [`FlushInto`]).
    pub flushable: bool,
}

impl Extrusion {
    /// Where printing it starts.
    ///
    /// # Returns
    ///
    /// The first point, or the origin for an empty extrusion.
    #[must_use]
    pub fn start(&self) -> Point2 {
        self.points.first().copied().unwrap_or_default()
    }

    /// Where printing it ends.
    ///
    /// # Returns
    ///
    /// The last point, or the origin for an empty extrusion.
    #[must_use]
    pub fn end(&self) -> Point2 {
        self.points.last().copied().unwrap_or_default()
    }

    /// The bead's width at point `index`.
    pub(crate) fn width_at(&self, index: usize) -> Coord {
        self.widths.get(index).copied().unwrap_or(self.width)
    }

    /// The bead's height at point `index`.
    pub(crate) fn height_at(&self, index: usize) -> Coord {
        self.heights.get(index).copied().unwrap_or(self.height)
    }

    /// How far below the layer's top the nozzle is at point `index`.
    pub(crate) fn lowered_at(&self, index: usize) -> Coord {
        self.lowered.get(index).copied().unwrap_or_default()
    }

    /// The same line printed from its end to its start.
    fn reversed(mut self) -> Self {
        self.points.reverse();
        self.widths.reverse();
        self.heights.reverse();
        self.lowered.reverse();
        self
    }

    /// An infill line.
    fn from_path(path: &ExtrusionPath) -> Self {
        Self {
            points: path.points.clone(),
            width: path.flow.width(),
            widths: Vec::new(),
            height: path.flow.height(),
            heights: Vec::new(),
            lowered: Vec::new(),
            feature: Feature::of(path.role),
            flow_ratio: path.flow_ratio,
            overhang: None,
            filament: 0,
            flushable: false,
        }
    }

    /// An open line whose width follows the part's.
    fn from_line(line: &VariableWidthLine, height: Coord, feature: Feature) -> Self {
        Self {
            points: line.points.clone(),
            width: line.widths.first().copied().unwrap_or_default(),
            widths: line.widths.clone(),
            height,
            heights: Vec::new(),
            lowered: Vec::new(),
            feature,
            flow_ratio: 1.0,
            overhang: None,
            filament: 0,
            flushable: false,
        }
    }
}

/// Which walls of an island print first.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum WallOrder {
    /// Inner walls, then the outer wall: the outer wall leans on the
    /// inner ones, which keeps it neat.
    #[default]
    InnerFirst,
    /// The outer wall, then the inner walls: the outer wall's size is the
    /// most accurate.
    OuterFirst,
    /// The walls from the third inwards, then the outer wall, then the
    /// wall next to it: the outer wall is as accurate as printed first,
    /// yet the inner walls still have something to lean on.
    InnerOuterInner,
}

/// One object's part of a layer.
#[derive(Debug, Clone, Copy)]
pub struct ObjectLayer<'a> {
    /// Its walls.
    pub walls: &'a Walls,
    /// Its infill lines, in the order they were laid out.
    pub infill: &'a [ExtrusionPath],
    /// Its support lines.
    pub support: &'a [ExtrusionPath],
    /// The layer's height, for walls whose lines do not carry it.
    pub height: Coord,
    /// Which walls print first.
    pub wall_order: WallOrder,
    /// Scarf seams on wall loops, if any.
    pub scarf: Option<ScarfSettings>,
    /// Where walls hang out past the layer below, by how much, smallest
    /// share first: walls are split where they cross from one band to
    /// another. Empty for none.
    pub overhangs: &'a [OverhangBand],
    /// The filament its walls and infill print with, from 0; its support
    /// prints with whichever is loaded.
    pub filament: usize,
    /// Which of its lines may take the plastic purged after a change.
    pub flush_into: FlushInto,
}

/// Which of an object's lines may print with the plastic purged after a
/// filament change, in place of purging it on the prime tower.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FlushInto {
    /// Its sparse infill, which does not show.
    pub infill: bool,
    /// All of it: an object printed to take purges.
    pub objects: bool,
    /// The body of its support (not the interface next to the part).
    pub support: bool,
}

impl FlushInto {
    /// Whether a line of `feature` may take purges.
    ///
    /// # Arguments
    ///
    /// * `feature` - What the line prints.
    ///
    /// # Returns
    ///
    /// True for sparse infill when flushing into infill, for support
    /// when flushing into support, and for every line of the object
    /// when flushing into objects.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_gcode::{Feature, FlushInto};
    ///
    /// let infill = FlushInto { infill: true, ..FlushInto::default() };
    ///
    /// assert!(infill.takes(Feature::Sparse));
    /// assert!(!infill.takes(Feature::OuterWall));
    /// assert!(!infill.takes(Feature::Support));
    /// ```
    #[must_use]
    pub fn takes(self, feature: Feature) -> bool {
        match feature {
            Feature::Support => self.support,
            Feature::SupportInterface | Feature::Brim | Feature::Skirt | Feature::PrimeTower => {
                false
            }
            Feature::Sparse => self.infill || self.objects,
            Feature::OuterWall
            | Feature::InnerWall
            | Feature::GapFill
            | Feature::InternalSolid
            | Feature::Bottom
            | Feature::Top
            | Feature::Bridge
            | Feature::Ironing => self.objects,
        }
    }
}

/// Everything printed on one layer.
#[derive(Debug, Clone, Default)]
pub struct LayerContent<'a> {
    /// The skirt and brims, printed first and as given.
    pub adhesion: Vec<&'a [ExtrusionPath]>,
    /// Each object's part of the layer.
    pub objects: Vec<ObjectLayer<'a>>,
}

impl LayerContent<'_> {
    /// Every object's outer wall lines: counter-clockwise round the part,
    /// clockwise round holes.
    ///
    /// # Returns
    ///
    /// The lines, for [`crate::PlannedLayer::outer_walls`].
    #[must_use]
    pub fn outer_walls(&self) -> Vec<Polygon> {
        self.objects
            .iter()
            .flat_map(|object| &object.walls.loops)
            .filter(|wall| wall.depth == 0)
            .map(|wall| wall.path.clone())
            .collect()
    }

    /// The outlines of every object's area inside its innermost walls:
    /// contours counter-clockwise, holes clockwise.
    ///
    /// # Returns
    ///
    /// The outlines, for [`crate::PlannedLayer::infill_areas`].
    #[must_use]
    pub fn infill_areas(&self) -> Vec<Polygon> {
        self.objects
            .iter()
            .flat_map(|object| &object.walls.infill_area)
            .flat_map(|area| std::iter::once(&area.contour).chain(&area.holes))
            .cloned()
            .collect()
    }
}

/// The area inside one outer wall and what prints there.
#[derive(Debug, Default)]
struct Island {
    /// The outer wall's line, for finding what lies inside.
    contour: Polygon,
    /// Its bounds: lowest and highest X, then Y, in units.
    bounds: [i64; 4],
    /// Each wall: its depth, and whether it may be printed backwards.
    walls: Vec<(usize, bool, Extrusion)>,
    gap_fill: Vec<Extrusion>,
    infill: Vec<Extrusion>,
}

impl Island {
    /// Whether `point` lies inside the island's outer wall.
    fn holds(&self, point: Point2) -> bool {
        let [low_x, high_x, low_y, high_y] = self.bounds;
        (low_x..=high_x).contains(&point.x.units())
            && (low_y..=high_y).contains(&point.y.units())
            && self.contour.contains(point)
    }
}

/// Put everything printed on a layer in printing order.
///
/// The skirt, brims, raft and support print first with the filament
/// already loaded, then the objects filament by filament: the loaded one
/// first, then the others in order, so each filament is loaded at most
/// once a layer.
///
/// # Arguments
///
/// * `content` - What the layer prints.
/// * `from` - Where the nozzle is before the layer starts.
/// * `filament` - The filament loaded before the layer starts, from 0.
///
/// # Returns
///
/// The layer's extrusions in printing order, each naming its filament.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2};
/// use layerforge_gcode::{LayerContent, plan_layer};
/// use layerforge_path::{ExtrusionPath, Flow, InfillRole};
///
/// let at = |x| Point2::from_mm(x, 0.0).expect("in range");
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let skirt = [ExtrusionPath {
///     points: vec![at(0.0), at(10.0)],
///     flow: Flow::new(mm(0.4), mm(0.2))?,
///     role: InfillRole::Skirt,
///     flow_ratio: 1.0,
/// }];
/// let content = LayerContent { adhesion: vec![&skirt], objects: Vec::new() };
///
/// let plan = plan_layer(&content, at(0.0), 1);
///
/// assert_eq!(plan.len(), 1);
/// assert_eq!(plan[0].filament, 1);
/// # Ok::<(), layerforge_path::PathError>(())
/// ```
#[must_use]
pub fn plan_layer(content: &LayerContent, from: Point2, filament: usize) -> Vec<Extrusion> {
    let mut plan: Vec<Extrusion> = content
        .adhesion
        .iter()
        .flat_map(|paths| paths.iter())
        .filter(|path| path.points.len() > 1)
        .map(Extrusion::from_path)
        .collect();
    let mut at = plan.last().map_or(from, Extrusion::end);
    let support: Vec<Extrusion> = content
        .objects
        .iter()
        .flat_map(|object| {
            object
                .support
                .iter()
                .map(move |path| (object.flush_into, path))
        })
        .filter(|(_, path)| path.points.len() > 1)
        .map(|(flush_into, path)| {
            let mut line = Extrusion::from_path(path);
            line.flushable = flush_into.takes(line.feature);
            line
        })
        .collect();
    at = append_ordered(&mut plan, runs(support), at, |_| true);
    for line in &mut plan {
        line.filament = filament;
    }
    let mut filaments: Vec<usize> = content
        .objects
        .iter()
        .map(|object| object.filament)
        .collect();
    filaments.sort_unstable();
    filaments.dedup();
    // The loaded filament moves to the front; the rest stay in order.
    if let Some(loaded) = filaments.iter().position(|&known| known == filament) {
        filaments[..=loaded].rotate_right(1);
    }
    let objects = filaments.iter().flat_map(|&filament| {
        content
            .objects
            .iter()
            .filter(move |object| object.filament == filament)
    });
    for object in objects {
        let first = plan.len();
        let bands = Bands::new(object.overhangs);
        let (islands, loose) = islands(object, &bands);
        let pieces: Vec<Piece> = islands
            .iter()
            .map(|island| {
                let entry = island.contour.points().first().copied().unwrap_or_default();
                Piece {
                    start: entry,
                    end: entry,
                    reversible: false,
                }
            })
            .collect();
        let mut islands: Vec<Option<Island>> = islands.into_iter().map(Some).collect();
        for visit in order_pieces(&pieces, at) {
            if let Some(island) = islands[visit.index].take() {
                at = print_island(&mut plan, island, object.wall_order, at);
            }
        }
        at = print_island(&mut plan, loose, object.wall_order, at);
        if !bands.is_empty() {
            // `split_off` moves the object's lines out of `plan`, to be put
            // back split.
            let lines = plan.split_off(first);
            plan.extend(
                lines
                    .into_iter()
                    .flat_map(|line| split_overhangs(line, &bands)),
            );
        }
        for line in &mut plan[first..] {
            line.filament = object.filament;
            line.flushable = object.flush_into.takes(line.feature);
        }
    }
    plan
}

/// Sort an object's lines into the islands they lie in; those in none go
/// in a last, loose one.
fn islands(object: &ObjectLayer, bands: &Bands) -> (Vec<Island>, Island) {
    let mut islands: Vec<Island> = object
        .walls
        .loops
        .iter()
        .filter(|wall| wall.depth == 0 && wall.path.signed_area_mm2() > 0.0)
        .map(|wall| {
            let points = wall.path.points();
            let bounds = points.iter().fold(
                [i64::MAX, i64::MIN, i64::MAX, i64::MIN],
                |[low_x, high_x, low_y, high_y], point| {
                    let (x, y) = (point.x.units(), point.y.units());
                    [low_x.min(x), high_x.max(x), low_y.min(y), high_y.max(y)]
                },
            );
            Island {
                contour: wall.path.clone(),
                bounds,
                ..Island::default()
            }
        })
        .collect();
    // Smallest first, so a line in an island inside another's hole goes
    // to the inner one.
    islands.sort_by(|a, b| {
        a.contour
            .signed_area_mm2()
            .total_cmp(&b.contour.signed_area_mm2())
    });
    let mut loose = Island::default();
    for wall in &object.walls.loops {
        let mut points = wall.path.points().to_vec();
        let Some(&first) = points.first() else {
            continue;
        };
        points.push(first);
        let mut widths = wall.widths.clone();
        if let Some(&width) = widths.first() {
            widths.push(width);
        }
        let extrusion = Extrusion {
            points,
            width: wall.flow.width(),
            widths,
            height: wall.flow.height(),
            heights: Vec::new(),
            lowered: Vec::new(),
            feature: Feature::wall(wall.depth),
            flow_ratio: 1.0,
            overhang: None,
            filament: 0,
            flushable: false,
        };
        let hole = wall.path.signed_area_mm2() < 0.0;
        // A seam hanging out too far gets no scarf: its ramp would print
        // over air.
        let seam_hangs = |settings: &ScarfSettings| {
            settings.max_overhang.is_some_and(|max| {
                bands
                    .share_at(first)
                    .is_some_and(|share| share >= max - 1e-9)
            })
        };
        let extrusion = object
            .scarf
            .filter(|settings| settings.applies(wall.depth, hole) && !seam_hangs(settings))
            .and_then(|settings| scarf(&extrusion, &settings))
            .unwrap_or(extrusion);
        home(&mut islands, &mut loose, first)
            .walls
            .push((wall.depth, false, extrusion));
    }
    for wall in &object.walls.open_walls {
        if let Some(&first) = wall.line.points.first() {
            let extrusion =
                Extrusion::from_line(&wall.line, object.height, Feature::wall(wall.depth));
            home(&mut islands, &mut loose, first)
                .walls
                .push((wall.depth, true, extrusion));
        }
    }
    for line in &object.walls.gap_fill {
        if let Some(&first) = line.points.first() {
            let extrusion = Extrusion::from_line(line, object.height, Feature::GapFill);
            home(&mut islands, &mut loose, first)
                .gap_fill
                .push(extrusion);
        }
    }
    for path in object.infill.iter().filter(|path| path.points.len() > 1) {
        home(&mut islands, &mut loose, path.points[0])
            .infill
            .push(Extrusion::from_path(path));
    }
    (islands, loose)
}

/// The island `point` lies in, else the loose one.
fn home<'a>(islands: &'a mut [Island], loose: &'a mut Island, point: Point2) -> &'a mut Island {
    match islands.iter().position(|island| island.holds(point)) {
        Some(index) => &mut islands[index],
        None => loose,
    }
}

/// Add an island's lines to the plan, starting from `at`.
///
/// # Returns
///
/// Where the nozzle ends.
fn print_island(
    plan: &mut Vec<Extrusion>,
    mut island: Island,
    wall_order: WallOrder,
    mut at: Point2,
) -> Point2 {
    // Stable sort: walls of one depth keep their order until ordered
    // below.
    island
        .walls
        .sort_by_key(|&(depth, _, _)| match (wall_order, depth) {
            (WallOrder::InnerFirst, _) => usize::MAX - depth,
            (WallOrder::OuterFirst, _) => depth,
            // Deepest first down to the third wall, then the outer, then the
            // second.
            (WallOrder::InnerOuterInner, 0) => usize::MAX - 1,
            (WallOrder::InnerOuterInner, 1) => usize::MAX,
            (WallOrder::InnerOuterInner, _) => usize::MAX - 1 - depth,
        });
    let mut walls = island.walls.into_iter().peekable();
    while let Some((depth, reversible, first)) = walls.next() {
        let mut level = vec![(reversible, first)];
        while let Some((_, reversible, wall)) = walls.next_if(|(next, _, _)| *next == depth) {
            level.push((reversible, wall));
        }
        let open: Vec<bool> = level.iter().map(|(reversible, _)| *reversible).collect();
        let walls = level.into_iter().map(|(_, wall)| vec![wall]).collect();
        at = append_ordered(plan, walls, at, |index| open[index]);
    }
    let gap_fill = island.gap_fill.into_iter().map(|line| vec![line]).collect();
    at = append_ordered(plan, gap_fill, at, |_| true);
    // Each feature's lines together, features in the order they were
    // laid out: ironing, say, stays after the top surface it smooths.
    let mut features: Vec<(Feature, Vec<Extrusion>)> = Vec::new();
    for line in island.infill {
        match features
            .iter_mut()
            .find(|(feature, _)| *feature == line.feature)
        {
            Some((_, lines)) => lines.push(line),
            None => features.push((line.feature, vec![line])),
        }
    }
    for (_, lines) in features {
        at = append_ordered(plan, runs(lines), at, |_| true);
    }
    at
}

/// Split lines, in the order they were laid out, into runs: a line joins
/// the run before it when it starts near where that run's last line
/// started or ended.
fn runs(lines: Vec<Extrusion>) -> Vec<Vec<Extrusion>> {
    let near = |a: Point2, b: Point2| {
        #[allow(clippy::cast_precision_loss)]
        let (dx, dy) = (
            (a.x.units() - b.x.units()) as f64,
            (a.y.units() - b.y.units()) as f64,
        );
        dx.hypot(dy) <= RUN_LINK
    };
    let mut runs: Vec<Vec<Extrusion>> = Vec::new();
    for line in lines {
        match runs.last_mut() {
            Some(run)
                if run.last().is_some_and(|previous| {
                    near(previous.start(), line.start()) || near(previous.end(), line.start())
                }) =>
            {
                run.push(line);
            }
            _ => runs.push(vec![line]),
        }
    }
    runs
}

/// Add runs of lines to the plan in an order that keeps the travel
/// between them short, from `at`. `reversible` tells which runs may be
/// printed backwards: last line first, each line from its end.
///
/// # Returns
///
/// Where the nozzle ends.
fn append_ordered(
    plan: &mut Vec<Extrusion>,
    runs: Vec<Vec<Extrusion>>,
    at: Point2,
    reversible: impl Fn(usize) -> bool,
) -> Point2 {
    let pieces: Vec<Piece> = runs
        .iter()
        .enumerate()
        .map(|(index, run)| Piece {
            start: run.first().map_or(at, Extrusion::start),
            end: run.last().map_or(at, Extrusion::end),
            reversible: reversible(index),
        })
        .collect();
    let mut runs: Vec<Option<Vec<Extrusion>>> = runs.into_iter().map(Some).collect();
    let mut end = at;
    for Visit { index, reversed } in order_pieces(&pieces, at) {
        if let Some(run) = runs[index].take() {
            if reversed {
                plan.extend(run.into_iter().rev().map(Extrusion::reversed));
            } else {
                plan.extend(run);
            }
            end = plan.last().map_or(end, Extrusion::end);
        }
    }
    end
}

#[cfg(test)]
mod tests {
    use layerforge_path::{Flow, WallLoop};

    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn at(x: f64, y: f64) -> Point2 {
        Point2::from_mm(x, y).expect("in range")
    }

    fn flow() -> Flow {
        Flow::new(mm(0.4), mm(0.2)).expect("valid")
    }

    /// A square wall loop, anticlockwise, `inset` in from a 10 mm square
    /// at `x0`.
    fn wall(x0: f64, inset: f64, depth: usize) -> WallLoop {
        let (low, high) = (inset, 10.0 - inset);
        WallLoop {
            path: Polygon::new(vec![
                at(x0 + low, low),
                at(x0 + high, low),
                at(x0 + high, high),
                at(x0 + low, high),
            ]),
            depth,
            flow: flow(),
            widths: Vec::new(),
        }
    }

    fn line(x0: f64, y: f64, role: InfillRole) -> ExtrusionPath {
        ExtrusionPath {
            points: vec![at(x0 + 2.0, y), at(x0 + 8.0, y)],
            flow: flow(),
            role,
            flow_ratio: 1.0,
        }
    }

    /// Two squares 10 mm apart, each with two walls and two infill lines.
    fn two_squares() -> (Walls, Vec<ExtrusionPath>) {
        let walls = Walls {
            loops: vec![
                wall(20.0, 0.2, 0),
                wall(20.0, 0.6, 1),
                wall(0.0, 0.2, 0),
                wall(0.0, 0.6, 1),
            ],
            ..Walls::default()
        };
        let infill = vec![
            line(0.0, 3.0, InfillRole::Top),
            line(20.0, 3.0, InfillRole::Top),
            line(0.0, 5.0, InfillRole::Top),
            line(20.0, 5.0, InfillRole::Top),
        ];
        (walls, infill)
    }

    fn content<'a>(
        walls: &'a Walls,
        infill: &'a [ExtrusionPath],
        wall_order: WallOrder,
    ) -> LayerContent<'a> {
        LayerContent {
            adhesion: Vec::new(),
            objects: vec![ObjectLayer {
                walls,
                infill,
                support: &[],
                height: mm(0.2),
                wall_order,
                scarf: None,
                overhangs: &[],
                filament: 0,
                flush_into: FlushInto::default(),
            }],
        }
    }

    #[test]
    fn islands_print_one_after_the_other_walls_then_infill() {
        let (walls, infill) = two_squares();

        let plan = plan_layer(
            &content(&walls, &infill, WallOrder::InnerFirst),
            at(0.0, 0.0),
            0,
        );

        let features: Vec<Feature> = plan.iter().map(|line| line.feature).collect();
        let island = [
            Feature::InnerWall,
            Feature::OuterWall,
            Feature::Top,
            Feature::Top,
        ];
        assert_eq!(features, [island, island].concat());
        // The nearer square first, its infill in the order laid out.
        assert!(plan[0].start().x < at(10.0, 0.0).x);
        assert_eq!(plan[2].start().y, at(0.0, 3.0).y);
        assert_eq!(plan[3].start().y, at(0.0, 5.0).y);
        // Loops come back to their seam.
        assert_eq!(plan[0].start(), plan[0].end());
    }

    #[test]
    fn outer_first_puts_the_outer_wall_first() {
        let (walls, infill) = two_squares();

        let plan = plan_layer(
            &content(&walls, &infill, WallOrder::OuterFirst),
            at(0.0, 0.0),
            0,
        );

        assert_eq!(plan[0].feature, Feature::OuterWall);
        assert_eq!(plan[1].feature, Feature::InnerWall);
    }

    #[test]
    fn inner_outer_inner_prints_the_outer_wall_between() {
        let walls = Walls {
            loops: (0..4_u8)
                .map(|depth| wall(0.0, 0.2 + 0.4 * f64::from(depth), usize::from(depth)))
                .collect(),
            ..Walls::default()
        };

        let plan = plan_layer(
            &content(&walls, &[], WallOrder::InnerOuterInner),
            at(0.0, 0.0),
            0,
        );

        // Each loop's inset tells its depth.
        let insets: Vec<f64> = plan
            .iter()
            .map(|line| {
                let left = line.points.iter().map(|point| point.x).min();
                (left.expect("has points").to_mm() * 10.0).round() / 10.0
            })
            .collect();
        assert_eq!(insets, [1.4, 1.0, 0.2, 0.6]);
    }

    #[test]
    fn walls_over_unsupported_area_are_split_off() {
        let (walls, infill) = two_squares();
        // Everything right of x = 25 mm hangs over air.
        let bands = [OverhangBand {
            share: 0.25,
            area: layerforge_core::union(&[Polygon::new(vec![
                at(25.0, -5.0),
                at(40.0, -5.0),
                at(40.0, 15.0),
                at(25.0, 15.0),
            ])]),
        }];
        let mut content = content(&walls, &infill, WallOrder::InnerFirst);
        content.objects[0].overhangs = &bands;

        let plan = plan_layer(&content, at(0.0, 0.0), 0);

        // The left square is held up; each wall of the right one is split.
        let overhangs = plan.iter().filter(|line| line.overhang.is_some()).count();
        assert!(overhangs >= 2, "{overhangs}");
        assert!(
            plan.iter()
                .filter(|line| line.overhang == Some(0.25))
                .all(|line| { line.points.iter().all(|point| point.x.to_mm() >= 24.99) })
        );
        assert!(
            plan.iter()
                .all(|line| line.feature != Feature::Top || line.overhang.is_none())
        );
        // Pieces of one wall follow on without a gap.
        assert!(
            plan.windows(2).any(
                |pair| pair[0].end() == pair[1].start() && pair[0].overhang != pair[1].overhang
            )
        );
    }

    #[test]
    fn seams_hanging_out_too_far_get_no_scarf() {
        let (walls, _) = two_squares();
        // The right square hangs out by 40% of its walls' width all round.
        let bands = [OverhangBand {
            share: 0.4,
            area: layerforge_core::union(&[Polygon::new(vec![
                at(15.0, -5.0),
                at(40.0, -5.0),
                at(40.0, 15.0),
                at(15.0, 15.0),
            ])]),
        }];
        let mut content = content(&walls, &[], WallOrder::InnerFirst);
        content.objects[0].overhangs = &bands;
        content.objects[0].scarf = Some(ScarfSettings {
            max_overhang: Some(0.4),
            ..ScarfSettings::default()
        });

        let plan = plan_layer(&content, at(0.0, 0.0), 0);

        let outer: Vec<&Extrusion> = plan
            .iter()
            .filter(|line| line.feature == Feature::OuterWall)
            .collect();
        let left = outer.iter().find(|line| line.start().x.to_mm() < 15.0);
        let right = outer.iter().find(|line| line.start().x.to_mm() > 15.0);
        assert!(left.is_some_and(|line| !line.heights.is_empty()));
        assert!(right.is_some_and(|line| line.heights.is_empty()));
    }

    #[test]
    fn adhesion_then_support_come_before_the_part() {
        let (walls, infill) = two_squares();
        let skirt = [line(-20.0, 0.0, InfillRole::Skirt)];
        let support = [line(40.0, 0.0, InfillRole::Support)];
        let mut content = content(&walls, &infill, WallOrder::InnerFirst);
        content.adhesion.push(&skirt);
        content.objects[0].support = &support;

        let plan = plan_layer(&content, at(0.0, 0.0), 0);

        assert_eq!(plan[0].feature, Feature::Skirt);
        assert_eq!(plan[1].feature, Feature::Support);
        assert_eq!(plan.len(), 10);
    }

    #[test]
    fn rows_print_as_runs_that_may_go_backwards() {
        // Two patches of monotonic rows, the far one laid out first.
        let row = |x0: f64, y: f64| ExtrusionPath {
            points: vec![at(x0, y), at(x0 + 5.0, y)],
            flow: flow(),
            role: InfillRole::Top,
            flow_ratio: 1.0,
        };
        let infill = [row(30.0, 0.0), row(30.0, 0.5), row(0.0, 0.0), row(0.0, 0.5)];
        let walls = Walls::default();

        let plan = plan_layer(
            &content(&walls, &infill, WallOrder::InnerFirst),
            at(0.0, 1.0),
            0,
        );

        // The near patch first, each patch's rows together and all
        // running the same way, one after the next.
        let starts: Vec<Point2> = plan.iter().map(Extrusion::start).collect();
        assert!(starts[0].x < at(10.0, 0.0).x);
        for patch in starts.chunks(2) {
            assert_eq!(patch[0].x, patch[1].x);
            assert_ne!(patch[0].y, patch[1].y);
        }
    }

    #[test]
    fn lines_outside_every_island_still_print() {
        let walls = Walls::default();
        let infill = [line(0.0, 0.0, InfillRole::Sparse)];

        let plan = plan_layer(
            &content(&walls, &infill, WallOrder::InnerFirst),
            at(0.0, 0.0),
            0,
        );

        assert_eq!(plan.len(), 1);
    }

    #[test]
    fn objects_print_filament_by_filament_starting_with_the_loaded_one() {
        let walls = [0.0, 20.0, 40.0].map(|x0| Walls {
            loops: vec![wall(x0, 0.2, 0)],
            ..Walls::default()
        });
        let support = [line(60.0, 0.0, InfillRole::Support)];
        let object = |walls, filament| ObjectLayer {
            filament,
            ..content(walls, &[], WallOrder::InnerFirst).objects[0]
        };
        let content = LayerContent {
            adhesion: Vec::new(),
            objects: vec![
                object(&walls[0], 2),
                ObjectLayer {
                    support: &support,
                    ..object(&walls[1], 0)
                },
                object(&walls[2], 1),
            ],
        };

        let plan = plan_layer(&content, at(0.0, 0.0), 1);

        // Support with what is loaded, then 1, then the others in order.
        let filaments: Vec<usize> = plan.iter().map(|line| line.filament).collect();
        assert_eq!(filaments, [1, 1, 0, 2]);
        assert_eq!(plan[0].feature, Feature::Support);
        assert!(plan[1].start().x > at(40.0, 0.0).x);
    }
}
