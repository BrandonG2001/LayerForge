//! Infill: straight lines across the area inside the walls, sparse or
//! solid.
//!
//! Lines are found by turning the area so the lines run along X and
//! sweeping it with horizontal scanlines: each scanline crosses the
//! outline an even number of times, and the stretches between the first
//! and second crossing, the third and fourth, and so on are inside. The
//! segments are then turned back.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_3};
use std::str::FromStr;

use layerforge_core::{
    Coord, ExPolygon, Layer, LayerSurfaces, OffsetJoin, Point2, clip_polylines, difference,
    intersection, offset, union_regions,
};
use rayon::prelude::*;

use crate::bridge::bridge_angle;
use crate::curves::{hilbert_curve, spiral};
use crate::graded::{Grading, dense_regions};
use crate::gyroid::gyroid_curves;
use crate::honeycomb::honeycomb_lines;
use crate::honeycomb3d::honeycomb_3d;
use crate::ironing::{IroningSettings, iron};
use crate::lightning::lightning_trees;
use crate::walls::opened;
use crate::{Flow, PathError, Walls};

/// Gyroid period in line pitches. A surface with area `S` per volume cuts
/// planes in lines of length `pi / 4 * S` per area (stereology's
/// Cauchy-Crofton relation), and the gyroid has `3.09 / a` area per volume
/// for period `a`, so lines one pitch `p` apart on average need
/// `a = pi / 4 * 3.09 * p`.
const GYROID_PERIOD_PER_PITCH: f64 = 2.43;
/// Honeycomb cell side in line pitches. Each cell of side `a` has area
/// `3 sqrt(3) / 2 a^2` and `4 a` of line (its two shared upright walls are
/// drawn twice, side by side), so lines one pitch `p` apart on average need
/// `a = 8 / (3 sqrt(3)) p`.
const HONEYCOMB_SIDE_PER_PITCH: f64 = 1.539_600_717_839_002;

/// Longest zig-zag link along the outline, in line pitches.
const MAX_LINK_PITCHES: i64 = 3;

/// Cell size of the sparsest graded cubic lattice, in finest cells: each
/// of its levels doubles the cell, so this is `2^(levels - 1)`.
pub(crate) const COARSEST_CELL: i64 = 4;

/// How lines are laid across an area.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum InfillPattern {
    /// Parallel lines, printed back and forth.
    #[default]
    Rectilinear,
    /// Two sets of parallel lines crossing at right angles on every layer.
    Grid,
    /// Parallel lines all printed in the same direction, each beside the
    /// last, so neighbouring lines shrink alike and top surfaces look even.
    Monotonic,
    /// Parallel lines joined end to end along the outline, so the nozzle
    /// draws long continuous zig-zags instead of separate lines.
    ZigZag,
    /// Wavy lines that change from layer to layer, tracing the gyroid
    /// surface: strong in every direction for little material.
    Gyroid,
    /// Loops that follow the outline inwards, like extra walls.
    Concentric,
    /// Hexagonal cells, the same on every layer: pairs of wavy lines that
    /// touch side by side along the cells' shared walls.
    Honeycomb,
    /// Three sets of lines 60 degrees apart that slide with height, so
    /// they trace stacked cubes standing on a corner: strong in every
    /// direction.
    Cubic,
    /// Cubic lines that are as dense as set near the part's walls, top and
    /// bottom, and halve in density twice towards the middle, saving
    /// material where strength matters least.
    AdaptiveCubic,
    /// Cubic lines that are as dense as set under top surfaces, which they
    /// must hold up, and halve in density twice away from them.
    SupportCubic,
    /// Branching lines that grow from the walls only where top surfaces
    /// above need holding up, thinning out lower down: the least material,
    /// but no strength.
    Lightning,
    /// Three sets of lines 60 degrees apart meeting at common points: a
    /// grid of triangles, the same on every layer.
    Triangles,
    /// Three sets of lines 60 degrees apart, one shifted so no three
    /// meet: hexagons ringed by small triangles, the same on every layer.
    TriHexagon,
    /// Parallel lines that turn 90 degrees every block of layers about as
    /// thick as the lines are apart.
    CrossHatch,
    /// One line wandering through a grid of square cells along the
    /// Hilbert curve, which never crosses itself.
    HilbertCurve,
    /// A round spiral winding out from the middle, drawn as short chords.
    ArchimedeanChords,
    /// A spiral winding out from the middle along an eight-pointed star.
    OctagramSpiral,
    /// The walls of stacked truncated octahedra, cut by each layer:
    /// octagons and diamonds that grow and shrink with height, strong in
    /// every direction.
    Honeycomb3d,
}

impl FromStr for InfillPattern {
    type Err = PathError;

    /// Parse a pattern by the name a project file uses for it.
    ///
    /// # Errors
    ///
    /// Returns [`PathError::UnknownInfillPattern`] for any name but
    /// `rectilinear`, `grid`, `monotonic`, `zig-zag` (or `zigzag`),
    /// `gyroid`, `concentric`, `honeycomb`, `cubic`, `adaptivecubic`,
    /// `supportcubic`, `lightning`, `triangles`, `tri-hexagon`,
    /// `crosshatch`, `hilbertcurve`, `archimedeanchords`, `octagramspiral`
    /// and `3dhoneycomb`; `line` is rectilinear and `monotonicline`
    /// monotonic.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_path::InfillPattern;
    ///
    /// assert_eq!("monotonic".parse::<InfillPattern>()?, InfillPattern::Monotonic);
    /// assert_eq!("hilbertcurve".parse::<InfillPattern>()?, InfillPattern::HilbertCurve);
    /// assert!("spirograph".parse::<InfillPattern>().is_err());
    /// # Ok::<(), layerforge_path::PathError>(())
    /// ```
    fn from_str(name: &str) -> Result<Self, Self::Err> {
        match name.trim() {
            "rectilinear" | "line" => Ok(Self::Rectilinear),
            "grid" => Ok(Self::Grid),
            "monotonic" | "monotonicline" => Ok(Self::Monotonic),
            "zig-zag" | "zigzag" => Ok(Self::ZigZag),
            "gyroid" => Ok(Self::Gyroid),
            "concentric" => Ok(Self::Concentric),
            "honeycomb" => Ok(Self::Honeycomb),
            "cubic" => Ok(Self::Cubic),
            "adaptivecubic" => Ok(Self::AdaptiveCubic),
            "supportcubic" => Ok(Self::SupportCubic),
            "lightning" => Ok(Self::Lightning),
            "triangles" => Ok(Self::Triangles),
            "tri-hexagon" => Ok(Self::TriHexagon),
            "crosshatch" => Ok(Self::CrossHatch),
            "hilbertcurve" => Ok(Self::HilbertCurve),
            "archimedeanchords" => Ok(Self::ArchimedeanChords),
            "octagramspiral" => Ok(Self::OctagramSpiral),
            "3dhoneycomb" => Ok(Self::Honeycomb3d),
            other => Err(PathError::UnknownInfillPattern {
                name: other.to_owned(),
            }),
        }
    }
}

/// What a line prints.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum InfillRole {
    /// Sparse infill inside the part.
    Sparse,
    /// Solid infill inside the top and bottom shells.
    InternalSolid,
    /// The underside of the first layer.
    Bottom,
    /// Solid infill printed over air or sparse infill.
    Bridge,
    /// The exposed top of the part.
    Top,
    /// A pass over a finished surface with very little flow, smoothing it.
    Ironing,
    /// The body of a support, under an overhang.
    Support,
    /// The dense layers of a support next to the part it holds up or
    /// stands on.
    SupportInterface,
    /// Loops round the first layer of the part, holding it to the bed.
    Brim,
    /// Loops round everything on the plate, a distance away, priming the
    /// nozzle.
    Skirt,
}

/// One open extrusion line.
#[derive(Debug, Clone, PartialEq)]
pub struct ExtrusionPath {
    /// The points the nozzle passes through, in printing order.
    pub points: Vec<Point2>,
    /// The bead laid along the path.
    pub flow: Flow,
    /// What the path fills.
    pub role: InfillRole,
    /// Fraction of the flow's normal amount laid along the path: 1 when
    /// printing, much less when ironing.
    pub flow_ratio: f64,
}

impl ExtrusionPath {
    /// Length of the path in mm.
    #[must_use]
    pub fn length_mm(&self) -> f64 {
        self.points
            .windows(2)
            .map(|pair| {
                let (dx, dy) = (
                    pair[1].x.to_mm() - pair[0].x.to_mm(),
                    pair[1].y.to_mm() - pair[0].y.to_mm(),
                );
                (dx * dx + dy * dy).sqrt()
            })
            .sum()
    }
}

/// How to fill one kind of surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InfillSettings {
    /// How the lines are laid.
    pub pattern: InfillPattern,
    /// Fraction of the area covered, from 0 (no infill) to 1 (solid).
    /// Values above 1 count as 1.
    pub density: f64,
    /// Direction of the lines in degrees, anticlockwise from +X.
    pub angle_deg: f64,
    /// Turn the lines by 90 degrees on every other layer.
    pub alternate: bool,
    /// The bead laid along each line.
    pub flow: Flow,
    /// How far the lines reach into the innermost wall, as a fraction of
    /// their width, so infill and walls bond.
    pub wall_overlap: f64,
}

/// Infill settings for every kind of surface in a region.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceFill {
    /// For sparse surfaces.
    pub sparse: InfillSettings,
    /// For solid surfaces inside the shells.
    pub internal_solid: InfillSettings,
    /// For bridges.
    pub bridge: BridgeFill,
    /// For the bottom surface on the bed.
    pub bottom: InfillSettings,
    /// For exposed top surfaces.
    pub top: InfillSettings,
    /// Whether and how to iron the finished surfaces.
    pub ironing: IroningSettings,
}

/// How to fill bridges.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BridgeFill {
    /// The lines; their direction is used when it is not aimed, or there
    /// is nothing below to aim at.
    pub settings: InfillSettings,
    /// Aim each bridge's lines across its gap, so they rest on what the
    /// layer below prints solid at both ends. Only
    /// [`generate_layer_infill`] sees the layer below.
    pub aim: bool,
    /// Fraction of the flow's normal amount laid along bridge lines.
    pub flow_ratio: f64,
}

impl BridgeFill {
    /// Bridges filled like `solid`, with straight lines in one direction,
    /// aimed, at full flow.
    #[must_use]
    pub fn like(solid: InfillSettings) -> Self {
        Self {
            settings: InfillSettings {
                pattern: InfillPattern::Monotonic,
                alternate: false,
                ..solid
            },
            aim: true,
            flow_ratio: 1.0,
        }
    }
}

/// Which layer is being filled.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct LayerPlace {
    /// The layer, counted from 0, for patterns that alternate.
    pub index: usize,
    /// The layer's height, for patterns that change with it.
    pub z: Coord,
    /// Whether this is the object's last layer, for ironing only the
    /// topmost surface.
    pub last: bool,
}

/// Fill an area with lines.
///
/// Gyroid curves trace the gyroid at the layer's height, with the period
/// that gives the density; they ignore the direction. Concentric loops step
/// inwards from the area's outline.
///
/// Zig-zag lines are joined end to end along the outline where the link is
/// at most three line pitches long.
///
/// Lightning, adaptive cubic and support cubic depend on the layers around
/// this one, which only [`generate_layer_infill`] sees. Alone, lightning
/// has nothing to hold up and gives no lines, and both graded cubic
/// patterns give their sparsest lattice.
///
/// Sparse fills (density below 1) keep their lines on one grid on every
/// layer, so the lines of neighbouring layers stack. Solid fills fit their
/// lines to each island instead, with the first and last line on its edges,
/// so no gap is left beside the walls; their lines may then sit slightly
/// closer than the flow's spacing.
///
/// # Arguments
///
/// * `area` - Where the lines' centres may go.
/// * `settings` - Pattern, density, direction and flow.
/// * `layer` - Which layer, for alternating directions and the gyroid.
/// * `role` - What the lines fill.
///
/// # Returns
///
/// The lines in printing order.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, union};
/// use layerforge_path::{
///     Flow, InfillPattern, InfillRole, InfillSettings, LayerPlace, fill_lines,
/// };
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let corner = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = union(&[Polygon::new(vec![
///     corner(0.0, 0.0), corner(10.0, 0.0), corner(10.0, 10.0), corner(0.0, 10.0),
/// ])]);
/// let settings = InfillSettings {
///     pattern: InfillPattern::Monotonic,
///     density: 1.0,
///     angle_deg: 0.0,
///     alternate: false,
///     flow: Flow::new(mm(0.5), mm(0.2))?,
///     wall_overlap: 0.0,
/// };
///
/// let lines = fill_lines(&square, &settings, LayerPlace::default(), InfillRole::Top);
///
/// // Lines at most 0.457 mm apart span 10 mm in 22 gaps, so 23 lines.
/// assert_eq!(lines.len(), 23);
/// # Ok::<(), layerforge_path::PathError>(())
/// ```
#[must_use]
pub fn fill_lines(
    area: &[ExPolygon],
    settings: &InfillSettings,
    layer: LayerPlace,
    role: InfillRole,
) -> Vec<ExtrusionPath> {
    if settings.density <= 0.0 || area.is_empty() {
        return Vec::new();
    }
    fill_at_pitch(area, settings, layer, role, line_pitch(settings))
}

/// Distance in units between neighbouring lines of a fill.
fn line_pitch(settings: &InfillSettings) -> i64 {
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    let pitch = ((settings.flow.spacing().units() as f64 / settings.density.min(1.0)).round()
        as i64)
        .max(1);
    pitch
}

/// Fill an area with lines `pitch` units apart, whatever the flow and
/// density say; see [`fill_lines`].
pub(crate) fn fill_at_pitch(
    area: &[ExPolygon],
    settings: &InfillSettings,
    layer: LayerPlace,
    role: InfillRole,
    pitch: i64,
) -> Vec<ExtrusionPath> {
    let path = |points| ExtrusionPath {
        points,
        flow: settings.flow,
        role,
        flow_ratio: 1.0,
    };
    match settings.pattern {
        InfillPattern::Gyroid => {
            #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
            let period = (pitch as f64 * GYROID_PERIOD_PER_PITCH).round() as i64;
            clip_polylines(&gyroid_curves(area, period, layer.z), area)
                .into_iter()
                .map(path)
                .collect()
        }
        InfillPattern::Concentric => concentric_loops(area, pitch)
            .into_iter()
            .map(path)
            .collect(),
        InfillPattern::Honeycomb => {
            #[allow(clippy::cast_precision_loss)]
            let side = pitch as f64 * HONEYCOMB_SIDE_PER_PITCH;
            let frame = Frame::new(settings.angle_deg.to_radians());
            #[allow(clippy::cast_precision_loss)]
            let gap = settings.flow.spacing().units() as f64;
            clip_polylines(&honeycomb_lines(area, &frame, side, gap), area)
                .into_iter()
                .map(path)
                .collect()
        }
        InfillPattern::HilbertCurve => {
            let frame = Frame::new(settings.angle_deg.to_radians());
            clip_polylines(&hilbert_curve(area, &frame, pitch), area)
                .into_iter()
                .map(path)
                .collect()
        }
        InfillPattern::Honeycomb3d => {
            let frame = Frame::new(settings.angle_deg.to_radians());
            clip_polylines(&honeycomb_3d(area, &frame, pitch, layer.z), area)
                .into_iter()
                .map(path)
                .collect()
        }
        InfillPattern::ArchimedeanChords | InfillPattern::OctagramSpiral => {
            let star = settings.pattern == InfillPattern::OctagramSpiral;
            clip_polylines(&spiral(area, pitch, star), area)
                .into_iter()
                .map(path)
                .collect()
        }
        InfillPattern::Rectilinear
        | InfillPattern::Grid
        | InfillPattern::Monotonic
        | InfillPattern::ZigZag
        | InfillPattern::Cubic
        | InfillPattern::Triangles
        | InfillPattern::TriHexagon
        | InfillPattern::CrossHatch => straight_lines(area, settings, layer, role, pitch),
        InfillPattern::AdaptiveCubic | InfillPattern::SupportCubic => straight_lines(
            area,
            settings,
            layer,
            role,
            pitch.saturating_mul(COARSEST_CELL),
        ),
        InfillPattern::Lightning => Vec::new(),
    }
}

/// Loops stepping inwards from an area's outline `pitch` apart, outermost
/// first, each closed by repeating its first point.
fn concentric_loops(area: &[ExPolygon], pitch: i64) -> Vec<Vec<Point2>> {
    let mut loops = Vec::new();
    let mut current = area.to_vec();
    while !current.is_empty() {
        for polygon in current
            .iter()
            .flat_map(|region| std::iter::once(&region.contour).chain(&region.holes))
        {
            let mut points = polygon.points().to_vec();
            if let Some(&first) = points.first() {
                points.push(first);
            }
            loops.push(points);
        }
        current = offset(&current, Coord::from_units(-pitch), OffsetJoin::Miter);
    }
    loops
}

/// Straight-line patterns: rectilinear, grid, monotonic, zig-zag, cubic,
/// triangles, tri-hexagon and crosshatch.
fn straight_lines(
    area: &[ExPolygon],
    settings: &InfillSettings,
    layer: LayerPlace,
    role: InfillRole,
    pitch: i64,
) -> Vec<ExtrusionPath> {
    let cubic = matches!(
        settings.pattern,
        InfillPattern::Cubic | InfillPattern::AdaptiveCubic | InfillPattern::SupportCubic
    );
    let three_way = matches!(
        settings.pattern,
        InfillPattern::Triangles | InfillPattern::TriHexagon
    );
    let turned = if settings.pattern == InfillPattern::CrossHatch {
        // Blocks about as thick as the lines are apart.
        layer.z.units() / pitch.max(1) % 2 == 1
    } else {
        settings.alternate && !cubic && !three_way && layer.index % 2 == 1
    };
    let angle = settings.angle_deg.to_radians() + if turned { FRAC_PI_2 } else { 0.0 };
    if three_way {
        // Three sets of lines, each a third as dense. Tri-hexagon shifts
        // the first set by half a spacing, so it never passes where the
        // other two cross.
        let angles = cubic_angles(angle);
        let spacing = pitch.saturating_mul(3);
        let shift = if settings.pattern == InfillPattern::TriHexagon {
            spacing / 2
        } else {
            0
        };
        let mut paths = LineSet {
            angles: &angles[..1],
            spacing,
            phase: shift,
        }
        .fill(area, settings, role);
        paths.extend(
            LineSet {
                angles: &angles[1..],
                spacing,
                phase: 0,
            }
            .fill(area, settings, role),
        );
        return paths;
    }
    if cubic {
        // Three sets of lines, each a third as dense.
        let lines = LineSet {
            angles: &cubic_angles(angle),
            spacing: pitch.saturating_mul(3),
            phase: cubic_phase(layer),
        };
        return lines.fill(area, settings, role);
    }
    // Grids lay two sets of lines, each half as dense.
    let (angles, spacing): (&[f64], i64) = if settings.pattern == InfillPattern::Grid {
        (&[angle, angle + FRAC_PI_2], pitch.saturating_mul(2))
    } else {
        (&[angle], pitch)
    };
    let lines = LineSet {
        angles,
        spacing,
        phase: 0,
    };
    lines.fill(area, settings, role)
}

/// The directions of cubic's three sets of lines, 60 degrees apart.
fn cubic_angles(angle: f64) -> [f64; 3] {
    [angle, angle + FRAC_PI_3, angle + 2.0 * FRAC_PI_3]
}

/// Where cubic's lines sit on a layer. The faces of cubes standing on a
/// corner tilt so that, in the plane of a layer, each set of lines moves
/// `z / sqrt(2)` across per height `z`.
fn cubic_phase(layer: LayerPlace) -> i64 {
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    let phase = (layer.z.units() as f64 * FRAC_1_SQRT_2).round() as i64;
    phase
}

/// Graded cubic: the sparsest lattice over the whole area, and the lines
/// each finer level adds inside its own region.
///
/// Level `k` has `2^k` times the finest pitch. The lines it adds are those
/// of its lattice that the next coarser one lacks: every other line, so
/// spaced like the coarser lattice and shifted by half that. Lines of
/// coarser levels run on through the finer regions unbroken.
fn graded_cubic(
    area: &[ExPolygon],
    settings: &InfillSettings,
    layer: LayerPlace,
    role: InfillRole,
    dense: &[Vec<ExPolygon>],
) -> Vec<ExtrusionPath> {
    let finest = line_pitch(settings).saturating_mul(3);
    let angles = cubic_angles(settings.angle_deg.to_radians());
    let phase = cubic_phase(layer);
    let coarsest = LineSet {
        angles: &angles,
        spacing: finest.saturating_mul(COARSEST_CELL),
        phase,
    };
    let mut paths = coarsest.fill(area, settings, role);
    for (level, region) in dense.iter().enumerate().rev() {
        let region = intersection(area, region);
        if region.is_empty() {
            continue;
        }
        let spacing = finest << level;
        let added = LineSet {
            angles: &angles,
            spacing: spacing.saturating_mul(2),
            phase: phase + spacing,
        };
        paths.extend(added.fill(&region, settings, role));
    }
    paths
}

/// Sets of parallel lines, one per direction, on a common grid.
struct LineSet<'a> {
    /// Direction of each set, in radians.
    angles: &'a [f64],
    /// Distance between the lines of a set.
    spacing: i64,
    /// Offset of sparse lines from the multiples of `spacing`.
    phase: i64,
}

impl LineSet<'_> {
    /// The lines inside an area, in printing order. Solid settings fit
    /// the lines to each island instead of the grid.
    fn fill(
        &self,
        area: &[ExPolygon],
        settings: &InfillSettings,
        role: InfillRole,
    ) -> Vec<ExtrusionPath> {
        let solid = settings.density >= 1.0;
        let monotonic = settings.pattern == InfillPattern::Monotonic;
        let (spacing, phase) = (self.spacing, self.phase);
        let mut paths = Vec::new();
        for &angle in self.angles {
            let frame = Frame::new(angle);
            for sweep in sweeps(area, &frame, spacing, phase, solid) {
                let crossings = sweep.crossings();
                if settings.pattern == InfillPattern::ZigZag {
                    // Links longer than a few line pitches would trace the
                    // outline like an extra wall, so those lines stay apart.
                    let links = ZigZag {
                        sweep: &sweep,
                        crossings: &crossings,
                        max_link: spacing.saturating_mul(MAX_LINK_PITCHES),
                    };
                    paths.extend(links.paths(&frame, settings.flow, role));
                } else {
                    let rows = sweep.rows(&crossings);
                    paths.extend(order_rows(&rows, &frame, monotonic, settings.flow, role));
                }
            }
        }
        paths
    }
}

/// Fill the surfaces of one layer.
///
/// Each surface is clipped to the area inside the walls, grown into the
/// innermost wall by its settings' overlap, and filled with its own
/// settings. Sparse parts narrower than a line are left empty, and lines
/// shorter than half their width are dropped. Overhangs
/// are not filled separately: they are part of the other surfaces.
///
/// The layer is filled as if it stood alone, so lightning, adaptive cubic
/// and support cubic come out as [`fill_lines`] describes; use
/// [`generate_layer_infill`] to fill them properly.
///
/// # Arguments
///
/// * `infill_area` - The area inside the walls.
/// * `surfaces` - The surfaces of each setting region.
/// * `fills` - The infill settings of each region, in the same order.
/// * `layer` - Which layer.
///
/// # Returns
///
/// The infill lines of the layer: sparse, then internal solid, bridge,
/// bottom and top, then any ironing.
#[must_use]
pub fn fill_surfaces(
    infill_area: &[ExPolygon],
    surfaces: &[LayerSurfaces],
    fills: &[SurfaceFill],
    layer: LayerPlace,
) -> Vec<ExtrusionPath> {
    fill_jobs(
        &layer_jobs(infill_area, surfaces, fills),
        layer,
        &CrossLayer::default(),
    )
}

/// One surface of one layer to fill: where, how and what for.
struct Job {
    role: InfillRole,
    /// Where the lines' centres go.
    area: Vec<ExPolygon>,
    settings: InfillSettings,
    ironing: IroningSettings,
    /// Fraction of the flow's normal amount laid.
    flow_ratio: f64,
    /// Whether to aim the lines across each island's gap.
    aim: bool,
}

/// The surfaces of one layer to fill, by role: sparse, then internal
/// solid, bridge, bottom and top. Empty surfaces are left out.
fn layer_jobs(
    infill_area: &[ExPolygon],
    surfaces: &[LayerSurfaces],
    fills: &[SurfaceFill],
) -> Vec<Job> {
    if infill_area.is_empty() {
        return Vec::new();
    }
    let mut jobs: Vec<_> = surfaces
        .iter()
        .zip(fills)
        .flat_map(|(layer, fill)| surface_jobs(layer, fill).map(|job| (job, fill)))
        .filter(|((_, surface, _), _)| !surface.is_empty())
        .collect();
    // `sort_by_key` is stable, so regions keep their order within a role.
    jobs.sort_by_key(|((role, _, _), _)| *role);
    // Regions usually share widths and overlaps, so each distinct reach
    // into the walls is offset once per layer. `(grow, opening)` keys it.
    let mut reaches: Vec<((i64, i64), Vec<ExPolygon>)> = Vec::new();
    jobs.into_iter()
        .map(|((role, surface, settings), fill)| {
            // Line centres stay half a width inside the walls' inner edge,
            // less the overlap.
            let width = settings.flow.width().units();
            #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
            let grow = (width as f64 * settings.wall_overlap).round() as i64 - width / 2;
            // Slivers narrower than a line hold no useful sparse infill,
            // only stubs (or, joined, a line tracing the walls). Going half
            // a width further in and coming back out removes them and
            // leaves wider parts as they were.
            let opening = if role == InfillRole::Sparse {
                width / 2
            } else {
                0
            };
            let key = (grow, opening);
            let index = if let Some(index) = reaches.iter().position(|(cached, _)| *cached == key) {
                index
            } else {
                let reach = offset(infill_area, Coord::from_units(grow), OffsetJoin::Miter);
                reaches.push((key, opened(reach, Coord::from_units(opening))));
                reaches.len() - 1
            };
            let area = intersection(surface, &reaches[index].1);
            let bridge = role == InfillRole::Bridge;
            Job {
                role,
                area,
                settings,
                ironing: fill.ironing,
                flow_ratio: if bridge { fill.bridge.flow_ratio } else { 1.0 },
                aim: bridge && fill.bridge.aim,
            }
        })
        .collect()
}

/// Fill a layer's surfaces, as [`layer_jobs`] gives them.
fn fill_jobs(jobs: &[Job], layer: LayerPlace, cross: &CrossLayer) -> Vec<ExtrusionPath> {
    let mut paths = Vec::new();
    // Ironing goes over the finished layer, so it comes last.
    let mut ironing = Vec::new();
    for job in jobs {
        let settings = &job.settings;
        let graded = |dense| graded_cubic(&job.area, settings, layer, job.role, dense);
        let lines = match (job.role, settings.pattern) {
            (InfillRole::Sparse, InfillPattern::Lightning) => {
                clip_polylines(&cross.lightning, &job.area)
                    .into_iter()
                    .map(|points| ExtrusionPath {
                        points,
                        flow: settings.flow,
                        role: job.role,
                        flow_ratio: 1.0,
                    })
                    .collect()
            }
            (InfillRole::Sparse, InfillPattern::AdaptiveCubic) => graded(&cross.adaptive),
            (InfillRole::Sparse, InfillPattern::SupportCubic) => graded(&cross.support),
            _ => fill_lines(&job.area, settings, layer, job.role),
        };
        // Lines shorter than half a width, where a line grazes a corner
        // of its area, lay almost nothing but still cost a travel.
        let long_enough =
            |path: &ExtrusionPath| path.length_mm() * 2.0 >= settings.flow.width().to_mm();
        paths.extend(
            lines
                .into_iter()
                .filter(long_enough)
                .map(|path| ExtrusionPath {
                    flow_ratio: path.flow_ratio * job.flow_ratio,
                    ..path
                }),
        );
        if job.ironing.irons(job.role, layer.last) {
            ironing.extend(
                iron(&job.area, &job.ironing, settings, layer)
                    .into_iter()
                    .filter(long_enough),
            );
        }
    }
    paths.extend(ironing);
    paths
}

/// Each surface of a region with its role and settings.
fn surface_jobs<'a>(
    layer: &'a LayerSurfaces,
    fill: &SurfaceFill,
) -> [(InfillRole, &'a [ExPolygon], InfillSettings); 5] {
    [
        (InfillRole::Sparse, &layer.sparse, fill.sparse),
        (
            InfillRole::InternalSolid,
            &layer.internal_solid,
            fill.internal_solid,
        ),
        (InfillRole::Bridge, &layer.bridge, fill.bridge.settings),
        (InfillRole::Bottom, &layer.bottom, fill.bottom),
        (InfillRole::Top, &layer.top, fill.top),
    ]
}

/// What a layer prints solid, for the layer above to rest bridges on: its
/// solid surfaces, and its walls, which take up the part of its sparse
/// surface outside its infill area.
fn support_below(surfaces: &[LayerSurfaces], infill_area: &[ExPolygon]) -> Vec<ExPolygon> {
    let gather = |pick: fn(&LayerSurfaces) -> [&Vec<ExPolygon>; 4]| -> Vec<ExPolygon> {
        surfaces
            .iter()
            .flat_map(|layer| pick(layer).into_iter().flatten().cloned())
            .collect()
    };
    let solid = gather(|layer| {
        [
            &layer.top,
            &layer.bottom,
            &layer.bridge,
            &layer.internal_solid,
        ]
    });
    let sparse: Vec<ExPolygon> = surfaces
        .iter()
        .flat_map(|layer| layer.sparse.iter().cloned())
        .collect();
    union_regions(&solid, &difference(&sparse, infill_area))
}

/// Split each aimed bridge job into one job per island, its lines turned
/// to rest on `support` at both ends where it can.
fn aim_bridges(jobs: Vec<Job>, support: &[ExPolygon]) -> Vec<Job> {
    let mut aimed = Vec::with_capacity(jobs.len());
    for job in jobs {
        if !job.aim {
            aimed.push(job);
            continue;
        }
        for island in &job.area {
            let angle_deg = bridge_angle(island, support, job.settings.flow.width())
                .unwrap_or(job.settings.angle_deg);
            aimed.push(Job {
                role: job.role,
                area: vec![island.clone()],
                settings: InfillSettings {
                    angle_deg,
                    alternate: false,
                    ..job.settings
                },
                ironing: job.ironing,
                flow_ratio: job.flow_ratio,
                aim: true,
            });
        }
    }
    aimed
}

/// What the layers around one layer ask of its sparse infill.
#[derive(Debug, Default)]
struct CrossLayer {
    /// Lightning trees on the layer.
    lightning: Vec<Vec<Point2>>,
    /// For adaptive cubic: where each finer level of the lattice is drawn,
    /// finest first.
    adaptive: Vec<Vec<ExPolygon>>,
    /// The same for support cubic.
    support: Vec<Vec<ExPolygon>>,
}

/// Work out, for every layer, what the layers around it ask of it.
///
/// Each pattern takes its line pitch from the first region that uses it
/// for sparse infill, and is laid out over the sparse areas of every
/// region that uses it.
fn cross_layer(jobs: &[Vec<Job>], layers: &[Layer]) -> Vec<CrossLayer> {
    let mut cross: Vec<CrossLayer> = jobs.iter().map(|_| CrossLayer::default()).collect();
    // The pitch of a sparse pattern, and its areas on every layer.
    let sparse = |pattern: InfillPattern| {
        let uses = |job: &&Job| job.role == InfillRole::Sparse && job.settings.pattern == pattern;
        let pitch = jobs
            .iter()
            .flatten()
            .find(uses)
            .map(|job| line_pitch(&job.settings))?;
        let areas: Vec<Vec<ExPolygon>> = jobs
            .par_iter()
            .map(|layer| {
                layer
                    .iter()
                    .filter(uses)
                    .flat_map(|job| job.area.iter().cloned())
                    .collect()
            })
            .collect();
        Some((pitch, areas))
    };
    let lightning = sparse(InfillPattern::Lightning);
    let adaptive = sparse(InfillPattern::AdaptiveCubic);
    let support = sparse(InfillPattern::SupportCubic);
    if lightning.is_none() && adaptive.is_none() && support.is_none() {
        return cross;
    }
    // Everything filled solid on each layer: what sparse infill holds up.
    let solid: Vec<Vec<ExPolygon>> = jobs
        .par_iter()
        .map(|layer| {
            layer
                .iter()
                .filter(|job| job.role != InfillRole::Sparse)
                .flat_map(|job| job.area.iter().cloned())
                .collect()
        })
        .collect();
    if let Some((pitch, areas)) = lightning {
        for (layer, trees) in cross
            .iter_mut()
            .zip(lightning_trees(&areas, &solid, layers, pitch))
        {
            layer.lightning = trees;
        }
    }
    if let Some((pitch, areas)) = adaptive {
        let grading = Grading::Adaptive { areas: &areas };
        for (layer, dense) in cross.iter_mut().zip(dense_regions(&grading, layers, pitch)) {
            layer.adaptive = dense;
        }
    }
    if let Some((pitch, areas)) = support {
        let grading = Grading::Support {
            areas: &areas,
            solid: &solid,
        };
        for (layer, dense) in cross.iter_mut().zip(dense_regions(&grading, layers, pitch)) {
            layer.support = dense;
        }
    }
    cross
}

/// Fill the surfaces of every layer in parallel.
///
/// Lightning, adaptive cubic and support cubic are laid out from the
/// surfaces of the layers around each layer first.
///
/// # Arguments
///
/// * `walls` - The walls of each layer, whose infill areas are filled.
/// * `surfaces` - The surfaces of each region on each layer,
///   `[layer][region]`.
/// * `fills` - The infill settings of each region on each layer,
///   `[layer][region]`.
/// * `layers` - The layers, bottom up.
///
/// # Returns
///
/// The infill lines of each layer, as [`fill_surfaces`] gives them. The
/// result stops at the shortest of the inputs.
#[must_use]
pub fn generate_layer_infill(
    walls: &[Walls],
    surfaces: &[Vec<LayerSurfaces>],
    fills: &[Vec<SurfaceFill>],
    layers: &[Layer],
) -> Vec<Vec<ExtrusionPath>> {
    let count = walls
        .len()
        .min(surfaces.len())
        .min(fills.len())
        .min(layers.len());
    let place = |index: usize| LayerPlace {
        index,
        z: layers[index].top,
        last: index + 1 == layers.len(),
    };
    let jobs = |index: usize| {
        let jobs = layer_jobs(&walls[index].infill_area, &surfaces[index], &fills[index]);
        if index == 0 || !jobs.iter().any(|job| job.aim) {
            return jobs;
        }
        let support = support_below(&surfaces[index - 1], &walls[index - 1].infill_area);
        aim_bridges(jobs, &support)
    };
    let spans_layers = fills[..count].iter().flatten().any(|fill| {
        matches!(
            fill.sparse.pattern,
            InfillPattern::Lightning | InfillPattern::AdaptiveCubic | InfillPattern::SupportCubic
        )
    });
    if !spans_layers {
        // Each layer on its own, in one pass: twice as fast for patterns
        // that allocate a lot as finding every layer's areas first and
        // filling them afterwards.
        return (0..count)
            .into_par_iter()
            .map(|index| fill_jobs(&jobs(index), place(index), &CrossLayer::default()))
            .collect();
    }
    let jobs: Vec<Vec<Job>> = (0..count).into_par_iter().map(jobs).collect();
    let cross = cross_layer(&jobs, &layers[..count]);
    jobs.par_iter()
        .zip(&cross)
        .enumerate()
        .map(|(index, (jobs, cross))| fill_jobs(jobs, place(index), cross))
        .collect()
}

/// A frame turned so that lines at `angle` run along its X axis.
pub(crate) struct Frame {
    sin: f64,
    cos: f64,
}

impl Frame {
    pub(crate) fn new(angle: f64) -> Self {
        let (sin, cos) = angle.sin_cos();
        Self { sin, cos }
    }

    /// A point's position in the frame, in units.
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    pub(crate) fn turn(&self, point: Point2) -> (i64, i64) {
        let (x, y) = (point.x.units() as f64, point.y.units() as f64);
        (
            (x * self.cos + y * self.sin).round() as i64,
            (y * self.cos - x * self.sin).round() as i64,
        )
    }

    /// The point at a position in the frame.
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    pub(crate) fn turn_back(&self, x: i64, y: i64) -> Point2 {
        let (x, y) = (x as f64, y as f64);
        Point2::new(
            Coord::from_units((x * self.cos - y * self.sin).round() as i64),
            Coord::from_units((x * self.sin + y * self.cos).round() as i64),
        )
    }
}

/// One scanline: its Y in the frame and the stretches of it inside the
/// area, as `(start x, end x)` from left to right.
pub(crate) type Row = (i64, Vec<(i64, i64)>);

/// Closed loops, turned into a frame, and the scanlines that sweep them.
pub(crate) struct Sweep {
    loops: Vec<Vec<(i64, i64)>>,
    scanlines: Vec<i64>,
}

/// Where a scanline crosses an outline.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Crossing {
    /// Index of the scanline.
    row: usize,
    /// Position along the scanline.
    x: i64,
    /// The loop crossed, and the edge of it: edge `i` runs from point `i`
    /// to the next.
    loop_index: usize,
    edge: usize,
    /// How far along the edge from its start the crossing is, in Y.
    along: i64,
}

/// The sweeps that fill an area in a frame.
///
/// Sparse fills sweep the whole area with scanlines at multiples of
/// `spacing` plus `phase`, the same on every layer for the same phase. Solid fills sweep each island on its
/// own, fitting scanlines from its lowest to its highest point no more than
/// `spacing` apart.
pub(crate) fn sweeps(
    area: &[ExPolygon],
    frame: &Frame,
    spacing: i64,
    phase: i64,
    solid: bool,
) -> Vec<Sweep> {
    // Every outline of every island, turned into the frame.
    let islands: Vec<Vec<Vec<(i64, i64)>>> = area
        .iter()
        .map(|island| {
            std::iter::once(&island.contour)
                .chain(&island.holes)
                .map(|polygon| {
                    polygon
                        .points()
                        .iter()
                        .map(|&point| frame.turn(point))
                        .collect()
                })
                .collect()
        })
        .collect();
    let y_range = |loops: &[Vec<(i64, i64)>]| {
        loops
            .iter()
            .flatten()
            .fold((i64::MAX, i64::MIN), |(low, high), &(_, y)| {
                (low.min(y), high.max(y))
            })
    };
    if solid {
        islands
            .into_iter()
            .map(|loops| {
                let (low, high) = y_range(&loops);
                let scanlines = fitted_scanlines(low, high, spacing);
                Sweep { loops, scanlines }
            })
            .collect()
    } else {
        let loops: Vec<Vec<(i64, i64)>> = islands.into_iter().flatten().collect();
        let (low, high) = y_range(&loops);
        // Multiples of `spacing`, plus `phase`, in [low, high]: the first
        // is rounded up, by Euclidean division so negative positions round
        // right.
        let first = -(phase - low).div_euclid(spacing);
        let last = (high - phase).div_euclid(spacing);
        let scanlines = (first..=last)
            .map(|index| index * spacing + phase)
            .collect();
        vec![Sweep { loops, scanlines }]
    }
}

/// Scanlines from `low` to `high` at most `spacing` apart, the first and
/// last one unit inside so that they still cross the outline.
fn fitted_scanlines(low: i64, high: i64, spacing: i64) -> Vec<i64> {
    let span = high - low;
    if span <= 2 {
        return vec![low + span / 2];
    }
    let inner = span - 2;
    // The number of gaps between scanlines, rounded up.
    let gaps = (inner + spacing - 1) / spacing;
    (0..=gaps)
        .map(|index| {
            let along = i128::from(inner) * i128::from(index) / i128::from(gaps);
            #[allow(clippy::cast_possible_truncation)] // At most `inner`.
            let along = along as i64;
            low + 1 + along
        })
        .collect()
}

impl Sweep {
    /// Every crossing of a scanline with a loop, by scanline and then from
    /// left to right.
    ///
    /// Each edge counts as crossing the scanlines in `[lower y, upper y)`,
    /// so a scanline through a vertex counts it once, and every scanline
    /// crosses the loops an even number of times.
    pub(crate) fn crossings(&self) -> Vec<Crossing> {
        let mut crossings = Vec::new();
        for (loop_index, points) in self.loops.iter().enumerate() {
            // Each point paired with the next, the last with the first.
            let edges = points.iter().zip(points.iter().cycle().skip(1));
            for (edge, (&start, &end)) in edges.enumerate() {
                if start.1 == end.1 {
                    continue;
                }
                let (low, high) = if start.1 < end.1 {
                    (start, end)
                } else {
                    (end, start)
                };
                // `partition_point` is a binary search for the first
                // scanline at or above each end.
                let first = self.scanlines.partition_point(|&y| y < low.1);
                let stop = self.scanlines.partition_point(|&y| y < high.1);
                for (row, &y) in self.scanlines.iter().enumerate().take(stop).skip(first) {
                    // Where the edge meets the scanline, exactly in i128.
                    let along = i128::from(y - low.1) * i128::from(high.0 - low.0)
                        / i128::from(high.1 - low.1);
                    #[allow(clippy::cast_possible_truncation)] // Between the ends.
                    let x = low.0 + along as i64;
                    crossings.push(Crossing {
                        row,
                        x,
                        loop_index,
                        edge,
                        along: (y - start.1).abs(),
                    });
                }
            }
        }
        crossings.sort_unstable_by_key(|crossing| (crossing.row, crossing.x));
        crossings
    }

    /// The stretches of each scanline inside the loops, from crossings in
    /// the order [`Sweep::crossings`] gives.
    pub(crate) fn rows(&self, crossings: &[Crossing]) -> Vec<Row> {
        crossings
            .chunk_by(|a, b| a.row == b.row)
            .filter_map(|row| {
                let stretches: Vec<(i64, i64)> = row
                    .chunks_exact(2)
                    .filter(|pair| pair[1].x > pair[0].x)
                    .map(|pair| (pair[0].x, pair[1].x))
                    .collect();
                (!stretches.is_empty()).then(|| (self.scanlines[row[0].row], stretches))
            })
            .collect()
    }
}

/// Joins the stretches of a sweep into zig-zags.
///
/// Two stretch ends are joined when they are on neighbouring scanlines and
/// next to each other along a loop, with no other crossing between them:
/// the link then follows the outline from one to the other.
struct ZigZag<'a> {
    sweep: &'a Sweep,
    /// Crossings in the order [`Sweep::crossings`] gives.
    crossings: &'a [Crossing],
    /// Longest link, in units.
    max_link: i64,
}

impl ZigZag<'_> {
    /// The joined paths, starting from the lowest leftmost stretch.
    fn paths(&self, frame: &Frame, flow: Flow, role: InfillRole) -> Vec<ExtrusionPath> {
        let count = self.crossings.len();
        // The other end of each crossing's stretch, if it has one.
        let mut partner: Vec<Option<usize>> = vec![None; count];
        let mut start = 0;
        for row in self.crossings.chunk_by(|a, b| a.row == b.row) {
            for pair in (start..start + row.len()).step_by(2) {
                if pair + 1 < start + row.len()
                    && self.crossings[pair + 1].x > self.crossings[pair].x
                {
                    partner[pair] = Some(pair + 1);
                    partner[pair + 1] = Some(pair);
                }
            }
            start += row.len();
        }
        // Each crossing's neighbours along its loop, before and after.
        let mut by_loop: Vec<usize> = (0..count).collect();
        by_loop.sort_unstable_by_key(|&index| {
            let crossing = &self.crossings[index];
            (crossing.loop_index, crossing.edge, crossing.along)
        });
        let mut before = vec![0; count];
        let mut after = vec![0; count];
        for group in
            by_loop.chunk_by(|&a, &b| self.crossings[a].loop_index == self.crossings[b].loop_index)
        {
            for (position, &index) in group.iter().enumerate() {
                after[index] = group[(position + 1) % group.len()];
                before[index] = group[(position + group.len() - 1) % group.len()];
            }
        }
        let point = |index: usize| {
            let crossing = &self.crossings[index];
            (crossing.x, self.sweep.scanlines[crossing.row])
        };
        let mut used = vec![false; count];
        let mut paths = Vec::new();
        for first in 0..count {
            if used[first] || partner[first].is_none() {
                continue;
            }
            let mut points = Vec::new();
            let mut entry = first;
            while let Some(exit) = partner[entry] {
                used[entry] = true;
                used[exit] = true;
                points.push(point(entry));
                points.push(point(exit));
                // Join the next scanline's stretch along the outline, by
                // the shorter way if both neighbours qualify.
                let link = [(after[exit], true), (before[exit], false)]
                    .into_iter()
                    .filter(|&(next, _)| {
                        self.crossings[next].row == self.crossings[exit].row + 1
                            && partner[next].is_some()
                            && !used[next]
                    })
                    .filter_map(|(next, forward)| {
                        let chain = self.chain(exit, next, forward);
                        let length = path_length(point(exit), &chain, point(next));
                        (length <= self.max_link).then_some((next, chain, length))
                    })
                    .min_by_key(|(_, _, length)| *length);
                let Some((next, chain, _)) = link else {
                    break;
                };
                points.extend(chain);
                entry = next;
            }
            points.dedup();
            paths.push(ExtrusionPath {
                points: points.iter().map(|&(x, y)| frame.turn_back(x, y)).collect(),
                flow,
                role,
                flow_ratio: 1.0,
            });
        }
        paths
    }

    /// The outline's points between two crossings on one loop, going
    /// forwards (in the loop's order) or backwards from `from`.
    fn chain(&self, from: usize, to: usize, forward: bool) -> Vec<(i64, i64)> {
        let (from, to) = (&self.crossings[from], &self.crossings[to]);
        let points = &self.sweep.loops[from.loop_index];
        let count = points.len();
        let mut chain = Vec::new();
        if forward {
            if from.edge == to.edge && to.along >= from.along {
                return chain;
            }
            // Edge `i` ends at point `i + 1`: walk the ends up to `to`'s
            // edge.
            let mut edge = from.edge;
            loop {
                edge = (edge + 1) % count;
                chain.push(points[edge]);
                if edge == to.edge {
                    break;
                }
            }
        } else {
            if from.edge == to.edge && to.along <= from.along {
                return chain;
            }
            // Edge `i` starts at point `i`: walk the starts back to the
            // edge after `to`'s.
            let stop = (to.edge + 1) % count;
            let mut edge = from.edge;
            loop {
                chain.push(points[edge]);
                if edge == stop {
                    break;
                }
                edge = (edge + count - 1) % count;
            }
        }
        chain
    }
}

/// Length in units of the path from `start` through `chain` to `end`.
fn path_length(start: (i64, i64), chain: &[(i64, i64)], end: (i64, i64)) -> i64 {
    let mut length = 0.0;
    let mut previous = start;
    for &point in chain.iter().chain(std::iter::once(&end)) {
        #[allow(clippy::cast_precision_loss)]
        let (dx, dy) = ((point.0 - previous.0) as f64, (point.1 - previous.1) as f64);
        length += (dx * dx + dy * dy).sqrt();
        previous = point;
    }
    #[allow(clippy::cast_possible_truncation)] // Lengths fit the coordinates.
    let length = length.round() as i64;
    length
}

/// Turn scanline stretches into paths in printing order: back and forth,
/// or all left to right when `monotonic`.
fn order_rows(
    rows: &[Row],
    frame: &Frame,
    monotonic: bool,
    flow: Flow,
    role: InfillRole,
) -> Vec<ExtrusionPath> {
    let mut paths = Vec::with_capacity(rows.iter().map(|(_, row)| row.len()).sum());
    for (index, (y, stretches)) in rows.iter().enumerate() {
        let backwards = !monotonic && index % 2 == 1;
        let line = |&(start, end): &(i64, i64)| {
            let (from, to) = if backwards {
                (end, start)
            } else {
                (start, end)
            };
            ExtrusionPath {
                points: vec![frame.turn_back(from, *y), frame.turn_back(to, *y)],
                flow,
                role,
                flow_ratio: 1.0,
            }
        };
        if backwards {
            paths.extend(stretches.iter().rev().map(line));
        } else {
            paths.extend(stretches.iter().map(line));
        }
    }
    paths
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Polygon, union};

    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(x0, y0),
            corner(x1, y0),
            corner(x1, y1),
            corner(x0, y1),
        ])])
    }

    fn settings(pattern: InfillPattern, density: f64, angle_deg: f64) -> InfillSettings {
        InfillSettings {
            pattern,
            density,
            angle_deg,
            alternate: false,
            flow: Flow::new(mm(0.45), mm(0.2)).expect("valid"),
            wall_overlap: 0.0,
        }
    }

    /// Layer `index` at the bed.
    fn at(index: usize) -> LayerPlace {
        LayerPlace {
            index,
            z: Coord::default(),
            last: false,
        }
    }

    fn total_length(paths: &[ExtrusionPath]) -> f64 {
        paths.iter().map(ExtrusionPath::length_mm).sum()
    }

    /// Y of each horizontal line, sorted.
    fn line_heights(paths: &[ExtrusionPath]) -> Vec<f64> {
        let mut heights: Vec<f64> = paths
            .iter()
            .map(|path| {
                assert_eq!(path.points[0].y, path.points[1].y);
                path.points[0].y.to_mm()
            })
            .collect();
        heights.sort_by(f64::total_cmp);
        heights
    }

    #[test]
    fn solid_lines_cover_the_area_edge_to_edge() {
        let square = rectangle(0.0, 0.0, 10.0, 10.0);
        let solid = settings(InfillPattern::Monotonic, 1.0, 0.0);

        let lines = fill_lines(&square, &solid, at(0), InfillRole::Top);

        let heights = line_heights(&lines);
        let spacing = solid.flow.spacing().to_mm();
        // First and last lines on the edges (one nanometre in), and no two
        // lines further apart than the spacing: the beads leave no gap.
        assert!(heights[0] < 1e-5 && heights[heights.len() - 1] > 10.0 - 1e-5);
        for pair in heights.windows(2) {
            assert!(pair[1] - pair[0] <= spacing + 1e-6);
            assert!(pair[1] - pair[0] > spacing * 0.95);
        }
        // Monotonic lines all run the same way, across the whole square.
        for line in &lines {
            assert!(line.points[0].x < line.points[1].x);
            assert!((line.length_mm() - 10.0).abs() < 1e-5);
        }
    }

    #[test]
    fn sparse_lines_follow_the_density_and_stack_between_layers() {
        let square = rectangle(0.0, 0.0, 20.0, 20.0);
        let sparse = settings(InfillPattern::Rectilinear, 0.2, 0.0);
        let shifted = rectangle(0.3, 0.3, 20.3, 20.3);

        let lines = fill_lines(&square, &sparse, at(0), InfillRole::Sparse);
        let other = fill_lines(&shifted, &sparse, at(2), InfillRole::Sparse);

        // Line spacing is the flow's spacing over the density.
        let pitch = sparse.flow.spacing().to_mm() / 0.2;
        let heights = line_heights(&lines);
        for pair in heights.windows(2) {
            assert!((pair[1] - pair[0] - pitch).abs() < 1e-5);
        }
        // Coverage matches the density within one line's worth.
        let covered = total_length(&lines) * sparse.flow.spacing().to_mm();
        assert!((covered / 400.0 - 0.2).abs() < 0.02);
        // Lines sit on the same grid on every layer.
        let other_heights = line_heights(&other);
        assert!(other_heights.iter().all(|height| {
            let steps = height / pitch;
            (steps - steps.round()).abs() < 1e-4
        }));
        // Back and forth: neighbouring lines run opposite ways.
        assert!(lines[0].points[0].x < lines[0].points[1].x);
        assert!(lines[1].points[0].x > lines[1].points[1].x);
    }

    #[test]
    fn lines_turn_with_the_angle_and_alternate() {
        let square = rectangle(0.0, 0.0, 10.0, 10.0);
        let mut diagonal = settings(InfillPattern::Rectilinear, 1.0, 45.0);
        diagonal.alternate = true;

        let even = fill_lines(&square, &diagonal, at(0), InfillRole::InternalSolid);
        let odd = fill_lines(&square, &diagonal, at(1), InfillRole::InternalSolid);

        let direction = |path: &ExtrusionPath| {
            let (dx, dy) = (
                path.points[1].x.to_mm() - path.points[0].x.to_mm(),
                path.points[1].y.to_mm() - path.points[0].y.to_mm(),
            );
            (dy / dx).abs()
        };
        let long = |path: &&ExtrusionPath| path.length_mm() > 1.0;
        assert!(
            even.iter()
                .filter(long)
                .all(|path| (direction(path) - 1.0).abs() < 1e-3)
        );
        // On odd layers the lines run at 135 degrees: still slope 1 in
        // size, but the other way.
        let signed = |path: &ExtrusionPath| {
            (path.points[1].x.units() - path.points[0].x.units()).signum()
                * (path.points[1].y.units() - path.points[0].y.units()).signum()
        };
        assert!(even.iter().filter(long).all(|path| signed(path) > 0));
        assert!(odd.iter().filter(long).all(|path| signed(path) < 0));
        // A solid diagonal fill of a square still covers its area.
        let covered = total_length(&even) * diagonal.flow.spacing().to_mm();
        assert!((covered - 100.0).abs() < 2.0);
    }

    #[test]
    fn grids_cross_and_holes_stay_empty() {
        let mut ring = rectangle(0.0, 0.0, 20.0, 20.0);
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        ring[0].holes.push(Polygon::new(vec![
            corner(5.0, 5.0),
            corner(5.0, 15.0),
            corner(15.0, 15.0),
            corner(15.0, 5.0),
        ]));
        let grid = settings(InfillPattern::Grid, 0.3, 0.0);

        let lines = fill_lines(&ring, &grid, at(0), InfillRole::Sparse);

        let horizontal = lines
            .iter()
            .filter(|path| path.points[0].y == path.points[1].y)
            .count();
        assert!(horizontal > 0 && horizontal < lines.len());
        // No line passes through the hole.
        let inside_hole = |point: &Point2| {
            let (x, y) = (point.x.to_mm(), point.y.to_mm());
            x > 5.0 + 1e-6 && x < 15.0 - 1e-6 && y > 5.0 + 1e-6 && y < 15.0 - 1e-6
        };
        for path in &lines {
            let middle = Point2::new(
                Coord::from_units((path.points[0].x.units() + path.points[1].x.units()) / 2),
                Coord::from_units((path.points[0].y.units() + path.points[1].y.units()) / 2),
            );
            assert!(!inside_hole(&middle));
        }
        // Each set is half as dense: the two sets cover the density.
        let covered = total_length(&lines) * grid.flow.spacing().to_mm();
        assert!((covered / 300.0 - 0.3).abs() < 0.03);
    }

    #[test]
    fn no_density_or_no_area_gives_no_lines() {
        let square = rectangle(0.0, 0.0, 10.0, 10.0);

        assert_eq!(
            fill_lines(
                &square,
                &settings(InfillPattern::Grid, 0.0, 0.0),
                at(0),
                InfillRole::Sparse
            ),
            Vec::<ExtrusionPath>::new()
        );
        assert_eq!(
            fill_lines(
                &[],
                &settings(InfillPattern::Grid, 0.5, 0.0),
                at(0),
                InfillRole::Sparse
            ),
            Vec::<ExtrusionPath>::new()
        );
    }

    #[test]
    fn surfaces_get_their_own_fills_and_reach_into_the_walls() {
        // Left half sparse, right half top, inside walls whose inner edge
        // is the 10 mm square.
        let infill_area = rectangle(0.0, 0.0, 10.0, 10.0);
        let surfaces = LayerSurfaces {
            sparse: rectangle(-1.0, -1.0, 5.0, 11.0),
            top: rectangle(5.0, -1.0, 11.0, 11.0),
            ..LayerSurfaces::default()
        };
        let mut top = settings(InfillPattern::Monotonic, 1.0, 0.0);
        top.wall_overlap = 0.25;
        let fill = SurfaceFill {
            sparse: settings(InfillPattern::Rectilinear, 0.2, 90.0),
            internal_solid: top,
            bridge: BridgeFill::like(top),
            bottom: top,
            top,
            ironing: IroningSettings::default(),
        };

        let lines = fill_surfaces(&infill_area, &[surfaces], &[fill], at(0));

        let first_top = lines
            .iter()
            .position(|path| path.role == InfillRole::Top)
            .expect("top lines");
        assert!(
            lines[..first_top]
                .iter()
                .all(|path| path.role == InfillRole::Sparse)
        );
        assert!(
            lines[first_top..]
                .iter()
                .all(|path| path.role == InfillRole::Top)
        );
        // Top lines run from x = 5 to the wall, whose inner edge they cross
        // by a quarter width less half a width: they end at 10 - 0.1125.
        let right = lines[first_top..]
            .iter()
            .flat_map(|path| &path.points)
            .map(|point| point.x.to_mm())
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((right - (10.0 - 0.1125)).abs() < 1e-5);
    }

    #[test]
    fn hairline_solid_strips_give_no_stubs() {
        // Inside walls whose inner edge is a 10 mm square: a solid strip
        // 0.1 mm wide along one wall, and a real 3 mm wide one.
        let infill_area = rectangle(0.0, 0.0, 10.0, 10.0);
        let solid = settings(InfillPattern::Monotonic, 1.0, 45.0);
        let fill = SurfaceFill {
            sparse: settings(InfillPattern::Rectilinear, 0.2, 45.0),
            internal_solid: solid,
            bridge: BridgeFill::like(solid),
            bottom: solid,
            top: solid,
            ironing: IroningSettings::default(),
        };
        let strip = |x1| LayerSurfaces {
            internal_solid: rectangle(-1.0, -1.0, x1, 11.0),
            ..LayerSurfaces::default()
        };

        let hairline = fill_surfaces(&infill_area, &[strip(0.1 + 0.225)], &[fill], at(0));
        let real = fill_surfaces(&infill_area, &[strip(3.0)], &[fill], at(0));

        assert_eq!(hairline, []);
        assert_ne!(real, []);
        let width = solid.flow.width().to_mm();
        assert!(real.iter().all(|path| path.length_mm() * 2.0 >= width));
    }

    /// The pieces of a path: each consecutive pair of its points.
    fn pieces(path: &ExtrusionPath) -> impl Iterator<Item = (Point2, Point2)> + '_ {
        path.points.windows(2).map(|pair| (pair[0], pair[1]))
    }

    #[test]
    fn zig_zags_join_every_line_of_a_square() {
        let square = rectangle(0.0, 0.0, 20.0, 20.0);
        let zigzag = settings(InfillPattern::ZigZag, 0.2, 0.0);
        let rectilinear = settings(InfillPattern::Rectilinear, 0.2, 0.0);

        let joined = fill_lines(&square, &zigzag, at(0), InfillRole::Sparse);
        let separate = fill_lines(&square, &rectilinear, at(0), InfillRole::Sparse);

        // One continuous path: the same lines, plus a link of one pitch up
        // the side between each pair.
        assert_eq!(joined.len(), 1);
        let pitch = zigzag.flow.spacing().to_mm() / 0.2;
        let links = f64::from(u32::try_from(separate.len() - 1).expect("few lines")) * pitch;
        assert!((joined[0].length_mm() - (total_length(&separate) + links)).abs() < 1e-4);
        // Links run along the square's sides.
        for (from, to) in pieces(&joined[0]).filter(|(from, to)| from.y != to.y) {
            assert_eq!(from.x, to.x);
            assert!(from.x.to_mm().abs() < 1e-9 || (from.x.to_mm() - 20.0).abs() < 1e-9);
        }
    }

    #[test]
    fn zig_zags_follow_the_outline_round_holes_and_stay_on_their_island() {
        let mut ring = rectangle(0.0, 0.0, 20.0, 20.0);
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        ring[0].holes.push(Polygon::new(vec![
            corner(6.0, 6.0),
            corner(6.0, 14.0),
            corner(14.0, 14.0),
            corner(14.0, 6.0),
        ]));
        let mut area = ring;
        area.extend(rectangle(30.0, 0.0, 40.0, 20.0));
        let zigzag = settings(InfillPattern::ZigZag, 0.25, 30.0);
        let rectilinear = settings(InfillPattern::Rectilinear, 0.25, 30.0);

        let joined = fill_lines(&area, &zigzag, at(0), InfillRole::Sparse);
        let lines = fill_lines(&area, &rectilinear, at(0), InfillRole::Sparse);

        // Joining only adds links: every line is still drawn.
        assert!(joined.len() < lines.len());
        assert!(total_length(&joined) > total_length(&lines));
        // No piece crosses the hole or the gap between the islands.
        let outside = |point: Point2| {
            let (x, y) = (point.x.to_mm(), point.y.to_mm());
            let in_hole = x > 6.0 + 1e-6 && x < 14.0 - 1e-6 && y > 6.0 + 1e-6 && y < 14.0 - 1e-6;
            let in_gap = x > 20.0 + 1e-6 && x < 30.0 - 1e-6;
            in_hole || in_gap
        };
        for (from, to) in joined.iter().flat_map(pieces) {
            let middle = Point2::new(
                Coord::from_units((from.x.units() + to.x.units()) / 2),
                Coord::from_units((from.y.units() + to.y.units()) / 2),
            );
            assert!(!outside(from) && !outside(middle), "{from:?} to {to:?}");
        }
    }

    #[test]
    fn sparse_slivers_are_left_empty() {
        // A square and, beside it, a strip narrower than a line.
        let mut infill_area = rectangle(0.0, 0.0, 10.0, 10.0);
        infill_area.extend(rectangle(12.0, 0.0, 12.6, 10.0));
        let surfaces = LayerSurfaces {
            sparse: infill_area.clone(),
            ..LayerSurfaces::default()
        };
        let sparse = settings(InfillPattern::ZigZag, 0.3, 90.0);
        let fill = SurfaceFill {
            sparse,
            internal_solid: sparse,
            bridge: BridgeFill::like(sparse),
            bottom: sparse,
            top: sparse,
            ironing: IroningSettings::default(),
        };

        let lines = fill_surfaces(&infill_area, &[surfaces], &[fill], at(0));

        assert_ne!(lines, []);
        let rightmost = lines
            .iter()
            .flat_map(|path| &path.points)
            .map(|point| point.x.to_mm())
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(rightmost < 10.0);
    }

    #[test]
    fn gyroid_covers_the_density_and_changes_with_height() {
        let square = rectangle(0.0, 0.0, 40.0, 40.0);
        let gyroid = settings(InfillPattern::Gyroid, 0.15, 0.0);
        let spacing = gyroid.flow.spacing().to_mm();

        // Over a period of heights the curves cover the density on
        // average, and every layer stays close to it.
        let period = spacing / 0.15 * GYROID_PERIOD_PER_PITCH;
        let coverages: Vec<f64> = (0..20)
            .map(|step| {
                let z = Coord::from_mm(period * f64::from(step) / 20.0).expect("in range");
                let lines = fill_lines(
                    &square,
                    &gyroid,
                    LayerPlace {
                        index: 0,
                        z,
                        last: false,
                    },
                    InfillRole::Sparse,
                );
                total_length(&lines) * spacing / 1600.0
            })
            .collect();

        let mean = coverages.iter().sum::<f64>() / 20.0;
        assert!((mean - 0.15).abs() < 0.015, "{coverages:?}");
        assert!(
            coverages
                .iter()
                .all(|coverage| (coverage - 0.15).abs() < 0.04)
        );
        assert!((coverages[0] - coverages[5]).abs() > 1e-6);
        // Every piece stays inside the square.
        let lines = fill_lines(&square, &gyroid, at(3), InfillRole::Sparse);
        for point in lines.iter().flat_map(|path| &path.points) {
            let (x, y) = (point.x.to_mm(), point.y.to_mm());
            assert!((-1e-6..=40.0 + 1e-6).contains(&x) && (-1e-6..=40.0 + 1e-6).contains(&y));
        }
    }

    #[test]
    fn concentric_loops_step_inwards() {
        let square = rectangle(0.0, 0.0, 10.0, 10.0);
        let concentric = settings(InfillPattern::Concentric, 1.0, 0.0);
        let spacing = concentric.flow.spacing().to_mm();

        let loops = fill_lines(&square, &concentric, at(0), InfillRole::Top);

        // Closed loops, outermost first, each a spacing inside the last.
        let count = f64::from(u32::try_from(loops.len()).expect("few loops"));
        assert!((count - (5.0 / spacing).ceil()).abs() < 1e-9);
        for (index, path) in loops.iter().enumerate() {
            assert_eq!(path.points.first(), path.points.last());
            let side = 10.0 - 2.0 * spacing * f64::from(u32::try_from(index).expect("few"));
            assert!((path.length_mm() - 4.0 * side).abs() < 1e-4);
        }
    }

    #[test]
    fn honeycomb_covers_the_density_inside_the_area() {
        let square = rectangle(0.0, 0.0, 40.0, 40.0);
        let honeycomb = settings(InfillPattern::Honeycomb, 0.2, 0.0);

        let lines = fill_lines(&square, &honeycomb, at(0), InfillRole::Sparse);

        let covered = total_length(&lines) * honeycomb.flow.spacing().to_mm() / 1600.0;
        assert!((covered - 0.2).abs() < 0.02, "{covered}");
        // The same on every layer.
        assert_eq!(
            lines,
            fill_lines(&square, &honeycomb, at(7), InfillRole::Sparse)
        );
        for point in lines.iter().flat_map(|path| &path.points) {
            let (x, y) = (point.x.to_mm(), point.y.to_mm());
            assert!((-1e-6..=40.0 + 1e-6).contains(&x) && (-1e-6..=40.0 + 1e-6).contains(&y));
        }
    }

    #[test]
    fn cubic_lines_run_three_ways_and_slide_with_height() {
        let square = rectangle(0.0, 0.0, 40.0, 40.0);
        let cubic = settings(InfillPattern::Cubic, 0.15, 0.0);
        let place = |z| LayerPlace {
            index: 0,
            z: Coord::from_mm(z).expect("in range"),
            last: false,
        };

        let low = fill_lines(&square, &cubic, place(0.0), InfillRole::Sparse);
        let high = fill_lines(&square, &cubic, place(1.0), InfillRole::Sparse);

        let covered = total_length(&low) * cubic.flow.spacing().to_mm() / 1600.0;
        assert!((covered - 0.15).abs() < 0.015, "{covered}");
        // Directions 0, 60 and 120 degrees, folded into [0, 180).
        let mut directions: Vec<i64> = low
            .iter()
            .filter(|path| path.length_mm() > 1.0)
            .map(|path| {
                let (from, to) = (path.points[0], path.points[1]);
                let angle = (to.y.to_mm() - from.y.to_mm())
                    .atan2(to.x.to_mm() - from.x.to_mm())
                    .to_degrees()
                    .rem_euclid(180.0);
                #[allow(clippy::cast_possible_truncation)]
                let rounded = angle.round() as i64 % 180;
                rounded
            })
            .collect();
        directions.sort_unstable();
        directions.dedup();
        assert_eq!(directions, [0, 60, 120]);
        // Horizontal lines rise by z / sqrt(2) between the two heights.
        let first_height = |paths: &[ExtrusionPath]| {
            paths
                .iter()
                .filter(|path| path.points[0].y == path.points[1].y)
                .map(|path| path.points[0].y.to_mm())
                .fold(f64::INFINITY, f64::min)
        };
        let pitch = cubic.flow.spacing().to_mm() / 0.15 * 3.0;
        let rise = (first_height(&high) - first_height(&low)).rem_euclid(pitch);
        assert!(
            (rise - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-5,
            "{rise}"
        );
    }

    #[test]
    fn patterns_parse_by_name() {
        assert_eq!("rectilinear".parse(), Ok(InfillPattern::Rectilinear));
        assert_eq!(" grid".parse(), Ok(InfillPattern::Grid));
        assert_eq!("zig-zag".parse(), Ok(InfillPattern::ZigZag));
        assert_eq!("gyroid".parse(), Ok(InfillPattern::Gyroid));
        assert_eq!("concentric".parse(), Ok(InfillPattern::Concentric));
        assert_eq!("honeycomb".parse(), Ok(InfillPattern::Honeycomb));
        assert_eq!("cubic".parse(), Ok(InfillPattern::Cubic));
        assert_eq!("adaptivecubic".parse(), Ok(InfillPattern::AdaptiveCubic));
        assert_eq!("supportcubic".parse(), Ok(InfillPattern::SupportCubic));
        assert_eq!("lightning".parse(), Ok(InfillPattern::Lightning));
        assert_eq!("line".parse(), Ok(InfillPattern::Rectilinear));
        assert_eq!("monotonicline".parse(), Ok(InfillPattern::Monotonic));
        assert_eq!("triangles".parse(), Ok(InfillPattern::Triangles));
        assert_eq!("tri-hexagon".parse(), Ok(InfillPattern::TriHexagon));
        assert_eq!("crosshatch".parse(), Ok(InfillPattern::CrossHatch));
        assert_eq!("hilbertcurve".parse(), Ok(InfillPattern::HilbertCurve));
        assert_eq!(
            "archimedeanchords".parse(),
            Ok(InfillPattern::ArchimedeanChords)
        );
        assert_eq!("octagramspiral".parse(), Ok(InfillPattern::OctagramSpiral));
        assert_eq!("3dhoneycomb".parse(), Ok(InfillPattern::Honeycomb3d));
        assert_eq!(
            "spirograph".parse::<InfillPattern>(),
            Err(PathError::UnknownInfillPattern {
                name: "spirograph".to_owned()
            })
        );
    }

    /// The lines running along the X axis.
    fn horizontal(paths: &[ExtrusionPath]) -> Vec<ExtrusionPath> {
        paths
            .iter()
            .filter(|path| path.points[0].y == path.points[path.points.len() - 1].y)
            .cloned()
            .collect()
    }

    #[test]
    fn triangles_and_tri_hexagon_lay_three_sets_one_shifted() {
        let square = rectangle(0.0, 0.0, 30.0, 30.0);
        let fill = |pattern| {
            fill_lines(
                &square,
                &settings(pattern, 0.2, 0.0),
                at(0),
                InfillRole::Sparse,
            )
        };

        let triangles = fill(InfillPattern::Triangles);
        let hexagons = fill(InfillPattern::TriHexagon);

        // A third of the lines run along X; the other two sets slant.
        let flat = line_heights(&horizontal(&triangles));
        assert!(
            flat.len() * 2 < triangles.len(),
            "{} {}",
            flat.len(),
            triangles.len()
        );
        let spacing = flat[1] - flat[0];
        let shifted = line_heights(&horizontal(&hexagons));
        let offset = (shifted[0] - flat[0]).rem_euclid(spacing);
        assert!((offset - spacing / 2.0).abs() < 1e-3, "{offset} {spacing}");
        // The same lines on every layer.
        let higher = LayerPlace {
            index: 1,
            z: mm(0.2),
            last: false,
        };
        let again = fill_lines(
            &square,
            &settings(InfillPattern::Triangles, 0.2, 0.0),
            higher,
            InfillRole::Sparse,
        );
        assert_eq!(again, triangles);
    }

    #[test]
    fn crosshatch_turns_every_block_of_layers() {
        let square = rectangle(0.0, 0.0, 20.0, 20.0);
        let crosshatch = settings(InfillPattern::CrossHatch, 0.15, 0.0);
        // The lines are about 2.7 mm apart, so blocks are that thick.
        let place = |z| LayerPlace {
            index: 0,
            z: mm(z),
            last: false,
        };
        let fill = |z| fill_lines(&square, &crosshatch, place(z), InfillRole::Sparse);

        assert_eq!(horizontal(&fill(1.0)).len(), fill(1.0).len());
        assert_eq!(horizontal(&fill(2.5)).len(), fill(2.5).len());
        assert_eq!(horizontal(&fill(4.0)), []);
        assert_eq!(horizontal(&fill(6.0)).len(), fill(6.0).len());
    }

    #[test]
    fn curve_patterns_cover_the_density() {
        let square = rectangle(0.0, 0.0, 20.0, 20.0);
        for pattern in [
            InfillPattern::HilbertCurve,
            InfillPattern::ArchimedeanChords,
            InfillPattern::OctagramSpiral,
        ] {
            let sparse = settings(pattern, 0.2, 0.0);

            let lines = fill_lines(&square, &sparse, at(0), InfillRole::Sparse);

            // Line length times spacing over the area is the density.
            let covered = total_length(&lines) * sparse.flow.spacing().to_mm() / 400.0;
            assert!((0.15..0.26).contains(&covered), "{pattern:?} {covered}");
        }
    }

    /// Sparse line length on each layer of a 60 mm square column, 30 mm
    /// tall, with a solid roof on its top five layers.
    fn column_sparse_lengths(pattern: InfillPattern) -> Vec<f64> {
        let layers = layerforge_core::fixed_layers(mm(30.0), mm(0.2), mm(0.2)).expect("valid");
        let roof = layers.len() - 5;
        let square = rectangle(0.0, 0.0, 60.0, 60.0);
        let walls: Vec<Walls> = layers
            .iter()
            .map(|_| Walls {
                loops: Vec::new(),
                infill_area: square.clone(),
                ..Walls::default()
            })
            .collect();
        let surfaces: Vec<Vec<LayerSurfaces>> = (0..layers.len())
            .map(|index| {
                let mut surfaces = LayerSurfaces::default();
                if index < roof {
                    surfaces.sparse.clone_from(&square);
                } else {
                    surfaces.internal_solid.clone_from(&square);
                }
                vec![surfaces]
            })
            .collect();
        let solid = settings(InfillPattern::Monotonic, 1.0, 0.0);
        let fill = SurfaceFill {
            sparse: settings(pattern, 0.2, 45.0),
            internal_solid: solid,
            bridge: BridgeFill::like(solid),
            bottom: solid,
            top: solid,
            ironing: IroningSettings::default(),
        };
        let fills = vec![vec![fill]; layers.len()];

        generate_layer_infill(&walls, &surfaces, &fills, &layers)
            .iter()
            .map(|paths| {
                let sparse: Vec<_> = paths
                    .iter()
                    .filter(|path| path.role == InfillRole::Sparse)
                    .cloned()
                    .collect();
                total_length(&sparse)
            })
            .collect()
    }

    #[test]
    fn lightning_holds_up_the_roof_and_thins_out_below() {
        let lengths = column_sparse_lengths(InfillPattern::Lightning);

        let under_roof = lengths.len() - 6;
        assert!(lengths[under_roof] > 0.0);
        assert!(lengths[0] < lengths[under_roof] / 2.0);
        // Alone, a layer has nothing to hold up.
        let square = rectangle(0.0, 0.0, 60.0, 60.0);
        let surfaces = LayerSurfaces {
            sparse: square.clone(),
            ..LayerSurfaces::default()
        };
        let fill = SurfaceFill {
            sparse: settings(InfillPattern::Lightning, 0.2, 45.0),
            internal_solid: settings(InfillPattern::Monotonic, 1.0, 0.0),
            bridge: BridgeFill::like(settings(InfillPattern::Monotonic, 1.0, 0.0)),
            bottom: settings(InfillPattern::Monotonic, 1.0, 0.0),
            top: settings(InfillPattern::Monotonic, 1.0, 0.0),
            ironing: IroningSettings::default(),
        };
        assert_eq!(fill_surfaces(&square, &[surfaces], &[fill], at(0)), []);
    }

    #[test]
    fn bridges_run_from_pillar_to_pillar() {
        // Two pillars, then a 20 by 6 mm deck spanning the 10 mm between
        // them, its middle a bridge.
        let layers = layerforge_core::fixed_layers(mm(0.4), mm(0.2), mm(0.2)).expect("valid");
        let deck = rectangle(0.0, 0.0, 20.0, 6.0);
        let pillars = union_regions(
            &rectangle(0.0, 0.0, 5.0, 6.0),
            &rectangle(15.0, 0.0, 20.0, 6.0),
        );
        let walls: Vec<Walls> = [&pillars, &deck]
            .into_iter()
            .map(|area| Walls {
                infill_area: area.clone(),
                ..Walls::default()
            })
            .collect();
        let below = LayerSurfaces {
            internal_solid: pillars.clone(),
            ..LayerSurfaces::default()
        };
        let above = LayerSurfaces {
            bridge: rectangle(5.0, 0.0, 15.0, 6.0),
            internal_solid: pillars,
            ..LayerSurfaces::default()
        };
        let solid = settings(InfillPattern::Monotonic, 1.0, 90.0);
        let fill = SurfaceFill {
            sparse: settings(InfillPattern::Rectilinear, 0.2, 45.0),
            internal_solid: solid,
            bridge: BridgeFill {
                flow_ratio: 0.95,
                ..BridgeFill::like(solid)
            },
            bottom: solid,
            top: solid,
            ironing: IroningSettings::default(),
        };

        let paths = generate_layer_infill(
            &walls,
            &[vec![below], vec![above.clone()]],
            &[vec![fill], vec![fill]],
            &layers,
        );

        // Aimed across the gap: along X, though solid infill runs along Y.
        let bridges: Vec<&ExtrusionPath> = paths[1]
            .iter()
            .filter(|path| path.role == InfillRole::Bridge)
            .collect();
        assert!(bridges.len() > 5, "{}", bridges.len());
        for path in &bridges {
            assert!((path.flow_ratio - 0.95).abs() < 1e-12);
            let (first, last) = (path.points[0], path.points[path.points.len() - 1]);
            assert_eq!(first.y, last.y, "{path:?}");
        }
        // Alone, with nothing below to aim at, a bridge keeps its angle.
        let alone = fill_surfaces(&deck, &[above], &[fill], at(1));
        for path in alone.iter().filter(|path| path.role == InfillRole::Bridge) {
            assert_eq!(path.points[0].x, path.points[path.points.len() - 1].x);
        }
    }

    #[test]
    fn graded_cubic_is_densest_near_the_surfaces_it_follows() {
        let support = column_sparse_lengths(InfillPattern::SupportCubic);
        let adaptive = column_sparse_lengths(InfillPattern::AdaptiveCubic);
        let cubic = column_sparse_lengths(InfillPattern::Cubic);

        let under_roof = support.len() - 6;
        let middle = support.len() / 2;
        // Support cubic matches plain cubic under the roof and thins out
        // below it; adaptive also thickens towards the bed and the sides.
        assert!((support[under_roof] - cubic[under_roof]).abs() < cubic[under_roof] * 0.05);
        assert!(support[0] < support[under_roof] * 0.6);
        assert!((adaptive[0] - cubic[0]).abs() < cubic[0] * 0.05);
        assert!(adaptive[middle] < adaptive[0] * 0.8);
        assert!(adaptive[middle] > support[middle]);
    }
}
