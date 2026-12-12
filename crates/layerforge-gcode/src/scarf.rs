//! Scarf seams: hiding where a wall loop starts and ends by sloping the
//! join instead of butting it.
//!
//! An ordinary loop starts and ends at the same point, leaving a bump or a
//! gap there. A scarfed loop starts with the nozzle low and a thin bead,
//! rising along the first stretch (the ramp) until it reaches the layer's
//! top and the full bead. After going round, it passes over the ramp once
//! more at the layer's top, its bead thinning as the ramp's thickens, so
//! the two add up to one even layer and the seam is spread along the ramp.

use layerforge_core::{Coord, Point2};

use crate::Extrusion;

/// Which wall loops get scarf seams, and their shape.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScarfSettings {
    /// Length of the ramp in mm, or `None` to ramp along the whole loop.
    pub length: Option<f64>,
    /// How many even steps the ramp rises in; at least one.
    pub steps: usize,
    /// The bead's height where the ramp starts, as a share of the layer's
    /// height, from 0 to 1.
    pub start_height: f64,
    /// Whether loops round holes get scarfs too, not only those round the
    /// part.
    pub holes: bool,
    /// Whether inner walls get scarfs too, not only the outer wall.
    pub inner_walls: bool,
    /// Only loops whose seam corner is at least this many degrees (180
    /// for straight on) get scarfs; sharper corners hide their seams.
    /// `None` scarfs every loop.
    pub min_corner_deg: Option<f64>,
    /// Scales the plastic laid on the ramp and on the pass over it.
    pub flow_ratio: f64,
    /// Loops whose seam hangs out past the layer below by at least this
    /// share of the wall's width get no scarf, `None` to scarf them all.
    /// Takes an [`crate::OverhangBand`] of this share to see.
    pub max_overhang: Option<f64>,
}

/// How fast the sloped parts of a scarf, the ramp and the pass over it,
/// print.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ScarfSpeed {
    /// A share of the wall's own speed: 1 for the same.
    Share(f64),
    /// A speed in mm/s; zero for the wall's own.
    Fixed(f64),
}

impl Default for ScarfSpeed {
    /// The wall's own speed.
    fn default() -> Self {
        Self::Share(1.0)
    }
}

impl ScarfSpeed {
    /// The speed in mm/s for a wall printing at `wall`.
    pub(crate) fn of(self, wall: f64) -> f64 {
        match self {
            Self::Share(share) if share > 0.0 => wall * share,
            Self::Fixed(speed) if speed > 0.0 => speed,
            Self::Share(_) | Self::Fixed(_) => wall,
        }
    }
}

impl Default for ScarfSettings {
    /// A 20 mm ramp in 10 steps from nothing, on outer walls round the
    /// part, whatever their corners.
    fn default() -> Self {
        Self {
            length: Some(20.0),
            steps: 10,
            start_height: 0.0,
            holes: false,
            inner_walls: false,
            min_corner_deg: None,
            flow_ratio: 1.0,
            max_overhang: None,
        }
    }
}

impl ScarfSettings {
    /// Whether a wall loop `depth` walls in, round a hole or not, gets a
    /// scarf.
    pub(crate) fn applies(&self, depth: usize, hole: bool) -> bool {
        (depth == 0 || self.inner_walls) && (!hole || self.holes)
    }
}

/// A closed wall loop with a scarf seam, or `None` to leave it as it is:
/// a loop too short, or whose seam corner is too sharp.
///
/// # Arguments
///
/// * `wall` - A closed loop, ending where it starts, printed at its full
///   height.
/// * `settings` - The scarf's shape.
pub(crate) fn scarf(wall: &Extrusion, settings: &ScarfSettings) -> Option<Extrusion> {
    let points = &wall.points;
    if points.len() < 4 || points.first() != points.last() {
        return None;
    }
    if let Some(min_corner) = settings.min_corner_deg {
        if seam_corner_deg(points) < min_corner {
            return None;
        }
    }
    let along = distances(points);
    let total = *along.last()?;
    let ramp = settings.length.map_or(total, |length| length.min(total));
    if ramp <= 0.0 {
        return None;
    }
    let height = wall.height.to_mm();
    let start = settings.start_height.clamp(0.0, 1.0);
    // The bead's height on the ramp, at a share of the way along it.
    let rising = |share: f64| height * (start + (1.0 - start) * share);
    // Distances along the loop where points go: every corner, and each
    // step of the ramp.
    let steps = settings.steps.max(1);
    // Step counts are small, so they are exact as `f64`.
    #[expect(clippy::cast_precision_loss)]
    let step_marks = (1..steps).map(|step| ramp * step as f64 / steps as f64);
    let mut ramp_marks: Vec<f64> = along
        .iter()
        .copied()
        .filter(|&distance| distance < ramp)
        .chain(step_marks)
        .chain(std::iter::once(ramp))
        .collect();
    ramp_marks.sort_by(f64::total_cmp);
    ramp_marks.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let point_count = ramp_marks.len() * 2 + points.len();
    let mut sloped = Extrusion {
        points: Vec::with_capacity(point_count),
        widths: Vec::with_capacity(point_count),
        heights: Vec::with_capacity(point_count),
        lowered: Vec::with_capacity(point_count),
        ..wall.clone()
    };
    let mut push = |distance: f64, bead: f64, lowered: f64| {
        let (point, width) = locate(wall, &along, distance);
        sloped.points.push(point);
        sloped.widths.push(width);
        sloped.heights.push(mm(bead));
        sloped.lowered.push(mm(lowered));
    };
    // Up the ramp, the nozzle as far below the top as the bead is thin;
    // the bead heights, which set the plastic laid, take the flow ratio.
    let ratio = settings.flow_ratio;
    for &distance in &ramp_marks {
        let bead = rising(distance / ramp);
        push(distance, bead * ratio, height - bead);
    }
    // Round the rest of the loop at full height.
    for &distance in along.iter().filter(|&&distance| distance > ramp) {
        push(distance, height, 0.0);
    }
    // Over the ramp again at the top, filling what it left.
    for &distance in &ramp_marks {
        push(
            total + distance,
            (height - rising(distance / ramp)) * ratio,
            0.0,
        );
    }
    Some(sloped)
}

/// Distance along the line to each of its points, in mm.
fn distances(points: &[Point2]) -> Vec<f64> {
    let mut total = 0.0;
    let mut along = Vec::with_capacity(points.len());
    along.push(0.0);
    for pair in points.windows(2) {
        total += length(pair[0], pair[1]);
        along.push(total);
    }
    along
}

/// The point and bead width `distance` mm along a closed loop, going round
/// again past its end.
fn locate(wall: &Extrusion, along: &[f64], distance: f64) -> (Point2, Coord) {
    let total = along.last().copied().unwrap_or_default();
    let distance = if distance > total + 1e-9 {
        distance - total
    } else {
        distance
    };
    // The segment the distance falls in: the last point at or before it.
    let index = along
        .partition_point(|&mark| mark <= distance + 1e-9)
        .saturating_sub(1)
        .min(along.len().saturating_sub(2));
    let span = along[index + 1] - along[index];
    let share = if span > 0.0 {
        ((distance - along[index]) / span).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (from, to) = (wall.points[index], wall.points[index + 1]);
    let blend = |a: Coord, b: Coord| {
        let (a, b) = (a.to_mm(), b.to_mm());
        a + (b - a) * share
    };
    let point = Point2::from_mm(blend(from.x, to.x), blend(from.y, to.y)).unwrap_or(from);
    let width = mm(blend(wall.width_at(index), wall.width_at(index + 1)));
    (point, width)
}

/// The corner at a closed loop's seam in degrees: 180 straight on, less
/// the sharper it turns.
fn seam_corner_deg(points: &[Point2]) -> f64 {
    let count = points.len() - 1;
    let (before, seam, after) = (points[count - 1], points[0], points[1]);
    let incoming = [
        before.x.to_mm() - seam.x.to_mm(),
        before.y.to_mm() - seam.y.to_mm(),
    ];
    let outgoing = [
        after.x.to_mm() - seam.x.to_mm(),
        after.y.to_mm() - seam.y.to_mm(),
    ];
    let cross = incoming[0] * outgoing[1] - incoming[1] * outgoing[0];
    let dot = incoming[0] * outgoing[0] + incoming[1] * outgoing[1];
    cross.abs().atan2(dot).to_degrees()
}

fn length(a: Point2, b: Point2) -> f64 {
    (b.x.to_mm() - a.x.to_mm()).hypot(b.y.to_mm() - a.y.to_mm())
}

/// A length in mm as a coordinate; scarf lengths are always in range.
fn mm(value: f64) -> Coord {
    Coord::from_mm(value).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Feature;

    fn at(x: f64, y: f64) -> Point2 {
        Point2::from_mm(x, y).expect("in range")
    }

    /// A closed 10 by 10 square loop starting at its corner.
    fn square() -> Extrusion {
        Extrusion {
            points: vec![
                at(0.0, 0.0),
                at(10.0, 0.0),
                at(10.0, 10.0),
                at(0.0, 10.0),
                at(0.0, 0.0),
            ],
            width: Coord::from_mm(0.4).expect("in range"),
            widths: Vec::new(),
            heights: Vec::new(),
            lowered: Vec::new(),
            height: Coord::from_mm(0.2).expect("in range"),
            feature: Feature::OuterWall,
            flow_ratio: 1.0,
            overhang: None,
            filament: 0,
            flushable: false,
        }
    }

    fn mm_of(values: &[Coord]) -> Vec<f64> {
        values
            .iter()
            .map(|value| (value.to_mm() * 1000.0).round() / 1000.0)
            .collect()
    }

    #[test]
    fn the_ramp_rises_and_is_filled_on_the_way_round() {
        let settings = ScarfSettings {
            length: Some(15.0),
            steps: 3,
            ..ScarfSettings::default()
        };

        let sloped = scarf(&square(), &settings).expect("scarfed");

        // Up the ramp at 0, 5, 10 (a corner) and 15; round past 20 and 30
        // to 40; then over the ramp again.
        let xs: Vec<(f64, f64)> = sloped
            .points
            .iter()
            .map(|point| (point.x.to_mm(), point.y.to_mm()))
            .collect();
        assert_eq!(
            xs,
            [
                (0.0, 0.0),
                (5.0, 0.0),
                (10.0, 0.0),
                (10.0, 5.0),
                (10.0, 10.0),
                (0.0, 10.0),
                (0.0, 0.0),
                (0.0, 0.0),
                (5.0, 0.0),
                (10.0, 0.0),
                (10.0, 5.0),
            ]
        );
        assert_eq!(
            mm_of(&sloped.heights),
            [
                0.0, 0.067, 0.133, 0.2, 0.2, 0.2, 0.2, 0.2, 0.133, 0.067, 0.0
            ]
        );
        assert_eq!(
            mm_of(&sloped.lowered),
            [0.2, 0.133, 0.067, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        );
        assert_eq!(sloped.widths.len(), sloped.points.len());
    }

    #[test]
    fn a_whole_loop_ramp_starts_part_way_up() {
        let settings = ScarfSettings {
            length: None,
            steps: 1,
            start_height: 0.5,
            ..ScarfSettings::default()
        };

        let sloped = scarf(&square(), &settings).expect("scarfed");

        // Corners at 0, 10, 20, 30 and 40 rising from half height, then
        // round again filling the rest.
        assert_eq!(
            mm_of(&sloped.heights),
            [0.1, 0.125, 0.15, 0.175, 0.2, 0.1, 0.075, 0.05, 0.025, 0.0]
        );
    }

    #[test]
    fn the_flow_ratio_scales_the_scarf_but_not_its_slope() {
        let settings = ScarfSettings {
            length: Some(15.0),
            steps: 3,
            flow_ratio: 0.5,
            ..ScarfSettings::default()
        };

        let sloped = scarf(&square(), &settings).expect("scarfed");

        assert_eq!(
            mm_of(&sloped.heights),
            [
                0.0, 0.033, 0.067, 0.1, 0.2, 0.2, 0.2, 0.1, 0.067, 0.033, 0.0
            ]
        );
        assert_eq!(mm_of(&sloped.lowered)[..4], [0.2, 0.133, 0.067, 0.0]);
    }

    #[test]
    fn sharp_seams_and_open_lines_are_left_alone() {
        let conditional = ScarfSettings {
            min_corner_deg: Some(155.0),
            ..ScarfSettings::default()
        };
        let mut open = square();
        open.points.pop();

        // The square's seam is a right angle.
        assert!((seam_corner_deg(&square().points) - 90.0).abs() < 1e-9);
        assert_eq!(scarf(&square(), &conditional), None);
        assert_eq!(scarf(&open, &ScarfSettings::default()), None);
    }

    #[test]
    fn holes_and_inner_walls_follow_the_settings() {
        let settings = ScarfSettings::default();
        let everything = ScarfSettings {
            holes: true,
            inner_walls: true,
            ..settings
        };

        assert!(settings.applies(0, false));
        assert!(!settings.applies(0, true));
        assert!(!settings.applies(1, false));
        assert!(everything.applies(2, true));
    }
}
