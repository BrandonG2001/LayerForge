//! Keeping travel from crossing walls.
//!
//! A travel that would leave the part and come back in, or cross a hole,
//! is routed along the wall it would cross instead, the shorter way round,
//! so the nozzle never drags over the outside of a wall. The same crossing
//! test tells whether a travel stays inside the infill, where a retraction
//! can be left out.
//!
//! Boundaries are closed rings: counter-clockwise round material,
//! clockwise round a hole in it. A travel's crossings with a ring, taken in
//! order, alternate between leaving and entering the material, so from a
//! start in the material every pair of crossings marks a stretch outside
//! it, which is replaced by a walk along the ring.

use layerforge_core::{Point2, Polygon};

/// How far a travel may go out of its way to keep from crossing walls.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum DetourLimit {
    /// Any detour.
    #[default]
    Unlimited,
    /// At most this many mm longer than the straight travel.
    Length(f64),
    /// At most this share of the straight travel longer, such as 0.5.
    Share(f64),
}

/// A point in mm.
type Xy = [f64; 2];

/// Ends closer than this share of a travel to a ring count as on it, not
/// crossing it.
const END_SHARE: f64 = 1e-9;
/// How far along a travel, in mm, its start's side of a ring is tested, so
/// a start on the ring takes the side the travel heads into.
const PROBE_MM: f64 = 1e-3;

/// One closed boundary in mm.
#[derive(Debug, Clone)]
struct Ring {
    points: Vec<Xy>,
    /// Distance along the ring to each point, then the ring's length.
    along: Vec<f64>,
    /// Lowest and highest corner of its bounds.
    low: Xy,
    high: Xy,
    /// Whether the material is inside the ring (counter-clockwise).
    material_inside: bool,
}

impl Ring {
    fn new(polygon: &Polygon) -> Option<Self> {
        let points: Vec<Xy> = polygon
            .points()
            .iter()
            .map(|point| [point.x.to_mm(), point.y.to_mm()])
            .collect();
        if points.len() < 3 {
            return None;
        }
        let mut along = Vec::with_capacity(points.len() + 1);
        let mut total = 0.0;
        let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for (index, &point) in points.iter().enumerate() {
            along.push(total);
            total += distance(point, points[(index + 1) % points.len()]);
            low = [low[0].min(point[0]), low[1].min(point[1])];
            high = [high[0].max(point[0]), high[1].max(point[1])];
        }
        along.push(total);
        Some(Self {
            points,
            along,
            low,
            high,
            material_inside: polygon.signed_area_mm2() > 0.0,
        })
    }

    /// Whether the segment's bounds meet the ring's.
    fn near(&self, from: Xy, to: Xy) -> bool {
        from[0].min(to[0]) <= self.high[0]
            && from[0].max(to[0]) >= self.low[0]
            && from[1].min(to[1]) <= self.high[1]
            && from[1].max(to[1]) >= self.low[1]
    }

    /// Whether `point` is inside the ring, by counting the edges a ray to
    /// its right crosses.
    fn encloses(&self, point: Xy) -> bool {
        let mut inside = false;
        let count = self.points.len();
        for index in 0..count {
            let (a, b) = (self.points[index], self.points[(index + 1) % count]);
            if (a[1] > point[1]) != (b[1] > point[1]) {
                let x = a[0] + (point[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
                if x > point[0] {
                    inside = !inside;
                }
            }
        }
        inside
    }

    /// Whether `point` is on the material's side of the ring.
    fn in_material(&self, point: Xy) -> bool {
        self.encloses(point) == self.material_inside
    }

    /// Where the segment crosses the ring, strictly between its ends, in
    /// order along it.
    fn crossings(&self, from: Xy, to: Xy, found: &mut Vec<Crossing>) {
        found.clear();
        let travel = [to[0] - from[0], to[1] - from[1]];
        let count = self.points.len();
        for edge in 0..count {
            let (a, b) = (self.points[edge], self.points[(edge + 1) % count]);
            let side = [b[0] - a[0], b[1] - a[1]];
            let denominator = cross(travel, side);
            if denominator.abs() < 1e-12 {
                continue;
            }
            let offset = [a[0] - from[0], a[1] - from[1]];
            let share = cross(offset, side) / denominator;
            let on_edge = cross(offset, travel) / denominator;
            // `[0, 1)` along the edge counts a crossing at a corner once.
            if share > END_SHARE && share < 1.0 - END_SHARE && (0.0..1.0).contains(&on_edge) {
                found.push(Crossing {
                    share,
                    edge,
                    at: [a[0] + side[0] * on_edge, a[1] + side[1] * on_edge],
                    along: self.along[edge] + on_edge * (self.along[edge + 1] - self.along[edge]),
                });
            }
        }
        found.sort_by(|a, b| a.share.total_cmp(&b.share));
    }

    /// The walk along the ring from crossing `entry` to `exit`, the shorter
    /// way round, ends included.
    fn walk(&self, entry: &Crossing, exit: &Crossing) -> Vec<Xy> {
        let count = self.points.len();
        let length = self.along[count];
        let forward = (exit.along - entry.along).rem_euclid(length);
        let (first, last) = (entry.edge, exit.edge);
        let mut path = vec![entry.at];
        if forward <= length - forward {
            // Forward passes the corners after the entry's edge, up to and
            // including the exit edge's first corner.
            let corners = if first == last {
                if exit.along >= entry.along { 0 } else { count }
            } else {
                (last + count - first) % count
            };
            path.extend((1..=corners).map(|step| self.points[(first + step) % count]));
        } else {
            // Backward passes the entry edge's first corner and those
            // before it, down to the corner after the exit's edge.
            let corners = if first == last {
                if entry.along >= exit.along { 0 } else { count }
            } else {
                (first + count - last) % count
            };
            path.extend((0..corners).map(|step| self.points[(first + count - step) % count]));
        }
        path.push(exit.at);
        path
    }
}

/// Where a travel crosses a ring.
#[derive(Debug, Clone, Copy)]
struct Crossing {
    /// How far along the travel, from 0 to 1.
    share: f64,
    /// The ring's edge crossed.
    edge: usize,
    /// The point crossed, in mm.
    at: Xy,
    /// Distance along the ring to it.
    along: f64,
}

/// A layer's boundaries, for routing travel and telling whether it crosses
/// them.
#[derive(Debug, Clone, Default)]
pub(crate) struct Boundaries {
    rings: Vec<Ring>,
}

impl Boundaries {
    /// Boundaries from closed rings, counter-clockwise round material.
    pub(crate) fn new(polygons: &[Polygon]) -> Self {
        Self {
            rings: polygons.iter().filter_map(Ring::new).collect(),
        }
    }

    /// Whether the travel from `from` to `to` stays inside the areas the
    /// boundaries enclose: crossing none of them, with its middle inside
    /// an odd number of rings (inside an outline and outside its holes).
    pub(crate) fn holds(&self, from: Point2, to: Point2) -> bool {
        let (from, to) = (mm(from), mm(to));
        let middle = [f64::midpoint(from[0], to[0]), f64::midpoint(from[1], to[1])];
        let mut found = Vec::new();
        let mut inside = false;
        for ring in &self.rings {
            if ring.near(from, to) {
                ring.crossings(from, to, &mut found);
                if !found.is_empty() {
                    return false;
                }
            }
            inside ^= ring.encloses(middle);
        }
        inside
    }

    /// Points to pass through on the way from `from` to `to` so the
    /// travel never leaves the material to come back in, nor crosses a
    /// hole; none to go straight, also when the detour is longer than
    /// `limit` allows.
    pub(crate) fn route(&self, from: Point2, to: Point2, limit: DetourLimit) -> Vec<Point2> {
        let (start, end) = (mm(from), mm(to));
        let straight = distance(start, end);
        if straight <= 0.0 {
            return Vec::new();
        }
        let probe_share = (PROBE_MM / straight).min(0.5);
        let probe = [
            start[0] + (end[0] - start[0]) * probe_share,
            start[1] + (end[1] - start[1]) * probe_share,
        ];
        // Each detour: where it starts and ends along the travel, and the
        // walk.
        let mut detours: Vec<(f64, f64, Vec<Xy>)> = Vec::new();
        let mut found = Vec::new();
        for ring in &self.rings {
            if !ring.near(start, end) {
                continue;
            }
            ring.crossings(start, end, &mut found);
            if found.is_empty() {
                continue;
            }
            let skip = usize::from(!ring.in_material(probe));
            for pair in found[skip..].chunks_exact(2) {
                detours.push((pair[0].share, pair[1].share, ring.walk(&pair[0], &pair[1])));
            }
        }
        if detours.is_empty() {
            return Vec::new();
        }
        detours.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut waypoints: Vec<Xy> = Vec::new();
        let mut reached = 0.0;
        for (entry, exit, walk) in detours {
            // Rings do not overlap, but a detour inside another one's
            // stretch is already passed.
            if entry < reached {
                continue;
            }
            waypoints.extend(walk);
            reached = exit;
        }
        let travelled: f64 = std::iter::once(start)
            .chain(waypoints.iter().copied())
            .chain(std::iter::once(end))
            .collect::<Vec<_>>()
            .windows(2)
            .map(|pair| distance(pair[0], pair[1]))
            .sum();
        let allowed = match limit {
            DetourLimit::Unlimited => f64::INFINITY,
            DetourLimit::Length(length) => length,
            DetourLimit::Share(share) => share * straight,
        };
        if travelled - straight > allowed {
            return Vec::new();
        }
        waypoints
            .into_iter()
            .filter_map(|point| Point2::from_mm(point[0], point[1]).ok())
            .collect()
    }
}

fn mm(point: Point2) -> Xy {
    [point.x.to_mm(), point.y.to_mm()]
}

fn distance(a: Xy, b: Xy) -> f64 {
    (b[0] - a[0]).hypot(b[1] - a[1])
}

fn cross(a: Xy, b: Xy) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(x: f64, y: f64) -> Point2 {
        Point2::from_mm(x, y).expect("in range")
    }

    fn ring(points: &[(f64, f64)]) -> Polygon {
        Polygon::new(points.iter().map(|&(x, y)| at(x, y)).collect())
    }

    /// A U shape, counter-clockwise: 30 wide, 20 tall, with a 10 wide
    /// notch from the top down to y = 5.
    fn u_shape() -> Polygon {
        ring(&[
            (0.0, 0.0),
            (30.0, 0.0),
            (30.0, 20.0),
            (20.0, 20.0),
            (20.0, 5.0),
            (10.0, 5.0),
            (10.0, 20.0),
            (0.0, 20.0),
        ])
    }

    fn mm_points(points: &[Point2]) -> Vec<(f64, f64)> {
        points
            .iter()
            .map(|point| {
                let round = |value: f64| (value * 1000.0).round() / 1000.0;
                (round(point.x.to_mm()), round(point.y.to_mm()))
            })
            .collect()
    }

    #[test]
    fn travel_across_a_notch_goes_round_it() {
        let boundaries = Boundaries::new(&[u_shape()]);

        let route = boundaries.route(at(5.0, 15.0), at(25.0, 15.0), DetourLimit::Unlimited);

        // Out of the left arm at x = 10, down round the notch's bottom
        // corners, and back in at x = 20.
        assert_eq!(
            mm_points(&route),
            [(10.0, 15.0), (10.0, 5.0), (20.0, 5.0), (20.0, 15.0)]
        );
        assert!(!boundaries.holds(at(5.0, 15.0), at(25.0, 15.0)));
    }

    #[test]
    fn travel_inside_or_between_parts_goes_straight() {
        let boundaries =
            Boundaries::new(&[u_shape(), ring(&[(40.0, 0.0), (50.0, 0.0), (50.0, 10.0)])]);

        assert_eq!(
            boundaries.route(at(5.0, 2.0), at(25.0, 2.0), DetourLimit::Unlimited),
            Vec::<Point2>::new()
        );
        assert!(boundaries.holds(at(5.0, 2.0), at(25.0, 2.0)));
        // Outside every area, or with no areas, nothing is held.
        assert!(!boundaries.holds(at(32.0, 2.0), at(38.0, 2.0)));
        assert!(!Boundaries::default().holds(at(5.0, 2.0), at(25.0, 2.0)));
        // From one part to another the walls must be crossed.
        assert_eq!(
            boundaries.route(at(25.0, 2.0), at(48.0, 2.0), DetourLimit::Unlimited),
            Vec::<Point2>::new()
        );
    }

    #[test]
    fn travel_goes_round_holes_the_shorter_way() {
        // A 40 by 40 square with a 10 by 10 hole (clockwise) at its middle,
        // nearer the top.
        let outline = ring(&[(0.0, 0.0), (40.0, 0.0), (40.0, 40.0), (0.0, 40.0)]);
        let hole = ring(&[(15.0, 18.0), (15.0, 28.0), (25.0, 28.0), (25.0, 18.0)]);
        let boundaries = Boundaries::new(&[outline, hole]);

        let route = boundaries.route(at(5.0, 25.0), at(35.0, 25.0), DetourLimit::Unlimited);

        // Over the top: 3 + 10 + 3 beats 7 + 10 + 7 underneath.
        assert_eq!(
            mm_points(&route),
            [(15.0, 25.0), (15.0, 28.0), (25.0, 28.0), (25.0, 25.0)]
        );
    }

    #[test]
    fn long_detours_are_refused() {
        let boundaries = Boundaries::new(&[u_shape()]);
        let travel = (at(5.0, 15.0), at(25.0, 15.0));

        // The detour adds 20 mm to the 20 mm travel.
        let short = boundaries.route(travel.0, travel.1, DetourLimit::Length(19.0));
        let enough = boundaries.route(travel.0, travel.1, DetourLimit::Share(1.0));

        assert_eq!(short, Vec::<Point2>::new());
        assert_eq!(enough.len(), 4);
    }

    #[test]
    fn starts_on_a_wall_take_the_side_they_head_into() {
        let boundaries = Boundaries::new(&[u_shape()]);

        // From the notch's left wall, out across the notch and back in.
        let route = boundaries.route(at(10.0, 15.0), at(25.0, 15.0), DetourLimit::Unlimited);
        // From inside to a point on the wall: no crossing in between.
        let onto = boundaries.route(at(5.0, 15.0), at(10.0, 15.0), DetourLimit::Unlimited);

        assert!(route.is_empty(), "{:?}", mm_points(&route));
        assert_eq!(onto, Vec::<Point2>::new());
    }
}
