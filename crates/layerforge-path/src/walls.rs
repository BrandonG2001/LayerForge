//! Classic walls: closed loops of constant width, each an inward offset of
//! the one outside it.

use layerforge_core::{Coord, ExPolygon, OffsetJoin, Point2, Polygon, offset};
use rayon::prelude::*;

use crate::Flow;

/// How many walls to print and with which flows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WallSettings {
    /// Number of walls, counting the outer one. Zero prints none.
    pub loops: usize,
    /// Flow of the outer wall, the one seen on the finished part.
    pub outer: Flow,
    /// Flow of every wall inside it.
    pub inner: Flow,
}

/// One closed wall line.
#[derive(Debug, Clone, PartialEq)]
pub struct WallLoop {
    /// The line the nozzle follows: counter-clockwise around an outline,
    /// clockwise around a hole. Once seams are placed it starts at the
    /// seam.
    pub path: Polygon,
    /// How many walls lie outside this one: 0 for the outer wall.
    pub depth: usize,
    /// The bead laid along the path.
    pub flow: Flow,
}

impl WallLoop {
    /// Where printing the loop starts and ends: its first point.
    ///
    /// # Returns
    ///
    /// The first point of the path, or `None` for an empty path.
    #[must_use]
    pub fn seam(&self) -> Option<Point2> {
        self.path.points().first().copied()
    }
}

/// The walls of a region and the area they leave inside for infill.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Walls {
    /// Every wall loop, outermost first.
    pub loops: Vec<WallLoop>,
    /// The area inside the innermost wall's bead.
    pub infill_area: Vec<ExPolygon>,
}

/// Generate the walls of one region of one layer.
///
/// The outer wall's bead touches the region's outline; each further wall
/// is one spacing further in. Parts too narrow for a wall get none, and
/// walls stop early where the region runs out of room.
///
/// # Arguments
///
/// * `area` - The region, as sliced.
/// * `settings` - Wall count and flows.
///
/// # Returns
///
/// The wall loops and the infill area inside them.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, union};
/// use layerforge_path::{Flow, WallSettings, generate_walls};
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let corner = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = union(&[Polygon::new(vec![
///     corner(0.0, 0.0), corner(10.0, 0.0), corner(10.0, 10.0), corner(0.0, 10.0),
/// ])]);
/// let flow = Flow::new(mm(0.4), mm(0.2))?;
/// let settings = WallSettings { loops: 2, outer: flow, inner: flow };
///
/// let walls = generate_walls(&square, &settings);
///
/// assert_eq!(walls.loops.len(), 2);
/// // The outer wall runs half a line width inside the 10 mm square.
/// assert!((walls.loops[0].path.length_mm() - 4.0 * 9.6).abs() < 1e-6);
/// # Ok::<(), layerforge_path::PathError>(())
/// ```
#[must_use]
pub fn generate_walls(area: &[ExPolygon], settings: &WallSettings) -> Walls {
    if settings.loops == 0 {
        return Walls {
            loops: Vec::new(),
            infill_area: area.to_vec(),
        };
    }
    let mut loops = Vec::new();
    let mut flow = settings.outer;
    // The centre line of the current wall: the outer wall's bead edge
    // touches the outline.
    let mut centre = inset(area, half(flow.width()));
    for depth in 0..settings.loops {
        if depth > 0 {
            // Neighbouring walls sit half of each one's spacing apart.
            let step = half(flow.spacing()).units() + half(settings.inner.spacing()).units();
            let next = inset(&centre, Coord::from_units(step));
            if next.is_empty() {
                break;
            }
            centre = next;
            flow = settings.inner;
        }
        if centre.is_empty() {
            break;
        }
        loops.extend(centre.iter().flat_map(|region| {
            // `move` copies `depth` and `flow` (both `Copy`) into the closure.
            std::iter::once(&region.contour)
                .chain(&region.holes)
                .map(move |path| WallLoop {
                    path: path.clone(),
                    depth,
                    flow,
                })
        }));
    }
    // Infill starts at the inner edge of the innermost wall's bead.
    let infill_area = if loops.is_empty() {
        Vec::new()
    } else {
        inset(&centre, half(flow.spacing()))
    };
    Walls { loops, infill_area }
}

/// Generate the walls of every layer in parallel.
///
/// # Arguments
///
/// * `areas` - The area of each layer, bottom up.
/// * `settings` - Wall settings of each layer, whose flows match its
///   height. Layers past the end of `settings` get no walls.
///
/// # Returns
///
/// The walls of each layer, in layer order.
#[must_use]
pub fn generate_layer_walls(areas: &[Vec<ExPolygon>], settings: &[WallSettings]) -> Vec<Walls> {
    areas
        .par_iter()
        .zip(settings)
        .map(|(area, settings)| generate_walls(area, settings))
        .collect()
}

/// Shrink regions by `distance`, keeping sharp corners.
fn inset(regions: &[ExPolygon], distance: Coord) -> Vec<ExPolygon> {
    offset(
        regions,
        Coord::from_units(-distance.units()),
        OffsetJoin::Miter,
    )
}

/// Half of a length, rounded towards zero.
fn half(length: Coord) -> Coord {
    Coord::from_units(length.units() / 2)
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Point2, union};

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
            loops,
            outer: Flow::new(mm(0.42), mm(0.2)).expect("valid"),
            inner: Flow::new(mm(0.45), mm(0.2)).expect("valid"),
        }
    }

    fn area(regions: &[ExPolygon]) -> f64 {
        regions.iter().map(ExPolygon::area_mm2).sum()
    }

    #[test]
    fn walls_step_inwards_by_their_spacing() {
        let walls = generate_walls(&rectangle(10.0, 10.0), &settings(3));
        let walls_settings = settings(3);
        let (outer, inner) = (
            walls_settings.outer.spacing().to_mm(),
            walls_settings.inner.spacing().to_mm(),
        );

        let sides: Vec<f64> = walls
            .loops
            .iter()
            .map(|wall| wall.path.length_mm() / 4.0)
            .collect();
        let depths: Vec<usize> = walls.loops.iter().map(|wall| wall.depth).collect();

        assert_eq!(depths, [0, 1, 2]);
        assert!((sides[0] - (10.0 - 0.42)).abs() < 1e-5);
        assert!((sides[1] - (sides[0] - (outer + inner))).abs() < 1e-5);
        assert!((sides[2] - (sides[1] - 2.0 * inner)).abs() < 1e-5);
        assert_eq!(walls.loops[0].flow, walls_settings.outer);
        assert_eq!(walls.loops[2].flow, walls_settings.inner);
        // Infill starts half an inner spacing inside the last wall.
        let infill_side = sides[2] - inner;
        assert!((area(&walls.infill_area) - infill_side * infill_side).abs() < 1e-4);
    }

    #[test]
    fn holes_get_walls_too() {
        let mut ring = rectangle(10.0, 10.0);
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        ring[0].holes.push(Polygon::new(vec![
            corner(3.0, 3.0),
            corner(3.0, 7.0),
            corner(7.0, 7.0),
            corner(7.0, 3.0),
        ]));

        let walls = generate_walls(&ring, &settings(1));

        assert_eq!(walls.loops.len(), 2);
        assert!(walls.loops[0].path.signed_area_mm2() > 0.0);
        // The wall round the hole runs clockwise, half a width outside it.
        assert!(walls.loops[1].path.signed_area_mm2() < 0.0);
        assert!((walls.loops[1].path.length_mm() - 4.0 * 4.42).abs() < 1e-5);
    }

    #[test]
    fn narrow_parts_get_fewer_walls() {
        // Two walls need 0.42 + 2 * 0.392 = 1.204 mm; 1.3 mm leaves no room
        // for a third wall or for infill.
        let walls = generate_walls(&rectangle(1.3, 10.0), &settings(3));

        assert_eq!(walls.loops.len(), 2);
        assert_eq!(walls.infill_area, Vec::<ExPolygon>::new());
    }

    #[test]
    fn too_narrow_for_any_wall() {
        let walls = generate_walls(&rectangle(0.3, 10.0), &settings(2));

        assert_eq!(walls, Walls::default());
    }

    #[test]
    fn layers_get_their_own_settings() {
        let layers = vec![rectangle(10.0, 10.0), rectangle(5.0, 5.0)];

        let walls = generate_layer_walls(&layers, &[settings(1), settings(2)]);

        assert_eq!(walls.len(), 2);
        assert_eq!(walls[0].loops.len(), 1);
        assert_eq!(walls[1].loops.len(), 2);
        assert_eq!(walls[1], generate_walls(&layers[1], &settings(2)));
    }

    #[test]
    fn no_walls_leaves_the_whole_area_for_infill() {
        let square = rectangle(5.0, 5.0);

        let walls = generate_walls(&square, &settings(0));

        assert_eq!(walls.loops, Vec::<WallLoop>::new());
        assert_eq!(walls.infill_area, square);
    }
}
