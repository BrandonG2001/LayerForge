//! Fuzzy skin: a rough, matte surface made by jittering the outer walls,
//! moving their points in and out or changing their width, at points no
//! farther apart than a set distance.

use std::str::FromStr;

use layerforge_core::{Coord, Point2, Polygon};
use rayon::prelude::*;

use crate::noise::{self, Perlin, cellular, random_fraction};
use crate::{PathError, WallLoop, Walls};

/// Which walls get fuzzy skin.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum FuzzyWalls {
    /// None.
    #[default]
    None,
    /// The outer walls round each part's outline, not round its holes.
    Outer,
    /// The outer walls, round holes too.
    OuterAndHoles,
    /// Every wall.
    All,
}

/// What is jittered.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum FuzzyMode {
    /// The wall's points move in and out.
    #[default]
    Displacement,
    /// The wall stays put and its bead grows and shrinks.
    Extrusion,
}

/// How the jitter varies from point to point.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum FuzzyNoise {
    /// Independent random jitter at every point.
    #[default]
    Classic,
    /// Smooth gradient noise, in octaves.
    Perlin,
    /// Gradient noise folded at zero, for puffy bumps.
    Billow,
    /// Gradient noise folded into sharp ridges.
    RidgedMulti,
    /// Distance to random points: cells like scales or stones.
    Voronoi,
}

/// Parse fuzzy skin options by the names project files use.
macro_rules! named {
    ($type:ty, $setting:literal, $($name:literal => $value:expr),+ $(,)?) => {
        impl FromStr for $type {
            type Err = PathError;

            /// Parse the option by the name a project file uses for it.
            ///
            /// # Errors
            ///
            /// Returns [`PathError::UnknownSettingValue`] for any other name.
            fn from_str(name: &str) -> Result<Self, Self::Err> {
                match name.trim() {
                    $($name => Ok($value),)+
                    other => Err(PathError::UnknownSettingValue {
                        setting: $setting,
                        name: other.to_owned(),
                    }),
                }
            }
        }
    };
}

named!(FuzzyWalls, "fuzzy_skin",
    "none" => Self::None,
    "external" => Self::Outer,
    "all" => Self::OuterAndHoles,
    "allwalls" => Self::All,
);
named!(FuzzyMode, "fuzzy_skin_mode",
    "displacement" => Self::Displacement,
    "extrusion" => Self::Extrusion,
);
named!(FuzzyNoise, "fuzzy_skin_noise_type",
    "classic" => Self::Classic,
    "perlin" => Self::Perlin,
    "billow" => Self::Billow,
    "ridgedmulti" => Self::RidgedMulti,
    "voronoi" => Self::Voronoi,
);

/// Fuzzy skin settings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FuzzySkinSettings {
    /// Which walls are jittered.
    pub walls: FuzzyWalls,
    /// What is jittered.
    pub mode: FuzzyMode,
    /// How the jitter varies.
    pub noise: FuzzyNoise,
    /// How far, all told, a point moves in and out, or a bead's width
    /// changes: half of it either way.
    pub thickness: Coord,
    /// The farthest apart jittered points lie.
    pub point_distance: Coord,
    /// Whether the first layer is jittered too.
    pub first_layer: bool,
    /// The size, in mm, of the smooth noises' features.
    pub scale: f64,
    /// How many octaves of the smooth noises are summed, each half the
    /// size of the last.
    pub octaves: u32,
    /// How much each octave counts against the one before.
    pub persistence: f64,
}

impl Default for FuzzySkinSettings {
    /// Creality Print's defaults, with fuzzy skin off.
    fn default() -> Self {
        Self {
            walls: FuzzyWalls::None,
            mode: FuzzyMode::Displacement,
            noise: FuzzyNoise::Classic,
            thickness: Coord::from_units(300_000),
            point_distance: Coord::from_units(800_000),
            first_layer: false,
            scale: 1.0,
            octaves: 4,
            persistence: 0.5,
        }
    }
}

/// Jitter the walls that fuzzy skin applies to, in every layer in parallel.
///
/// Call it once seams are placed: each loop still starts at its seam.
///
/// # Arguments
///
/// * `layers` - The walls of each layer, bottom up.
/// * `heights` - The height of each layer's top above the bed, which
///   places the smooth noises in space so neighbouring layers match.
/// * `settings` - Which walls, and how.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, union};
/// use layerforge_path::{
///     Flow, FuzzySkinSettings, FuzzyWalls, ThinSettings, WallGenerator, WallSettings,
///     apply_fuzzy_skin, generate_walls,
/// };
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let corner = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = union(&[Polygon::new(vec![
///     corner(0.0, 0.0), corner(10.0, 0.0), corner(10.0, 10.0), corner(0.0, 10.0),
/// ])]);
/// let flow = Flow::new(mm(0.4), mm(0.2))?;
/// let walls = WallSettings {
///     generator: WallGenerator::Classic,
///     loops: 1,
///     outer: flow,
///     inner: flow,
///     thin: ThinSettings::default(),
/// };
/// let mut layers = vec![generate_walls(&square, &walls); 2];
/// let fuzzy = FuzzySkinSettings { walls: FuzzyWalls::Outer, ..FuzzySkinSettings::default() };
///
/// apply_fuzzy_skin(&mut layers, &[mm(0.2), mm(0.4)], &fuzzy);
///
/// // The first layer stays smooth; the second has a point every 0.8 mm
/// // or closer.
/// assert_eq!(layers[0].loops[0].path.points().len(), 4);
/// assert!(layers[1].loops[0].path.points().len() >= 48);
/// # Ok::<(), layerforge_path::PathError>(())
/// ```
pub fn apply_fuzzy_skin(layers: &mut [Walls], heights: &[Coord], settings: &FuzzySkinSettings) {
    if settings.walls == FuzzyWalls::None || settings.thickness.units() <= 0 {
        return;
    }
    let perlin = Perlin::new(PERLIN_SEED);
    let skip = usize::from(!settings.first_layer);
    layers
        .par_iter_mut()
        .zip(heights)
        .enumerate()
        .skip(skip)
        .for_each(|(layer_index, (walls, height))| {
            for (loop_index, wall) in walls.loops.iter_mut().enumerate() {
                if fuzzed(wall, settings.walls) {
                    let jitter = Jitter {
                        settings,
                        perlin: &perlin,
                        height: height.to_mm(),
                        seed: noise::seed(layer_index as u64, loop_index as u64),
                    };
                    jitter.apply(wall);
                }
            }
        });
}

/// The shuffle of the smooth noises: any fixed number.
const PERLIN_SEED: u64 = 0x5EED;

/// Whether a wall gets fuzzy skin.
fn fuzzed(wall: &WallLoop, walls: FuzzyWalls) -> bool {
    match walls {
        FuzzyWalls::None => false,
        // Outlines run counter-clockwise, holes clockwise.
        FuzzyWalls::Outer => wall.depth == 0 && wall.path.signed_area_mm2() > 0.0,
        FuzzyWalls::OuterAndHoles => wall.depth == 0,
        FuzzyWalls::All => true,
    }
}

/// Jitters the loops of one layer.
struct Jitter<'a> {
    settings: &'a FuzzySkinSettings,
    perlin: &'a Perlin,
    /// Height of the layer in mm.
    height: f64,
    /// Seed of the loop, for classic noise.
    seed: u64,
}

impl Jitter<'_> {
    /// Split the loop's edges so no two points are farther apart than the
    /// point distance, then jitter every point.
    fn apply(&self, wall: &mut WallLoop) {
        let points = wall.path.points();
        let count = points.len();
        if count < 3 {
            return;
        }
        let nominal = wall.flow.width();
        let widths: Vec<Coord> = if wall.widths.is_empty() {
            vec![nominal; count]
        } else {
            wall.widths.clone()
        };
        let step = self.settings.point_distance.to_mm().max(0.01);
        let half = self.settings.thickness.to_mm() / 2.0;
        let mut new_points = Vec::new();
        let mut new_widths = Vec::new();
        for index in 0..count {
            let next = (index + 1) % count;
            let (from, to) = (mm(points[index]), mm(points[next]));
            let edge = (to.0 - from.0, to.1 - from.1);
            let length = edge.0.hypot(edge.1);
            // At a corner the point moves along the mean of its edges'
            // normals; along an edge, along the edge's own.
            let previous = mm(points[(index + count - 1) % count]);
            let corner_normal = normal((to.0 - previous.0, to.1 - previous.1));
            let edge_normal = normal(edge);
            // Less a hair, so an edge of exactly whole steps (9.6 / 0.8
            // comes out a little over 12) gets no extra point.
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let parts = (length / step - 1e-9).ceil().max(1.0) as usize;
            for part in 0..parts {
                #[allow(clippy::cast_precision_loss)]
                let along = part as f64 / parts as f64;
                let position = (from.0 + edge.0 * along, from.1 + edge.1 * along);
                let width =
                    widths[index].to_mm() + (widths[next].to_mm() - widths[index].to_mm()) * along;
                let direction = if part == 0 {
                    corner_normal
                } else {
                    edge_normal
                };
                let amount = self.noise(new_points.len(), position) * half;
                let (position, width) = match self.settings.mode {
                    FuzzyMode::Displacement => (
                        (
                            position.0 + direction.0 * amount,
                            position.1 + direction.1 * amount,
                        ),
                        width,
                    ),
                    // Never below half the bead.
                    FuzzyMode::Extrusion => (position, (width + amount).max(width / 2.0)),
                };
                new_points.push(point(position));
                new_widths.push(Coord::from_mm(width).unwrap_or(nominal));
            }
        }
        let uniform = new_widths.iter().all(|&width| width == nominal);
        wall.widths = if uniform && wall.widths.is_empty() {
            Vec::new()
        } else {
            new_widths
        };
        wall.path = Polygon::new(new_points);
    }

    /// The jitter of the `index`th point of the loop, at `position` in mm,
    /// from -1 to 1.
    fn noise(&self, index: usize, position: (f64, f64)) -> f64 {
        let settings = self.settings;
        if settings.noise == FuzzyNoise::Classic {
            return random_fraction(noise::seed(self.seed, index as u64)) * 2.0 - 1.0;
        }
        let scale = settings.scale.max(1e-3);
        let (x, y, z) = (position.0 / scale, position.1 / scale, self.height / scale);
        if settings.noise == FuzzyNoise::Voronoi {
            return cellular(PERLIN_SEED, x, y, z);
        }
        let (mut total, mut weight, mut amplitude, mut frequency) = (0.0, 0.0, 1.0, 1.0);
        for _ in 0..settings.octaves.max(1) {
            let value = self
                .perlin
                .at(x * frequency, y * frequency, z * frequency)
                .clamp(-1.0, 1.0);
            total += amplitude
                * match settings.noise {
                    // Folded at zero, so every octave bulges outwards.
                    FuzzyNoise::Billow => value.abs() * 2.0 - 1.0,
                    // Folded and turned over: sharp crests where the noise
                    // crosses zero.
                    FuzzyNoise::RidgedMulti => (1.0 - value.abs()).powi(2) * 2.0 - 1.0,
                    FuzzyNoise::Classic | FuzzyNoise::Perlin | FuzzyNoise::Voronoi => value,
                };
            weight += amplitude;
            amplitude *= settings.persistence;
            frequency *= 2.0;
        }
        (total / weight).clamp(-1.0, 1.0)
    }
}

fn mm(point: Point2) -> (f64, f64) {
    (point.x.to_mm(), point.y.to_mm())
}

fn point(position: (f64, f64)) -> Point2 {
    #[allow(clippy::cast_possible_truncation)]
    let units = |value: f64| Coord::from_units((value * 1e6).round() as i64);
    Point2::new(units(position.0), units(position.1))
}

/// The unit normal to the right of a direction: outwards for a loop that
/// runs counter-clockwise round its outline. Zero for no direction.
fn normal(direction: (f64, f64)) -> (f64, f64) {
    let length = direction.0.hypot(direction.1);
    if length == 0.0 {
        return (0.0, 0.0);
    }
    (direction.1 / length, -direction.0 / length)
}

#[cfg(test)]
mod tests {
    use layerforge_core::union;

    use super::*;
    use crate::{Flow, ThinSettings, WallGenerator, WallSettings, generate_walls};

    fn mm_coord(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    /// A 10 mm square with a 4 mm square hole, with two walls.
    fn ring_walls() -> Walls {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        let square = |low: f64, high: f64| {
            Polygon::new(vec![
                corner(low, low),
                corner(high, low),
                corner(high, high),
                corner(low, high),
            ])
        };
        let ring =
            layerforge_core::difference(&union(&[square(0.0, 10.0)]), &union(&[square(3.0, 7.0)]));
        let flow = Flow::new(mm_coord(0.4), mm_coord(0.2)).expect("valid");
        generate_walls(
            &ring,
            &WallSettings {
                generator: WallGenerator::Classic,
                loops: 2,
                outer: flow,
                inner: flow,
                thin: ThinSettings::default(),
            },
        )
    }

    fn fuzz(walls: FuzzyWalls, mode: FuzzyMode, noise: FuzzyNoise) -> (Walls, Walls) {
        let original = ring_walls();
        let mut layers = vec![original.clone(); 2];
        let settings = FuzzySkinSettings {
            walls,
            mode,
            noise,
            ..FuzzySkinSettings::default()
        };
        apply_fuzzy_skin(&mut layers, &[mm_coord(0.2), mm_coord(0.4)], &settings);
        (original, layers.swap_remove(1))
    }

    /// How far each point of `fuzzed` lies from the nearest edge of
    /// `smooth`, in mm.
    fn offsets(smooth: &WallLoop, fuzzed: &WallLoop) -> Vec<f64> {
        let corners = smooth.path.points();
        fuzzed
            .path
            .points()
            .iter()
            .map(|&point| {
                let at = mm(point);
                (0..corners.len())
                    .map(|index| {
                        let (a, b) = (mm(corners[index]), mm(corners[(index + 1) % corners.len()]));
                        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                        let t = (((at.0 - a.0) * dx + (at.1 - a.1) * dy) / (dx * dx + dy * dy))
                            .clamp(0.0, 1.0);
                        (at.0 - a.0 - dx * t).hypot(at.1 - a.1 - dy * t)
                    })
                    .fold(f64::INFINITY, f64::min)
            })
            .collect()
    }

    #[test]
    fn outer_walls_move_within_half_the_thickness() {
        let (original, fuzzed) = fuzz(
            FuzzyWalls::Outer,
            FuzzyMode::Displacement,
            FuzzyNoise::Classic,
        );

        // Only the outline's outer wall changes.
        let changed: Vec<bool> = original
            .loops
            .iter()
            .zip(&fuzzed.loops)
            .map(|(before, after)| before != after)
            .collect();
        assert_eq!(changed, [true, false, false, false]);
        let (before, after) = (&original.loops[0], &fuzzed.loops[0]);
        // 4 sides of 9.6 mm, a point every 0.8 mm.
        assert_eq!(after.path.points().len(), 48);
        let moved = offsets(before, after);
        assert!(
            moved.iter().all(|&offset| offset <= 0.15 + 1e-6),
            "{moved:?}"
        );
        assert!(moved.iter().filter(|&&offset| offset > 0.05).count() > 10);
        assert_eq!(after.widths, []);
        // Still starting where the seam was, give or take the jitter.
        let (start, seam) = (mm(after.path.points()[0]), mm(before.path.points()[0]));
        assert!((start.0 - seam.0).hypot(start.1 - seam.1) <= 0.15 * 2.0_f64.sqrt() + 1e-6);
    }

    #[test]
    fn which_walls_are_fuzzy() {
        let changed = |walls| {
            let (original, fuzzed) = fuzz(walls, FuzzyMode::Displacement, FuzzyNoise::Classic);
            original
                .loops
                .iter()
                .zip(&fuzzed.loops)
                .filter(|(before, after)| before != after)
                .count()
        };

        assert_eq!(changed(FuzzyWalls::None), 0);
        assert_eq!(changed(FuzzyWalls::OuterAndHoles), 2);
        assert_eq!(changed(FuzzyWalls::All), 4);
    }

    #[test]
    fn extrusion_mode_changes_widths_not_points() {
        let (original, fuzzed) = fuzz(FuzzyWalls::Outer, FuzzyMode::Extrusion, FuzzyNoise::Classic);

        let after = &fuzzed.loops[0];
        assert!(
            offsets(&original.loops[0], after)
                .iter()
                .all(|&offset| offset < 1e-6)
        );
        assert_eq!(after.widths.len(), after.path.points().len());
        for width in &after.widths {
            assert!(
                (0.25 - 1e-6..=0.55 + 1e-6).contains(&width.to_mm()),
                "{width:?}"
            );
        }
    }

    #[test]
    fn smooth_noises_vary_gently_along_the_wall() {
        for noise in [
            FuzzyNoise::Perlin,
            FuzzyNoise::Billow,
            FuzzyNoise::RidgedMulti,
            FuzzyNoise::Voronoi,
        ] {
            let (original, fuzzed) = fuzz(FuzzyWalls::Outer, FuzzyMode::Displacement, noise);

            let moved = offsets(&original.loops[0], &fuzzed.loops[0]);
            assert!(
                moved.iter().all(|&offset| offset <= 0.15 + 1e-6),
                "{noise:?}"
            );
            assert!(
                moved.iter().any(|&offset| offset > 0.01),
                "{noise:?} {moved:?}"
            );
        }
    }

    #[test]
    fn names_parse_as_project_files_write_them() {
        assert_eq!("external".parse(), Ok(FuzzyWalls::Outer));
        assert_eq!("allwalls".parse(), Ok(FuzzyWalls::All));
        assert_eq!("extrusion".parse(), Ok(FuzzyMode::Extrusion));
        assert_eq!("ridgedmulti".parse(), Ok(FuzzyNoise::RidgedMulti));
        assert_eq!(
            "sideways".parse::<FuzzyMode>(),
            Err(PathError::UnknownSettingValue {
                setting: "fuzzy_skin_mode",
                name: "sideways".to_owned()
            })
        );
    }
}
