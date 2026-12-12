//! Choosing which way up to print an object: the orientation with the
//! least overhanging surface, and the most surface flat on the bed.
//!
//! Candidate "down" directions are the normals of the object's largest
//! groups of similarly facing triangles, plus the way it stands now. Each
//! is scored in one parallel pass over the triangles: the area that would
//! hang over air steeper than 45 degrees (counted by its shadow on the
//! bed, roughly what support must hold up), less the area resting flat on
//! the bed. Ties go to the lower print.

use std::collections::HashMap;

use layerforge_core::TriangleMesh;
use layerforge_core::glam::{Quat, Vec3};
use rayon::prelude::{IndexedParallelIterator, IntoParallelRefIterator, ParallelIterator};

/// How many of the largest face groups become candidates.
const CANDIDATES: usize = 24;
/// Normals are grouped on a grid of this many steps per unit.
const NORMAL_GRID: f32 = 24.0;
/// A face hangs over air when its normal points down more steeply than
/// this cosine (45 degrees from vertical).
const OVERHANG_COSINE: f32 = std::f32::consts::FRAC_1_SQRT_2;
/// A face lies flat on the bed when its normal is within this cosine of
/// straight down (about 2.5 degrees).
const FLAT_COSINE: f32 = 0.999;
/// How close to the lowest point, in mm, a flat face must be to rest on
/// the bed.
const CONTACT_TOLERANCE: f32 = 0.05;
/// How much a square millimetre on the bed makes up for one hanging over
/// air: contact helps the print stick, but support costs material, time
/// and surface finish, so overhang counts for more.
const CONTACT_WEIGHT: f64 = 0.5;
/// Triangles per parallel task.
const PARALLEL_MIN_LEN: usize = 4096;

/// How well one orientation prints; lower is better.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Score {
    /// The shadow on the bed of the area hanging over air, mm^2.
    overhang: f64,
    /// The area resting flat on the bed, mm^2.
    contact: f64,
    /// Height of the print, mm.
    height: f32,
}

impl Score {
    /// Overhang less weighted contact: what to minimise.
    fn cost(&self) -> f64 {
        self.overhang - CONTACT_WEIGHT * self.contact
    }

    /// Whether this score beats another by more than rounding.
    fn beats(&self, other: &Self) -> bool {
        let (mine, theirs) = (self.cost(), other.cost());
        let margin = 1e-3 * (mine.abs() + theirs.abs()).max(1.0);
        mine < theirs - margin || (mine <= theirs + margin && self.height < other.height - 1e-3)
    }
}

/// The rotation that best orients an object for printing.
///
/// # Arguments
///
/// * `meshes` - The object's printed parts, as loaded.
/// * `current` - The object's tilt now; it is kept unless another
///   orientation prints better.
///
/// # Returns
///
/// The tilt to apply before placing the object.
#[must_use]
pub fn best_tilt(meshes: &[&TriangleMesh], current: Quat) -> Quat {
    let current_down = current.inverse() * Vec3::NEG_Z;
    let incumbent = (current_down, score(meshes, current_down));
    let (down, _) = candidates(meshes)
        .into_iter()
        .map(|down| (down, score(meshes, down)))
        .fold(incumbent, |best, candidate| {
            if candidate.1.beats(&best.1) {
                candidate
            } else {
                best
            }
        });
    if down == current_down {
        current
    } else {
        Quat::from_rotation_arc(down, Vec3::NEG_Z)
    }
}

/// The normals of the largest groups of similarly facing triangles.
fn candidates(meshes: &[&TriangleMesh]) -> Vec<Vec3> {
    // Each triangle adds its area-weighted normal (the cross product, of
    // length twice the area) to its grid cell.
    let groups = meshes
        .iter()
        .map(|mesh| {
            let vertices = mesh.vertices();
            mesh.triangles()
                .par_iter()
                .with_min_len(PARALLEL_MIN_LEN)
                .fold(
                    HashMap::new,
                    |mut groups: HashMap<[i8; 3], Vec3>, triangle| {
                        let [a, b, c] = triangle.map(|index| vertices[index as usize]);
                        let weighted = (b - a).cross(c - a);
                        if let Some(unit) = weighted.try_normalize() {
                            // Components lie in -1 to 1, so the cells fit an i8.
                            #[allow(clippy::cast_possible_truncation)]
                            let cell = (unit * NORMAL_GRID)
                                .round()
                                .to_array()
                                .map(|value| value as i8);
                            *groups.entry(cell).or_insert(Vec3::ZERO) += weighted;
                        }
                        groups
                    },
                )
                .reduce(HashMap::new, merge)
        })
        .fold(HashMap::new(), merge);
    // Largest first; equal areas in cell order, so ties always break the
    // same way whatever order the map holds them in.
    let mut groups: Vec<([i8; 3], Vec3)> = groups.into_iter().collect();
    groups.sort_by(|a, b| {
        b.1.length_squared()
            .total_cmp(&a.1.length_squared())
            .then(a.0.cmp(&b.0))
    });
    groups
        .into_iter()
        .take(CANDIDATES)
        .filter_map(|(_, weighted)| weighted.try_normalize())
        .collect()
}

/// Add one map of grouped normals into another.
fn merge(mut into: HashMap<[i8; 3], Vec3>, from: HashMap<[i8; 3], Vec3>) -> HashMap<[i8; 3], Vec3> {
    for (cell, weighted) in from {
        *into.entry(cell).or_insert(Vec3::ZERO) += weighted;
    }
    into
}

/// How an object prints with `down` pointing at the bed.
fn score(meshes: &[&TriangleMesh], down: Vec3) -> Score {
    // With `down` turned to -Z, a point's height is its distance along
    // `-down`: no rotation needs computing.
    let up = -down;
    let (lowest, highest) = meshes.iter().flat_map(|mesh| mesh.vertices()).fold(
        (f32::MAX, f32::MIN),
        |(low, high), vertex| {
            let height = vertex.dot(up);
            (low.min(height), high.max(height))
        },
    );
    let (overhang, contact) = meshes
        .iter()
        .map(|mesh| {
            let vertices = mesh.vertices();
            mesh.triangles()
                .par_iter()
                .with_min_len(PARALLEL_MIN_LEN)
                .map(|triangle| {
                    let corners = triangle.map(|index| vertices[index as usize]);
                    let weighted = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
                    let area = weighted.length() / 2.0;
                    if area <= 0.0 {
                        return (0.0, 0.0);
                    }
                    let facing = weighted.dot(up) / (2.0 * area);
                    let resting = corners
                        .iter()
                        .all(|corner| corner.dot(up) - lowest <= CONTACT_TOLERANCE);
                    if facing < -FLAT_COSINE && resting {
                        (0.0, f64::from(area))
                    } else if facing < -OVERHANG_COSINE {
                        (f64::from(area * -facing), 0.0)
                    } else {
                        (0.0, 0.0)
                    }
                })
                .reduce(|| (0.0, 0.0), |a, b| (a.0 + b.0, a.1 + b.1))
        })
        .fold((0.0, 0.0), |a, b| (a.0 + b.0, a.1 + b.1));
    Score {
        overhang,
        contact,
        height: highest - lowest,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A closed box with its corner at the origin.
    fn cuboid(size: Vec3) -> TriangleMesh {
        let corners: Vec<Vec3> = (0..8_u8)
            .map(|corner| {
                size * Vec3::new(
                    f32::from(corner & 1),
                    f32::from((corner >> 1) & 1),
                    f32::from((corner >> 2) & 1),
                )
            })
            .collect();
        let triangles = vec![
            [0, 2, 1],
            [1, 2, 3],
            [4, 5, 6],
            [5, 7, 6],
            [0, 1, 4],
            [1, 5, 4],
            [2, 6, 3],
            [3, 6, 7],
            [0, 4, 2],
            [2, 4, 6],
            [1, 3, 5],
            [3, 7, 5],
        ];
        TriangleMesh::new(corners, triangles).expect("valid cuboid")
    }

    /// A square-based pyramid standing on its point: a big top face and
    /// four steep sides.
    fn upside_down_pyramid() -> TriangleMesh {
        TriangleMesh::new(
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(-20.0, -20.0, 10.0),
                Vec3::new(20.0, -20.0, 10.0),
                Vec3::new(20.0, 20.0, 10.0),
                Vec3::new(-20.0, 20.0, 10.0),
            ],
            vec![
                [1, 2, 3],
                [1, 3, 4],
                [0, 2, 1],
                [0, 3, 2],
                [0, 4, 3],
                [0, 1, 4],
            ],
        )
        .expect("valid pyramid")
    }

    fn down_after(tilt: Quat) -> Vec3 {
        // The direction the tilt turns to point straight down.
        tilt.inverse() * Vec3::NEG_Z
    }

    #[test]
    fn a_box_already_lying_flat_stays_as_it_is() {
        let slab = cuboid(Vec3::new(40.0, 30.0, 5.0));
        let on_side = Quat::from_rotation_y(std::f32::consts::FRAC_PI_2);
        let flipped = Quat::from_rotation_x(std::f32::consts::PI);

        assert_eq!(best_tilt(&[&slab], Quat::IDENTITY), Quat::IDENTITY);
        // Upside down is as good as the right way up, so it stays.
        assert_eq!(best_tilt(&[&slab], flipped), flipped);
        // On its edge it is laid flat again.
        let down = down_after(best_tilt(&[&slab], on_side));
        assert!(down.z.abs() > 0.999, "points {down} down");
    }

    #[test]
    fn a_box_standing_on_end_is_laid_down_on_its_biggest_side() {
        let post = cuboid(Vec3::new(5.0, 30.0, 40.0));

        let down = down_after(best_tilt(&[&post], Quat::IDENTITY));

        // Its 30 x 40 sides face +-X; lying on one of them is lowest.
        assert!(down.x.abs() > 0.999, "points {down} down");
    }

    #[test]
    fn a_pyramid_on_its_point_is_turned_onto_its_base() {
        let pyramid = upside_down_pyramid();

        let down = down_after(best_tilt(&[&pyramid], Quat::IDENTITY));

        assert!(down.z > 0.999, "points {down} down");
        let flipped = score(&[&pyramid], Vec3::Z);
        assert!(
            flipped.cost() < 0.0,
            "the base rests on the bed: {flipped:?}"
        );
    }

    #[test]
    fn overhangs_count_their_shadow_and_flat_contact_counts_against() {
        let cube = cuboid(Vec3::splat(10.0));

        let standing = score(&[&cube], Vec3::NEG_Z);

        // The bottom rests on the bed; nothing overhangs.
        assert!((standing.contact - 100.0).abs() < 1e-3);
        assert!(standing.overhang.abs() < 1e-9);
        assert!((standing.height - 10.0).abs() < 1e-5);
    }
}
