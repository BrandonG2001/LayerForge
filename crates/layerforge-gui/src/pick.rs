//! Finding what is under the mouse in the 3D view: a ray from the camera,
//! tested against each object's triangles.

use layerforge_core::glam::{Affine3A, Vec3};
use layerforge_core::{Aabb, Model, PartKind};
use rayon::prelude::{IndexedParallelIterator, IntoParallelRefIterator, ParallelIterator};

/// Triangles per parallel task when testing a ray.
const PARALLEL_MIN_LEN: usize = 4096;
/// How far past a triangle's edges, as a fraction of the triangle, a ray
/// still hits it. Rounding can otherwise let a ray along the edge two
/// triangles share slip between both and hit the face behind.
const EDGE_TOLERANCE: f32 = 1e-5;

/// A half-line `origin + t * direction` for `t >= 0`; the direction need
/// not be unit length, so `t` keeps its meaning through an affine
/// transform.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ray {
    /// Where the ray starts, in mm.
    pub origin: Vec3,
    /// Which way it goes.
    pub direction: Vec3,
}

impl Ray {
    /// The point at parameter `t`.
    ///
    /// # Arguments
    ///
    /// * `t` - Distance along the ray in units of `direction`.
    ///
    /// # Returns
    ///
    /// `origin + t * direction`.
    #[must_use]
    pub fn at(&self, t: f32) -> Vec3 {
        self.origin + t * self.direction
    }

    /// Where the ray crosses the horizontal plane at a height.
    ///
    /// # Arguments
    ///
    /// * `z` - The plane's height in mm.
    ///
    /// # Returns
    ///
    /// The crossing, or `None` when the ray runs level or points away.
    #[must_use]
    pub fn at_height(&self, z: f32) -> Option<Vec3> {
        if self.direction.z.abs() < f32::EPSILON {
            return None;
        }
        let t = (z - self.origin.z) / self.direction.z;
        (t >= 0.0).then(|| self.at(t))
    }

    /// The ray in another frame.
    ///
    /// # Arguments
    ///
    /// * `transform` - Maps this frame's points to the other frame's.
    ///
    /// # Returns
    ///
    /// The same half-line there, with the same `t` at the same points.
    #[must_use]
    pub fn transformed(&self, transform: &Affine3A) -> Self {
        Self {
            origin: transform.transform_point3(self.origin),
            direction: transform.transform_vector3(self.direction),
        }
    }

    /// Whether the ray passes through a box (slab test).
    ///
    /// # Arguments
    ///
    /// * `bounds` - The box.
    ///
    /// # Returns
    ///
    /// `true` when some point of the ray is inside or on the box.
    #[must_use]
    pub fn hits_box(&self, bounds: &Aabb) -> bool {
        // Dividing by a zero direction gives infinities, which the min and
        // max below handle: a level ray inside a slab spans all of it.
        let inverse = self.direction.recip();
        let low = (bounds.min - self.origin) * inverse;
        let high = (bounds.max - self.origin) * inverse;
        let near = low.min(high).max_element().max(0.0);
        let far = low.max(high).min_element();
        // NaN (a level ray exactly on a slab face) counts as a hit.
        near <= far || near.is_nan() || far.is_nan()
    }

    /// Where the ray meets a triangle (Moller-Trumbore), from either side.
    ///
    /// # Arguments
    ///
    /// * `corners` - The triangle's corners.
    ///
    /// # Returns
    ///
    /// The ray parameter of the hit, or `None` for a miss.
    #[must_use]
    pub fn hit_triangle(&self, [first, second, third]: [Vec3; 3]) -> Option<f32> {
        let (side, other_side) = (second - first, third - first);
        let cross = self.direction.cross(other_side);
        let determinant = side.dot(cross);
        // Relative to the sizes involved, so tiny and huge models alike
        // treat a ray along the triangle's plane as a miss.
        let scale = side.length() * other_side.length() * self.direction.length();
        if determinant.abs() <= f32::EPSILON * scale {
            return None;
        }
        let inverse = determinant.recip();
        let from_first = self.origin - first;
        // Barycentric weights of the second and third corners.
        let weight_second = from_first.dot(cross) * inverse;
        let inside = -EDGE_TOLERANCE..=1.0 + EDGE_TOLERANCE;
        if !inside.contains(&weight_second) {
            return None;
        }
        let across = from_first.cross(side);
        let weight_third = self.direction.dot(across) * inverse;
        if weight_third < -EDGE_TOLERANCE || weight_second + weight_third > 1.0 + EDGE_TOLERANCE {
            return None;
        }
        let distance = other_side.dot(across) * inverse;
        (distance >= 0.0).then_some(distance)
    }
}

/// The nearest object the ray hits.
///
/// # Arguments
///
/// * `model` - The model as loaded.
/// * `transforms` - Each object's placement transform.
/// * `ray` - The ray, in bed coordinates.
///
/// # Returns
///
/// The object's index and the ray parameter of the hit, or `None` when the
/// ray hits no printed part.
#[must_use]
pub fn pick(model: &Model, transforms: &[Affine3A], ray: &Ray) -> Option<(usize, f32)> {
    model
        .objects
        .iter()
        .zip(transforms)
        .enumerate()
        .filter_map(|(index, (object, transform))| {
            // Testing the ray in the object's loaded frame leaves the mesh
            // as it is.
            let local = ray.transformed(&transform.inverse());
            object
                .parts
                .iter()
                .filter(|part| part.kind == PartKind::Normal)
                .filter(|part| {
                    part.mesh
                        .bounding_box()
                        .is_some_and(|bounds| local.hits_box(&bounds))
                })
                .filter_map(|part| nearest_hit(&part.mesh, &local))
                .min_by(f32::total_cmp)
                .map(|t| (index, t))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
}

/// The ray parameter of the nearest triangle hit, in parallel.
fn nearest_hit(mesh: &layerforge_core::TriangleMesh, ray: &Ray) -> Option<f32> {
    let vertices = mesh.vertices();
    mesh.triangles()
        .par_iter()
        .with_min_len(PARALLEL_MIN_LEN)
        .filter_map(|triangle| ray.hit_triangle(triangle.map(|index| vertices[index as usize])))
        .min_by(f32::total_cmp)
}

#[cfg(test)]
mod tests {
    use layerforge_core::{ModelObject, TriangleMesh};

    use super::*;

    fn down_at(x: f32, y: f32) -> Ray {
        Ray {
            origin: Vec3::new(x, y, 100.0),
            direction: Vec3::NEG_Z,
        }
    }

    fn square(z: f32) -> TriangleMesh {
        TriangleMesh::new(
            vec![
                Vec3::new(0.0, 0.0, z),
                Vec3::new(10.0, 0.0, z),
                Vec3::new(10.0, 10.0, z),
                Vec3::new(0.0, 10.0, z),
            ],
            vec![[0, 1, 2], [0, 2, 3]],
        )
        .expect("valid square")
    }

    #[test]
    fn a_ray_grazing_an_edge_still_hits() {
        let triangle = [
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ];
        // A rounding error past the long edge, as between two triangles
        // sharing it.
        let just_past = 0.5 + 2.0 * f32::EPSILON;

        assert!(down_at(just_past, 0.5).hit_triangle(triangle).is_some());
        assert_eq!(down_at(0.51, 0.5).hit_triangle(triangle), None);
    }

    #[test]
    fn a_ray_hits_a_triangle_inside_and_misses_outside() {
        let triangle = [
            Vec3::ZERO,
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(0.0, 10.0, 0.0),
        ];

        assert_eq!(down_at(2.0, 2.0).hit_triangle(triangle), Some(100.0));
        assert_eq!(down_at(8.0, 8.0).hit_triangle(triangle), None);
        // Pointing away from the triangle.
        let up = Ray {
            direction: Vec3::Z,
            ..down_at(2.0, 2.0)
        };
        assert_eq!(up.hit_triangle(triangle), None);
    }

    #[test]
    fn the_box_test_passes_through_and_beside() {
        let bounds = Aabb {
            min: Vec3::ZERO,
            max: Vec3::splat(10.0),
        };

        assert!(down_at(5.0, 5.0).hits_box(&bounds));
        assert!(!down_at(15.0, 5.0).hits_box(&bounds));
        let level = Ray {
            origin: Vec3::new(-5.0, 5.0, 5.0),
            direction: Vec3::X,
        };
        assert!(level.hits_box(&bounds));
    }

    #[test]
    fn the_ray_meets_a_height_ahead_only() {
        let ray = Ray {
            origin: Vec3::new(0.0, 0.0, 10.0),
            direction: Vec3::new(1.0, 0.0, -1.0),
        };

        assert_eq!(ray.at_height(0.0), Some(Vec3::new(10.0, 0.0, 0.0)));
        assert_eq!(ray.at_height(20.0), None);
    }

    #[test]
    fn the_nearest_placed_object_is_picked() {
        let model = Model {
            objects: vec![
                ModelObject::from_mesh("low", square(0.0)),
                ModelObject::from_mesh("high", square(0.0)),
            ],
            ..Model::default()
        };
        // The second object is lifted 5 mm, so it is nearer a ray from above.
        let lifted = Affine3A::from_translation(Vec3::new(0.0, 0.0, 5.0));

        let picked = pick(&model, &[Affine3A::IDENTITY, lifted], &down_at(5.0, 5.0));

        assert_eq!(picked, Some((1, 95.0)));
        assert_eq!(
            pick(&model, &[Affine3A::IDENTITY, lifted], &down_at(50.0, 5.0)),
            None
        );
        // Moved away, the second object is missed and the first is hit.
        let away = Affine3A::from_translation(Vec3::new(100.0, 0.0, 0.0));
        assert_eq!(
            pick(&model, &[Affine3A::IDENTITY, away], &down_at(5.0, 5.0)),
            Some((0, 100.0))
        );
    }
}
