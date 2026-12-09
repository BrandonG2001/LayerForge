//! Cutting a mesh in two along a plane, capping both cut faces.

use std::collections::HashMap;

use glam::Vec3;
use rayon::prelude::*;

use crate::polygon::{chain_loops, triangulate_loops};
use crate::{CoreError, TriangleMesh};

/// Minimum vertices per rayon task when measuring distances to the plane.
const PARALLEL_MIN_LEN: usize = 4096;

impl TriangleMesh {
    /// Cut the mesh along a plane into the part behind it and the part in
    /// front of it, closing each cut face with a flat cap.
    ///
    /// Caps follow every closed outline in the plane, so hollow parts get
    /// caps with matching holes. A vertex exactly on the plane counts as in
    /// front. Outlines that do not close (when the input has holes) are left
    /// open.
    ///
    /// # Arguments
    ///
    /// * `origin` - Any point on the plane.
    /// * `normal` - Direction the front side faces; need not be unit length.
    ///
    /// # Returns
    ///
    /// `(behind, in_front)`. Either may be empty if the plane misses the mesh.
    ///
    /// # Errors
    ///
    /// Returns [`CoreError::ZeroLengthNormal`] if `normal` has zero length or
    /// is not finite.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::TriangleMesh;
    /// use layerforge_core::glam::Vec3;
    ///
    /// let tetrahedron = TriangleMesh::new(
    ///     vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
    ///     vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
    /// )?;
    /// let (below, above) = tetrahedron.cut_by_plane(Vec3::new(0.0, 0.0, 0.5), Vec3::Z)?;
    /// assert!(below.edge_report().is_watertight());
    /// assert!((below.volume() + above.volume() - tetrahedron.volume()).abs() < 1e-6);
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    pub fn cut_by_plane(&self, origin: Vec3, normal: Vec3) -> Result<(Self, Self), CoreError> {
        let normal = normal.try_normalize().ok_or(CoreError::ZeroLengthNormal)?;
        let distances: Vec<f32> = self
            .vertices
            .par_iter()
            .with_min_len(PARALLEL_MIN_LEN)
            .map(|&vertex| (vertex - origin).dot(normal))
            .collect();
        let in_front = |index: u32| distances[index as usize] >= 0.0;

        let mut vertices = self.vertices.clone();
        let mut crossings: HashMap<(u32, u32), u32> = HashMap::new();
        let mut crossing = |from: u32, to: u32| {
            // Key by the sorted pair so both triangles on an edge share the
            // new vertex, and compute it from the same end so it is identical.
            let (low, high) = (from.min(to), from.max(to));
            *crossings.entry((low, high)).or_insert_with(|| {
                let (start, end) = (vertices[low as usize], vertices[high as usize]);
                let (start_distance, end_distance) =
                    (distances[low as usize], distances[high as usize]);
                let t = start_distance / (start_distance - end_distance);
                vertices.push(start + (end - start) * t);
                // Fits: at most one new vertex per edge, and the input caps
                // corners at u32::MAX.
                #[allow(clippy::cast_possible_truncation)]
                let index = (vertices.len() - 1) as u32;
                index
            })
        };

        // [behind, in front]
        let mut halves: [Vec<[u32; 3]>; 2] = [Vec::new(), Vec::new()];
        // Cut edges in the direction the part behind traverses them.
        let mut cut_edges: Vec<[u32; 2]> = Vec::new();
        for &triangle in &self.triangles {
            let sides = triangle.map(in_front);
            if sides[0] == sides[1] && sides[1] == sides[2] {
                halves[usize::from(sides[0])].push(triangle);
                continue;
            }
            // Exactly one corner is alone on its side; rotate it to the
            // front of the triangle, keeping the winding.
            // Corner 2 if 0 and 1 agree, else 1 if 0 and 2 agree, else 0.
            let lone = if sides[0] == sides[1] {
                2
            } else {
                usize::from(sides[0] == sides[2])
            };
            let [a, b, c] = [0, 1, 2].map(|offset| triangle[(lone + offset) % 3]);
            let lone_side = usize::from(sides[lone]);
            let (on_ab, on_ca) = (crossing(a, b), crossing(c, a));
            halves[lone_side].push([a, on_ab, on_ca]);
            halves[1 - lone_side].push([on_ab, b, c]);
            halves[1 - lone_side].push([on_ab, c, on_ca]);
            cut_edges.push(if lone_side == 0 {
                [on_ab, on_ca]
            } else {
                [on_ca, on_ab]
            });
        }

        // The cap faces forward on the part behind, backward on the front.
        let cap = triangulate_loops(&vertices, &chain_loops(&cut_edges), normal);
        let [mut behind, mut front] = halves;
        behind.extend_from_slice(&cap);
        front.extend(cap.iter().map(|&[a, b, c]| [a, c, b]));
        Ok((
            Self::compacted(&vertices, &behind),
            Self::compacted(&vertices, &front),
        ))
    }

    /// A mesh of `triangles` holding only the vertices they use, in order
    /// of first use.
    fn compacted(vertices: &[Vec3], triangles: &[[u32; 3]]) -> Self {
        let mut new_index: Vec<Option<u32>> = vec![None; vertices.len()];
        let mut kept = Vec::new();
        let triangles = triangles
            .iter()
            .map(|triangle| {
                triangle.map(|vertex| {
                    *new_index[vertex as usize].get_or_insert_with(|| {
                        kept.push(vertices[vertex as usize]);
                        // Fits: kept <= vertices, which fit in u32.
                        #[allow(clippy::cast_possible_truncation)]
                        let index = (kept.len() - 1) as u32;
                        index
                    })
                })
            })
            .collect();
        Self {
            vertices: kept,
            triangles,
        }
    }
}

#[cfg(test)]
mod tests {
    use glam::Affine3A;

    use super::*;

    /// Closed box from `min` to `max`, outward-facing unless `inward`.
    fn cuboid(min: Vec3, max: Vec3, inward: bool) -> TriangleMesh {
        let vertices = (0..8_u8)
            .map(|bits| {
                Vec3::new(
                    if bits & 1 == 0 { min.x } else { max.x },
                    if bits & 2 == 0 { min.y } else { max.y },
                    if bits & 4 == 0 { min.z } else { max.z },
                )
            })
            .collect();
        let mut triangles = vec![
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
        if inward {
            for triangle in &mut triangles {
                triangle.swap(1, 2);
            }
        }
        TriangleMesh::new(vertices, triangles).expect("valid box")
    }

    fn assert_close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1e-4,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn horizontal_cut_splits_volume_and_closes_both_parts() {
        let cube = cuboid(Vec3::ZERO, Vec3::ONE, false);

        let (below, above) = cube
            .cut_by_plane(Vec3::new(0.0, 0.0, 0.25), Vec3::Z)
            .expect("valid plane");

        assert_close(below.volume(), 0.25);
        assert_close(above.volume(), 0.75);
        assert!(below.edge_report().is_watertight());
        assert!(above.edge_report().is_watertight());
        assert_eq!(below.bounding_box().expect("non-empty").max.z, 0.25);
        assert_eq!(above.bounding_box().expect("non-empty").min.z, 0.25);
    }

    #[test]
    fn hollow_box_gets_caps_with_holes() {
        let mut hollow = cuboid(Vec3::ZERO, Vec3::splat(4.0), false);
        hollow
            .append(&cuboid(Vec3::ONE, Vec3::splat(3.0), true))
            .expect("small meshes fit");

        let (below, above) = hollow
            .cut_by_plane(Vec3::new(0.0, 0.0, 2.0), Vec3::Z)
            .expect("valid plane");

        assert_close(below.volume(), 28.0);
        assert_close(above.volume(), 28.0);
        assert!(below.edge_report().is_watertight());
        assert!(above.edge_report().is_watertight());
    }

    #[test]
    fn tilted_cut_conserves_volume() {
        let mut cube = cuboid(Vec3::ZERO, Vec3::splat(2.0), false);
        cube.apply_transform(&Affine3A::from_rotation_y(0.3));

        let (back, front) = cube
            .cut_by_plane(Vec3::new(1.0, 0.7, 0.9), Vec3::new(1.0, 2.0, -0.5))
            .expect("valid plane");

        assert_close(back.volume() + front.volume(), 8.0);
        assert!(back.edge_report().is_watertight());
        assert!(front.edge_report().is_watertight());
    }

    #[test]
    fn plane_missing_the_mesh_leaves_one_side_empty() {
        let cube = cuboid(Vec3::ZERO, Vec3::ONE, false);

        let (below, above) = cube
            .cut_by_plane(Vec3::new(0.0, 0.0, 5.0), Vec3::Z)
            .expect("valid plane");

        assert_eq!(below.vertex_count(), 8);
        assert!(above.is_empty());
        assert_eq!(above.vertex_count(), 0);
    }

    #[test]
    fn zero_normal_is_rejected() {
        let cube = cuboid(Vec3::ZERO, Vec3::ONE, false);

        assert_eq!(
            cube.cut_by_plane(Vec3::ZERO, Vec3::ZERO),
            Err(CoreError::ZeroLengthNormal)
        );
        assert_eq!(
            cube.cut_by_plane(Vec3::ZERO, Vec3::NAN),
            Err(CoreError::ZeroLengthNormal)
        );
    }
}
