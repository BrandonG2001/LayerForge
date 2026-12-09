//! Mesh repair: make a loaded mesh closed and consistently oriented so it
//! slices cleanly.
//!
//! Self-intersections and non-manifold edges are not rebuilt here. Slicing
//! unions each layer's outlines, which resolves overlapping shells the way
//! a printer needs; [`RepairReport::remaining`] reports what is left.

use std::collections::VecDeque;

use glam::Vec3;
use rayon::prelude::*;

use crate::polygon::{chain_loops, loop_normal, triangulate_loops};
use crate::{EdgeReport, TriangleMesh};

/// What [`TriangleMesh::repair`] changed.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RepairReport {
    /// Triangles removed because two corners were the same vertex.
    pub degenerate_removed: usize,
    /// Triangles removed because another triangle used the same vertices.
    pub duplicates_removed: usize,
    /// Triangles flipped to agree with their neighbours.
    pub triangles_flipped: usize,
    /// Holes closed with new triangles.
    pub holes_filled: usize,
    /// Closed shells turned the right way out (they enclosed negative volume).
    pub inverted_shells_fixed: usize,
    /// Edge check after repair.
    pub remaining: EdgeReport,
}

/// Each triangle's shell, plus the flips that make each shell agree.
struct Shells {
    /// Shell index per triangle.
    labels: Vec<u32>,
    count: usize,
    /// Whether each triangle must flip to match its shell's majority.
    flips: Vec<bool>,
}

impl TriangleMesh {
    /// Repair the mesh in place, in this order: remove degenerate and
    /// duplicate triangles, make neighbouring triangles agree on
    /// orientation, fill holes, then turn inside-out shells the right way.
    ///
    /// Holes are triangulated in the plane that best fits them; a hole whose
    /// outline overlaps itself in that plane is closed with a fan from its
    /// centre instead.
    ///
    /// # Returns
    ///
    /// What changed, and the edge check afterwards.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::TriangleMesh;
    /// use layerforge_core::glam::Vec3;
    ///
    /// // A tetrahedron missing its base.
    /// let mut mesh = TriangleMesh::new(
    ///     vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
    ///     vec![[0, 1, 3], [0, 3, 2], [1, 2, 3]],
    /// )?;
    /// let report = mesh.repair();
    /// assert_eq!(report.holes_filled, 1);
    /// assert!(report.remaining.is_watertight());
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    pub fn repair(&mut self) -> RepairReport {
        let degenerate_removed = self.remove_degenerate_triangles();
        let duplicates_removed = self.remove_duplicate_triangles();
        let triangles_flipped = self.orient_consistently();
        let holes_filled = self.fill_holes();
        let inverted_shells_fixed = self.fix_inverted_shells();
        RepairReport {
            degenerate_removed,
            duplicates_removed,
            triangles_flipped,
            holes_filled,
            inverted_shells_fixed,
            remaining: self.edge_report(),
        }
    }

    /// Remove triangles that use one vertex twice. Zero-area triangles with
    /// three distinct vertices stay: they can be what joins two edges.
    fn remove_degenerate_triangles(&mut self) -> usize {
        let before = self.triangles.len();
        self.triangles
            .retain(|&[a, b, c]| a != b && b != c && c != a);
        before - self.triangles.len()
    }

    /// Remove triangles that use the same three vertices as an earlier
    /// triangle, whatever their winding.
    fn remove_duplicate_triangles(&mut self) -> usize {
        let mut keyed: Vec<([u32; 3], u32)> = self
            .triangles
            .par_iter()
            .enumerate()
            .map(|(index, triangle)| {
                let mut key = *triangle;
                key.sort_unstable();
                // Fits: mesh constructors cap triangles below u32::MAX.
                #[allow(clippy::cast_possible_truncation)]
                (key, index as u32)
            })
            .collect();
        keyed.par_sort_unstable();
        let mut keep = vec![true; self.triangles.len()];
        for pair in keyed.windows(2) {
            if pair[0].0 == pair[1].0 {
                keep[pair[1].1 as usize] = false;
            }
        }
        let before = self.triangles.len();
        let mut flags = keep.into_iter();
        self.triangles.retain(|_| flags.next().unwrap_or(true));
        before - self.triangles.len()
    }

    /// Group triangles into shells through edges shared by exactly two
    /// triangles, and work out which triangles disagree with their shell.
    fn shells(&self) -> Shells {
        let adjacency = self.face_adjacency();
        let triangle_count = self.triangles.len();
        let mut labels = vec![u32::MAX; triangle_count];
        let mut flips = vec![false; triangle_count];
        let mut count = 0;
        let mut queue = VecDeque::new();
        let mut members = Vec::new();
        for seed in 0..triangle_count {
            if labels[seed] != u32::MAX {
                continue;
            }
            // Fits: there are fewer shells than triangles.
            #[allow(clippy::cast_possible_truncation)]
            let label = count as u32;
            count += 1;
            labels[seed] = label;
            members.clear();
            queue.push_back(seed);
            while let Some(triangle) = queue.pop_front() {
                members.push(triangle);
                let corners = self.triangles[triangle];
                for (side, neighbor) in adjacency.neighbors(triangle).into_iter().enumerate() {
                    let Some(neighbor) = neighbor.map(|index| index as usize) else {
                        continue;
                    };
                    if labels[neighbor] != u32::MAX {
                        continue;
                    }
                    let edge = (corners[side], corners[(side + 1) % 3]);
                    // Neighbours agree when they traverse the shared edge in
                    // opposite directions.
                    let same_direction = (0..3).any(|k| {
                        let other = self.triangles[neighbor];
                        (other[k], other[(k + 1) % 3]) == edge
                    });
                    flips[neighbor] = flips[triangle] ^ same_direction;
                    labels[neighbor] = label;
                    queue.push_back(neighbor);
                }
            }
            // Flip whichever orientation is the minority.
            let flipped = members.iter().filter(|&&member| flips[member]).count();
            if 2 * flipped > members.len() {
                for &member in &members {
                    flips[member] = !flips[member];
                }
            }
        }
        Shells {
            labels,
            count,
            flips,
        }
    }

    /// Flip triangles so every shell has one consistent orientation.
    fn orient_consistently(&mut self) -> usize {
        let flips = self.shells().flips;
        let mut flipped = 0;
        for (triangle, flip) in self.triangles.iter_mut().zip(flips) {
            if flip {
                triangle.swap(1, 2);
                flipped += 1;
            }
        }
        flipped
    }

    /// Close every loop of boundary edges.
    fn fill_holes(&mut self) -> usize {
        // Boundary edges in the direction their one triangle traverses them.
        let boundary: Vec<[u32; 2]> = self
            .sorted_edge_uses()
            .chunk_by(|left, right| left.key == right.key)
            .filter_map(|uses| match uses {
                [single] => {
                    let (triangle, side) = single.triangle_and_side();
                    let corners = self.triangles[triangle as usize];
                    Some([corners[side], corners[(side + 1) % 3]])
                }
                _ => None,
            })
            .collect();

        let loops = chain_loops(&boundary);
        for ring in &loops {
            // The patch runs against the hole's edges, so it faces the
            // opposite way to the hole's winding.
            let normal = -loop_normal(&self.vertices, ring);
            let patch = normal
                .try_normalize()
                .map(|normal| triangulate_loops(&self.vertices, std::slice::from_ref(ring), normal))
                .filter(|patch| patch.len() == ring.len() - 2);
            match patch {
                Some(patch) => self.triangles.extend(patch),
                None => self.fill_with_fan(ring),
            }
        }
        loops.len()
    }

    /// Close a loop with a fan of triangles around a new centre vertex.
    fn fill_with_fan(&mut self, ring: &[u32]) {
        #[allow(clippy::cast_precision_loss)] // loop lengths are small
        let centre = ring
            .iter()
            .map(|&index| self.vertices[index as usize])
            .sum::<Vec3>()
            / ring.len() as f32;
        // Fits: mesh constructors cap vertices below u32::MAX.
        #[allow(clippy::cast_possible_truncation)]
        let centre_index = self.vertices.len() as u32;
        self.vertices.push(centre);
        self.triangles.extend(
            ring.iter()
                .zip(ring.iter().cycle().skip(1))
                .map(|(&from, &to)| [to, from, centre_index]),
        );
    }

    /// Reverse every closed shell whose enclosed volume is negative.
    fn fix_inverted_shells(&mut self) -> usize {
        let shells = self.shells();
        let mut volumes = vec![0.0_f64; shells.count];
        for (triangle, &label) in self.triangles.iter().zip(&shells.labels) {
            let [a, b, c] = triangle.map(|index| self.vertices[index as usize].as_dvec3());
            volumes[label as usize] += a.dot(b.cross(c));
        }
        let inverted: Vec<bool> = volumes.iter().map(|&volume| volume < 0.0).collect();
        for (triangle, &label) in self.triangles.iter_mut().zip(&shells.labels) {
            if inverted[label as usize] {
                triangle.swap(1, 2);
            }
        }
        inverted.iter().filter(|&&flag| flag).count()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Closed, outward-facing unit cube (same layout as the mesh tests).
    fn cube() -> TriangleMesh {
        let vertices = (0..8_u8)
            .map(|bits| {
                Vec3::new(
                    f32::from(bits & 1),
                    f32::from((bits >> 1) & 1),
                    f32::from((bits >> 2) & 1),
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
        TriangleMesh::new(vertices, triangles).expect("valid cube")
    }

    fn with_triangles(triangles: Vec<[u32; 3]>) -> TriangleMesh {
        TriangleMesh::new(cube().vertices, triangles).expect("valid")
    }

    #[test]
    fn clean_mesh_is_unchanged() {
        let mut mesh = cube();

        let report = mesh.repair();

        assert_eq!(
            report,
            RepairReport {
                remaining: cube().edge_report(),
                ..RepairReport::default()
            }
        );
        assert_eq!(mesh, cube());
    }

    #[test]
    fn flipped_triangle_is_turned_back() {
        let mut triangles = cube().triangles;
        triangles[5].swap(1, 2);
        let mut mesh = with_triangles(triangles);

        let report = mesh.repair();

        assert_eq!(report.triangles_flipped, 1);
        assert_eq!(mesh, cube());
    }

    #[test]
    fn inside_out_cube_is_turned_right_way_out() {
        let mut mesh = cube();
        for triangle in &mut mesh.triangles {
            triangle.swap(1, 2);
        }

        let report = mesh.repair();

        assert_eq!(report.inverted_shells_fixed, 1);
        assert_eq!(report.triangles_flipped, 0);
        assert!((mesh.volume() - 1.0).abs() < 1e-6);
    }

    #[test]
    fn missing_triangle_is_filled() {
        let mut mesh = with_triangles(cube().triangles[1..].to_vec());

        let report = mesh.repair();

        assert_eq!(report.holes_filled, 1);
        assert!(report.remaining.is_watertight());
        assert!((mesh.volume() - 1.0).abs() < 1e-6);
    }

    #[test]
    fn missing_face_is_filled_flat() {
        let mut mesh = with_triangles(cube().triangles[2..].to_vec());

        let report = mesh.repair();

        assert_eq!(report.holes_filled, 1);
        assert_eq!(mesh.vertex_count(), 8, "planar hole needs no centre vertex");
        assert_eq!(mesh.triangle_count(), 12);
        assert!(report.remaining.is_watertight());
        assert!((mesh.volume() - 1.0).abs() < 1e-6);
    }

    #[test]
    fn degenerate_and_duplicate_triangles_are_removed() {
        let mut triangles = cube().triangles;
        triangles.push([0, 0, 3]);
        triangles.push([2, 1, 0]); // same vertices as [0, 2, 1]
        triangles.push([1, 2, 3]); // exact copy
        let mut mesh = with_triangles(triangles);

        let report = mesh.repair();

        assert_eq!(report.degenerate_removed, 1);
        assert_eq!(report.duplicates_removed, 2);
        assert_eq!(mesh, cube());
    }

    #[test]
    fn fan_fill_closes_a_hole() {
        // The fan is the fallback when earcut cannot triangulate a hole.
        // Removing triangle [0, 2, 1] leaves the boundary 0 -> 1 -> 2 as its
        // neighbours traverse it.
        let mut mesh = with_triangles(cube().triangles[1..].to_vec());
        let ring = [0, 1, 2];

        mesh.fill_with_fan(&ring);

        assert_eq!(mesh.vertex_count(), 9);
        assert!(mesh.edge_report().is_watertight());
    }

    #[test]
    fn report_keeps_non_manifold_edges_it_cannot_fix() {
        let vertices = vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, Vec3::NEG_Y];
        let mut fan =
            TriangleMesh::new(vertices, vec![[0, 1, 2], [1, 0, 3], [0, 1, 4]]).expect("valid");

        let report = fan.repair();

        assert!(report.remaining.non_manifold_edges > 0);
    }
}
