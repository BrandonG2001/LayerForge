//! Planar polygon helpers shared by hole filling and plane cuts.

use std::collections::{HashMap, HashSet};

use earcut::Earcut;
use glam::{DVec3, Vec3};

/// Chain directed edges into closed loops, each following its edges'
/// direction. Chains that never close (on a non-watertight input) are
/// dropped. Where several loops touch at one vertex, each edge still ends up
/// in exactly one loop.
pub(crate) fn chain_loops(edges: &[[u32; 2]]) -> Vec<Vec<u32>> {
    let mut outgoing: HashMap<u32, Vec<u32>> = HashMap::with_capacity(edges.len());
    for &[from, to] in edges {
        outgoing.entry(from).or_default().push(to);
    }
    let mut loops = Vec::new();
    for &[start, _] in edges {
        // Every `pop` consumes an edge, so this terminates.
        while let Some(first) = outgoing.get_mut(&start).and_then(Vec::pop) {
            let mut ring = vec![start];
            let mut current = first;
            let mut closed = true;
            while current != start {
                ring.push(current);
                if let Some(next) = outgoing.get_mut(&current).and_then(Vec::pop) {
                    current = next;
                } else {
                    closed = false;
                    break;
                }
            }
            if closed {
                loops.push(ring);
            }
        }
    }
    loops
}

/// Area-weighted normal of a loop (Newell's method), pointing the way the
/// loop winds counter-clockwise. Zero for a degenerate loop.
pub(crate) fn loop_normal(vertices: &[Vec3], ring: &[u32]) -> Vec3 {
    let point = |index: u32| vertices[index as usize].as_dvec3();
    let origin = ring.first().map_or(DVec3::ZERO, |&index| point(index));
    let doubled_area: DVec3 = ring
        .iter()
        .zip(ring.iter().cycle().skip(1))
        .map(|(&from, &to)| (point(from) - origin).cross(point(to) - origin))
        .sum();
    doubled_area.as_vec3()
}

/// Triangulate loops lying in one plane. A loop inside an odd number of
/// other loops is a hole in the smallest loop around it.
///
/// # Arguments
///
/// * `vertices` - Positions the loops index into.
/// * `loops` - Closed loops of vertex indices; their winding is ignored.
/// * `normal` - Unit normal of the plane.
///
/// # Returns
///
/// Triangles wound counter-clockwise when seen from the side `normal`
/// points to. A polygon that cannot be triangulated (for example, one that
/// overlaps itself) yields fewer than `vertices - 2` triangles.
pub(crate) fn triangulate_loops(
    vertices: &[Vec3],
    loops: &[Vec<u32>],
    normal: Vec3,
) -> Vec<[u32; 3]> {
    let normal = normal.as_dvec3();
    let u_axis = normal.any_orthonormal_vector();
    // u x v = normal, so counter-clockwise in (u, v) faces along `normal`.
    let v_axis = normal.cross(u_axis);
    let origin = loops
        .first()
        .and_then(|ring| ring.first())
        .map_or(DVec3::ZERO, |&index| vertices[index as usize].as_dvec3());
    let rings: Vec<Vec<[f64; 2]>> = loops
        .iter()
        .map(|ring| {
            ring.iter()
                .map(|&index| {
                    let offset = vertices[index as usize].as_dvec3() - origin;
                    [offset.dot(u_axis), offset.dot(v_axis)]
                })
                .collect()
        })
        .collect();
    let areas: Vec<f64> = rings.iter().map(|ring| signed_area(ring).abs()).collect();

    // For each loop, the loops strictly around it.
    let enclosing: Vec<Vec<usize>> = (0..rings.len())
        .map(|inner| {
            (0..rings.len())
                .filter(|&outer| {
                    outer != inner
                        && areas[outer] > areas[inner]
                        && contains(&rings[outer], rings[inner][0])
                })
                .collect()
        })
        .collect();
    let parent = |ring: usize| {
        enclosing[ring]
            .iter()
            .copied()
            .min_by(|&left, &right| areas[left].total_cmp(&areas[right]))
    };

    let mut earcut = Earcut::new();
    let mut triangles = Vec::new();
    let mut corner_ids: Vec<u32> = Vec::new();
    let mut points: Vec<[f64; 2]> = Vec::new();
    let mut hole_starts: Vec<u32> = Vec::new();
    let mut output: Vec<u32> = Vec::new();
    let mut group: Vec<usize> = Vec::new();
    for outer in (0..rings.len()).filter(|&ring| enclosing[ring].len() % 2 == 0) {
        corner_ids.clear();
        points.clear();
        hole_starts.clear();
        group.clear();
        group.push(outer);
        group.extend((0..rings.len()).filter(|&ring| {
            enclosing[ring].len() == enclosing[outer].len() + 1 && parent(ring) == Some(outer)
        }));
        for &ring in &group {
            if ring != outer {
                // Fits: a cap has far fewer than 2^32 points.
                #[allow(clippy::cast_possible_truncation)]
                hole_starts.push(points.len() as u32);
            }
            points.extend_from_slice(&rings[ring]);
            corner_ids.extend_from_slice(&loops[ring]);
        }
        earcut.earcut(points.iter().copied(), &hole_starts, &mut output);
        let first_new = triangles.len();
        triangles.extend(output.chunks_exact(3).map(|corner| {
            let [a, b, c] = [corner[0], corner[1], corner[2]].map(|index| index as usize);
            let ids = [corner_ids[a], corner_ids[b], corner_ids[c]];
            if cross_2d(points[a], points[b], points[c]) >= 0.0 {
                ids
            } else {
                [ids[0], ids[2], ids[1]]
            }
        }));
        reinsert_skipped_points(
            &mut triangles,
            first_new,
            group.iter().map(|&ring| loops[ring].as_slice()),
        );
    }
    triangles
}

/// Put back ring points that earcut skipped.
///
/// Earcut drops points exactly in line with their neighbours. The mesh
/// around a cap still has those points, so a cap edge that jumps over them
/// would not meet the mesh's edges. Each triangle with such an edge becomes
/// a fan through the skipped points, from a corner away from them.
///
/// # Arguments
///
/// * `triangles` - Output; entries from `first_new` on are this polygon's.
/// * `first_new` - Index of the polygon's first triangle.
/// * `rings` - The polygon's outer ring and holes, as vertex indices.
fn reinsert_skipped_points<'r>(
    triangles: &mut Vec<[u32; 3]>,
    first_new: usize,
    rings: impl Iterator<Item = &'r [u32]>,
) {
    let used: HashSet<u32> = triangles[first_new..].iter().flatten().copied().collect();
    // (from, to) -> the points skipped between them, in that direction.
    let mut skipped: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
    for ring in rings {
        let Some(start) = ring.iter().position(|vertex| used.contains(vertex)) else {
            continue;
        };
        let mut at = start;
        loop {
            let mut run = Vec::new();
            let mut next = (at + 1) % ring.len();
            while !used.contains(&ring[next]) {
                run.push(ring[next]);
                next = (next + 1) % ring.len();
            }
            if !run.is_empty() {
                let reversed = run.iter().rev().copied().collect();
                skipped.insert((ring[at], ring[next]), run);
                skipped.insert((ring[next], ring[at]), reversed);
            }
            at = next;
            if at == start {
                break;
            }
        }
    }
    if skipped.is_empty() {
        return;
    }

    let polygon_triangles = triangles.split_off(first_new);
    let mut outline = Vec::new();
    for triangle in polygon_triangles {
        let runs = [0, 1, 2].map(|side| skipped.get(&(triangle[side], triangle[(side + 1) % 3])));
        if runs.iter().all(Option::is_none) {
            triangles.push(triangle);
            continue;
        }
        // Start at a corner whose two sides skip nothing, if there is one,
        // so no fan triangle lies flat along an edge.
        let apex = (0..3)
            .find(|&corner| runs[corner].is_none() && runs[(corner + 2) % 3].is_none())
            .unwrap_or(0);
        outline.clear();
        for offset in 0..3 {
            let side = (apex + offset) % 3;
            outline.push(triangle[side]);
            if let Some(run) = runs[side] {
                outline.extend_from_slice(run);
            }
        }
        triangles.extend(
            outline
                .windows(2)
                .skip(1)
                .map(|pair| [outline[0], pair[0], pair[1]]),
        );
    }
}

/// Twice the signed area of triangle `abc` (positive when counter-clockwise).
fn cross_2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Signed area of a closed ring (shoelace formula).
fn signed_area(ring: &[[f64; 2]]) -> f64 {
    ring.iter()
        .zip(ring.iter().cycle().skip(1))
        .map(|(a, b)| a[0] * b[1] - b[0] * a[1])
        .sum::<f64>()
        / 2.0
}

/// Even-odd point-in-polygon test.
fn contains(ring: &[[f64; 2]], point: [f64; 2]) -> bool {
    let mut inside = false;
    for (a, b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
        if (a[1] > point[1]) != (b[1] > point[1]) {
            let crossing_x = a[0] + (point[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if point[0] < crossing_x {
                inside = !inside;
            }
        }
    }
    inside
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Corners of an axis-aligned square in the XY plane, counter-clockwise.
    fn square(vertices: &mut Vec<Vec3>, min: f32, max: f32) -> Vec<u32> {
        let first = u32::try_from(vertices.len()).expect("small test");
        vertices.extend([
            Vec3::new(min, min, 0.0),
            Vec3::new(max, min, 0.0),
            Vec3::new(max, max, 0.0),
            Vec3::new(min, max, 0.0),
        ]);
        (first..first + 4).collect()
    }

    fn area(vertices: &[Vec3], triangles: &[[u32; 3]]) -> f32 {
        triangles
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|index| vertices[index as usize]);
                (b - a).cross(c - a).z / 2.0
            })
            .sum()
    }

    #[test]
    fn chain_loops_follows_edge_direction() {
        let loops = chain_loops(&[[2, 0], [0, 1], [1, 2]]);

        assert_eq!(loops, vec![vec![2, 0, 1]]);
    }

    #[test]
    fn chain_loops_separates_loops_sharing_a_vertex() {
        // Two triangles touching at vertex 0 (a bow tie).
        let loops = chain_loops(&[[0, 1], [1, 2], [2, 0], [0, 3], [3, 4], [4, 0]]);

        assert_eq!(loops.len(), 2);
        assert_eq!(loops.iter().map(Vec::len).sum::<usize>(), 6);
    }

    #[test]
    fn chain_loops_drops_open_chains() {
        assert_eq!(chain_loops(&[[0, 1], [1, 2]]), Vec::<Vec<u32>>::new());
    }

    #[test]
    fn loop_normal_follows_winding() {
        let mut vertices = Vec::new();
        let ring = square(&mut vertices, 0.0, 2.0);

        let normal = loop_normal(&vertices, &ring);

        assert_eq!(normal, Vec3::new(0.0, 0.0, 8.0));
    }

    #[test]
    fn square_with_square_hole_triangulates_its_area() {
        let mut vertices = Vec::new();
        let outer = square(&mut vertices, 0.0, 4.0);
        let mut hole = square(&mut vertices, 1.0, 3.0);
        hole.reverse();

        let triangles = triangulate_loops(&vertices, &[hole, outer], Vec3::Z);

        assert_eq!(triangles.len(), 8);
        assert!((area(&vertices, &triangles) - 12.0).abs() < 1e-5);
    }

    #[test]
    fn triangles_face_the_requested_normal() {
        let mut vertices = Vec::new();
        let ring = square(&mut vertices, 0.0, 1.0);

        let up = triangulate_loops(&vertices, std::slice::from_ref(&ring), Vec3::Z);
        let down = triangulate_loops(&vertices, &[ring], Vec3::NEG_Z);

        assert!((area(&vertices, &up) - 1.0).abs() < 1e-6);
        assert!((area(&vertices, &down) + 1.0).abs() < 1e-6);
    }

    #[test]
    fn collinear_points_are_kept_as_corners() {
        // A unit square with a point in the middle of every side: earcut
        // drops the midpoints, and they must come back.
        let vertices = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.5, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 0.5, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.5, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.5, 0.0),
        ];
        let ring: Vec<u32> = (0..8).collect();

        let triangles = triangulate_loops(&vertices, &[ring], Vec3::Z);

        let used: HashSet<u32> = triangles.iter().flatten().copied().collect();
        assert_eq!(used.len(), 8);
        assert_eq!(triangles.len(), 6);
        assert!((area(&vertices, &triangles) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn island_inside_hole_is_its_own_polygon() {
        let mut vertices = Vec::new();
        let outer = square(&mut vertices, 0.0, 10.0);
        let hole = square(&mut vertices, 2.0, 8.0);
        let island = square(&mut vertices, 4.0, 6.0);

        let triangles = triangulate_loops(&vertices, &[outer, hole, island], Vec3::Z);

        assert!((area(&vertices, &triangles) - (100.0 - 36.0 + 4.0)).abs() < 1e-4);
    }
}
