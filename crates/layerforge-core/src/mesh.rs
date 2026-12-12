//! Indexed triangle meshes: the in-memory form of every loaded model.

use glam::{Affine3A, Quat, Vec3};
// The rayon prelude adds `.par_iter()` and friends to slices and `Vec`s.
use rayon::prelude::*;

use crate::CoreError;

/// Minimum items per rayon task. Below this, splitting work across threads
/// costs more than it saves.
const PARALLEL_MIN_LEN: usize = 4096;

/// An axis-aligned bounding box.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aabb {
    /// Corner with the smallest X, Y and Z.
    pub min: Vec3,
    /// Corner with the largest X, Y and Z.
    pub max: Vec3,
}

impl Aabb {
    /// Extent along each axis.
    ///
    /// # Returns
    ///
    /// `max - min`.
    #[must_use]
    pub fn size(&self) -> Vec3 {
        self.max - self.min
    }

    /// Midpoint of the box.
    ///
    /// # Returns
    ///
    /// `(min + max) / 2`.
    #[must_use]
    pub fn center(&self) -> Vec3 {
        (self.min + self.max) * 0.5
    }

    /// The smallest box holding both `self` and `other`.
    ///
    /// # Arguments
    ///
    /// * `other` - The second box.
    ///
    /// # Returns
    ///
    /// A box from the lower of the two minimums to the higher of the two
    /// maximums.
    #[must_use]
    pub fn union(self, other: Self) -> Self {
        Self {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }
}

/// Counts from checking every edge of a mesh.
///
/// In a watertight mesh every edge is shared by exactly two triangles that
/// traverse it in opposite directions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct EdgeReport {
    /// Number of distinct edges.
    pub edge_count: usize,
    /// Edges used by only one triangle (holes in the surface).
    pub boundary_edges: usize,
    /// Edges shared by more than two triangles.
    pub non_manifold_edges: usize,
    /// Edges whose two triangles traverse them the same way, meaning one
    /// of the two has its normal flipped.
    pub misoriented_edges: usize,
}

impl EdgeReport {
    /// Whether the surface is closed, manifold and consistently oriented.
    ///
    /// # Returns
    ///
    /// `true` when every edge is shared by exactly two opposed triangles.
    #[must_use]
    pub fn is_watertight(&self) -> bool {
        self.boundary_edges == 0 && self.non_manifold_edges == 0 && self.misoriented_edges == 0
    }
}

/// Each triangle's neighbours, from [`TriangleMesh::face_adjacency`].
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct FaceAdjacency {
    neighbors: Vec<[Option<u32>; 3]>,
}

impl FaceAdjacency {
    /// Neighbours of one triangle.
    ///
    /// # Arguments
    ///
    /// * `triangle` - Triangle index.
    ///
    /// # Returns
    ///
    /// For side `k` (from corner `k` to corner `(k + 1) % 3`), the triangle
    /// across that edge, or `None` on a hole or non-manifold edge.
    ///
    /// # Panics
    ///
    /// Panics if `triangle` is out of range, like slice indexing.
    #[must_use]
    pub fn neighbors(&self, triangle: usize) -> [Option<u32>; 3] {
        self.neighbors[triangle]
    }

    /// The whole table, indexed by triangle.
    ///
    /// # Returns
    ///
    /// One `[side 0, side 1, side 2]` entry per triangle.
    #[must_use]
    pub fn as_slice(&self) -> &[[Option<u32>; 3]] {
        &self.neighbors
    }
}

/// One triangle's use of an edge, for sorting edges together.
#[derive(Debug, Clone, Copy)]
pub(crate) struct EdgeUse {
    /// Lower vertex index in the high 32 bits, higher in the low 32 bits.
    pub(crate) key: u64,
    /// `triangle * 3 + side`.
    pub(crate) corner: u32,
    /// Whether the triangle traverses the edge from lower to higher vertex.
    pub(crate) forward: bool,
}

impl EdgeUse {
    pub(crate) fn triangle_and_side(self) -> (u32, usize) {
        (self.corner / 3, (self.corner % 3) as usize)
    }
}

/// Union-find over vertex indices, with path halving and union by size.
struct DisjointSets {
    parent: Vec<u32>,
    size: Vec<u32>,
}

impl DisjointSets {
    fn new(count: usize) -> Self {
        // Fits: mesh constructors cap vertex counts at u32::MAX.
        #[allow(clippy::cast_possible_truncation)]
        let parent = (0..count as u32).collect();
        Self {
            parent,
            size: vec![1; count],
        }
    }

    fn find(&mut self, mut item: u32) -> u32 {
        while self.parent[item as usize] != item {
            let grandparent = self.parent[self.parent[item as usize] as usize];
            self.parent[item as usize] = grandparent;
            item = grandparent;
        }
        item
    }

    fn union(&mut self, left: u32, right: u32) {
        let (mut left, mut right) = (self.find(left), self.find(right));
        if left == right {
            return;
        }
        if self.size[left as usize] < self.size[right as usize] {
            // Attach the smaller tree under the larger to keep trees shallow.
            std::mem::swap(&mut left, &mut right);
        }
        self.parent[right as usize] = left;
        self.size[left as usize] += self.size[right as usize];
    }
}

/// A triangle mesh with shared vertices.
///
/// Triangles are counter-clockwise when seen from outside, so normals point
/// outwards (the STL and 3MF convention). Vertices are `f32` millimetres,
/// the precision every mesh file format stores.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TriangleMesh {
    pub(crate) vertices: Vec<Vec3>,
    pub(crate) triangles: Vec<[u32; 3]>,
}

impl TriangleMesh {
    /// Build a mesh from vertices and triangles that index into them.
    ///
    /// # Arguments
    ///
    /// * `vertices` - Vertex positions in millimetres.
    /// * `triangles` - Vertex indices, three per triangle, counter-clockwise
    ///   seen from outside.
    ///
    /// # Returns
    ///
    /// The mesh.
    ///
    /// # Errors
    ///
    /// Returns [`CoreError::NonFiniteVertex`] if a vertex has a NaN or infinite component.
    /// Returns [`CoreError::VertexIndexOutOfRange`] if a triangle refers to a missing vertex.
    /// Returns [`CoreError::MeshTooLarge`] if there are more than `u32::MAX`
    /// vertices or triangle corners.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::TriangleMesh;
    /// use layerforge_core::glam::Vec3;
    ///
    /// let mesh = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]])?;
    /// assert_eq!(mesh.triangle_count(), 1);
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    pub fn new(vertices: Vec<Vec3>, triangles: Vec<[u32; 3]>) -> Result<Self, CoreError> {
        let corner_count = 3 * triangles.len();
        if u32::try_from(corner_count.max(vertices.len())).is_err() {
            return Err(CoreError::MeshTooLarge { corner_count });
        }
        if let Some(index) = vertices
            .par_iter()
            .position_first(|vertex| !vertex.is_finite())
        {
            return Err(CoreError::NonFiniteVertex { index });
        }
        let vertex_count = vertices.len();
        let out_of_range =
            triangles
                .par_iter()
                .enumerate()
                .find_map_first(|(triangle, corners)| {
                    corners
                        .iter()
                        .copied()
                        .find(|&index| index as usize >= vertex_count)
                        .map(|index| (triangle, index))
                });
        // `if let Some(..) = ..` runs the block only when the value matches
        // the pattern, like `if (x := f()) is not None:` in Python.
        if let Some((triangle, index)) = out_of_range {
            return Err(CoreError::VertexIndexOutOfRange {
                triangle,
                index,
                vertex_count,
            });
        }
        Ok(Self {
            vertices,
            triangles,
        })
    }

    /// Build a mesh from separate triangles, merging corners at the same
    /// position into shared vertices.
    ///
    /// File formats such as STL store every triangle's corners separately.
    /// Welding them is what makes edge adjacency, repair and slicing
    /// possible. Corners merge only when bit-for-bit equal (with `-0.0`
    /// treated as `0.0`), so no geometry moves. Runs in parallel in
    /// O(n log n).
    ///
    /// # Arguments
    ///
    /// * `soup` - Triangles as three corner positions each, counter-clockwise
    ///   seen from outside.
    ///
    /// # Returns
    ///
    /// The welded mesh, with triangles in input order.
    ///
    /// # Errors
    ///
    /// Returns [`CoreError::NonFiniteVertex`] (with the corner index) if a corner
    /// has a NaN or infinite component.
    /// Returns [`CoreError::MeshTooLarge`] if there are more than `u32::MAX` corners.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::TriangleMesh;
    /// use layerforge_core::glam::Vec3;
    ///
    /// // Two triangles forming a square share two corners.
    /// let soup = [
    ///     [Vec3::ZERO, Vec3::X, Vec3::ONE.with_z(0.0)],
    ///     [Vec3::ZERO, Vec3::ONE.with_z(0.0), Vec3::Y],
    /// ];
    /// let mesh = TriangleMesh::from_triangle_soup(&soup)?;
    /// assert_eq!(mesh.vertex_count(), 4);
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    pub fn from_triangle_soup(soup: &[[Vec3; 3]]) -> Result<Self, CoreError> {
        // `as_flattened` views `&[[Vec3; 3]]` as `&[Vec3]` without copying.
        let corners = soup.as_flattened();
        if u32::try_from(corners.len()).is_err() {
            return Err(CoreError::MeshTooLarge {
                corner_count: corners.len(),
            });
        }
        if let Some(index) = corners
            .par_iter()
            .position_first(|corner| !corner.is_finite())
        {
            return Err(CoreError::NonFiniteVertex { index });
        }

        // Sort (position bits, corner index) pairs so equal positions sit
        // next to each other, then give each run of equal keys one vertex.
        #[allow(clippy::cast_possible_truncation)] // length checked above
        let mut keyed: Vec<([u32; 3], u32)> = corners
            .par_iter()
            .enumerate()
            .map(|(index, &corner)| (position_key(corner), index as u32))
            .collect();
        keyed.par_sort_unstable();

        let mut corner_to_vertex = vec![0_u32; corners.len()];
        let mut vertices = Vec::new();
        let mut previous_key = None;
        for (key, corner) in keyed {
            if previous_key != Some(key) {
                vertices.push(corners[corner as usize]);
                previous_key = Some(key);
            }
            #[allow(clippy::cast_possible_truncation)] // vertices <= corners <= u32::MAX
            let vertex = (vertices.len() - 1) as u32;
            corner_to_vertex[corner as usize] = vertex;
        }

        let triangles = corner_to_vertex
            .chunks_exact(3)
            .map(|corner| [corner[0], corner[1], corner[2]])
            .collect();
        Ok(Self {
            vertices,
            triangles,
        })
    }

    /// Vertex positions in millimetres.
    ///
    /// # Returns
    ///
    /// All vertices, in index order.
    #[must_use]
    pub fn vertices(&self) -> &[Vec3] {
        &self.vertices
    }

    /// Triangles as vertex-index triples.
    ///
    /// # Returns
    ///
    /// All triangles, counter-clockwise seen from outside.
    #[must_use]
    pub fn triangles(&self) -> &[[u32; 3]] {
        &self.triangles
    }

    /// Number of vertices.
    ///
    /// # Returns
    ///
    /// The vertex count.
    #[must_use]
    pub fn vertex_count(&self) -> usize {
        self.vertices.len()
    }

    /// Number of triangles.
    ///
    /// # Returns
    ///
    /// The triangle count.
    #[must_use]
    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    /// Whether the mesh has no triangles.
    ///
    /// # Returns
    ///
    /// `true` for an empty mesh.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }

    /// The three corner positions of every triangle, in parallel.
    fn par_corners(&self) -> impl IndexedParallelIterator<Item = [Vec3; 3]> + '_ {
        self.triangles
            .par_iter()
            .with_min_len(PARALLEL_MIN_LEN)
            .map(|triangle| triangle.map(|index| self.vertices[index as usize]))
    }

    /// The smallest axis-aligned box holding every vertex.
    ///
    /// # Returns
    ///
    /// The box, or `None` if the mesh has no vertices.
    #[must_use]
    pub fn bounding_box(&self) -> Option<Aabb> {
        self.vertices
            .par_iter()
            .with_min_len(PARALLEL_MIN_LEN)
            .map(|&vertex| Aabb {
                min: vertex,
                max: vertex,
            })
            .reduce_with(Aabb::union)
    }

    /// Enclosed volume in cubic millimetres.
    ///
    /// Sums the signed volumes of the tetrahedra formed by each triangle and
    /// the origin, accumulating in `f64`. Meaningful only for watertight
    /// meshes (see [`TriangleMesh::edge_report`]).
    ///
    /// # Returns
    ///
    /// The volume; negative if the triangles face inwards.
    #[must_use]
    pub fn volume(&self) -> f64 {
        let six_times_volume: f64 = self
            .par_corners()
            .map(|[a, b, c]| a.as_dvec3().dot(b.as_dvec3().cross(c.as_dvec3())))
            .sum();
        six_times_volume / 6.0
    }

    /// Check every edge for holes, non-manifold sharing and flipped
    /// neighbours. Runs in parallel in O(n log n).
    ///
    /// # Returns
    ///
    /// Counts of each kind of edge.
    #[must_use]
    pub fn edge_report(&self) -> EdgeReport {
        let mut report = EdgeReport::default();
        for shared in self
            .sorted_edge_uses()
            .chunk_by(|left, right| left.key == right.key)
        {
            report.edge_count += 1;
            match shared {
                [_] => report.boundary_edges += 1,
                [first, second] if first.forward == second.forward => {
                    report.misoriented_edges += 1;
                }
                [_, _] => {}
                _ => report.non_manifold_edges += 1,
            }
        }
        report
    }

    /// Find each triangle's neighbour across each of its edges. Runs in
    /// parallel in O(n log n).
    ///
    /// Only edges shared by exactly two triangles link them; edges on a hole
    /// or shared by three or more triangles have no neighbour. Neighbours
    /// are linked even when their winding disagrees, so repair can find and
    /// flip them.
    ///
    /// # Returns
    ///
    /// The neighbour table.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::TriangleMesh;
    /// use layerforge_core::glam::Vec3;
    ///
    /// let square = TriangleMesh::new(
    ///     vec![Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y],
    ///     vec![[0, 1, 2], [0, 2, 3]],
    /// )?;
    /// let adjacency = square.face_adjacency();
    /// // Triangle 0's third edge (corner 2 -> corner 0) borders triangle 1.
    /// assert_eq!(adjacency.neighbors(0), [None, None, Some(1)]);
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    #[must_use]
    pub fn face_adjacency(&self) -> FaceAdjacency {
        let mut neighbors = vec![[None; 3]; self.triangles.len()];
        for shared in self
            .sorted_edge_uses()
            .chunk_by(|left, right| left.key == right.key)
        {
            if let [first, second] = shared {
                let (first_triangle, first_side) = first.triangle_and_side();
                let (second_triangle, second_side) = second.triangle_and_side();
                neighbors[first_triangle as usize][first_side] = Some(second_triangle);
                neighbors[second_triangle as usize][second_side] = Some(first_triangle);
            }
        }
        FaceAdjacency { neighbors }
    }

    /// Every triangle edge, sorted so uses of the same edge are adjacent.
    pub(crate) fn sorted_edge_uses(&self) -> Vec<EdgeUse> {
        let mut edges: Vec<EdgeUse> =
            self.triangles
                .par_iter()
                .enumerate()
                .with_min_len(PARALLEL_MIN_LEN)
                .flat_map_iter(|(triangle, &[a, b, c])| {
                    [(a, b), (b, c), (c, a)].into_iter().enumerate().map(
                        move |(side, (from, to))| EdgeUse {
                            key: (u64::from(from.min(to)) << 32) | u64::from(from.max(to)),
                            // Fits: `new` and `from_triangle_soup` cap corners at u32::MAX.
                            #[allow(clippy::cast_possible_truncation)]
                            corner: (triangle * 3 + side) as u32,
                            forward: from < to,
                        },
                    )
                })
                .collect();
        edges.par_sort_unstable_by_key(|edge| edge.key);
        edges
    }

    /// Split the mesh into its connected parts: groups of triangles linked
    /// through shared vertices. A file holding several separate objects
    /// loads as one mesh; this separates them.
    ///
    /// # Returns
    ///
    /// One mesh per part, ordered by each part's first triangle. Vertices no
    /// triangle uses are dropped.
    #[must_use]
    pub fn split_into_parts(&self) -> Vec<TriangleMesh> {
        let mut sets = DisjointSets::new(self.vertices.len());
        for &[a, b, c] in &self.triangles {
            sets.union(a, b);
            sets.union(a, c);
        }

        // Each vertex belongs to exactly one part, so one remap table serves
        // all parts.
        let mut part_of_root = vec![None; self.vertices.len()];
        let mut new_index = vec![0_u32; self.vertices.len()];
        let mut parts: Vec<TriangleMesh> = Vec::new();
        for triangle in &self.triangles {
            let root = sets.find(triangle[0]) as usize;
            let part = *part_of_root[root].get_or_insert_with(|| {
                parts.push(Self::default());
                parts.len() - 1
            });
            let mesh = &mut parts[part];
            let remapped = triangle.map(|vertex| {
                let vertex = vertex as usize;
                if new_index[vertex] == 0 {
                    mesh.vertices.push(self.vertices[vertex]);
                    // Stored +1 so 0 can mean "not yet copied".
                    #[allow(clippy::cast_possible_truncation)] // part <= whole mesh
                    let stored = mesh.vertices.len() as u32;
                    new_index[vertex] = stored;
                }
                new_index[vertex] - 1
            });
            mesh.triangles.push(remapped);
        }
        parts
    }

    /// Add another mesh's triangles to this one.
    ///
    /// # Arguments
    ///
    /// * `other` - The mesh to copy in. Its vertices are not welded to
    ///   this mesh's.
    ///
    /// # Errors
    ///
    /// Returns [`CoreError::MeshTooLarge`] if the combined mesh would exceed
    /// `u32::MAX` vertices or triangle corners; `self` is then unchanged.
    pub fn append(&mut self, other: &Self) -> Result<(), CoreError> {
        let vertex_count = self.vertices.len() + other.vertices.len();
        let corner_count = 3 * (self.triangles.len() + other.triangles.len());
        let offset = u32::try_from(self.vertices.len())
            .ok()
            .filter(|_| u32::try_from(vertex_count.max(corner_count)).is_ok())
            .ok_or(CoreError::MeshTooLarge { corner_count })?;
        self.vertices.extend_from_slice(&other.vertices);
        self.triangles.extend(
            other
                .triangles
                .iter()
                .map(|triangle| triangle.map(|index| index + offset)),
        );
        Ok(())
    }

    /// Apply an affine transform (move, rotate, scale, mirror) to every
    /// vertex.
    ///
    /// A transform that mirrors (negative determinant) would turn the
    /// surface inside out, so triangle winding is reversed to keep normals
    /// pointing outwards.
    ///
    /// # Arguments
    ///
    /// * `transform` - The transform to apply.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::TriangleMesh;
    /// use layerforge_core::glam::{Affine3A, Vec3};
    ///
    /// let mut mesh = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]])?;
    /// mesh.apply_transform(&Affine3A::from_translation(Vec3::new(10.0, 0.0, 0.0)));
    /// assert_eq!(mesh.vertices()[0], Vec3::new(10.0, 0.0, 0.0));
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    pub fn apply_transform(&mut self, transform: &Affine3A) {
        self.vertices
            .par_iter_mut()
            .with_min_len(PARALLEL_MIN_LEN)
            .for_each(|vertex| *vertex = transform.transform_point3(*vertex));
        if transform.matrix3.determinant() < 0.0 {
            self.triangles
                .par_iter_mut()
                .with_min_len(PARALLEL_MIN_LEN)
                .for_each(|triangle| triangle.swap(1, 2));
        }
    }

    /// Move the mesh vertically so its lowest point sits on the bed (Z = 0).
    pub fn place_on_bed(&mut self) {
        if let Some(bounds) = self.bounding_box() {
            self.apply_transform(&Affine3A::from_translation(Vec3::new(
                0.0,
                0.0,
                -bounds.min.z,
            )));
        }
    }

    /// Rotate the mesh so one triangle faces straight down, then place it on
    /// the bed.
    ///
    /// # Arguments
    ///
    /// * `triangle` - Index of the triangle to lay flat.
    ///
    /// # Errors
    ///
    /// Returns [`CoreError::TriangleIndexOutOfRange`] if `triangle` does not exist.
    /// Returns [`CoreError::DegenerateTriangle`] if the triangle has zero area.
    pub fn lay_flat(&mut self, triangle: usize) -> Result<(), CoreError> {
        let corners = self
            .triangles
            .get(triangle)
            .ok_or(CoreError::TriangleIndexOutOfRange {
                triangle,
                triangle_count: self.triangles.len(),
            })?
            .map(|index| self.vertices[index as usize]);
        let normal = (corners[1] - corners[0])
            .cross(corners[2] - corners[0])
            .try_normalize()
            .ok_or(CoreError::DegenerateTriangle { triangle })?;
        self.apply_transform(&Affine3A::from_quat(Quat::from_rotation_arc(
            normal,
            Vec3::NEG_Z,
        )));
        self.place_on_bed();
        Ok(())
    }
}

/// Bit pattern of a position, with `-0.0` folded into `0.0` so the two
/// weld together.
fn position_key(position: Vec3) -> [u32; 3] {
    // IEEE 754: -0.0 + 0.0 == +0.0, and every other value is unchanged.
    let folded = position + Vec3::ZERO;
    [folded.x.to_bits(), folded.y.to_bits(), folded.z.to_bits()]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A closed, outward-facing cube from (0,0,0) to (`side`, `side`, `side`).
    fn cube(side: f32) -> TriangleMesh {
        let vertices = (0..8_u8)
            .map(|bits| {
                Vec3::new(
                    f32::from(bits & 1) * side,
                    f32::from((bits >> 1) & 1) * side,
                    f32::from((bits >> 2) & 1) * side,
                )
            })
            .collect();
        let triangles = vec![
            [0, 2, 1],
            [1, 2, 3], // bottom (z = 0)
            [4, 5, 6],
            [5, 7, 6], // top
            [0, 1, 4],
            [1, 5, 4], // front (y = 0)
            [2, 6, 3],
            [3, 6, 7], // back
            [0, 4, 2],
            [2, 4, 6], // left (x = 0)
            [1, 3, 5],
            [3, 7, 5], // right
        ];
        TriangleMesh::new(vertices, triangles).expect("cube is valid")
    }

    /// The cube's triangles with separate corners, as an STL would store them.
    fn cube_soup(side: f32) -> Vec<[Vec3; 3]> {
        let mesh = cube(side);
        mesh.triangles()
            .iter()
            .map(|triangle| triangle.map(|index| mesh.vertices()[index as usize]))
            .collect()
    }

    fn assert_close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1e-4,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn new_rejects_out_of_range_index() {
        let result = TriangleMesh::new(vec![Vec3::ZERO; 3], vec![[0, 1, 2], [0, 1, 3]]);

        assert_eq!(
            result,
            Err(CoreError::VertexIndexOutOfRange {
                triangle: 1,
                index: 3,
                vertex_count: 3,
            })
        );
    }

    #[test]
    fn new_rejects_non_finite_vertex() {
        let result = TriangleMesh::new(vec![Vec3::ZERO, Vec3::NAN, Vec3::X], vec![[0, 1, 2]]);

        assert_eq!(result, Err(CoreError::NonFiniteVertex { index: 1 }));
    }

    #[test]
    fn soup_welds_shared_corners() {
        let mesh = TriangleMesh::from_triangle_soup(&cube_soup(2.0)).expect("valid soup");

        assert_eq!(mesh.vertex_count(), 8);
        assert_eq!(mesh.triangle_count(), 12);
        assert!(mesh.edge_report().is_watertight());
    }

    #[test]
    fn soup_welds_negative_zero_with_zero() {
        let soup = [
            [Vec3::new(-0.0, 0.0, 0.0), Vec3::X, Vec3::Y],
            [Vec3::ZERO, Vec3::Y, Vec3::NEG_X],
        ];

        let mesh = TriangleMesh::from_triangle_soup(&soup).expect("valid soup");

        assert_eq!(mesh.vertex_count(), 4);
    }

    #[test]
    fn soup_keeps_triangle_order() {
        let soup = cube_soup(1.0);

        let mesh = TriangleMesh::from_triangle_soup(&soup).expect("valid soup");

        for (triangle, expected) in mesh.triangles().iter().zip(&soup) {
            assert_eq!(
                triangle.map(|index| mesh.vertices()[index as usize]),
                *expected
            );
        }
    }

    #[test]
    fn soup_reports_non_finite_corner_index() {
        let soup = [
            [Vec3::ZERO, Vec3::X, Vec3::Y],
            [Vec3::ZERO, Vec3::X, Vec3::INFINITY],
        ];

        let result = TriangleMesh::from_triangle_soup(&soup);

        assert_eq!(result, Err(CoreError::NonFiniteVertex { index: 5 }));
    }

    #[test]
    fn empty_mesh_has_no_bounds_and_zero_volume() {
        let mesh = TriangleMesh::default();

        assert!(mesh.is_empty());
        assert_eq!(mesh.bounding_box(), None);
        assert_close(mesh.volume(), 0.0);
    }

    #[test]
    fn cube_bounds_and_volume() {
        let mesh = cube(10.0);

        let bounds = mesh.bounding_box().expect("cube has vertices");

        assert_eq!(bounds.min, Vec3::ZERO);
        assert_eq!(bounds.size(), Vec3::splat(10.0));
        assert_eq!(bounds.center(), Vec3::splat(5.0));
        assert_close(mesh.volume(), 1000.0);
    }

    #[test]
    fn closed_cube_is_watertight() {
        let report = cube(1.0).edge_report();

        assert_eq!(
            report,
            EdgeReport {
                edge_count: 18,
                boundary_edges: 0,
                non_manifold_edges: 0,
                misoriented_edges: 0,
            }
        );
    }

    #[test]
    fn missing_triangle_leaves_three_boundary_edges() {
        let full = cube(1.0);
        let open = TriangleMesh::new(full.vertices().to_vec(), full.triangles()[1..].to_vec())
            .expect("valid");

        let report = open.edge_report();

        assert_eq!(report.boundary_edges, 3);
        assert!(!report.is_watertight());
    }

    #[test]
    fn flipped_triangle_misorients_its_three_edges() {
        let full = cube(1.0);
        let mut triangles = full.triangles().to_vec();
        triangles[0].swap(1, 2);
        let flipped = TriangleMesh::new(full.vertices().to_vec(), triangles).expect("valid");

        let report = flipped.edge_report();

        assert_eq!(report.misoriented_edges, 3);
    }

    #[test]
    fn edge_shared_by_three_triangles_is_non_manifold() {
        let vertices = vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, Vec3::NEG_Y];
        let fan =
            TriangleMesh::new(vertices, vec![[0, 1, 2], [1, 0, 3], [0, 1, 4]]).expect("valid");

        let report = fan.edge_report();

        assert_eq!(report.non_manifold_edges, 1);
    }

    #[test]
    fn translate_and_scale_move_bounds() {
        let mut mesh = cube(1.0);

        mesh.apply_transform(&Affine3A::from_scale_rotation_translation(
            Vec3::splat(2.0),
            Quat::IDENTITY,
            Vec3::new(5.0, 0.0, 1.0),
        ));

        let bounds = mesh.bounding_box().expect("non-empty");
        assert_eq!(bounds.min, Vec3::new(5.0, 0.0, 1.0));
        assert_eq!(bounds.size(), Vec3::splat(2.0));
        assert_close(mesh.volume(), 8.0);
    }

    #[test]
    fn mirror_keeps_volume_positive_and_watertight() {
        let mut mesh = cube(3.0);

        mesh.apply_transform(&Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0)));

        assert_close(mesh.volume(), 27.0);
        assert!(mesh.edge_report().is_watertight());
    }

    #[test]
    fn rotation_preserves_volume() {
        let mut mesh = cube(2.0);

        mesh.apply_transform(&Affine3A::from_rotation_z(0.7));

        assert_close(mesh.volume(), 8.0);
    }

    #[test]
    fn place_on_bed_moves_lowest_point_to_zero() {
        let mut mesh = cube(1.0);
        mesh.apply_transform(&Affine3A::from_translation(Vec3::new(0.0, 0.0, 7.5)));

        mesh.place_on_bed();

        assert_eq!(mesh.bounding_box().expect("non-empty").min.z, 0.0);
    }

    #[test]
    fn lay_flat_puts_chosen_face_on_bed() {
        let mut mesh = cube(1.0);
        mesh.apply_transform(&Affine3A::from_rotation_x(0.5));
        let top_face = 2;

        mesh.lay_flat(top_face).expect("face exists and has area");

        let [a, b, c] = mesh.triangles()[top_face].map(|index| mesh.vertices()[index as usize]);
        let normal = (b - a).cross(c - a).normalize();
        assert!(normal.abs_diff_eq(Vec3::NEG_Z, 1e-5), "normal is {normal}");
        for corner in [a, b, c] {
            assert!(corner.z.abs() < 1e-5, "corner {corner} is off the bed");
        }
        assert_close(mesh.volume(), 1.0);
    }

    #[test]
    fn lay_flat_rejects_missing_and_degenerate_triangles() {
        let mut mesh = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::X * 2.0], vec![[0, 1, 2]])
            .expect("valid");

        assert_eq!(
            mesh.lay_flat(4),
            Err(CoreError::TriangleIndexOutOfRange {
                triangle: 4,
                triangle_count: 1,
            })
        );
        assert_eq!(
            mesh.lay_flat(0),
            Err(CoreError::DegenerateTriangle { triangle: 0 })
        );
    }

    #[test]
    fn cube_adjacency_is_complete_and_symmetric() {
        let mesh = cube(1.0);

        let adjacency = mesh.face_adjacency();

        for (triangle, sides) in adjacency.as_slice().iter().enumerate() {
            for neighbor in sides {
                let neighbor = neighbor.expect("closed cube has no open edges") as usize;
                assert_ne!(neighbor, triangle);
                assert!(
                    adjacency
                        .neighbors(neighbor)
                        .contains(&u32::try_from(triangle).ok())
                );
            }
        }
    }

    #[test]
    fn adjacency_crosses_the_shared_edge() {
        // Bottom face: triangle 0 is [0, 2, 1], triangle 1 is [1, 2, 3].
        let mesh = cube(1.0);

        let adjacency = mesh.face_adjacency();

        // Side 1 of triangle 0 runs 2 -> 1; side 0 of triangle 1 runs 1 -> 2.
        assert_eq!(adjacency.neighbors(0)[1], Some(1));
        assert_eq!(adjacency.neighbors(1)[0], Some(0));
    }

    #[test]
    fn adjacency_leaves_holes_and_non_manifold_edges_unlinked() {
        let vertices = vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, Vec3::NEG_Y];
        let fan =
            TriangleMesh::new(vertices, vec![[0, 1, 2], [1, 0, 3], [0, 1, 4]]).expect("valid");

        let adjacency = fan.face_adjacency();

        assert!(adjacency.as_slice().iter().flatten().all(Option::is_none));
    }

    #[test]
    fn split_separates_disconnected_cubes() {
        let mut two = cube(1.0);
        let mut far = cube(2.0);
        far.apply_transform(&Affine3A::from_translation(Vec3::new(10.0, 0.0, 0.0)));
        two.append(&far).expect("small meshes fit");

        let parts = two.split_into_parts();

        assert_eq!(parts.len(), 2);
        assert_eq!(parts[0].vertex_count(), 8);
        assert_close(parts[0].volume(), 1.0);
        assert_eq!(parts[1].vertex_count(), 8);
        assert_close(parts[1].volume(), 8.0);
        assert!(parts[1].edge_report().is_watertight());
    }

    #[test]
    fn split_keeps_vertex_connected_triangles_together() {
        // Two triangles touching at a single vertex form one part.
        let mesh = TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::NEG_X, Vec3::NEG_Y],
            vec![[0, 1, 2], [0, 3, 4]],
        )
        .expect("valid");

        assert_eq!(mesh.split_into_parts().len(), 1);
    }

    #[test]
    fn split_drops_unused_vertices() {
        let mesh = TriangleMesh::new(vec![Vec3::Z, Vec3::ZERO, Vec3::X, Vec3::Y], vec![[1, 2, 3]])
            .expect("valid");

        let parts = mesh.split_into_parts();

        assert_eq!(parts[0].vertices(), &[Vec3::ZERO, Vec3::X, Vec3::Y]);
        assert_eq!(parts[0].triangles(), &[[0, 1, 2]]);
    }

    #[test]
    fn append_offsets_indices() {
        let mut mesh = cube(1.0);

        mesh.append(&cube(1.0)).expect("small meshes fit");

        assert_eq!(mesh.vertex_count(), 16);
        assert_eq!(mesh.triangles()[12], [8, 10, 9]);
        assert_close(mesh.volume(), 2.0);
    }
}
