//! What the 3D view draws, as flat vertex lists ready to upload to the GPU:
//! the model's printed parts and the bed's grid.

use bytemuck::{Pod, Zeroable};
use layerforge_core::glam::{Affine3A, Vec3};
use layerforge_core::{Aabb, Model, PartKind};
use rayon::prelude::{
    IndexedParallelIterator, IntoParallelRefIterator, ParallelIterator, ParallelSliceMut,
};

/// Triangles per parallel task: fewer is not worth a thread's time.
const PARALLEL_MIN_LEN: usize = 4096;

/// Spacing of the bed's grid lines, in mm.
pub const GRID_SPACING: f64 = 10.0;

/// One corner of a shaded triangle.
///
/// `#[repr(C)]` lays the fields out in order with C's rules, so the GPU
/// reads them where the vertex layout says; `Pod` lets `bytemuck` view a
/// slice of these as plain bytes without copying.
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
#[repr(C)]
pub struct MeshVertex {
    /// Position in mm.
    pub position: [f32; 3],
    /// The triangle's unit normal, the same at all three corners so faces
    /// shade flat as the printer would see them.
    pub normal: [f32; 3],
    /// Index of the object the triangle belongs to, to highlight the
    /// selected one.
    pub object: u32,
}

/// One end of a bed grid line, in mm.
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
#[repr(C)]
pub struct LineVertex {
    /// Position in mm.
    pub position: [f32; 3],
}

/// The corners of every triangle of the model's printed parts, three per
/// triangle; modifiers, negative volumes, blockers and enforcers are not
/// drawn.
///
/// # Arguments
///
/// * `model` - The loaded model, in bed coordinates.
/// * `transforms` - Each object's placement; objects past the end of the
///   slice are drawn where they loaded.
///
/// # Returns
///
/// The vertices of a triangle list, built in parallel.
#[must_use]
pub fn model_vertices(model: &Model, transforms: &[Affine3A]) -> Vec<MeshVertex> {
    let parts = model
        .objects
        .iter()
        .zip(0_u32..)
        .flat_map(|(object, index)| {
            let transform = transforms
                .get(index as usize)
                .copied()
                .unwrap_or(Affine3A::IDENTITY);
            object
                .parts
                .iter()
                .filter(|part| part.kind == PartKind::Normal)
                .map(move |part| (index, transform, &part.mesh))
        });
    let total = parts
        .clone()
        .map(|(_, _, mesh)| mesh.triangle_count() * 3)
        .sum();
    // Allocated zeroed by the OS and filled in place in parallel: no
    // copying of pieces together afterwards.
    let mut vertices: Vec<MeshVertex> = bytemuck::zeroed_vec(total);
    let mut rest = vertices.as_mut_slice();
    for (object, transform, mesh) in parts {
        // `mem::take` swaps an empty slice into `rest` so its halves can
        // outlive this loop turn.
        let (part, after) = std::mem::take(&mut rest).split_at_mut(mesh.triangle_count() * 3);
        rest = after;
        let corners = mesh.vertices();
        part.par_chunks_exact_mut(3)
            .zip(mesh.triangles().par_iter())
            .with_min_len(PARALLEL_MIN_LEN)
            .for_each(|(out, triangle)| {
                let [a, b, c] =
                    triangle.map(|index| transform.transform_point3(corners[index as usize]));
                // A degenerate triangle has no normal; zero leaves it unlit.
                let normal = (b - a).cross(c - a).normalize_or_zero().to_array();
                for (slot, corner) in out.iter_mut().zip([a, b, c]) {
                    *slot = MeshVertex {
                        position: corner.to_array(),
                        normal,
                        object,
                    };
                }
            });
    }
    vertices
}

/// The box round the model's printed parts.
///
/// # Arguments
///
/// * `model` - The loaded model.
///
/// # Returns
///
/// The box, or `None` when no printed part has a vertex.
#[must_use]
pub fn model_bounds(model: &Model) -> Option<Aabb> {
    model
        .objects
        .iter()
        .flat_map(|object| &object.parts)
        .filter(|part| part.kind == PartKind::Normal)
        .filter_map(|part| part.mesh.bounding_box())
        .reduce(Aabb::union)
}

/// The bed's grid as a line list: lines every [`GRID_SPACING`] mm across
/// the bed, and its edges.
///
/// # Arguments
///
/// * `bed` - The bed's `[low_x, low_y, high_x, high_y]` in mm, as
///   `Settings::bed_bounds` gives it.
///
/// # Returns
///
/// Two vertices per line, at Z = 0.
#[must_use]
pub fn bed_lines(bed: [f64; 4]) -> Vec<LineVertex> {
    let [low_x, low_y, high_x, high_y] = bed;
    let mut vertices = Vec::new();
    let mut add = |from: [f64; 2], to: [f64; 2]| {
        // The bed is at most a few metres across, well inside f32's
        // precision, so the narrowing casts lose nothing that shows.
        #[allow(clippy::cast_possible_truncation)]
        vertices.extend([from, to].map(|[x, y]| LineVertex {
            position: [x as f32, y as f32, 0.0],
        }));
    };
    for x in grid_positions(low_x, high_x) {
        add([x, low_y], [x, high_y]);
    }
    for y in grid_positions(low_y, high_y) {
        add([low_x, y], [high_x, y]);
    }
    vertices
}

/// Both ends of a range and every multiple of [`GRID_SPACING`] between
/// them.
fn grid_positions(low: f64, high: f64) -> impl Iterator<Item = f64> {
    let first = (low / GRID_SPACING).floor() + 1.0;
    std::iter::once(low)
        .chain(
            (0_u32..)
                .map(move |step| (first + f64::from(step)) * GRID_SPACING)
                .take_while(move |&position| position < high),
        )
        .chain(std::iter::once(high))
}

/// The box the camera frames: the bed with the model on it.
///
/// # Arguments
///
/// * `bed` - The bed's `[low_x, low_y, high_x, high_y]` in mm.
/// * `model` - The model's box, if it has one.
///
/// # Returns
///
/// The union of the bed (at Z = 0) and the model's box.
#[must_use]
pub fn view_bounds(bed: [f64; 4], model: Option<Aabb>) -> Aabb {
    #[allow(clippy::cast_possible_truncation)]
    let bed = Aabb {
        min: Vec3::new(bed[0] as f32, bed[1] as f32, 0.0),
        max: Vec3::new(bed[2] as f32, bed[3] as f32, 0.0),
    };
    model.map_or(bed, |model| bed.union(model))
}

#[cfg(test)]
mod tests {
    use layerforge_core::{ModelObject, ObjectPart, TriangleMesh};

    use super::*;

    fn cube(origin: Vec3, size: f32) -> TriangleMesh {
        let corners: Vec<Vec3> = (0..8)
            .map(|corner| {
                origin
                    + size
                        * Vec3::new(
                            f32::from(u8::from(corner & 1 != 0)),
                            f32::from(u8::from(corner & 2 != 0)),
                            f32::from(u8::from(corner & 4 != 0)),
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
        TriangleMesh::new(corners, triangles).expect("valid cube")
    }

    fn two_cubes() -> Model {
        let mut second = ModelObject::from_mesh("b", cube(Vec3::new(50.0, 0.0, 0.0), 10.0));
        second.parts.push(ObjectPart {
            name: "modifier".into(),
            kind: PartKind::Modifier,
            mesh: cube(Vec3::splat(-100.0), 1.0),
            settings: layerforge_core::Settings::default(),
        });
        Model {
            objects: vec![ModelObject::from_mesh("a", cube(Vec3::ZERO, 20.0)), second],
            ..Model::default()
        }
    }

    #[test]
    fn printed_parts_become_flat_shaded_triangles_tagged_with_their_object() {
        let vertices = model_vertices(&two_cubes(), &[]);

        // Two cubes of 12 triangles; the modifier is not drawn.
        assert_eq!(vertices.len(), 2 * 12 * 3);
        assert!(vertices[..36].iter().all(|vertex| vertex.object == 0));
        assert!(vertices[36..].iter().all(|vertex| vertex.object == 1));
        for triangle in vertices.as_chunks::<3>().0 {
            // Bit-for-bit the same normal at every corner.
            let bits = |vertex: &MeshVertex| vertex.normal.map(f32::to_bits);
            assert!(
                triangle
                    .iter()
                    .all(|corner| bits(corner) == bits(&triangle[0]))
            );
            assert!((Vec3::from(triangle[0].normal).length() - 1.0).abs() < 1e-6);
        }
        // The bottom face points down.
        assert_eq!(vertices[0].normal, [0.0, 0.0, -1.0]);
    }

    #[test]
    fn each_object_is_drawn_where_its_transform_puts_it() {
        let lifted = Affine3A::from_translation(Vec3::new(0.0, 0.0, 7.0));

        let vertices = model_vertices(&two_cubes(), &[Affine3A::IDENTITY, lifted]);

        assert!(
            (vertices[..36]
                .iter()
                .map(|vertex| vertex.position[2])
                .fold(f32::MAX, f32::min))
            .abs()
                < 1e-6
        );
        let lowest = vertices[36..]
            .iter()
            .map(|vertex| vertex.position[2])
            .fold(f32::MAX, f32::min);
        assert!((lowest - 7.0).abs() < 1e-6);
    }

    #[test]
    fn the_bounds_leave_out_modifiers() {
        let bounds = model_bounds(&two_cubes()).expect("cubes have vertices");

        assert_eq!(bounds.min, Vec3::ZERO);
        assert_eq!(bounds.max, Vec3::new(60.0, 20.0, 20.0));
        assert_eq!(model_bounds(&Model::default()), None);
    }

    #[test]
    fn the_grid_covers_the_bed_with_its_edges() {
        let lines = bed_lines([0.0, 0.0, 25.0, 20.0]);

        // X lines at 0, 10, 20, 25 and Y lines at 0, 10, 20 (the edge
        // already on the grid is drawn once).
        let x_lines: Vec<f32> = lines
            .as_chunks::<2>()
            .0
            .iter()
            .take(4)
            .map(|line| line[0].position[0])
            .collect();
        assert_eq!(x_lines, vec![0.0, 10.0, 20.0, 25.0]);
        assert_eq!(lines.len(), 2 * (4 + 3));
        assert_eq!(lines[1].position, [0.0, 20.0, 0.0]);
    }

    #[test]
    fn the_view_covers_the_bed_and_the_model() {
        let model = model_bounds(&two_cubes());

        let view = view_bounds([0.0, 0.0, 40.0, 40.0], model);

        assert_eq!(view.min, Vec3::ZERO);
        assert_eq!(view.max, Vec3::new(60.0, 40.0, 20.0));
    }
}
