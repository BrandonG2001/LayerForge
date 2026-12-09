//! Wavefront OBJ import (geometry only).
//!
//! Reads `v x y z` vertices and `f` faces. Face entries may be `v`, `v/vt`,
//! `v//vn` or `v/vt/vn`, with 1-based or negative (relative) indices.
//! Polygons are split into triangle fans. Texture coordinates, normals,
//! groups and materials are ignored.

use std::fs;
use std::path::Path;

use layerforge_core::TriangleMesh;
use layerforge_core::glam::Vec3;

use crate::{IoError, parse_ascii_number};

/// Read an OBJ file from disk.
///
/// # Arguments
///
/// * `path` - Path to the `.obj` file.
///
/// # Returns
///
/// All faces as one mesh.
///
/// # Errors
///
/// Returns [`IoError::Read`] if the file cannot be read, and any error from
/// [`parse_obj`].
pub fn read_obj(path: &Path) -> Result<TriangleMesh, IoError> {
    let bytes = fs::read(path).map_err(|source| IoError::Read {
        path: path.to_path_buf(),
        source,
    })?;
    parse_obj(&bytes)
}

/// Parse OBJ data.
///
/// # Arguments
///
/// * `bytes` - The whole OBJ file.
///
/// # Returns
///
/// All faces as one mesh, polygons split into triangle fans.
///
/// # Errors
///
/// Returns [`IoError::ObjLine`] for a malformed `v` or `f` line.
/// Returns [`IoError::Mesh`] if a face refers to a vertex the file never
/// defines, or a coordinate is not finite.
///
/// # Examples
///
/// ```
/// let quad = b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n";
/// let mesh = layerforge_io::parse_obj(quad)?;
/// assert_eq!(mesh.triangle_count(), 2);
/// # Ok::<(), layerforge_io::IoError>(())
/// ```
pub fn parse_obj(bytes: &[u8]) -> Result<TriangleMesh, IoError> {
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    let mut polygon: Vec<u32> = Vec::with_capacity(8);

    for (line_index, line) in bytes.split(|&byte| byte == b'\n').enumerate() {
        let error = |reason| IoError::ObjLine {
            line: line_index + 1,
            reason,
        };
        let mut tokens = line
            .split(u8::is_ascii_whitespace)
            .filter(|token| !token.is_empty());
        match tokens.next() {
            Some(b"v") => {
                let mut coordinate = || {
                    tokens
                        .next()
                        .and_then(parse_ascii_number::<f32>)
                        .ok_or_else(|| error("vertex needs three numbers"))
                };
                vertices.push(Vec3::new(coordinate()?, coordinate()?, coordinate()?));
            }
            Some(b"f") => {
                polygon.clear();
                for token in tokens {
                    let position = token.split(|&byte| byte == b'/').next().unwrap_or(token);
                    let index = parse_ascii_number::<i64>(position)
                        .and_then(|raw| resolve_index(raw, vertices.len()))
                        .ok_or_else(|| error("invalid vertex index"))?;
                    polygon.push(index);
                }
                if polygon.len() < 3 {
                    return Err(error("face needs at least three vertices"));
                }
                triangles.extend(
                    polygon
                        .windows(2)
                        .skip(1)
                        .map(|pair| [polygon[0], pair[0], pair[1]]),
                );
            }
            _ => {}
        }
    }
    Ok(TriangleMesh::new(vertices, triangles)?)
}

/// Turn a 1-based or negative OBJ index into a 0-based one.
///
/// Positive indices may refer to vertices defined later in the file, so
/// their range is checked when the mesh is built. Negative indices count
/// back from the vertices defined so far.
fn resolve_index(raw: i64, defined: usize) -> Option<u32> {
    let zero_based = match raw {
        1.. => raw - 1,
        ..=-1 => i64::try_from(defined).ok()? + raw,
        0 => return None,
    };
    u32::try_from(zero_based).ok()
}

#[cfg(test)]
mod tests {
    use layerforge_core::CoreError;

    use super::*;

    #[test]
    fn quad_is_split_into_fan() {
        let mesh = parse_obj(b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n").expect("valid");

        assert_eq!(mesh.triangles(), &[[0, 1, 2], [0, 2, 3]]);
    }

    #[test]
    fn slash_forms_and_negative_indices_resolve() {
        let text =
            b"# comment\r\no part\r\nv 0 0 0\r\nv 1 0 0\r\nv 0 1 0\r\nvt 0 0\r\nvn 0 0 1\r\n\
f 1/1/1 2//1 -1/1\r\n";

        let mesh = parse_obj(text).expect("valid");

        assert_eq!(mesh.triangles(), &[[0, 1, 2]]);
    }

    #[test]
    fn tetrahedron_is_watertight() {
        let text = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";

        let mesh = parse_obj(text).expect("valid");

        assert!(mesh.edge_report().is_watertight());
        assert!((mesh.volume() - 1.0 / 6.0).abs() < 1e-6);
    }

    #[test]
    fn faces_may_refer_to_later_vertices() {
        let mesh = parse_obj(b"f 1 2 3\nv 0 0 0\nv 1 0 0\nv 0 1 0\n").expect("valid");

        assert_eq!(mesh.triangle_count(), 1);
    }

    #[test]
    fn malformed_lines_report_line_number() {
        let cases: [(&[u8], usize, &str); 4] = [
            (b"v 1 2\n", 1, "vertex needs three numbers"),
            (
                b"v 0 0 0\nv 1 0 0\nf 1 2\n",
                3,
                "face needs at least three vertices",
            ),
            (b"v 0 0 0\nf 0 1 1\n", 2, "invalid vertex index"),
            (b"v 0 0 0\nf -2 1 1\n", 2, "invalid vertex index"),
        ];
        for (text, expected_line, expected_reason) in cases {
            let result = parse_obj(text);

            assert!(
                matches!(result, Err(IoError::ObjLine { line, reason })
                    if line == expected_line && reason == expected_reason),
                "case {:?}",
                String::from_utf8_lossy(text)
            );
        }
    }

    #[test]
    fn missing_vertex_is_a_mesh_error() {
        let result = parse_obj(b"v 0 0 0\nf 1 2 3\n");

        assert!(matches!(
            result,
            Err(IoError::Mesh(CoreError::VertexIndexOutOfRange { .. }))
        ));
    }
}
