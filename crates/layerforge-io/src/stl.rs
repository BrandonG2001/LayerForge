//! STL import and export.
//!
//! Binary STL: an 80-byte header, a little-endian `u32` triangle count, then
//! one 50-byte record per triangle (normal, three corners, two spare bytes).
//! ASCII STL: `solid` ... `facet normal` ... `vertex x y z` ... `endsolid`.
//! Stored normals are ignored on import; winding order defines orientation.

use std::fs;
use std::io::Write;
use std::path::Path;

use layerforge_core::TriangleMesh;
use layerforge_core::glam::Vec3;
use rayon::prelude::*;

use crate::IoError;

const HEADER_LEN: usize = 80;
const PREFIX_LEN: usize = HEADER_LEN + 4;
const RECORD_LEN: usize = 50;
const HEADER_TEXT: &[u8] = b"binary STL written by LayerForge";
/// Typical bytes per facet in an ASCII STL, used to pre-size buffers.
const ASCII_BYTES_PER_FACET: usize = 250;
/// Minimum records per rayon task when encoding or decoding binary STL.
const PARALLEL_MIN_LEN: usize = 4096;

/// How an STL file is encoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Encoding {
    Ascii,
    Binary { triangle_count: usize },
}

/// Read an STL file (ASCII or binary) from disk.
///
/// # Arguments
///
/// * `path` - Path to the `.stl` file.
///
/// # Returns
///
/// The model as a welded triangle mesh.
///
/// # Errors
///
/// Returns [`IoError::Read`] if the file cannot be read, and any error from
/// [`parse_stl`].
pub fn read_stl(path: &Path) -> Result<TriangleMesh, IoError> {
    let bytes = fs::read(path).map_err(|source| IoError::Read {
        path: path.to_path_buf(),
        source,
    })?;
    parse_stl(&bytes)
}

/// Parse STL data (ASCII or binary) and weld it into an indexed mesh.
///
/// Binary data is recognised by its size matching the header's triangle
/// count, so binary files whose header starts with `solid` still load.
/// Binary records decode in parallel.
///
/// # Arguments
///
/// * `bytes` - The whole STL file.
///
/// # Returns
///
/// The model as a welded triangle mesh.
///
/// # Errors
///
/// Returns [`IoError::NotStl`] if the data is too short for a binary STL and is not ASCII.
/// Returns [`IoError::TruncatedStl`] if a binary STL is shorter than its header says.
/// Returns [`IoError::AsciiStl`] for a malformed ASCII facet.
/// Returns [`IoError::Mesh`] if a coordinate is NaN or infinite.
///
/// # Examples
///
/// ```
/// let ascii = b"solid t facet normal 0 0 1 outer loop
///     vertex 0 0 0 vertex 1 0 0 vertex 0 1 0
///     endloop endfacet endsolid t";
/// let mesh = layerforge_io::parse_stl(ascii)?;
/// assert_eq!(mesh.triangle_count(), 1);
/// # Ok::<(), layerforge_io::IoError>(())
/// ```
pub fn parse_stl(bytes: &[u8]) -> Result<TriangleMesh, IoError> {
    let soup = match detect_encoding(bytes)? {
        Encoding::Binary { triangle_count } => parse_binary(bytes, triangle_count),
        Encoding::Ascii => parse_ascii(bytes)?,
    };
    Ok(TriangleMesh::from_triangle_soup(&soup)?)
}

/// Write a mesh as binary STL, encoding records in parallel.
///
/// # Arguments
///
/// * `mesh` - The mesh to write.
/// * `writer` - Destination; it receives one `write_all` call, so it needs
///   no extra buffering.
///
/// # Errors
///
/// Returns [`IoError::TooManyTrianglesForStl`] if the mesh has more than `u32::MAX` triangles.
/// Returns [`IoError::Write`] if the writer fails.
///
/// # Examples
///
/// ```
/// use layerforge_core::TriangleMesh;
/// use layerforge_core::glam::Vec3;
///
/// let mesh = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]])?;
/// let mut bytes = Vec::new();
/// layerforge_io::write_binary_stl(&mesh, &mut bytes)?;
/// assert_eq!(bytes.len(), 84 + 50);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn write_binary_stl<W: Write>(mesh: &TriangleMesh, writer: &mut W) -> Result<(), IoError> {
    let triangle_count =
        u32::try_from(mesh.triangle_count()).map_err(|_| IoError::TooManyTrianglesForStl {
            triangle_count: mesh.triangle_count(),
        })?;
    let mut buffer = vec![0_u8; PREFIX_LEN + RECORD_LEN * mesh.triangle_count()];
    buffer[..HEADER_TEXT.len()].copy_from_slice(HEADER_TEXT);
    buffer[HEADER_LEN..PREFIX_LEN].copy_from_slice(&triangle_count.to_le_bytes());

    let vertices = mesh.vertices();
    buffer[PREFIX_LEN..]
        .par_chunks_exact_mut(RECORD_LEN)
        .with_min_len(PARALLEL_MIN_LEN)
        .zip(mesh.triangles().par_iter())
        .for_each(|(record, triangle)| {
            let [a, b, c] = triangle.map(|index| vertices[index as usize]);
            let normal = (b - a).cross(c - a).normalize_or_zero();
            for (slot, vector) in [normal, a, b, c].into_iter().enumerate() {
                let floats = vector.to_array().map(f32::to_le_bytes);
                record[slot * 12..slot * 12 + 12].copy_from_slice(floats.as_flattened());
            }
        });
    writer.write_all(&buffer)?;
    Ok(())
}

/// Decide whether `bytes` is ASCII or binary STL.
fn detect_encoding(bytes: &[u8]) -> Result<Encoding, IoError> {
    let declared = bytes
        .get(HEADER_LEN..PREFIX_LEN)
        .map(|count| u32::from_le_bytes([count[0], count[1], count[2], count[3]]));
    // u64 arithmetic cannot overflow: u32::MAX * 50 + 84 < 2^38.
    let expected_bytes =
        declared.map(|count| PREFIX_LEN as u64 + RECORD_LEN as u64 * u64::from(count));

    let exact_binary = expected_bytes == Some(bytes.len() as u64);
    if !exact_binary && bytes.trim_ascii_start().starts_with(b"solid") {
        return Ok(Encoding::Ascii);
    }
    match (declared, expected_bytes) {
        // Some exporters append padding after the last record; ignore it.
        (Some(count), Some(expected)) if expected <= bytes.len() as u64 => Ok(Encoding::Binary {
            triangle_count: count as usize,
        }),
        (Some(triangle_count), Some(expected_bytes)) => Err(IoError::TruncatedStl {
            triangle_count,
            expected_bytes,
            actual_bytes: bytes.len(),
        }),
        _ => Err(IoError::NotStl {
            actual_bytes: bytes.len(),
        }),
    }
}

/// Decode binary STL records in parallel. `bytes` must hold
/// `triangle_count` complete records (checked by `detect_encoding`).
fn parse_binary(bytes: &[u8], triangle_count: usize) -> Vec<[Vec3; 3]> {
    bytes[PREFIX_LEN..PREFIX_LEN + RECORD_LEN * triangle_count]
        .par_chunks_exact(RECORD_LEN)
        .with_min_len(PARALLEL_MIN_LEN)
        // Corners start after the 12-byte normal.
        .map(|record| [12, 24, 36].map(|offset| read_vec3(&record[offset..offset + 12])))
        .collect()
}

/// Read three little-endian `f32`s.
fn read_vec3(bytes: &[u8]) -> Vec3 {
    let float =
        |at: usize| f32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]);
    Vec3::new(float(0), float(4), float(8))
}

/// Parse ASCII STL. Only `vertex` and `endfacet` matter; every other
/// keyword (and the stored normal) is skipped.
fn parse_ascii(bytes: &[u8]) -> Result<Vec<[Vec3; 3]>, IoError> {
    let mut tokens = bytes
        .split(u8::is_ascii_whitespace)
        .filter(|token| !token.is_empty());
    let mut soup = Vec::with_capacity(bytes.len() / ASCII_BYTES_PER_FACET);
    let mut corners = [Vec3::ZERO; 3];
    let mut corner_count = 0;

    while let Some(token) = tokens.next() {
        match token {
            b"vertex" => {
                let facet = soup.len();
                let slot = corners.get_mut(corner_count).ok_or(IoError::AsciiStl {
                    facet,
                    reason: "more than three vertices",
                })?;
                let mut coordinate = || {
                    tokens
                        .next()
                        .and_then(|token| std::str::from_utf8(token).ok())
                        .and_then(|text| text.parse::<f32>().ok())
                        .ok_or(IoError::AsciiStl {
                            facet,
                            reason: "vertex needs three numbers",
                        })
                };
                *slot = Vec3::new(coordinate()?, coordinate()?, coordinate()?);
                corner_count += 1;
            }
            b"endfacet" => {
                if corner_count != 3 {
                    return Err(IoError::AsciiStl {
                        facet: soup.len(),
                        reason: "fewer than three vertices",
                    });
                }
                soup.push(corners);
                corner_count = 0;
            }
            _ => {}
        }
    }
    if corner_count != 0 {
        return Err(IoError::AsciiStl {
            facet: soup.len(),
            reason: "file ends inside a facet",
        });
    }
    Ok(soup)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Closed tetrahedron with outward-facing triangles; volume 1/6.
    fn tetrahedron() -> TriangleMesh {
        TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        )
        .expect("valid tetrahedron")
    }

    fn binary(mesh: &TriangleMesh) -> Vec<u8> {
        let mut bytes = Vec::new();
        write_binary_stl(mesh, &mut bytes).expect("writing to a Vec cannot fail");
        bytes
    }

    #[test]
    fn binary_round_trip_preserves_mesh() {
        let original = tetrahedron();

        let loaded = parse_stl(&binary(&original)).expect("valid STL");

        assert_eq!(loaded.vertex_count(), 4);
        assert_eq!(loaded.triangle_count(), 4);
        assert!(loaded.edge_report().is_watertight());
        assert!((loaded.volume() - 1.0 / 6.0).abs() < 1e-6);
    }

    #[test]
    fn binary_writer_stores_unit_normals() {
        let bytes = binary(&tetrahedron());

        let first_normal = read_vec3(&bytes[PREFIX_LEN..PREFIX_LEN + 12]);

        assert_eq!(first_normal, Vec3::NEG_Z);
    }

    #[test]
    fn binary_with_solid_header_is_still_binary() {
        let mut bytes = binary(&tetrahedron());
        bytes[..5].copy_from_slice(b"solid");

        let loaded = parse_stl(&bytes).expect("size identifies binary");

        assert_eq!(loaded.triangle_count(), 4);
    }

    #[test]
    fn binary_trailing_padding_is_ignored() {
        let mut bytes = binary(&tetrahedron());
        bytes.extend_from_slice(&[0; 7]);

        let loaded = parse_stl(&bytes).expect("padding is tolerated");

        assert_eq!(loaded.triangle_count(), 4);
    }

    #[test]
    fn truncated_binary_is_rejected() {
        let mut bytes = binary(&tetrahedron());
        bytes.truncate(bytes.len() - 1);

        let result = parse_stl(&bytes);

        assert!(matches!(
            result,
            Err(IoError::TruncatedStl {
                triangle_count: 4,
                expected_bytes: 284,
                actual_bytes: 283,
            })
        ));
    }

    #[test]
    fn short_non_ascii_data_is_not_stl() {
        let result = parse_stl(b"PK\x03\x04");

        assert!(matches!(result, Err(IoError::NotStl { actual_bytes: 4 })));
    }

    #[test]
    fn binary_nan_is_rejected() {
        let mut bytes = binary(&tetrahedron());
        bytes[PREFIX_LEN + 12..PREFIX_LEN + 16].copy_from_slice(&f32::NAN.to_le_bytes());

        let result = parse_stl(&bytes);

        assert!(matches!(result, Err(IoError::Mesh(_))));
    }

    const ASCII_TETRAHEDRON: &[u8] = b"  solid tet
facet normal 0 0 -1
  outer loop
    vertex 0 0 0
    vertex 0 1 0
    vertex 1 0 0
  endloop
endfacet
facet normal 0 -1 0
  outer loop
    vertex 0 0 0
    vertex 1 0 0
    vertex 0 0 1
  endloop
endfacet
facet normal -1 0 0
  outer loop
    vertex 0 0 0
    vertex 0 0 1
    vertex 0 1 0
  endloop
endfacet
facet normal 0.577 0.577 0.577
  outer loop
    vertex 1 0 0
    vertex 0 1 0
    vertex 0 0 1
  endloop
endfacet
endsolid tet
";

    #[test]
    fn ascii_tetrahedron_loads_watertight() {
        let mesh = parse_stl(ASCII_TETRAHEDRON).expect("valid ASCII STL");

        assert_eq!(mesh.vertex_count(), 4);
        assert!(mesh.edge_report().is_watertight());
        assert!((mesh.volume() - 1.0 / 6.0).abs() < 1e-6);
    }

    #[test]
    fn ascii_accepts_exponents_and_crlf() {
        let text = b"solid s\r\nfacet normal 0 0 1\r\nouter loop\r\nvertex 0 0 0\r\n\
vertex 1e1 0 0\r\nvertex 0 -2.5E-1 0\r\nendloop\r\nendfacet\r\nendsolid s\r\n";

        let mesh = parse_stl(text).expect("valid ASCII STL");

        assert_eq!(
            mesh.bounding_box().expect("non-empty").size(),
            Vec3::new(10.0, 0.25, 0.0)
        );
    }

    #[test]
    fn ascii_empty_solid_is_empty_mesh() {
        let mesh = parse_stl(b"solid empty\nendsolid empty\n").expect("valid");

        assert!(mesh.is_empty());
    }

    #[test]
    fn ascii_bad_number_reports_facet() {
        let text = b"solid s facet normal 0 0 1 outer loop vertex 0 0 0 vertex 1 x 0";

        let result = parse_stl(text);

        assert!(matches!(
            result,
            Err(IoError::AsciiStl {
                facet: 0,
                reason: "vertex needs three numbers",
            })
        ));
    }

    #[test]
    fn ascii_rejects_wrong_vertex_counts() {
        let four = b"solid s facet outer loop vertex 0 0 0 vertex 1 0 0 vertex 0 1 0 \
vertex 1 1 0 endloop endfacet endsolid";
        let two = b"solid s facet outer loop vertex 0 0 0 vertex 1 0 0 endloop endfacet endsolid";
        let unterminated = b"solid s facet outer loop vertex 0 0 0";

        assert!(matches!(
            parse_stl(four),
            Err(IoError::AsciiStl {
                reason: "more than three vertices",
                ..
            })
        ));
        assert!(matches!(
            parse_stl(two),
            Err(IoError::AsciiStl {
                reason: "fewer than three vertices",
                ..
            })
        ));
        assert!(matches!(
            parse_stl(unterminated),
            Err(IoError::AsciiStl {
                reason: "file ends inside a facet",
                ..
            })
        ));
    }

    #[test]
    fn read_stl_reports_missing_file_path() {
        let path = Path::new("no/such/model.stl");

        let result = read_stl(path);

        assert!(matches!(result, Err(IoError::Read { path: reported, .. }) if reported == path));
    }
}
