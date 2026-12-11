//! Thumbnails: small pictures of the plate written into the G-code, for a
//! printer's screen or a print host to show.
//!
//! The plate's meshes are drawn by a small software renderer: an
//! orthographic three-quarter view from the front, shaded in the filament
//! colour on a transparent background. Each pixel is sampled four times
//! (2x2) for smooth edges, and bands of rows are drawn in parallel. The
//! picture is encoded as PNG and written as base64 comment lines.

use std::fmt::Write as _;
use std::io::Write as _;

use base64::Engine as _;
use base64::engine::general_purpose::STANDARD;
use flate2::Compression;
use flate2::write::ZlibEncoder;
use layerforge_core::TriangleMesh;
use layerforge_core::glam::Vec3;
use rayon::prelude::*;

use crate::GcodeError;

/// Samples per pixel along each axis.
const SUPERSAMPLE: usize = 2;
/// Rows of samples each parallel band draws.
const BAND_ROWS: usize = 16;
/// Share of the picture left empty round the plate on each side.
const MARGIN: f32 = 0.05;
/// Characters of base64 on each comment line.
const LINE_WIDTH: usize = 78;
/// Brightness of faces turned away from the light.
const AMBIENT: f32 = 0.35;

/// How a thumbnail is written into the G-code.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ThumbnailFormat {
    /// `; thumbnail begin WxH length` blocks, read by most print hosts and
    /// firmware.
    #[default]
    Png,
    /// Creality's `; png begin W*H length top bottom 0` blocks, which also
    /// give the first and last rows the plate is drawn on.
    CrealityPng,
}

/// A picture of the plate, encoded as PNG.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Thumbnail {
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
    /// How it is written into the G-code.
    pub format: ThumbnailFormat,
    /// The PNG file's bytes.
    pub png: Vec<u8>,
    /// The first and last rows, from the top, with anything drawn on
    /// them; `None` for an empty picture.
    pub drawn_rows: Option<(u32, u32)>,
}

/// Draw the plate's meshes as a thumbnail.
///
/// The view looks down at 35 degrees from the front left, turned 30
/// degrees, and the meshes fill the picture but for a small margin.
///
/// # Arguments
///
/// * `meshes` - The meshes to draw, in plate millimetres.
/// * `width`, `height` - Size in pixels.
/// * `colour` - The filament's colour as red, green and blue.
/// * `format` - How the thumbnail is to be written.
///
/// # Returns
///
/// The thumbnail, transparent where nothing is drawn.
///
/// # Errors
///
/// Returns [`GcodeError::Io`] if compressing the picture fails.
///
/// # Examples
///
/// ```
/// use layerforge_core::TriangleMesh;
/// use layerforge_core::glam::Vec3;
/// use layerforge_gcode::{ThumbnailFormat, render_thumbnail};
///
/// let triangle = TriangleMesh::new(
///     vec![Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 10.0)],
///     vec![[0, 1, 2]],
/// )?;
/// let thumbnail = render_thumbnail(&[&triangle], 32, 32, [0, 174, 66], ThumbnailFormat::Png)?;
///
/// assert!(thumbnail.png.starts_with(b"\x89PNG"));
/// assert!(thumbnail.drawn_rows.is_some());
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn render_thumbnail(
    meshes: &[&TriangleMesh],
    width: u32,
    height: u32,
    colour: [u8; 3],
    format: ThumbnailFormat,
) -> Result<Thumbnail, GcodeError> {
    // `u32` to `usize` never loses anything on 32- or 64-bit targets.
    let (columns, rows) = (width as usize, height as usize);
    let samples = draw(meshes, columns * SUPERSAMPLE, rows * SUPERSAMPLE);
    let rgba = downsample(&samples, columns, rows, colour);
    // Rows are counted as `u32` alongside the pixels, so none converts.
    let mut drawn = (0..height)
        .zip(rgba.chunks_exact(columns * 4))
        .filter(|(_, row)| row.chunks_exact(4).any(|pixel| pixel[3] > 0))
        .map(|(index, _)| index);
    let top = drawn.next();
    Ok(Thumbnail {
        width,
        height,
        format,
        png: encode_png(width, height, &rgba)?,
        drawn_rows: top.map(|top| (top, drawn.next_back().unwrap_or(top))),
    })
}

/// The thumbnail as G-code comment lines.
pub(crate) fn thumbnail_block(thumbnail: &Thumbnail) -> String {
    let data = STANDARD.encode(&thumbnail.png);
    let (width, height) = (thumbnail.width, thumbnail.height);
    let mut text = String::with_capacity(data.len() + data.len() / LINE_WIDTH * 3 + 200);
    // Writing to a `String` cannot fail, so its results are dropped.
    let _ = match thumbnail.format {
        ThumbnailFormat::Png => {
            writeln!(text, ";\n; thumbnail begin {width}x{height} {}", data.len())
        }
        ThumbnailFormat::CrealityPng => {
            let (top, bottom) = thumbnail.drawn_rows.unwrap_or_default();
            writeln!(
                text,
                "; THUMBNAIL_BLOCK_START\n\n;\n; png begin {width}*{height} {} {top} {bottom} 0",
                data.len()
            )
        }
    };
    // base64 is ASCII, so splitting the bytes never splits a character.
    for line in data.as_bytes().chunks(LINE_WIDTH) {
        text.push_str("; ");
        text.push_str(std::str::from_utf8(line).unwrap_or_default());
        text.push('\n');
    }
    text.push_str(match thumbnail.format {
        ThumbnailFormat::Png => "; thumbnail end\n;\n\n",
        ThumbnailFormat::CrealityPng => "; png end\n; THUMBNAIL_BLOCK_END\n\n",
    });
    text
}

/// One triangle on screen: its corners in samples (x right, y down, and
/// depth away from the viewer) and how brightly it is lit.
#[derive(Debug, Clone, Copy)]
struct ScreenTriangle {
    corners: [[f32; 3]; 3],
    shade: f32,
}

/// The view: screen axes and the light, all unit vectors.
struct View {
    right: Vec3,
    up: Vec3,
    forward: Vec3,
    light: Vec3,
}

impl View {
    /// Looking down at 35 degrees from the front, turned 30 degrees to
    /// the left.
    fn three_quarter() -> Self {
        let (azimuth, elevation) = ((-30.0_f32).to_radians(), 35.0_f32.to_radians());
        let forward = Vec3::new(
            -azimuth.sin() * elevation.cos(),
            azimuth.cos() * elevation.cos(),
            -elevation.sin(),
        );
        let right = Vec3::new(azimuth.cos(), azimuth.sin(), 0.0);
        let up = right.cross(forward);
        // From over the viewer's left shoulder.
        let light = (up - forward - 0.5 * right).normalize();
        Self {
            right,
            up,
            forward,
            light,
        }
    }

    /// A point on screen before scaling: across, up, and depth.
    fn project(&self, point: Vec3) -> Vec3 {
        Vec3::new(
            point.dot(self.right),
            point.dot(self.up),
            point.dot(self.forward),
        )
    }
}

/// Draw the meshes into `columns` by `rows` samples: each the brightness
/// of the nearest face there, or `None` where there is none.
fn draw(meshes: &[&TriangleMesh], columns: usize, rows: usize) -> Vec<Option<f32>> {
    let view = View::three_quarter();
    let mut samples = vec![None; columns * rows];
    let triangles = screen_triangles(meshes, &view, columns, rows);
    if triangles.is_empty() {
        return samples;
    }
    // Bin each triangle into the bands of rows it covers, so each band
    // only looks at its own.
    let band_count = rows.div_ceil(BAND_ROWS);
    let mut bands: Vec<Vec<u32>> = vec![Vec::new(); band_count];
    for (index, triangle) in triangles.iter().enumerate() {
        let (top, bottom) = row_span(triangle, rows);
        let index = u32::try_from(index).expect("meshes hold at most u32::MAX triangles");
        for band in bands
            .iter_mut()
            .take(bottom / BAND_ROWS + 1)
            .skip(top / BAND_ROWS)
        {
            band.push(index);
        }
    }
    samples
        .par_chunks_mut(columns * BAND_ROWS)
        .zip(&bands)
        .enumerate()
        .for_each(|(band, (samples, members))| {
            let mut depth = vec![f32::INFINITY; samples.len()];
            let first_row = band * BAND_ROWS;
            for &index in members {
                let triangle = &triangles[index as usize];
                fill(triangle, first_row, columns, samples, &mut depth);
            }
        });
    samples
}

/// Every triangle of the meshes on screen, scaled and centred to fit
/// `columns` by `rows` samples.
fn screen_triangles(
    meshes: &[&TriangleMesh],
    view: &View,
    columns: usize,
    rows: usize,
) -> Vec<ScreenTriangle> {
    let projected: Vec<Vec<Vec3>> = meshes
        .par_iter()
        .map(|mesh| {
            mesh.vertices()
                .iter()
                .map(|&point| view.project(point))
                .collect()
        })
        .collect();
    let (low, high) = projected.iter().flatten().fold(
        (Vec3::INFINITY, Vec3::NEG_INFINITY),
        |(low, high), &point| (low.min(point), high.max(point)),
    );
    if low.x > high.x {
        return Vec::new();
    }
    // Sample counts are far below 2^24, so they are exact as `f32`.
    #[expect(clippy::cast_precision_loss)]
    let (columns, rows) = (columns as f32, rows as f32);
    let extent = (high - low).max(Vec3::splat(1e-6));
    let scale = (columns / extent.x).min(rows / extent.y) * (1.0 - 2.0 * MARGIN);
    let centre = (low + high) / 2.0;
    let to_screen = |point: Vec3| {
        [
            (point.x - centre.x) * scale + columns / 2.0,
            rows / 2.0 - (point.y - centre.y) * scale,
            point.z,
        ]
    };
    meshes
        .par_iter()
        .zip(&projected)
        .flat_map_iter(|(mesh, points)| {
            let vertices = mesh.vertices();
            mesh.triangles().iter().map(move |&[a, b, c]| {
                let [a, b, c] = [a, b, c].map(|index| index as usize);
                let normal = (vertices[b] - vertices[a])
                    .cross(vertices[c] - vertices[a])
                    .normalize_or_zero();
                // Faces are lit on whichever side faces the viewer.
                let normal = if normal.dot(view.forward) > 0.0 {
                    -normal
                } else {
                    normal
                };
                ScreenTriangle {
                    corners: [
                        to_screen(points[a]),
                        to_screen(points[b]),
                        to_screen(points[c]),
                    ],
                    shade: AMBIENT + (1.0 - AMBIENT) * normal.dot(view.light).max(0.0),
                }
            })
        })
        .collect()
}

/// The first and last sample rows a triangle may cover, within `rows`.
fn row_span(triangle: &ScreenTriangle, rows: usize) -> (usize, usize) {
    let ys = triangle.corners.map(|corner| corner[1]);
    let top = ys[0].min(ys[1]).min(ys[2]).floor().max(0.0);
    let bottom = ys[0].max(ys[1]).max(ys[2]).ceil().max(0.0);
    // Float to integer `as` saturates; the values are clamped first.
    #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let span = (top as usize, (bottom as usize).min(rows.saturating_sub(1)));
    span
}

/// Fill a triangle into a band of samples starting at `first_row`, keeping
/// the nearest face in each.
fn fill(
    triangle: &ScreenTriangle,
    first_row: usize,
    columns: usize,
    samples: &mut [Option<f32>],
    depth: &mut [f32],
) {
    let [first_corner, second_corner, third_corner] = triangle.corners;
    let area = (second_corner[0] - first_corner[0]) * (third_corner[1] - first_corner[1])
        - (second_corner[1] - first_corner[1]) * (third_corner[0] - first_corner[0]);
    if area.abs() < 1e-12 {
        return;
    }
    let band_rows = samples.len() / columns;
    let xs = [first_corner[0], second_corner[0], third_corner[0]];
    let ys = [first_corner[1], second_corner[1], third_corner[1]];
    // Float to integer `as` saturates; the values are clamped first.
    #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let clamp = |value: f32, limit: usize| (value.max(0.0) as usize).min(limit);
    #[expect(clippy::cast_precision_loss)]
    let first = first_row as f32;
    let left = clamp(xs[0].min(xs[1]).min(xs[2]).floor(), columns);
    let right = clamp(xs[0].max(xs[1]).max(xs[2]).ceil() + 1.0, columns);
    let top = clamp(ys[0].min(ys[1]).min(ys[2]).floor() - first, band_rows);
    let bottom = clamp(ys[0].max(ys[1]).max(ys[2]).ceil() + 1.0 - first, band_rows);
    for row in top..bottom {
        #[expect(clippy::cast_precision_loss)]
        let sample_y = first + row as f32 + 0.5;
        for column in left..right {
            #[expect(clippy::cast_precision_loss)]
            let sample_x = column as f32 + 0.5;
            // Barycentric weights from the edge functions; all of one sign
            // inside, whichever way the triangle winds.
            let weight_a = ((second_corner[0] - sample_x) * (third_corner[1] - sample_y)
                - (second_corner[1] - sample_y) * (third_corner[0] - sample_x))
                / area;
            let weight_b = ((third_corner[0] - sample_x) * (first_corner[1] - sample_y)
                - (third_corner[1] - sample_y) * (first_corner[0] - sample_x))
                / area;
            let weight_c = 1.0 - weight_a - weight_b;
            if weight_a < 0.0 || weight_b < 0.0 || weight_c < 0.0 {
                continue;
            }
            let z = weight_a * first_corner[2]
                + weight_b * second_corner[2]
                + weight_c * third_corner[2];
            let index = row * columns + column;
            if z < depth[index] {
                depth[index] = z;
                samples[index] = Some(triangle.shade);
            }
        }
    }
}

/// Average each pixel's samples into RGBA: the colour at their mean
/// brightness, as opaque as the share of them covered.
fn downsample(samples: &[Option<f32>], columns: usize, rows: usize, colour: [u8; 3]) -> Vec<u8> {
    let sample_columns = columns * SUPERSAMPLE;
    let mut rgba = vec![0; columns * rows * 4];
    rgba.par_chunks_mut(columns * 4)
        .enumerate()
        .for_each(|(row, pixels)| {
            for (column, pixel) in pixels.chunks_exact_mut(4).enumerate() {
                let (covered, brightness) = (0..SUPERSAMPLE * SUPERSAMPLE)
                    .filter_map(|sample| {
                        let y = row * SUPERSAMPLE + sample / SUPERSAMPLE;
                        let x = column * SUPERSAMPLE + sample % SUPERSAMPLE;
                        samples[y * sample_columns + x]
                    })
                    .fold((0_u8, 0.0_f32), |(count, sum), shade| {
                        (count + 1, sum + shade)
                    });
                if covered == 0 {
                    continue;
                }
                let mean = brightness / f32::from(covered);
                // Float to integer `as` saturates; the values are in 0..=255.
                #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let channel = |value: u8| (f32::from(value) * mean).round().min(255.0) as u8;
                pixel[0] = channel(colour[0]);
                pixel[1] = channel(colour[1]);
                pixel[2] = channel(colour[2]);
                #[expect(clippy::cast_possible_truncation)]
                let samples_per_pixel = (SUPERSAMPLE * SUPERSAMPLE) as u8;
                pixel[3] = u8::try_from(u16::from(covered) * 255 / u16::from(samples_per_pixel))
                    .unwrap_or(u8::MAX);
            }
        });
    rgba
}

/// Encode RGBA pixels as a PNG file: each row filtered by the difference
/// from the pixel to its left, then deflated.
fn encode_png(width: u32, height: u32, rgba: &[u8]) -> Result<Vec<u8>, GcodeError> {
    let stride = width as usize * 4;
    let mut filtered = Vec::with_capacity((stride + 1) * height as usize);
    for row in rgba.chunks_exact(stride) {
        // Filter type 1, "Sub".
        filtered.push(1);
        filtered.extend(
            row.iter().enumerate().map(|(index, &byte)| {
                byte.wrapping_sub(if index >= 4 { row[index - 4] } else { 0 })
            }),
        );
    }
    let mut deflate = ZlibEncoder::new(Vec::new(), Compression::best());
    deflate.write_all(&filtered)?;
    let compressed = deflate.finish()?;
    let mut png = Vec::with_capacity(compressed.len() + 64);
    png.extend_from_slice(b"\x89PNG\r\n\x1a\n");
    let mut header = Vec::with_capacity(13);
    header.extend_from_slice(&width.to_be_bytes());
    header.extend_from_slice(&height.to_be_bytes());
    // 8 bits a channel, RGBA, deflate, adaptive filtering, no interlace.
    header.extend_from_slice(&[8, 6, 0, 0, 0]);
    chunk(&mut png, *b"IHDR", &header);
    chunk(&mut png, *b"IDAT", &compressed);
    chunk(&mut png, *b"IEND", &[]);
    Ok(png)
}

/// Append a PNG chunk: its length, kind, data and checksum.
fn chunk(png: &mut Vec<u8>, kind: [u8; 4], data: &[u8]) {
    let length = u32::try_from(data.len()).expect("a thumbnail chunk is under 4 GiB");
    png.extend_from_slice(&length.to_be_bytes());
    png.extend_from_slice(&kind);
    png.extend_from_slice(data);
    let mut checksum = crc32fast::Hasher::new();
    checksum.update(&kind);
    checksum.update(data);
    png.extend_from_slice(&checksum.finalize().to_be_bytes());
}

#[cfg(test)]
mod tests {
    use std::io::Read as _;

    use flate2::read::ZlibDecoder;

    use super::*;

    /// A cube of side `size` mm with a corner at the origin.
    fn cube(size: f32) -> TriangleMesh {
        let corner = |index: u32| {
            Vec3::new(
                if index & 1 == 0 { 0.0 } else { size },
                if index & 2 == 0 { 0.0 } else { size },
                if index & 4 == 0 { 0.0 } else { size },
            )
        };
        let faces = [
            [0, 2, 1, 1, 2, 3],
            [4, 5, 6, 5, 7, 6],
            [0, 1, 4, 1, 5, 4],
            [2, 6, 3, 3, 6, 7],
            [0, 4, 2, 2, 4, 6],
            [1, 3, 5, 3, 7, 5],
        ];
        let triangles = faces
            .iter()
            .flat_map(|face| [[face[0], face[1], face[2]], [face[3], face[4], face[5]]])
            .collect();
        TriangleMesh::new((0..8).map(corner).collect(), triangles).expect("a valid cube")
    }

    /// The pixels of a PNG written by [`encode_png`].
    fn decode(png: &[u8]) -> (u32, u32, Vec<u8>) {
        let width = u32::from_be_bytes(png[16..20].try_into().expect("four bytes"));
        let height = u32::from_be_bytes(png[20..24].try_into().expect("four bytes"));
        let length = u32::from_be_bytes(png[33..37].try_into().expect("four bytes")) as usize;
        assert_eq!(&png[37..41], b"IDAT");
        let mut filtered = Vec::new();
        ZlibDecoder::new(&png[41..41 + length])
            .read_to_end(&mut filtered)
            .expect("inflates");
        let stride = width as usize * 4;
        let mut pixels = Vec::new();
        for row in filtered.chunks_exact(stride + 1) {
            assert_eq!(row[0], 1);
            let start = pixels.len();
            for (index, &byte) in row[1..].iter().enumerate() {
                let left = if index >= 4 {
                    pixels[start + index - 4]
                } else {
                    0
                };
                pixels.push(byte.wrapping_add(left));
            }
        }
        (width, height, pixels)
    }

    #[test]
    fn a_cube_fills_the_middle_and_leaves_the_corners_clear() {
        let mesh = cube(10.0);

        let thumbnail = render_thumbnail(&[&mesh], 48, 40, [200, 100, 50], ThumbnailFormat::Png)
            .expect("renders");
        let (width, height, pixels) = decode(&thumbnail.png);

        assert_eq!((width, height), (48, 40));
        let alpha = |x: usize, y: usize| pixels[(y * 48 + x) * 4 + 3];
        assert_eq!(alpha(24, 20), 255);
        assert_eq!(alpha(0, 0), 0);
        assert_eq!(alpha(47, 39), 0);
        // Filled to the margins, top to bottom: 5% of 40 rows is 2.
        let (top, bottom) = thumbnail.drawn_rows.expect("drawn");
        assert!(
            (1..=3).contains(&top) && (36..=38).contains(&bottom),
            "{top} {bottom}"
        );
        // Lit faces are tinted with the colour, never brighter.
        let centre = &pixels[(20 * 48 + 24) * 4..][..3];
        assert!(centre[0] <= 200 && centre[0] > centre[1] && centre[1] > centre[2]);
    }

    #[test]
    fn the_png_checksums_hold() {
        let png = encode_png(2, 1, &[1, 2, 3, 255, 4, 5, 6, 255]).expect("encodes");

        let header = &png[8..8 + 4 + 4 + 13 + 4];
        let mut checksum = crc32fast::Hasher::new();
        checksum.update(&header[4..21]);
        assert_eq!(header[21..25], checksum.finalize().to_be_bytes());
        assert_eq!(decode(&png).2, [1, 2, 3, 255, 4, 5, 6, 255]);
        assert!(png.ends_with(&[0, 0, 0, 0, b'I', b'E', b'N', b'D', 0xAE, 0x42, 0x60, 0x82]));
    }

    #[test]
    fn nothing_to_draw_is_a_clear_picture() {
        let thumbnail = render_thumbnail(&[], 8, 8, [0; 3], ThumbnailFormat::Png).expect("renders");

        assert_eq!(thumbnail.drawn_rows, None);
        assert!(decode(&thumbnail.png).2.iter().all(|&byte| byte == 0));
    }

    #[test]
    fn blocks_follow_each_format() {
        let thumbnail = Thumbnail {
            width: 96,
            height: 96,
            format: ThumbnailFormat::CrealityPng,
            png: vec![7; 100],
            drawn_rows: Some((22, 74)),
        };
        let standard = Thumbnail {
            format: ThumbnailFormat::Png,
            ..thumbnail.clone()
        };

        let creality = thumbnail_block(&thumbnail);
        let plain = thumbnail_block(&standard);

        // 100 bytes are 136 base64 characters: a line of 78, then 58.
        assert!(
            creality
                .starts_with("; THUMBNAIL_BLOCK_START\n\n;\n; png begin 96*96 136 22 74 0\n; BwcH")
        );
        assert!(creality.ends_with("\n; png end\n; THUMBNAIL_BLOCK_END\n\n"));
        assert!(plain.starts_with(";\n; thumbnail begin 96x96 136\n"));
        assert!(plain.ends_with("\n; thumbnail end\n;\n\n"));
        let data_lines: Vec<usize> = plain
            .lines()
            // Data lines: "; " then base64, which has no spaces.
            .filter(|line| line.len() > 2 && line.starts_with("; ") && !line[2..].contains(' '))
            .map(str::len)
            .collect();
        assert_eq!(data_lines, [80, 60]);
    }
}
