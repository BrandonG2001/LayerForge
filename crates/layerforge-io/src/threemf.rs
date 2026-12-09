//! 3MF import and export.
//!
//! A 3MF file is a ZIP package. `_rels/.rels` names the root model part
//! (usually `3D/3dmodel.model`), an XML document listing objects (meshes or
//! components that place other objects) and build items (objects placed on
//! the plate). The Production extension lets components refer to objects in
//! other parts through a `path` attribute, which slicer project files use to
//! store one part per object.
//!
//! Import flattens each build item into one mesh in plate coordinates.
//! Export writes one mesh object and one build item per model object.

use std::borrow::Cow;
use std::collections::HashMap;
use std::fmt::Write as _;
use std::fs::File;
use std::io::{BufReader, Read, Seek, Write};
use std::path::Path;
use std::str::FromStr;

use layerforge_core::glam::{Affine3A, Vec3};
use layerforge_core::{Model, ModelObject, TriangleMesh};
use memchr::{memchr, memmem, memrchr};
use quick_xml::escape::escape;
use quick_xml::events::attributes::Attribute;
use quick_xml::events::{BytesStart, Event};
use quick_xml::{Reader, XmlVersion};
use rayon::prelude::*;
use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, ZipArchive, ZipWriter};

use crate::IoError;

/// Relationship type that marks the root model part.
const MODEL_RELATIONSHIP: &str = "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel";
/// Root model part used when the package has no relationships part.
const DEFAULT_ROOT_PART: &str = "3d/3dmodel.model";
/// Deepest component nesting accepted; deeper nesting is treated as a cycle.
const MAX_COMPONENT_DEPTH: usize = 32;
/// Largest decompressed part accepted, guarding against ZIP bombs.
const MAX_PART_BYTES: u64 = 4 << 30;
/// Target bytes per parallel chunk when parsing vertex and triangle lists.
const PARSE_CHUNK_BYTES: usize = 1 << 20;
/// Items per parallel formatting chunk when writing XML.
const WRITE_CHUNK: usize = 16_384;

const CONTENT_TYPES_XML: &str = concat!(
    r#"<?xml version="1.0" encoding="UTF-8"?>"#,
    r#"<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">"#,
    r#"<Default Extension="rels" "#,
    r#"ContentType="application/vnd.openxmlformats-package.relationships+xml"/>"#,
    r#"<Default Extension="model" "#,
    r#"ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>"#,
    "</Types>"
);
const RELATIONSHIPS_XML: &str = concat!(
    r#"<?xml version="1.0" encoding="UTF-8"?>"#,
    r#"<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">"#,
    r#"<Relationship Target="/3D/3dmodel.model" Id="rel0" "#,
    r#"Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>"#,
    "</Relationships>"
);

/// A reference to an object: a build item or a component.
#[derive(Debug, Clone, PartialEq)]
struct ObjectRef {
    /// Normalised part path, or `None` for the referring part itself.
    part: Option<String>,
    object_id: u32,
    transform: Affine3A,
}

#[derive(Debug, Clone, PartialEq)]
enum ObjectContent {
    Mesh(TriangleMesh),
    Components(Vec<ObjectRef>),
}

#[derive(Debug, Clone, PartialEq)]
struct ObjectDef {
    name: Option<String>,
    content: ObjectContent,
}

/// One parsed `.model` part.
#[derive(Debug, Default)]
struct ModelPart {
    objects: HashMap<u32, ObjectDef>,
    build: Vec<ObjectRef>,
}

/// An `<object>` being read.
struct ObjectBuilder {
    id: u32,
    name: Option<String>,
    vertices: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
    components: Vec<ObjectRef>,
}

impl ObjectBuilder {
    fn finish(self) -> Result<(u32, ObjectDef), IoError> {
        let content = if self.components.is_empty() {
            ObjectContent::Mesh(TriangleMesh::new(self.vertices, self.triangles)?)
        } else {
            ObjectContent::Components(self.components)
        };
        Ok((
            self.id,
            ObjectDef {
                name: self.name,
                content,
            },
        ))
    }
}

/// Read a 3MF file from disk.
///
/// # Arguments
///
/// * `path` - Path to the `.3mf` file.
///
/// # Returns
///
/// One object per build item, in plate coordinates.
///
/// # Errors
///
/// Returns [`IoError::Read`] if the file cannot be opened, and any error from
/// [`parse_3mf`].
pub fn read_3mf(path: &Path) -> Result<Model, IoError> {
    let file = File::open(path).map_err(|source| IoError::Read {
        path: path.to_path_buf(),
        source,
    })?;
    parse_3mf(BufReader::new(file))
}

/// Parse a 3MF package. Model parts are decompressed in turn, then parsed
/// in parallel.
///
/// # Arguments
///
/// * `reader` - The package; `Seek` is needed to read the ZIP directory.
///
/// # Returns
///
/// One object per build item, with component and item transforms and the
/// model's unit applied, so coordinates are plate millimetres.
///
/// # Errors
///
/// Returns [`IoError::Zip`] if the data is not a ZIP archive.
/// Returns [`IoError::Xml`] for malformed XML.
/// Returns [`IoError::ThreeMfAttribute`] or [`IoError::ThreeMfUnit`] for invalid values.
/// Returns [`IoError::ThreeMfMissingPart`] or [`IoError::ThreeMfMissingObject`] for
/// broken references.
/// Returns [`IoError::ThreeMfComponentDepth`] for cyclic components.
/// Returns [`IoError::ThreeMfPartTooLarge`] for oversized parts.
/// Returns [`IoError::Mesh`] for invalid geometry.
pub fn parse_3mf<R: Read + Seek>(reader: R) -> Result<Model, IoError> {
    let mut archive = ZipArchive::new(reader)?;
    let root = root_part_path(&mut archive)?;

    let raw_parts = entry_names(&archive)?
        .into_iter()
        .filter(|name| name.to_ascii_lowercase().ends_with(".model"))
        .map(|name| Ok((part_key(&name), read_entry(&mut archive, &name)?)))
        .collect::<Result<Vec<_>, IoError>>()?;
    let parts = raw_parts
        .par_iter()
        .map(|(key, bytes)| Ok((key.clone(), parse_part(bytes)?)))
        .collect::<Result<HashMap<_, _>, IoError>>()?;

    let root_part = parts
        .get(&root)
        .ok_or_else(|| IoError::ThreeMfMissingPart { path: root.clone() })?;
    let objects = root_part
        .build
        .iter()
        .map(|item| build_object(&parts, &root, item))
        .collect::<Result<_, _>>()?;
    Ok(Model { objects })
}

/// Write a model as a 3MF package: one mesh object and one build item per
/// model object. XML is formatted in parallel.
///
/// # Arguments
///
/// * `model` - The model to write; coordinates are millimetres.
/// * `writer` - Destination; `Seek` lets the ZIP writer patch headers.
///
/// # Errors
///
/// Returns [`IoError::Zip`] or [`IoError::Io`] if writing fails.
///
/// # Examples
///
/// ```
/// use std::io::Cursor;
///
/// use layerforge_core::glam::Vec3;
/// use layerforge_core::{Model, ModelObject, TriangleMesh};
///
/// let mesh = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]])?;
/// let model = Model { objects: vec![ModelObject { name: "tri".into(), mesh }] };
/// let mut file = Cursor::new(Vec::new());
/// layerforge_io::write_3mf(&model, &mut file)?;
/// file.set_position(0);
/// assert_eq!(layerforge_io::parse_3mf(file)?, model);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn write_3mf<W: Write + Seek>(model: &Model, writer: W) -> Result<(), IoError> {
    let mut zip = ZipWriter::new(writer);
    let options = SimpleFileOptions::default()
        .compression_method(CompressionMethod::Deflated)
        .compression_level(Some(1))
        .large_file(true);
    zip.start_file("[Content_Types].xml", options)?;
    zip.write_all(CONTENT_TYPES_XML.as_bytes())?;
    zip.start_file("_rels/.rels", options)?;
    zip.write_all(RELATIONSHIPS_XML.as_bytes())?;
    zip.start_file("3D/3dmodel.model", options)?;
    write_model_xml(model, &mut zip)?;
    zip.finish()?;
    Ok(())
}

/// Write the root model XML.
fn write_model_xml(model: &Model, out: &mut impl Write) -> Result<(), IoError> {
    out.write_all(
        concat!(
            r#"<?xml version="1.0" encoding="UTF-8"?>"#,
            "\n",
            r#"<model unit="millimeter" xml:lang="en-US" "#,
            r#"xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">"#,
            "\n<resources>\n"
        )
        .as_bytes(),
    )?;
    for (index, object) in model.objects.iter().enumerate() {
        let id = index + 1;
        let name = escape(object.name.as_str());
        writeln!(
            out,
            r#"<object id="{id}" type="model" name="{name}"><mesh><vertices>"#
        )?;
        write_parallel(out, object.mesh.vertices(), |text, vertex| {
            let _ = writeln!(
                text,
                r#"<vertex x="{}" y="{}" z="{}"/>"#,
                vertex.x, vertex.y, vertex.z
            );
        })?;
        out.write_all(b"</vertices><triangles>\n")?;
        write_parallel(out, object.mesh.triangles(), |text, [v1, v2, v3]| {
            let _ = writeln!(text, r#"<triangle v1="{v1}" v2="{v2}" v3="{v3}"/>"#);
        })?;
        out.write_all(b"</triangles></mesh></object>\n")?;
    }
    out.write_all(b"</resources>\n<build>\n")?;
    for id in 1..=model.objects.len() {
        writeln!(out, r#"<item objectid="{id}"/>"#)?;
    }
    out.write_all(b"</build>\n</model>\n")?;
    Ok(())
}

/// Format `items` in parallel chunks, then write the chunks in order.
fn write_parallel<T: Sync>(
    out: &mut impl Write,
    items: &[T],
    format: impl Fn(&mut String, &T) + Sync,
) -> Result<(), IoError> {
    let chunks: Vec<String> = items
        .par_chunks(WRITE_CHUNK)
        .map(|chunk| {
            let mut text = String::with_capacity(chunk.len() * 64);
            for item in chunk {
                format(&mut text, item);
            }
            text
        })
        .collect();
    for chunk in chunks {
        out.write_all(chunk.as_bytes())?;
    }
    Ok(())
}

/// Lower-case part path without a leading slash, as used for lookups. ZIP
/// entry names and OPC part names compare case-insensitively.
fn part_key(path: &str) -> String {
    path.trim_start_matches('/').to_ascii_lowercase()
}

/// Find the root model part from `_rels/.rels`, falling back to the
/// conventional path.
fn root_part_path<R: Read + Seek>(archive: &mut ZipArchive<R>) -> Result<String, IoError> {
    let Some(rels_name) = entry_names(archive)?
        .into_iter()
        .find(|name| name.eq_ignore_ascii_case("_rels/.rels"))
    else {
        return Ok(DEFAULT_ROOT_PART.to_owned());
    };
    let bytes = read_entry(archive, &rels_name)?;
    let mut reader = Reader::from_reader(bytes.as_slice());
    loop {
        match reader.read_event()? {
            Event::Start(element) | Event::Empty(element)
                if element.local_name().as_ref() == "Relationship" =>
            {
                if let [Some(kind), Some(target)] = text_attributes(&element, ["Type", "Target"])? {
                    if kind.trim() == MODEL_RELATIONSHIP {
                        return Ok(part_key(target.trim()));
                    }
                }
            }
            Event::Eof => return Ok(DEFAULT_ROOT_PART.to_owned()),
            _ => {}
        }
    }
}

/// Every entry name in the archive. Collected up front because the name
/// iterator borrows the archive, which reading an entry also needs.
fn entry_names<R: Read + Seek>(archive: &ZipArchive<R>) -> Result<Vec<String>, IoError> {
    archive
        .file_names()
        .map(|name| Ok(name?.into_owned()))
        .collect()
}

/// Decompress one archive entry, refusing entries over [`MAX_PART_BYTES`].
fn read_entry<R: Read + Seek>(archive: &mut ZipArchive<R>, name: &str) -> Result<Vec<u8>, IoError> {
    let too_large = || IoError::ThreeMfPartTooLarge {
        path: name.to_owned(),
        max_bytes: MAX_PART_BYTES,
    };
    let entry = archive.by_name(name)?;
    let declared = usize::try_from(entry.size())
        .ok()
        .filter(|&size| size as u64 <= MAX_PART_BYTES)
        .ok_or_else(too_large)?;
    let mut bytes = Vec::with_capacity(declared);
    // The declared size can lie, so cap what is actually inflated too.
    entry.take(MAX_PART_BYTES + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > MAX_PART_BYTES {
        return Err(too_large());
    }
    Ok(bytes)
}

/// Parse one `.model` part.
///
/// The bodies of `<vertices>` and `<triangles>`, almost all of a part's
/// bytes, are handed to [`parse_list`] to parse in parallel; the reader then
/// resumes after their closing tag.
fn parse_part(bytes: &[u8]) -> Result<ModelPart, IoError> {
    let mut part = ModelPart::default();
    let mut scale = 1.0_f32;
    let mut current: Option<ObjectBuilder> = None;
    // `reader` reads `bytes[reader_start..]`.
    let mut reader_start = 0;
    let mut reader = fragment_reader(bytes);
    loop {
        // A slice reader's events borrow `bytes`, not the reader, so the
        // reader can be replaced while `element` is alive.
        match reader.read_event()? {
            Event::Start(element) => {
                let list = match (element.local_name().as_ref(), current.as_mut()) {
                    ("vertices", Some(object)) => Some(("vertices", object)),
                    ("triangles", Some(object)) => Some(("triangles", object)),
                    _ => None,
                };
                let Some((list_name, object)) = list else {
                    start_element(&element, &mut part, &mut scale, &mut current)?;
                    continue;
                };
                let position = usize::try_from(reader.buffer_position())
                    .expect("reader position is within a slice held in memory");
                let body_start = reader_start + position;
                let (body_end, after) = find_closing_tag(bytes, body_start, list_name)?;
                let body = &bytes[body_start..body_end];
                if list_name == "vertices" {
                    object
                        .vertices
                        .extend(parse_list(body, |element| parse_vertex(element, scale))?);
                } else {
                    object.triangles.extend(parse_list(body, parse_triangle)?);
                }
                reader_start = after;
                reader = fragment_reader(&bytes[after..]);
            }
            Event::Empty(element) => {
                start_element(&element, &mut part, &mut scale, &mut current)?;
                // A self-closing `<object/>` has no end tag.
                if element.local_name().as_ref() == "object" {
                    finish_object(&mut part, &mut current)?;
                }
            }
            Event::End(element) if element.local_name().as_ref() == "object" => {
                finish_object(&mut part, &mut current)?;
            }
            Event::Eof => return Ok(part),
            _ => {}
        }
    }
}

/// A reader over part of a document. End-tag matching is off because a
/// fragment can close elements opened before it.
fn fragment_reader(bytes: &[u8]) -> Reader<&[u8]> {
    let mut reader = Reader::from_reader(bytes);
    let config = reader.config_mut();
    config.check_end_names = false;
    config.allow_unmatched_ends = true;
    reader
}

/// Find the closing tag of `local_name` (with or without a namespace
/// prefix) at or after `from`.
///
/// # Returns
///
/// The offset of its `<` and the offset just past its `>`.
fn find_closing_tag(
    bytes: &[u8],
    from: usize,
    local_name: &'static str,
) -> Result<(usize, usize), IoError> {
    let needle = format!("{local_name}>");
    memmem::find_iter(&bytes[from..], needle.as_bytes())
        .map(|hit| from + hit)
        .find_map(|name_at| {
            let open = from + memrchr(b'<', &bytes[from..name_at])?;
            let between = &bytes[open + 1..name_at];
            let is_closing =
                between.first() == Some(&b'/') && (between.len() == 1 || between.ends_with(b":"));
            is_closing.then_some((open, name_at + needle.len()))
        })
        .ok_or(IoError::ThreeMfUnclosed {
            element: local_name,
        })
}

/// Parse a run of sibling elements, such as the body of `<vertices>`, in
/// parallel chunks split at `<` boundaries.
///
/// A split can land inside a comment or CDATA section; if any chunk fails,
/// the whole run is parsed again sequentially so such files still load (or
/// report their real error).
fn parse_list<T: Send>(
    body: &[u8],
    parse_one: impl Fn(&BytesStart<'_>) -> Result<Option<T>, IoError> + Sync,
) -> Result<Vec<T>, IoError> {
    let mut bounds = vec![0];
    let mut at = PARSE_CHUNK_BYTES;
    while let Some(offset) = body.get(at..).and_then(|rest| memchr(b'<', rest)) {
        bounds.push(at + offset);
        at += offset + PARSE_CHUNK_BYTES;
    }
    bounds.push(body.len());
    if bounds.len() == 2 {
        return parse_fragment(body, &parse_one);
    }

    let chunks = bounds
        .par_windows(2)
        .map(|window| parse_fragment(&body[window[0]..window[1]], &parse_one))
        .collect::<Result<Vec<_>, _>>();
    match chunks {
        Ok(chunks) => {
            let mut items = Vec::with_capacity(chunks.iter().map(Vec::len).sum());
            for chunk in chunks {
                items.extend(chunk);
            }
            Ok(items)
        }
        Err(_) => parse_fragment(body, &parse_one),
    }
}

/// Parse every element in a fragment with `parse_one`, keeping the
/// elements it accepts.
fn parse_fragment<T>(
    fragment: &[u8],
    parse_one: &impl Fn(&BytesStart<'_>) -> Result<Option<T>, IoError>,
) -> Result<Vec<T>, IoError> {
    let mut reader = fragment_reader(fragment);
    let mut items = Vec::new();
    loop {
        match reader.read_event()? {
            Event::Start(element) | Event::Empty(element) => {
                if let Some(item) = parse_one(&element)? {
                    items.push(item);
                }
            }
            Event::Eof => return Ok(items),
            _ => {}
        }
    }
}

/// Parse a `<vertex>`, scaled to millimetres; other elements give `None`.
fn parse_vertex(element: &BytesStart<'_>, scale: f32) -> Result<Option<Vec3>, IoError> {
    if element.local_name().as_ref() != "vertex" {
        return Ok(None);
    }
    let [x, y, z] = raw_attributes(element, ["x", "y", "z"])?;
    let coordinate = |value: Option<&str>, name| number::<f32>(value, "vertex", name);
    let vertex = Vec3::new(
        coordinate(x.as_deref(), "x")?,
        coordinate(y.as_deref(), "y")?,
        coordinate(z.as_deref(), "z")?,
    );
    Ok(Some(vertex * scale))
}

/// Parse a `<triangle>`; other elements give `None`.
fn parse_triangle(element: &BytesStart<'_>) -> Result<Option<[u32; 3]>, IoError> {
    if element.local_name().as_ref() != "triangle" {
        return Ok(None);
    }
    let [v1, v2, v3] = raw_attributes(element, ["v1", "v2", "v3"])?;
    Ok(Some([
        number(v1.as_deref(), "triangle", "v1")?,
        number(v2.as_deref(), "triangle", "v2")?,
        number(v3.as_deref(), "triangle", "v3")?,
    ]))
}

/// Handle an opening (or self-closing) element outside vertex and
/// triangle lists.
fn start_element(
    element: &BytesStart<'_>,
    part: &mut ModelPart,
    scale: &mut f32,
    current: &mut Option<ObjectBuilder>,
) -> Result<(), IoError> {
    match (element.local_name().as_ref(), current.as_mut()) {
        ("component", Some(object)) => {
            object.components.push(object_ref(element, "component")?);
        }
        ("object", _) => {
            let [id] = raw_attributes(element, ["id"])?;
            let [name] = text_attributes(element, ["name"])?;
            *current = Some(ObjectBuilder {
                id: number(id.as_deref(), "object", "id")?,
                name: name.map(Cow::into_owned),
                vertices: Vec::new(),
                triangles: Vec::new(),
                components: Vec::new(),
            });
        }
        ("item", _) => part.build.push(object_ref(element, "item")?),
        ("model", _) => *scale = unit_scale(element)?,
        _ => {}
    }
    Ok(())
}

fn finish_object(part: &mut ModelPart, current: &mut Option<ObjectBuilder>) -> Result<(), IoError> {
    if let Some(object) = current.take() {
        let (id, definition) = object.finish()?;
        part.objects.insert(id, definition);
    }
    Ok(())
}

/// Millimetres per model unit.
fn unit_scale(element: &BytesStart<'_>) -> Result<f32, IoError> {
    let [unit] = raw_attributes(element, ["unit"])?;
    match unit.as_deref().map(str::trim) {
        None | Some("millimeter") => Ok(1.0),
        Some("micron") => Ok(0.001),
        Some("centimeter") => Ok(10.0),
        Some("inch") => Ok(25.4),
        Some("foot") => Ok(304.8),
        Some("meter") => Ok(1000.0),
        Some(other) => Err(IoError::ThreeMfUnit {
            unit: other.to_owned(),
        }),
    }
}

/// Read a build item or component reference.
fn object_ref(element: &BytesStart<'_>, element_name: &'static str) -> Result<ObjectRef, IoError> {
    let [object_id, transform] = raw_attributes(element, ["objectid", "transform"])?;
    let [path] = text_attributes(element, ["path"])?;
    Ok(ObjectRef {
        part: path.map(|path| part_key(path.trim())),
        object_id: number(object_id.as_deref(), element_name, "objectid")?,
        transform: transform.map_or(Ok(Affine3A::IDENTITY), |text| {
            parse_transform(&text, element_name)
        })?,
    })
}

/// Parse a 3MF transform: 12 numbers, the columns of a 3x4 affine matrix.
fn parse_transform(text: &str, element: &'static str) -> Result<Affine3A, IoError> {
    let invalid = || IoError::ThreeMfAttribute {
        element,
        attribute: "transform",
    };
    let mut values = [0.0_f32; 12];
    let mut tokens = text.split_ascii_whitespace();
    for value in &mut values {
        *value = tokens
            .next()
            .and_then(|token| token.parse::<f32>().ok())
            .filter(|number| number.is_finite())
            .ok_or_else(invalid)?;
    }
    if tokens.next().is_some() {
        return Err(invalid());
    }
    // 3MF lists m00 m01 m02 m10 ... m32 for row vectors, which is exactly
    // column-major order for glam's column vectors.
    Ok(Affine3A::from_cols_array(&values))
}

/// Find several attributes by local name in one pass, converting each match.
fn find_attributes<'a, T, const N: usize>(
    element: &'a BytesStart<'_>,
    names: [&str; N],
    convert: impl Fn(Attribute<'a>) -> Result<T, IoError>,
) -> Result<[Option<T>; N], IoError> {
    let mut values = [const { None }; N];
    for attribute in element.attributes() {
        let attribute = attribute.map_err(quick_xml::Error::from)?;
        if let Some(slot) = names
            .iter()
            .position(|name| *name == attribute.key.local_name().as_ref())
        {
            values[slot] = Some(convert(attribute)?);
        }
    }
    Ok(values)
}

/// Attribute values as written, without entity expansion. Used for numbers
/// and keywords, which never contain entities, and is the hot path for
/// vertices and triangles.
fn raw_attributes<'a, const N: usize>(
    element: &'a BytesStart<'_>,
    names: [&str; N],
) -> Result<[Option<Cow<'a, str>>; N], IoError> {
    find_attributes(element, names, |attribute| Ok(attribute.value))
}

/// Attribute values with entities such as `&amp;` expanded, for free text.
fn text_attributes<'a, const N: usize>(
    element: &'a BytesStart<'_>,
    names: [&str; N],
) -> Result<[Option<Cow<'a, str>>; N], IoError> {
    find_attributes(element, names, |attribute| {
        Ok(attribute.normalized_value(XmlVersion::Implicit1_0)?)
    })
}

/// Parse a required numeric attribute.
fn number<T: FromStr>(
    value: Option<&str>,
    element: &'static str,
    attribute: &'static str,
) -> Result<T, IoError> {
    value
        .and_then(|text| text.trim().parse().ok())
        .ok_or(IoError::ThreeMfAttribute { element, attribute })
}

/// Flatten one build item into a model object.
fn build_object(
    parts: &HashMap<String, ModelPart>,
    root: &str,
    item: &ObjectRef,
) -> Result<ModelObject, IoError> {
    let part = item.part.as_deref().unwrap_or(root);
    let mut mesh = TriangleMesh::default();
    flatten(parts, part, item.object_id, item.transform, &mut mesh, 0)?;
    let name = find_object(parts, part, item.object_id)?
        .name
        .clone()
        .unwrap_or_else(|| format!("Object {}", item.object_id));
    Ok(ModelObject { name, mesh })
}

fn find_object<'p>(
    parts: &'p HashMap<String, ModelPart>,
    part: &str,
    id: u32,
) -> Result<&'p ObjectDef, IoError> {
    parts
        .get(part)
        .ok_or_else(|| IoError::ThreeMfMissingPart {
            path: part.to_owned(),
        })?
        .objects
        .get(&id)
        .ok_or_else(|| IoError::ThreeMfMissingObject {
            id,
            part: part.to_owned(),
        })
}

/// Append object `id`, placed by `transform`, to `out`, expanding
/// components recursively.
fn flatten(
    parts: &HashMap<String, ModelPart>,
    part: &str,
    id: u32,
    transform: Affine3A,
    out: &mut TriangleMesh,
    depth: usize,
) -> Result<(), IoError> {
    if depth > MAX_COMPONENT_DEPTH {
        return Err(IoError::ThreeMfComponentDepth {
            max_depth: MAX_COMPONENT_DEPTH,
        });
    }
    match &find_object(parts, part, id)?.content {
        ObjectContent::Mesh(mesh) => {
            let mut placed = mesh.clone();
            placed.apply_transform(&transform);
            out.append(&placed)?;
        }
        ObjectContent::Components(components) => {
            for component in components {
                // The component's own transform applies first, then ours.
                flatten(
                    parts,
                    component.part.as_deref().unwrap_or(part),
                    component.object_id,
                    transform * component.transform,
                    out,
                    depth + 1,
                )?;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::io::Cursor;

    use super::*;

    const MODEL_HEADER: &str = r#"<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">"#;
    const TETRAHEDRON_MESH: &str = r#"<mesh><vertices>
        <vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/>
        <vertex x="0" y="1" z="0"/><vertex x="0" y="0" z="1"/></vertices>
        <triangles><triangle v1="0" v2="2" v3="1"/><triangle v1="0" v2="1" v3="3"/>
        <triangle v1="0" v2="3" v3="2"/><triangle v1="1" v2="2" v3="3"/></triangles></mesh>"#;

    /// Build a ZIP archive in memory from (name, contents) pairs.
    fn archive(files: &[(&str, &str)]) -> Cursor<Vec<u8>> {
        let mut zip = ZipWriter::new(Cursor::new(Vec::new()));
        for (name, contents) in files {
            zip.start_file(*name, SimpleFileOptions::default())
                .expect("in-memory zip");
            zip.write_all(contents.as_bytes()).expect("in-memory zip");
        }
        let mut cursor = zip.finish().expect("in-memory zip");
        cursor.set_position(0);
        cursor
    }

    fn tetrahedron(offset: Vec3) -> TriangleMesh {
        let mut mesh = TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        )
        .expect("valid");
        mesh.apply_transform(&Affine3A::from_translation(offset));
        mesh
    }

    #[test]
    fn round_trip_preserves_objects_exactly() {
        let model = Model {
            objects: vec![
                ModelObject {
                    name: "first <&> \"part\"".into(),
                    mesh: tetrahedron(Vec3::ZERO),
                },
                ModelObject {
                    name: "second".into(),
                    mesh: tetrahedron(Vec3::new(0.1, 20.3, 1e-3)),
                },
            ],
        };
        let mut file = Cursor::new(Vec::new());

        write_3mf(&model, &mut file).expect("in-memory write");
        file.set_position(0);
        let loaded = parse_3mf(file).expect("valid 3MF");

        assert_eq!(loaded, model);
    }

    #[test]
    fn missing_rels_falls_back_to_default_root() {
        let xml = format!(
            r#"{MODEL_HEADER}<resources><object id="1">{TETRAHEDRON_MESH}</object></resources>
            <build><item objectid="1"/></build></model>"#
        );

        let model = parse_3mf(archive(&[("3D/3dmodel.model", &xml)])).expect("valid");

        assert_eq!(model.objects.len(), 1);
        assert_eq!(model.objects[0].name, "Object 1");
        assert!((model.objects[0].mesh.volume() - 1.0 / 6.0).abs() < 1e-6);
    }

    #[test]
    fn units_scale_to_millimetres() {
        let xml = format!(
            r#"<model unit="centimeter"><resources><object id="1">{TETRAHEDRON_MESH}</object>
            </resources><build><item objectid="1"/></build></model>"#
        );

        let model = parse_3mf(archive(&[("3D/3dmodel.model", &xml)])).expect("valid");

        let size = model.objects[0]
            .mesh
            .bounding_box()
            .expect("non-empty")
            .size();
        assert_eq!(size, Vec3::splat(10.0));
    }

    #[test]
    fn components_across_parts_compose_transforms() {
        let rels = r#"<Relationships><Relationship Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" Target="/3D/main.model" Id="r"/></Relationships>"#;
        // Component moves +5 in X; build item scales by 2 then moves +100 in Y.
        let root = format!(
            r#"{MODEL_HEADER}<resources><object id="7" name="assembly"><components>
            <component objectid="3" path="/3D/Objects/part.model" transform="1 0 0 0 1 0 0 0 1 5 0 0"/>
            </components></object></resources>
            <build><item objectid="7" transform="2 0 0 0 2 0 0 0 2 0 100 0"/></build></model>"#
        );
        let part = format!(
            r#"{MODEL_HEADER}<resources><object id="3">{TETRAHEDRON_MESH}</object></resources><build/></model>"#
        );

        let model = parse_3mf(archive(&[
            ("_rels/.rels", rels),
            ("3D/main.model", &root),
            ("3D/Objects/part.model", &part),
        ]))
        .expect("valid");

        let object = &model.objects[0];
        let bounds = object.mesh.bounding_box().expect("non-empty");
        assert_eq!(object.name, "assembly");
        assert_eq!(bounds.min, Vec3::new(10.0, 100.0, 0.0));
        assert_eq!(bounds.size(), Vec3::splat(2.0));
        assert!((object.mesh.volume() - 8.0 / 6.0).abs() < 1e-5);
    }

    #[test]
    fn missing_object_is_reported() {
        let xml =
            format!(r#"{MODEL_HEADER}<resources/><build><item objectid="4"/></build></model>"#);

        let result = parse_3mf(archive(&[("3D/3dmodel.model", &xml)]));

        assert!(matches!(
            result,
            Err(IoError::ThreeMfMissingObject { id: 4, .. })
        ));
    }

    #[test]
    fn component_cycle_is_reported() {
        let xml = format!(
            r#"{MODEL_HEADER}<resources>
            <object id="1"><components><component objectid="2"/></components></object>
            <object id="2"><components><component objectid="1"/></components></object>
            </resources><build><item objectid="1"/></build></model>"#
        );

        let result = parse_3mf(archive(&[("3D/3dmodel.model", &xml)]));

        assert!(matches!(result, Err(IoError::ThreeMfComponentDepth { .. })));
    }

    #[test]
    fn bad_values_are_rejected() {
        let cases = [
            (r#"<vertex x="1" y="oops" z="0"/>"#, "y"),
            (r#"<vertex x="1" y="0"/>"#, "z"),
        ];
        for (vertex, attribute) in cases {
            let xml = format!(
                r#"{MODEL_HEADER}<resources><object id="1"><mesh><vertices>{vertex}</vertices></mesh></object></resources></model>"#
            );

            let result = parse_3mf(archive(&[("3D/3dmodel.model", &xml)]));

            assert!(
                matches!(result, Err(IoError::ThreeMfAttribute { element: "vertex", attribute: found }) if found == attribute)
            );
        }
    }

    #[test]
    fn bad_transform_and_unit_are_rejected() {
        let transform = format!(
            r#"{MODEL_HEADER}<resources><object id="1">{TETRAHEDRON_MESH}</object></resources>
            <build><item objectid="1" transform="1 0 0"/></build></model>"#
        );
        let unit = r#"<model unit="furlong"><resources/></model>"#;

        let transform_result = parse_3mf(archive(&[("3D/3dmodel.model", &transform)]));
        let unit_result = parse_3mf(archive(&[("3D/3dmodel.model", unit)]));

        assert!(matches!(
            transform_result,
            Err(IoError::ThreeMfAttribute {
                attribute: "transform",
                ..
            })
        ));
        assert!(matches!(unit_result, Err(IoError::ThreeMfUnit { unit }) if unit == "furlong"));
    }

    #[test]
    fn missing_root_part_is_reported() {
        let result = parse_3mf(archive(&[("readme.txt", "hello")]));

        assert!(matches!(result, Err(IoError::ThreeMfMissingPart { .. })));
    }

    #[test]
    fn non_zip_data_is_rejected() {
        let result = parse_3mf(Cursor::new(b"solid not a zip".to_vec()));

        assert!(matches!(result, Err(IoError::Zip(_))));
    }

    /// A strip of `count` vertices along X with a triangle fan over them,
    /// written with `prefix` on every element and a comment in the middle
    /// of each list when `comment` is set.
    fn strip_model(count: u32, prefix: &str, comment: bool) -> String {
        let mut vertices = String::new();
        let mut triangles = String::new();
        for index in 0..count {
            let _ = write!(vertices, r#"<{prefix}vertex x="{index}" y="0" z="0"/>"#);
            if index >= 2 {
                let _ = write!(
                    triangles,
                    r#"<{prefix}triangle v1="0" v2="{}" v3="{index}"/>"#,
                    index - 1
                );
            }
            if comment && index == count / 2 {
                vertices.push_str("<!-- <vertex x=\"9\" y=\"9\" z=\"9\"/> -->");
                triangles.push_str("<!-- a comment -->");
            }
        }
        format!(
            r#"<{prefix}model><{prefix}resources><{prefix}object id="1"><{prefix}mesh>
            <{prefix}vertices>{vertices}</{prefix}vertices>
            <{prefix}triangles>{triangles}</{prefix}triangles>
            </{prefix}mesh></{prefix}object></{prefix}resources>
            <{prefix}build><{prefix}item objectid="1"/></{prefix}build></{prefix}model>"#
        )
    }

    #[test]
    fn large_lists_parse_in_parallel_chunks() {
        // About 60 bytes per vertex: 40k vertices span several 1 MiB chunks.
        let count = 40_000;
        let xml = strip_model(count, "", false);
        assert!(xml.len() > 2 * PARSE_CHUNK_BYTES);

        let model = parse_3mf(archive(&[("3D/3dmodel.model", &xml)])).expect("valid");

        let mesh = &model.objects[0].mesh;
        assert_eq!(mesh.vertex_count(), count as usize);
        assert_eq!(mesh.triangle_count(), count as usize - 2);
        assert_eq!(mesh.vertices()[12_345], Vec3::new(12_345.0, 0.0, 0.0));
        assert_eq!(mesh.triangles().last(), Some(&[0, count - 2, count - 1]));
    }

    #[test]
    fn comments_inside_lists_fall_back_to_sequential_parse() {
        let count = 40_000;
        let xml = strip_model(count, "", true);

        let model = parse_3mf(archive(&[("3D/3dmodel.model", &xml)])).expect("valid");

        assert_eq!(model.objects[0].mesh.vertex_count(), count as usize);
    }

    #[test]
    fn namespace_prefixes_are_accepted() {
        let xml = strip_model(5, "m:", false);

        let model = parse_3mf(archive(&[("3D/3dmodel.model", &xml)])).expect("valid");

        assert_eq!(model.objects[0].mesh.triangle_count(), 3);
    }

    #[test]
    fn unclosed_vertex_list_is_reported() {
        let xml = r#"<model><resources><object id="1"><mesh><vertices><vertex x="0" y="0" z="0"/>"#;

        let result = parse_3mf(archive(&[("3D/3dmodel.model", xml)]));

        assert!(matches!(
            result,
            Err(IoError::ThreeMfUnclosed {
                element: "vertices"
            })
        ));
    }
}
