//! 3MF import and export.
//!
//! A 3MF file is a ZIP package. `_rels/.rels` names the root model part
//! (usually `3D/3dmodel.model`), an XML document listing objects (meshes or
//! components that place other objects) and build items (objects placed on
//! the plate). The Production extension lets components refer to objects in
//! other parts through a `path` attribute, which slicer project files use to
//! store one part per object.
//!
//! Import turns each build item into an object in plate coordinates, with
//! one part per component (or one part for a plain mesh object). Slicer
//! project metadata (names, part types, plates, settings; see
//! [`crate::project`]) is applied when present.
//!
//! Export uses the same project layout: a root part of component objects,
//! one `3D/Objects/object_N.model` part per object holding its part meshes,
//! and the project metadata files.

use std::borrow::Cow;
use std::collections::HashMap;
use std::fmt::Write as _;
use std::fs::File;
use std::io::{BufReader, Read, Seek, Write};
use std::path::Path;
use std::str::FromStr;

use layerforge_core::glam::{Affine3A, Vec3};
use layerforge_core::{
    Model, ModelObject, ObjectPart, PartKind, Plate, Settings, TriangleMesh, plate_origin,
};
use memchr::{memchr, memmem, memrchr};
use quick_xml::escape::escape;
use quick_xml::events::attributes::Attribute;
use quick_xml::events::{BytesStart, Event};
use quick_xml::{Reader, XmlVersion};
use rayon::prelude::*;
use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, ZipArchive, ZipWriter};

use crate::IoError;
use crate::project::{
    MODEL_SETTINGS_PATH, ModelSettings, ObjectMetadata, PROJECT_SETTINGS_PATH, model_settings_xml,
    parse_model_settings, parse_project_settings, project_settings_json,
};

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
const CORE_NAMESPACE: &str = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02";
const PRODUCTION_NAMESPACE: &str =
    "http://schemas.microsoft.com/3dmanufacturing/production/2015/06";
/// Namespace of the `3mfVersion` marker that project-aware slicers look for.
const BAMBU_NAMESPACE: &str = "http://schemas.bambulab.com/package/2021";
/// 3MF transform for "no transform".
const IDENTITY_TRANSFORM: &str = "1 0 0 0 1 0 0 0 1 0 0 0";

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
/// One object per build item, in plate coordinates, with project plates and
/// settings when the file has them.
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
/// model's unit applied, so coordinates are plate millimetres: each
/// plate's objects on the bed, though the file keeps plates in a grid
/// (see [`plate_origin`]). Each
/// component of an object becomes one part. Project metadata, when present,
/// names objects and parts, sets part types and overrides, and fills
/// [`Model::plates`] and [`Model::settings`].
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
/// Returns [`IoError::ProjectSettingsJson`] or [`IoError::ProjectSettingValue`]
/// for invalid project settings.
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

    let metadata = match read_optional(&mut archive, MODEL_SETTINGS_PATH)? {
        Some(bytes) => parse_model_settings(&bytes)?,
        None => ModelSettings::default(),
    };
    let settings = match read_optional(&mut archive, PROJECT_SETTINGS_PATH)? {
        Some(bytes) => parse_project_settings(&bytes)?,
        None => Settings::default(),
    };

    let root_part = parts
        .get(&root)
        .ok_or_else(|| IoError::ThreeMfMissingPart { path: root.clone() })?;
    // Plates name (object id, instance) pairs, where the instance counts the
    // build items placing that object so far.
    let mut instance_counts: HashMap<u32, u32> = HashMap::new();
    let mut object_index = HashMap::new();
    let objects = root_part
        .build
        .iter()
        .enumerate()
        .map(|(index, item)| {
            let instance = instance_counts.entry(item.object_id).or_default();
            object_index.insert((item.object_id, *instance), index);
            *instance += 1;
            build_object(&parts, &root, item, metadata.objects.get(&item.object_id))
        })
        .collect::<Result<_, _>>()?;
    let plates = metadata
        .plates
        .into_iter()
        .map(|plate| Plate {
            name: plate.name,
            locked: plate.locked,
            objects: plate
                .instances
                .iter()
                .filter_map(|key| object_index.get(key).copied())
                .collect(),
        })
        .collect();
    let mut model = Model {
        objects,
        plates,
        settings,
    };
    on_their_beds(&mut model);
    Ok(model)
}

/// Move every plate's objects from the project's shared coordinates, where
/// plates sit in a grid, onto the bed.
fn on_their_beds(model: &mut Model) {
    let (bed, count) = (model.settings.bed_bounds(), model.plates.len());
    // The first plate's objects are on the bed already. Each object is on
    // one plate: it came from one build item.
    for (index, plate) in model.plates.iter().enumerate().skip(1) {
        let back = Affine3A::from_translation(-plate_origin(bed, index, count));
        for &object in &plate.objects {
            if let Some(object) = model.objects.get_mut(object) {
                for part in &mut object.parts {
                    part.mesh.apply_transform(&back);
                }
            }
        }
    }
}

/// Read an entry by case-insensitive name, or `None` if there is none.
fn read_optional<R: Read + Seek>(
    archive: &mut ZipArchive<R>,
    name: &str,
) -> Result<Option<Vec<u8>>, IoError> {
    let found = entry_names(archive)?
        .into_iter()
        .find(|entry| entry.eq_ignore_ascii_case(name));
    found.map(|entry| read_entry(archive, &entry)).transpose()
}

/// Write a model as a 3MF project package, in the layout Creality Print
/// and Bambu Studio save: one component object per model object in the root
/// part, its part meshes in `3D/Objects/object_N.model`, and
/// `Metadata/model_settings.config` with names, part types, overrides and
/// plates. `Metadata/project_settings.config` is written when the model has
/// settings. XML is formatted in parallel.
///
/// # Arguments
///
/// * `model` - The model to write; coordinates are millimetres on the bed.
///   Each plate's objects are placed at its spot (see [`plate_origin`]).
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
/// let model = Model {
///     objects: vec![ModelObject::from_mesh("tri", mesh)],
///     ..Model::default()
/// };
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
    zip.write_all(root_model_xml(model).as_bytes())?;
    zip.start_file("3D/_rels/3dmodel.model.rels", options)?;
    zip.write_all(object_relationships_xml(model.objects.len()).as_bytes())?;
    for (index, object) in model.objects.iter().enumerate() {
        zip.start_file(object_part_path(index), options)?;
        write_object_part(index, object, &mut zip)?;
    }
    zip.start_file(MODEL_SETTINGS_PATH, options)?;
    zip.write_all(model_settings_xml(model).as_bytes())?;
    if !model.settings.is_empty() {
        zip.start_file(PROJECT_SETTINGS_PATH, options)?;
        zip.write_all(project_settings_json(&model.settings)?.as_bytes())?;
    }
    zip.finish()?;
    Ok(())
}

/// Package path of object `index`'s part meshes, without the leading slash.
fn object_part_path(index: usize) -> String {
    format!("3D/Objects/object_{}.model", index + 1)
}

/// A UUID that is unique within one written package: `group` says what it
/// names (1 build, 2 item, 3 object, 4 component, 5 part mesh), `a` and `b`
/// which one. The Production extension requires one on each build, item,
/// object and component.
fn package_uuid(group: u16, a: usize, b: usize) -> String {
    format!("{a:08x}-{group:04x}-4000-8000-{b:012x}")
}

/// The XML declaration and opening `<model>` tag shared by every part.
fn model_start_tag() -> String {
    format!(
        concat!(
            r#"<?xml version="1.0" encoding="UTF-8"?>"#,
            "\n",
            r#"<model unit="millimeter" xml:lang="en-US" xmlns="{}" "#,
            r#"xmlns:BambuStudio="{}" xmlns:p="{}" requiredextensions="p">"#,
            "\n"
        ),
        CORE_NAMESPACE, BAMBU_NAMESPACE, PRODUCTION_NAMESPACE
    )
}

/// The root part: one component object and one build item per model object.
fn root_model_xml(model: &Model) -> String {
    let mut xml = model_start_tag();
    let _ = writeln!(
        xml,
        r#"<metadata name="Application">LayerForge {}</metadata>"#,
        env!("CARGO_PKG_VERSION")
    );
    xml.push_str("<metadata name=\"BambuStudio:3mfVersion\">1</metadata>\n<resources>\n");
    for (index, object) in model.objects.iter().enumerate() {
        let _ = writeln!(
            xml,
            r#"<object id="{}" p:UUID="{}" type="model" name="{}"><components>"#,
            index + 1,
            package_uuid(3, index, 0),
            escape(object.name.as_str())
        );
        for part_index in 0..object.parts.len() {
            let _ = writeln!(
                xml,
                r#"<component p:path="/{}" objectid="{}" p:UUID="{}" transform="{}"/>"#,
                object_part_path(index),
                part_index + 1,
                package_uuid(4, index, part_index),
                IDENTITY_TRANSFORM
            );
        }
        xml.push_str("</components></object>\n");
    }
    let _ = writeln!(
        xml,
        "</resources>\n<build p:UUID=\"{}\">",
        package_uuid(1, 0, 0)
    );
    let (bed, count) = (model.settings.bed_bounds(), model.plates.len());
    let mut origins = vec![Vec3::ZERO; model.objects.len()];
    for (index, plate) in model.plates.iter().enumerate() {
        for &object in &plate.objects {
            if let Some(origin) = origins.get_mut(object) {
                *origin = plate_origin(bed, index, count);
            }
        }
    }
    for (index, origin) in origins.iter().enumerate() {
        let _ = writeln!(
            xml,
            r#"<item objectid="{}" p:UUID="{}" transform="1 0 0 0 1 0 0 0 1 {} {} {}" printable="1"/>"#,
            index + 1,
            package_uuid(2, index, 0),
            origin.x,
            origin.y,
            origin.z
        );
    }
    xml.push_str("</build>\n</model>\n");
    xml
}

/// Relationships from the root part to each object's part.
fn object_relationships_xml(object_count: usize) -> String {
    let mut xml = String::from(concat!(
        r#"<?xml version="1.0" encoding="UTF-8"?>"#,
        "\n",
        r#"<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">"#,
        "\n"
    ));
    for index in 0..object_count {
        let _ = writeln!(
            xml,
            r#"<Relationship Target="/{}" Id="rel-{}" Type="{}"/>"#,
            object_part_path(index),
            index + 1,
            MODEL_RELATIONSHIP
        );
    }
    xml.push_str("</Relationships>\n");
    xml
}

/// One object's part file: a mesh object per part, ids from 1.
fn write_object_part(
    object_index: usize,
    object: &ModelObject,
    out: &mut impl Write,
) -> Result<(), IoError> {
    out.write_all(model_start_tag().as_bytes())?;
    out.write_all(b"<resources>\n")?;
    for (index, part) in object.parts.iter().enumerate() {
        writeln!(
            out,
            r#"<object id="{}" p:UUID="{}" type="model" name="{}"><mesh><vertices>"#,
            index + 1,
            package_uuid(5, object_index, index),
            escape(part.name.as_str())
        )?;
        write_parallel(out, part.mesh.vertices(), |text, vertex| {
            let _ = writeln!(
                text,
                r#"<vertex x="{}" y="{}" z="{}"/>"#,
                vertex.x, vertex.y, vertex.z
            );
        })?;
        out.write_all(b"</vertices><triangles>\n")?;
        write_parallel(out, part.mesh.triangles(), |text, [v1, v2, v3]| {
            let _ = writeln!(text, r#"<triangle v1="{v1}" v2="{v2}" v3="{v3}"/>"#);
        })?;
        out.write_all(b"</triangles></mesh></object>\n")?;
    }
    out.write_all(b"</resources>\n<build/>\n</model>\n")?;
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
pub(crate) fn raw_attributes<'a, const N: usize>(
    element: &'a BytesStart<'_>,
    names: [&str; N],
) -> Result<[Option<Cow<'a, str>>; N], IoError> {
    find_attributes(element, names, |attribute| Ok(attribute.value))
}

/// Attribute values with entities such as `&amp;` expanded, for free text.
pub(crate) fn text_attributes<'a, const N: usize>(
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

/// Turn one build item into a model object: one part per component of the
/// item's object (each flattened), or one part for a mesh object.
fn build_object(
    parts: &HashMap<String, ModelPart>,
    root: &str,
    item: &ObjectRef,
    metadata: Option<&ObjectMetadata>,
) -> Result<ModelObject, IoError> {
    let item_part = item.part.as_deref().unwrap_or(root);
    let definition = find_object(parts, item_part, item.object_id)?;
    let name = metadata
        .and_then(|object| object.name.clone())
        .or_else(|| definition.name.clone())
        .unwrap_or_else(|| format!("Object {}", item.object_id));
    // (part path, object id, transform) of each piece that becomes a part.
    let pieces: Vec<(&str, u32, Affine3A)> = match &definition.content {
        ObjectContent::Mesh(_) => vec![(item_part, item.object_id, item.transform)],
        ObjectContent::Components(components) => components
            .iter()
            .map(|component| {
                (
                    component.part.as_deref().unwrap_or(item_part),
                    component.object_id,
                    // The component's own transform applies first.
                    item.transform * component.transform,
                )
            })
            .collect(),
    };
    let object_parts = pieces
        .into_iter()
        .map(|(part_path, id, transform)| {
            let mut mesh = TriangleMesh::default();
            flatten(parts, part_path, id, transform, &mut mesh, 0)?;
            let part_metadata = metadata.and_then(|object| object.parts.get(&id));
            let part_name = part_metadata
                .and_then(|part| part.name.clone())
                .or_else(|| find_object(parts, part_path, id).ok()?.name.clone())
                .unwrap_or_else(|| name.clone());
            Ok(ObjectPart {
                name: part_name,
                kind: part_metadata.map_or(PartKind::Normal, |part| part.kind),
                mesh,
                settings: part_metadata
                    .map(|part| part.settings.clone())
                    .unwrap_or_default(),
            })
        })
        .collect::<Result<_, IoError>>()?;
    Ok(ModelObject {
        name,
        parts: object_parts,
        settings: metadata
            .map(|object| object.settings.clone())
            .unwrap_or_default(),
    })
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

    use layerforge_core::SettingValue;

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
        // The second object is on plate 2, saved 264 mm along X and moved
        // back on reading: its X offset is a binary fraction, so f32 adds
        // and subtracts it exactly.
        let mut second =
            ModelObject::from_mesh("second", tetrahedron(Vec3::new(0.125, 20.3, 1e-3)));
        second
            .settings
            .insert("extruder", SettingValue::Single("2".into()));
        second.parts.push(ObjectPart {
            name: "denser infill".into(),
            kind: PartKind::Modifier,
            mesh: tetrahedron(Vec3::splat(0.25)),
            settings: Settings::default(),
        });
        second.parts[1]
            .settings
            .insert("sparse_infill_density", SettingValue::Single("40%".into()));
        let mut settings = Settings::default();
        settings.insert("layer_height", SettingValue::Single("0.2".into()));
        settings.insert("nozzle_diameter", SettingValue::List(vec!["0.4".into()]));
        let model = Model {
            objects: vec![
                ModelObject::from_mesh("first <&> \"part\"", tetrahedron(Vec3::ZERO)),
                second,
            ],
            plates: vec![
                Plate {
                    name: "left".into(),
                    locked: false,
                    objects: vec![0],
                },
                Plate {
                    name: String::new(),
                    locked: true,
                    objects: vec![1],
                },
            ],
            settings,
        };
        let mut file = Cursor::new(Vec::new());

        write_3mf(&model, &mut file).expect("in-memory write");
        file.set_position(0);
        let loaded = parse_3mf(file).expect("valid 3MF");

        assert_eq!(loaded, model);
    }

    #[test]
    fn later_plates_objects_are_moved_onto_the_bed() {
        // As Creality Print saves them: on a 260 mm bed, three plates in two
        // columns, 312 mm apart; the third starts the second row, below.
        let settings = r#"{"printable_area": ["0x0", "260x0", "260x260", "0x260"]}"#;
        let plate = |id: u32| {
            format!(
                r#"<plate><metadata key="plater_id" value="{id}"/><model_instance>
                <metadata key="object_id" value="{id}"/><metadata key="instance_id" value="0"/>
                </model_instance></plate>"#
            )
        };
        let model_settings = format!("<config>{}{}{}</config>", plate(1), plate(2), plate(3));
        let root = format!(
            r#"{MODEL_HEADER}<resources><object id="1" type="model">{TETRAHEDRON_MESH}</object>
            <object id="2" type="model">{TETRAHEDRON_MESH}</object>
            <object id="3" type="model">{TETRAHEDRON_MESH}</object></resources>
            <build><item objectid="1" transform="1 0 0 0 1 0 0 0 1 130 130 0"/>
            <item objectid="2" transform="1 0 0 0 1 0 0 0 1 442 130 0"/>
            <item objectid="3" transform="1 0 0 0 1 0 0 0 1 130 -182 0"/></build></model>"#
        );
        let file = archive(&[
            ("3D/3dmodel.model", &root),
            (MODEL_SETTINGS_PATH, &model_settings),
            (PROJECT_SETTINGS_PATH, settings),
        ]);

        let model = parse_3mf(file).expect("valid 3MF");

        for object in &model.objects {
            assert_eq!(
                object.parts[0].mesh.vertices()[0],
                Vec3::new(130.0, 130.0, 0.0)
            );
        }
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
        assert!((model.objects[0].parts[0].mesh.volume() - 1.0 / 6.0).abs() < 1e-6);
    }

    #[test]
    fn units_scale_to_millimetres() {
        let xml = format!(
            r#"<model unit="centimeter"><resources><object id="1">{TETRAHEDRON_MESH}</object>
            </resources><build><item objectid="1"/></build></model>"#
        );

        let model = parse_3mf(archive(&[("3D/3dmodel.model", &xml)])).expect("valid");

        let size = model.objects[0].parts[0]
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
        let bounds = object.parts[0].mesh.bounding_box().expect("non-empty");
        assert_eq!(object.name, "assembly");
        assert_eq!(bounds.min, Vec3::new(10.0, 100.0, 0.0));
        assert_eq!(bounds.size(), Vec3::splat(2.0));
        assert!((object.parts[0].mesh.volume() - 8.0 / 6.0).abs() < 1e-5);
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

        let mesh = &model.objects[0].parts[0].mesh;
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

        assert_eq!(
            model.objects[0].parts[0].mesh.vertex_count(),
            count as usize
        );
    }

    #[test]
    fn namespace_prefixes_are_accepted() {
        let xml = strip_model(5, "m:", false);

        let model = parse_3mf(archive(&[("3D/3dmodel.model", &xml)])).expect("valid");

        assert_eq!(model.objects[0].parts[0].mesh.triangle_count(), 3);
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

    /// A project saved by Creality Print 7.3 (source path anonymised): one
    /// object on one plate, with 675 printer, process and filament settings.
    const CREALITY_PROJECT: &[u8] = include_bytes!("../tests/data/door_hanger_creality.3mf");

    #[test]
    fn creality_project_loads_names_plates_and_settings() {
        let model = parse_3mf(Cursor::new(CREALITY_PROJECT)).expect("valid project");

        let object = &model.objects[0];
        assert_eq!(object.name, "Door Hanger.stl");
        assert_eq!(object.settings.first("extruder"), Some("1"));
        assert_eq!(object.parts.len(), 1);
        assert_eq!(object.parts[0].kind, PartKind::Normal);
        let mesh = &object.parts[0].mesh;
        assert!(mesh.edge_report().is_watertight());
        assert!((mesh.volume() - 5980.13).abs() < 0.1);
        // The build item lays the part flat in the middle of the 220 mm bed.
        let bounds = mesh.bounding_box().expect("not empty");
        assert!(
            (bounds.size() - Vec3::new(61.012, 50.0, 20.0))
                .abs()
                .max_element()
                < 1e-3
        );
        assert_eq!(model.plates.len(), 1);
        assert_eq!(model.plates[0].objects, [0]);
        assert_eq!(model.settings.len(), 675);
        assert_eq!(
            model.settings.first("printer_settings_id"),
            Some("Creality Ender-3 V3 KE 0.4 nozzle")
        );
        assert_eq!(
            model.settings.get("printable_area"),
            Some(&SettingValue::List(
                ["0x0", "220x0", "220x220", "0x220"]
                    .map(String::from)
                    .to_vec()
            ))
        );
    }

    #[test]
    fn creality_project_round_trips() {
        let model = parse_3mf(Cursor::new(CREALITY_PROJECT)).expect("valid project");
        let mut file = Cursor::new(Vec::new());

        write_3mf(&model, &mut file).expect("in-memory write");
        file.set_position(0);

        assert_eq!(parse_3mf(file).expect("valid 3MF"), model);
    }
}
