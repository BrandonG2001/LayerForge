//! Slicer project metadata stored beside the geometry in a 3MF package.
//!
//! Creality Print (and Bambu Studio, whose layout it shares) saves:
//!
//! * `Metadata/model_settings.config`: XML naming each object and part,
//!   giving each part a type (normal, modifier, negative volume, support
//!   blocker or enforcer), per-object and per-part setting overrides, and the
//!   objects on each plate.
//! * `Metadata/project_settings.config`: JSON of every print setting, each a
//!   string or a list of strings (one per extruder or filament).
//!
//! The layout was worked out from project files saved by Creality Print.

use std::collections::HashMap;
use std::fmt::Write as _;

use layerforge_core::{Model, PartKind, SettingValue, Settings};
use quick_xml::Reader;
use quick_xml::escape::escape;
use quick_xml::events::Event;
use serde_json::Value;

use crate::IoError;
use crate::threemf::{raw_attributes, text_attributes};

/// Package path of the object and plate metadata.
pub(crate) const MODEL_SETTINGS_PATH: &str = "Metadata/model_settings.config";
/// Package path of the project's print settings.
pub(crate) const PROJECT_SETTINGS_PATH: &str = "Metadata/project_settings.config";

/// Object and part metadata keys that describe where geometry came from or
/// how it was placed, not how to print it. They are dropped on load: the
/// placement is already applied, and source paths can reveal user folders.
const PROVENANCE_KEYS: [&str; 7] = [
    "matrix",
    "source_file",
    "source_object_id",
    "source_volume_id",
    "source_offset_x",
    "source_offset_y",
    "source_offset_z",
];

/// Metadata for one part, keyed in [`ObjectMetadata::parts`] by the id of
/// the object its component refers to.
#[derive(Debug, Default, PartialEq)]
pub(crate) struct PartMetadata {
    pub(crate) name: Option<String>,
    pub(crate) kind: PartKind,
    pub(crate) settings: Settings,
}

/// Metadata for one object, keyed by its id in the root model part.
#[derive(Debug, Default, PartialEq)]
pub(crate) struct ObjectMetadata {
    pub(crate) name: Option<String>,
    pub(crate) settings: Settings,
    pub(crate) parts: HashMap<u32, PartMetadata>,
}

/// One plate: its name, lock state, and the (object id, instance) pairs on
/// it. An instance counts the build items that place the same object.
#[derive(Debug, Default, PartialEq)]
pub(crate) struct PlateMetadata {
    pub(crate) name: String,
    pub(crate) locked: bool,
    pub(crate) instances: Vec<(u32, u32)>,
}

/// Everything read from `model_settings.config`.
#[derive(Debug, Default, PartialEq)]
pub(crate) struct ModelSettings {
    pub(crate) objects: HashMap<u32, ObjectMetadata>,
    pub(crate) plates: Vec<PlateMetadata>,
}

/// The `subtype` attribute value for each part kind.
fn kind_name(kind: PartKind) -> &'static str {
    match kind {
        PartKind::Normal => "normal_part",
        PartKind::NegativeVolume => "negative_part",
        PartKind::Modifier => "modifier_part",
        PartKind::SupportBlocker => "support_blocker",
        PartKind::SupportEnforcer => "support_enforcer",
    }
}

/// The part kind for a `subtype` value; unknown values print as normal parts.
fn parse_kind(name: &str) -> PartKind {
    match name {
        "negative_part" => PartKind::NegativeVolume,
        "modifier_part" => PartKind::Modifier,
        "support_blocker" => PartKind::SupportBlocker,
        "support_enforcer" => PartKind::SupportEnforcer,
        _ => PartKind::Normal,
    }
}

/// Which element a `<metadata>` entry belongs to.
enum Scope {
    Object(u32),
    Part(u32, u32),
    Plate,
    Instance,
    Other,
}

/// Parse `model_settings.config`.
///
/// # Errors
///
/// Returns [`IoError::Xml`] for malformed XML and
/// [`IoError::ThreeMfAttribute`] for a missing or non-numeric id.
pub(crate) fn parse_model_settings(bytes: &[u8]) -> Result<ModelSettings, IoError> {
    let mut settings = ModelSettings::default();
    let mut reader = Reader::from_reader(bytes);
    let mut scope = Scope::Other;
    let mut object_id = 0;
    // Each `<model_instance>` collects its object id and instance number.
    let mut instance = (None, 0);
    loop {
        let (element, is_empty) = match reader.read_event()? {
            Event::Start(element) => (element, false),
            Event::Empty(element) => (element, true),
            Event::End(element) => {
                match element.local_name().as_ref() {
                    "part" => scope = Scope::Object(object_id),
                    "model_instance" => {
                        if let (Some(id), number) = instance {
                            if let Some(plate) = settings.plates.last_mut() {
                                plate.instances.push((id, number));
                            }
                        }
                        instance = (None, 0);
                        scope = Scope::Plate;
                    }
                    "object" | "plate" => scope = Scope::Other,
                    _ => {}
                }
                continue;
            }
            Event::Eof => return Ok(settings),
            _ => continue,
        };
        match element.local_name().as_ref() {
            "object" => {
                let [id] = raw_attributes(&element, ["id"])?;
                object_id = required_id(id.as_deref(), "object")?;
                settings.objects.entry(object_id).or_default();
                scope = Scope::Object(object_id);
            }
            "part" => {
                let [id, subtype] = raw_attributes(&element, ["id", "subtype"])?;
                let part_id = required_id(id.as_deref(), "part")?;
                let part = settings
                    .objects
                    .entry(object_id)
                    .or_default()
                    .parts
                    .entry(part_id)
                    .or_default();
                part.kind = parse_kind(subtype.as_deref().unwrap_or_default().trim());
                if !is_empty {
                    scope = Scope::Part(object_id, part_id);
                }
            }
            "plate" => {
                settings.plates.push(PlateMetadata::default());
                scope = Scope::Plate;
            }
            "model_instance" => scope = Scope::Instance,
            "metadata" => {
                let [key, value] = text_attributes(&element, ["key", "value"])?;
                let (Some(key), Some(value)) = (key, value) else {
                    continue;
                };
                apply_metadata(&mut settings, &scope, &mut instance, &key, &value);
            }
            _ => {}
        }
    }
}

/// Store one `<metadata key value>` entry in the element it belongs to.
fn apply_metadata(
    settings: &mut ModelSettings,
    scope: &Scope,
    instance: &mut (Option<u32>, u32),
    key: &str,
    value: &str,
) {
    match scope {
        Scope::Object(id) => {
            let object = settings.objects.entry(*id).or_default();
            store(&mut object.name, &mut object.settings, key, value);
        }
        Scope::Part(object_id, part_id) => {
            let part = settings
                .objects
                .entry(*object_id)
                .or_default()
                .parts
                .entry(*part_id)
                .or_default();
            store(&mut part.name, &mut part.settings, key, value);
        }
        Scope::Plate => {
            if let Some(plate) = settings.plates.last_mut() {
                match key {
                    "plater_name" => value.clone_into(&mut plate.name),
                    "locked" => plate.locked = value.trim() == "true",
                    _ => {}
                }
            }
        }
        Scope::Instance => match key {
            "object_id" => instance.0 = value.trim().parse().ok(),
            "instance_id" => instance.1 = value.trim().parse().unwrap_or(0),
            _ => {}
        },
        Scope::Other => {}
    }
}

/// Keep `name`, drop provenance keys, and keep everything else as a setting.
fn store(name: &mut Option<String>, settings: &mut Settings, key: &str, value: &str) {
    if key == "name" {
        *name = Some(value.to_owned());
    } else if !PROVENANCE_KEYS.contains(&key) {
        settings.insert(key, SettingValue::Single(value.to_owned()));
    }
}

fn required_id(value: Option<&str>, element: &'static str) -> Result<u32, IoError> {
    value
        .and_then(|text| text.trim().parse().ok())
        .ok_or(IoError::ThreeMfAttribute {
            element,
            attribute: "id",
        })
}

/// Parse `project_settings.config`.
///
/// # Errors
///
/// Returns [`IoError::ProjectSettingsJson`] for invalid JSON or a document
/// that is not an object, and [`IoError::ProjectSettingValue`] for a value
/// that is neither a string nor a list of strings.
pub(crate) fn parse_project_settings(bytes: &[u8]) -> Result<Settings, IoError> {
    // Deserialising straight into a map rejects a top level that is not an
    // object.
    let values: serde_json::Map<String, Value> = serde_json::from_slice(bytes)?;
    let mut settings = Settings::default();
    for (key, value) in values {
        let value = match value {
            Value::String(text) => SettingValue::Single(text),
            Value::Array(items) => SettingValue::List(
                items
                    .into_iter()
                    .map(|item| match item {
                        Value::String(text) => Ok(text),
                        _ => Err(()),
                    })
                    .collect::<Result<_, ()>>()
                    .map_err(|()| IoError::ProjectSettingValue { key: key.clone() })?,
            ),
            _ => return Err(IoError::ProjectSettingValue { key }),
        };
        settings.insert(key, value);
    }
    Ok(settings)
}

/// Format settings as `project_settings.config` JSON, keys in order.
pub(crate) fn project_settings_json(settings: &Settings) -> Result<String, IoError> {
    let map: serde_json::Map<String, Value> = settings
        .iter()
        .map(|(key, value)| {
            let json = match value {
                SettingValue::Single(text) => Value::String(text.clone()),
                SettingValue::List(items) => {
                    Value::Array(items.iter().cloned().map(Value::String).collect())
                }
            };
            (key.to_owned(), json)
        })
        .collect();
    Ok(serde_json::to_string_pretty(&map)?)
}

/// Format `model_settings.config` for a model written with object `i` as
/// root object id `i + 1` and its part `j` as part id `j + 1`.
pub(crate) fn model_settings_xml(model: &Model) -> String {
    let mut xml = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<config>\n");
    for (object_index, object) in model.objects.iter().enumerate() {
        let _ = writeln!(xml, "  <object id=\"{}\">", object_index + 1);
        write_metadata(&mut xml, 4, &object.name, &object.settings);
        for (part_index, part) in object.parts.iter().enumerate() {
            let _ = writeln!(
                xml,
                "    <part id=\"{}\" subtype=\"{}\">",
                part_index + 1,
                kind_name(part.kind)
            );
            write_metadata(&mut xml, 6, &part.name, &part.settings);
            xml.push_str("    </part>\n");
        }
        xml.push_str("  </object>\n");
    }
    for (plate_index, plate) in model.plates.iter().enumerate() {
        xml.push_str("  <plate>\n");
        let _ = writeln!(
            xml,
            "    <metadata key=\"plater_id\" value=\"{}\"/>",
            plate_index + 1
        );
        let _ = writeln!(
            xml,
            "    <metadata key=\"plater_name\" value=\"{}\"/>",
            escape(plate.name.as_str())
        );
        let _ = writeln!(
            xml,
            "    <metadata key=\"locked\" value=\"{}\"/>",
            plate.locked
        );
        for object_index in &plate.objects {
            let _ = writeln!(
                xml,
                "    <model_instance>\n      \
                 <metadata key=\"object_id\" value=\"{}\"/>\n      \
                 <metadata key=\"instance_id\" value=\"0\"/>\n    \
                 </model_instance>",
                object_index + 1
            );
        }
        xml.push_str("  </plate>\n");
    }
    xml.push_str("</config>\n");
    xml
}

/// Write a name entry and one entry per single-valued setting.
fn write_metadata(xml: &mut String, indent: usize, name: &str, settings: &Settings) {
    let pad = " ".repeat(indent);
    let _ = writeln!(
        xml,
        "{pad}<metadata key=\"name\" value=\"{}\"/>",
        escape(name)
    );
    for (key, value) in settings.iter() {
        // Object and part overrides are always single values.
        if let SettingValue::Single(value) = value {
            let _ = writeln!(
                xml,
                "{pad}<metadata key=\"{}\" value=\"{}\"/>",
                escape(key),
                escape(value.as_str())
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use layerforge_core::{ModelObject, ObjectPart, Plate, TriangleMesh};

    use super::*;

    const MODEL_SETTINGS: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<config>
  <object id="2">
    <metadata key="name" value="Door &amp; Hanger.stl"/>
    <metadata key="extruder" value="1"/>
    <part id="1" subtype="normal_part">
      <metadata key="name" value="Body"/>
      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>
      <metadata key="source_file" value="C:\Users\someone\part.stl"/>
      <metadata key="wall_loops" value="4"/>
      <mesh_stat edges_fixed="0"/>
    </part>
    <part id="5" subtype="modifier_part"/>
  </object>
  <plate>
    <metadata key="plater_id" value="1"/>
    <metadata key="plater_name" value="First"/>
    <metadata key="locked" value="true"/>
    <model_instance>
      <metadata key="object_id" value="2"/>
      <metadata key="instance_id" value="1"/>
    </model_instance>
  </plate>
  <assemble><assemble_item object_id="2" instance_id="0"/></assemble>
</config>"#;

    #[test]
    fn model_settings_read_names_kinds_overrides_and_plates() {
        let settings = parse_model_settings(MODEL_SETTINGS.as_bytes()).expect("valid");

        let object = &settings.objects[&2];
        assert_eq!(object.name.as_deref(), Some("Door & Hanger.stl"));
        assert_eq!(object.settings.first("extruder"), Some("1"));
        let body = &object.parts[&1];
        assert_eq!(body.name.as_deref(), Some("Body"));
        assert_eq!(body.kind, PartKind::Normal);
        assert_eq!(body.settings.first("wall_loops"), Some("4"));
        // Placement and source-file entries are dropped.
        assert_eq!(body.settings.len(), 1);
        assert_eq!(object.parts[&5].kind, PartKind::Modifier);
        assert_eq!(
            settings.plates,
            [PlateMetadata {
                name: "First".into(),
                locked: true,
                instances: vec![(2, 1)],
            }]
        );
    }

    #[test]
    fn part_ids_must_be_numbers() {
        let xml = r#"<config><object id="1"><part id="x"/></object></config>"#;

        let result = parse_model_settings(xml.as_bytes());

        assert!(matches!(
            result,
            Err(IoError::ThreeMfAttribute {
                element: "part",
                attribute: "id"
            })
        ));
    }

    #[test]
    fn every_part_kind_round_trips_through_its_name() {
        for kind in [
            PartKind::Normal,
            PartKind::NegativeVolume,
            PartKind::Modifier,
            PartKind::SupportBlocker,
            PartKind::SupportEnforcer,
        ] {
            assert_eq!(parse_kind(kind_name(kind)), kind);
        }
        assert_eq!(parse_kind("something_new"), PartKind::Normal);
    }

    #[test]
    fn project_settings_round_trip() {
        let json = br#"{"layer_height": "0.2", "nozzle_diameter": ["0.4", "0.6"]}"#;

        let settings = parse_project_settings(json).expect("valid");
        let written = project_settings_json(&settings).expect("serialisable");

        assert_eq!(settings.first("layer_height"), Some("0.2"));
        assert_eq!(
            settings.get("nozzle_diameter"),
            Some(&SettingValue::List(vec!["0.4".into(), "0.6".into()]))
        );
        assert_eq!(
            parse_project_settings(written.as_bytes()).ok(),
            Some(settings)
        );
    }

    #[test]
    fn project_settings_reject_other_value_types() {
        for json in [r#"{"a": 1}"#, r#"{"a": ["x", 2]}"#] {
            let result = parse_project_settings(json.as_bytes());

            assert!(
                matches!(&result, Err(IoError::ProjectSettingValue { key }) if key == "a"),
                "{json}"
            );
        }
        assert!(matches!(
            parse_project_settings(b"[1, 2]"),
            Err(IoError::ProjectSettingsJson(_))
        ));
    }

    #[test]
    fn written_model_settings_read_back() {
        let mut object = ModelObject::from_mesh("A <1>", TriangleMesh::default());
        object
            .settings
            .insert("extruder", SettingValue::Single("2".into()));
        object.parts.push(ObjectPart {
            name: "mod".into(),
            kind: PartKind::SupportBlocker,
            ..ObjectPart::default()
        });
        let model = Model {
            objects: vec![object],
            plates: vec![Plate {
                name: "P & Q".into(),
                locked: false,
                objects: vec![0],
            }],
            settings: Settings::default(),
        };

        let read = parse_model_settings(model_settings_xml(&model).as_bytes()).expect("valid");

        let object = &read.objects[&1];
        assert_eq!(object.name.as_deref(), Some("A <1>"));
        assert_eq!(object.settings.first("extruder"), Some("2"));
        assert_eq!(object.parts[&2].kind, PartKind::SupportBlocker);
        assert_eq!(read.plates[0].name, "P & Q");
        assert_eq!(read.plates[0].instances, [(1, 0)]);
    }
}
