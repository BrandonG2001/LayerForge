//! The settings panel: the project's print settings from the catalogue,
//! by section and group, in a simple or advanced view, with search.
//!
//! Values are edited as the text project files keep. A setting the project
//! does not set shows its default; changing it sets it, and Reset unsets it
//! again. A list (one value per filament or extruder) whose values are all
//! the same is edited as one value.

use eframe::egui::{
    self, CollapsingHeader, DragValue, Grid, Id, RichText, ScrollArea, TextEdit, Ui,
};
use layerforge_core::catalogue::{
    CATALOGUE, SettingDef, SettingDefault, SettingGroup, SettingKind, SettingMode, SettingSection,
};
use layerforge_core::{SettingValue, Settings};

use crate::document::Document;

/// How many steps a drag takes to cross a number's whole range.
const DRAG_STEPS: f64 = 2000.0;

/// What the panel shows: the view, the section and the search.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SettingsPanel {
    mode: SettingMode,
    section: SettingSection,
    search: String,
}

impl Default for SettingsPanel {
    /// The simple view of the process settings, with no search.
    fn default() -> Self {
        Self {
            mode: SettingMode::Simple,
            section: SettingSection::Process,
            search: String::new(),
        }
    }
}

/// A change made in one row.
#[derive(Debug, Clone, PartialEq)]
enum RowEdit {
    /// Set the setting to this value.
    Set(SettingValue),
    /// Unset it, so its default applies.
    Reset,
}

impl SettingsPanel {
    /// Draw the panel and apply what is changed in it.
    ///
    /// # Arguments
    ///
    /// * `ui` - Where to draw.
    /// * `document` - The open model, whose settings are shown; `None`
    ///   shows a note instead.
    ///
    /// # Returns
    ///
    /// Whether a setting changed.
    pub fn show(&mut self, ui: &mut Ui, document: Option<&mut Document>) -> bool {
        ui.heading("Settings");
        let Some(document) = document else {
            ui.label("Open a model to see its settings.");
            return false;
        };
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.mode, SettingMode::Simple, "Simple");
            ui.selectable_value(&mut self.mode, SettingMode::Advanced, "Advanced");
        });
        ui.add(TextEdit::singleline(&mut self.search).hint_text("Search all settings"));
        let searching = !self.search.trim().is_empty();
        if !searching {
            ui.horizontal(|ui| {
                for section in SettingSection::ALL {
                    ui.selectable_value(&mut self.section, section, section.label());
                }
            });
        }
        ui.separator();
        let mut edits = Vec::new();
        ScrollArea::vertical().show(ui, |ui| {
            let mut shown = false;
            for group in SettingGroup::ALL {
                let defs: Vec<&SettingDef> = CATALOGUE
                    .iter()
                    .filter(|def| def.group == group && self.shows(def))
                    .collect();
                if defs.is_empty() {
                    continue;
                }
                shown = true;
                let heading = if searching {
                    format!("{}: {}", group.section().label(), group.label())
                } else {
                    group.label().to_owned()
                };
                CollapsingHeader::new(heading)
                    .id_salt(group.label())
                    .default_open(true)
                    .show(ui, |ui| {
                        Grid::new(group.label()).num_columns(2).show(ui, |ui| {
                            for def in defs {
                                if let Some(edit) = setting_row(ui, def, document.settings()) {
                                    edits.push((def.key, edit));
                                }
                                ui.end_row();
                            }
                        });
                    });
            }
            if !shown {
                ui.weak("No settings match.");
            }
        });
        let changed = !edits.is_empty();
        for (key, edit) in edits {
            document.set_setting(
                key,
                match edit {
                    RowEdit::Set(value) => Some(value),
                    RowEdit::Reset => None,
                },
            );
        }
        changed
    }

    /// Whether a setting is listed: a search finds it in any section and
    /// view; otherwise it must be in the section and the view.
    fn shows(&self, def: &SettingDef) -> bool {
        if self.search.trim().is_empty() {
            def.group.section() == self.section
                && (self.mode == SettingMode::Advanced || def.mode == SettingMode::Simple)
        } else {
            def.matches(&self.search)
        }
    }
}

/// One setting's label and editor.
fn setting_row(ui: &mut Ui, def: &SettingDef, settings: &Settings) -> Option<RowEdit> {
    let current = settings.get(def.key);
    let default = def.default_value();
    let changed = current.is_some() && current != default.as_ref();
    let text = if changed {
        RichText::new(def.label).strong()
    } else {
        RichText::new(def.label)
    };
    let label = ui
        .label(text)
        .on_hover_text(format!("{}\n\nSetting: {}", def.help, def.key));
    ui.horizontal(|ui| {
        let edit = match (current.or(default.as_ref()), def.default) {
            (Some(value), _) => edit_value(ui, def, value, label.id).map(RowEdit::Set),
            (None, SettingDefault::Auto { follows, seed }) => {
                ui.weak(format!("Auto: {follows}"));
                ui.small_button("Set")
                    .on_hover_text("Give it a value of its own.")
                    .clicked()
                    .then(|| RowEdit::Set(SettingValue::Single(seed.to_owned())))
            }
            (None, SettingDefault::Value(_)) => None,
        };
        let reset = changed
            && ui
                .small_button("Reset")
                .on_hover_text("Back to the default.")
                .clicked();
        if reset { Some(RowEdit::Reset) } else { edit }
    })
    .inner
}

/// An editor for a value: one for a single value or a list of equal
/// values, else one per entry.
fn edit_value(
    ui: &mut Ui,
    def: &SettingDef,
    value: &SettingValue,
    label: Id,
) -> Option<SettingValue> {
    match value {
        SettingValue::List(points) if def.kind == SettingKind::Points => {
            let joined = points.join(", ");
            edit_text(ui, def, &joined, (def.key, 0_usize), label).map(|text| {
                SettingValue::List(
                    text.split(',')
                        .map(|point| point.trim().to_owned())
                        .collect(),
                )
            })
        }
        SettingValue::Single(text) => {
            edit_text(ui, def, text, (def.key, 0), label).map(SettingValue::Single)
        }
        SettingValue::List(values) => match values.first() {
            Some(first) if values.iter().all(|value| value == first) => {
                edit_text(ui, def, first, (def.key, 0), label)
                    .map(|text| SettingValue::List(vec![text; values.len()]))
            }
            _ => {
                let mut edited = None;
                for (index, entry) in values.iter().enumerate() {
                    if let Some(text) = edit_text(ui, def, entry, (def.key, index), label) {
                        let mut list = values.clone();
                        list[index] = text;
                        edited = Some(SettingValue::List(list));
                    }
                }
                edited
            }
        },
    }
}

/// An editor for one value as text, by the setting's kind; a value the
/// kind cannot read (a width in percent, say) is edited as plain text.
///
/// # Returns
///
/// The new text, when it changed.
fn edit_text(
    ui: &mut Ui,
    def: &SettingDef,
    text: &str,
    id: (&str, usize),
    label: Id,
) -> Option<String> {
    let trimmed = text.trim();
    match def.kind {
        SettingKind::Number {
            unit,
            min,
            max,
            integer,
        } => match trimmed.parse::<f64>() {
            Ok(mut number) => {
                let suffix = if unit.is_empty() {
                    String::new()
                } else {
                    format!(" {unit}")
                };
                let drag = DragValue::new(&mut number)
                    .range(min..=max)
                    .speed(if integer {
                        0.05
                    } else {
                        (max - min) / DRAG_STEPS
                    })
                    .max_decimals(if integer { 0 } else { 3 })
                    .suffix(suffix);
                ui.add(drag)
                    .labelled_by(label)
                    .changed()
                    .then(|| format_number(number, integer))
            }
            Err(_) => plain_text(ui, text, label),
        },
        SettingKind::Percent { min, max } => {
            match trimmed.trim_end_matches('%').trim().parse::<f64>() {
                Ok(mut number) => {
                    let drag = DragValue::new(&mut number)
                        .range(min..=max)
                        .speed(0.2)
                        .max_decimals(1)
                        .suffix("%");
                    ui.add(drag)
                        .labelled_by(label)
                        .changed()
                        .then(|| format!("{}%", format_number(number, false)))
                }
                Err(_) => plain_text(ui, text, label),
            }
        }
        SettingKind::Toggle => {
            let mut on = !matches!(trimmed, "" | "0" | "false");
            ui.checkbox(&mut on, "")
                .labelled_by(label)
                .changed()
                .then(|| if on { "1" } else { "0" }.to_owned())
        }
        SettingKind::Choice(options) => {
            let shown = options
                .iter()
                .find(|(value, _)| *value == trimmed)
                .map_or(trimmed, |(_, name)| name);
            let mut chosen = trimmed.to_owned();
            egui::ComboBox::from_id_salt(id)
                .selected_text(shown)
                .show_ui(ui, |ui| {
                    for (value, name) in options {
                        ui.selectable_value(&mut chosen, (*value).to_owned(), *name);
                    }
                })
                .response
                .labelled_by(label);
            (chosen != trimmed).then_some(chosen)
        }
        SettingKind::Text => {
            let mut edited = text.to_owned();
            ui.add(
                TextEdit::multiline(&mut edited)
                    .code_editor()
                    .desired_rows(3)
                    .desired_width(ui.available_width()),
            )
            .labelled_by(label)
            .changed()
            .then_some(edited)
        }
        SettingKind::Points => plain_text(ui, text, label),
    }
}

/// A one-line text editor.
fn plain_text(ui: &mut Ui, text: &str, label: Id) -> Option<String> {
    let mut edited = text.to_owned();
    ui.add(TextEdit::singleline(&mut edited).desired_width(ui.available_width()))
        .labelled_by(label)
        .changed()
        .then_some(edited)
}

/// A number as project files write it: whole, or with up to four decimals
/// and no trailing zeros.
///
/// # Arguments
///
/// * `number` - The value.
/// * `integer` - Whether to round it to a whole number.
///
/// # Returns
///
/// The text, such as `0.25` or `3`.
#[must_use]
pub fn format_number(number: f64, integer: bool) -> String {
    let text = if integer {
        format!("{number:.0}")
    } else {
        let fixed = format!("{number:.4}");
        fixed.trim_end_matches('0').trim_end_matches('.').to_owned()
    };
    // Rounding a tiny negative number leaves "-0".
    if text == "-0" { "0".to_owned() } else { text }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_are_written_without_trailing_zeros() {
        assert_eq!(format_number(0.25, false), "0.25");
        assert_eq!(format_number(0.300_000_000_000_000_04, false), "0.3");
        assert_eq!(format_number(2.0, false), "2");
        assert_eq!(format_number(2.6, true), "3");
        assert_eq!(format_number(-0.000_01, false), "0");
    }

    #[test]
    fn the_simple_view_shows_fewer_settings_and_search_spans_sections() {
        let mut panel = SettingsPanel::default();
        let layer = layerforge_core::catalogue::find("layer_height").expect("catalogued");
        let resolution = layerforge_core::catalogue::find("resolution").expect("catalogued");
        let retraction = layerforge_core::catalogue::find("retraction_length").expect("catalogued");

        assert!(panel.shows(layer));
        assert!(!panel.shows(resolution));
        assert!(!panel.shows(retraction));
        panel.mode = SettingMode::Advanced;
        assert!(panel.shows(resolution));
        panel.search = "retraction length".into();
        assert!(panel.shows(retraction));
        assert!(!panel.shows(layer));
    }
}
