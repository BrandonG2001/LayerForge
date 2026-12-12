//! The print settings LayerForge understands, described for people: a
//! label, a group, the kind of value, whether it shows in the simple view,
//! and the value used when a project does not set it.
//!
//! The defaults here are the slicer's own: filling a project's missing
//! settings with them ([`with_defaults`]) slices exactly as leaving them
//! out does, so a settings panel can show what will really be used.

use crate::{SettingValue, Settings};

/// The part of the settings a group belongs to, as Creality Print splits
/// them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SettingSection {
    /// The machine: bed, nozzle, firmware, retraction and custom G-code.
    Printer,
    /// The material: temperatures, flow and cooling.
    Filament,
    /// How to print: layers, walls, infill, speeds, support and adhesion.
    Process,
}

impl SettingSection {
    /// Every section, in the order a panel shows them.
    pub const ALL: [Self; 3] = [Self::Printer, Self::Filament, Self::Process];

    /// The section's name for people.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Printer => "Printer",
            Self::Filament => "Filament",
            Self::Process => "Process",
        }
    }
}

/// A heading settings are listed under.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SettingGroup {
    /// Bed, nozzle and firmware.
    Machine,
    /// Retraction, wiping and lifting.
    Retraction,
    /// Start, end and layer change G-code.
    CustomGcode,
    /// The filament's size, weight, flow and temperatures.
    Material,
    /// The part-cooling fan and slowing down for small layers.
    Cooling,
    /// Layer heights, line widths, seams and ironing.
    Quality,
    /// Walls, top and bottom shells and infill.
    Strength,
    /// Print and travel speeds.
    Speed,
    /// Supports under overhangs.
    Support,
    /// Skirt, brim and raft.
    Adhesion,
    /// Prime tower and flushing for filament changes.
    MultiMaterial,
    /// Fuzzy skin, arcs and travel.
    Others,
}

impl SettingGroup {
    /// Every group, in the order a panel shows them.
    pub const ALL: [Self; 12] = [
        Self::Machine,
        Self::Retraction,
        Self::CustomGcode,
        Self::Material,
        Self::Cooling,
        Self::Quality,
        Self::Strength,
        Self::Speed,
        Self::Support,
        Self::Adhesion,
        Self::MultiMaterial,
        Self::Others,
    ];

    /// The group's heading.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Machine => "Machine",
            Self::Retraction => "Retraction",
            Self::CustomGcode => "Custom G-code",
            Self::Material => "Material",
            Self::Cooling => "Cooling",
            Self::Quality => "Quality",
            Self::Strength => "Strength",
            Self::Speed => "Speed",
            Self::Support => "Support",
            Self::Adhesion => "Adhesion",
            Self::MultiMaterial => "Multi-material",
            Self::Others => "Others",
        }
    }

    /// The section the group is in.
    #[must_use]
    pub fn section(self) -> SettingSection {
        match self {
            Self::Machine | Self::Retraction | Self::CustomGcode => SettingSection::Printer,
            Self::Material | Self::Cooling => SettingSection::Filament,
            Self::Quality
            | Self::Strength
            | Self::Speed
            | Self::Support
            | Self::Adhesion
            | Self::MultiMaterial
            | Self::Others => SettingSection::Process,
        }
    }
}

/// Which view a setting shows in.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub enum SettingMode {
    /// The settings most prints need; shown in both views.
    #[default]
    Simple,
    /// Everything else; shown only in the advanced view.
    Advanced,
}

/// What kind of value a setting holds, and so how to edit it. Values are
/// kept as text, as project files store them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SettingKind {
    /// A number: `integer` for counts, else a decimal.
    Number {
        /// The unit shown after it, or empty.
        unit: &'static str,
        /// The smallest sensible value.
        min: f64,
        /// The largest sensible value.
        max: f64,
        /// Whether only whole numbers make sense.
        integer: bool,
    },
    /// A percentage, saved with a `%` sign, such as `15%`.
    Percent {
        /// The smallest sensible value.
        min: f64,
        /// The largest sensible value.
        max: f64,
    },
    /// On (`1`) or off (`0`).
    Toggle,
    /// One of a few named options: (saved value, label) pairs.
    Choice(&'static [(&'static str, &'static str)]),
    /// Free text over several lines, such as custom G-code.
    Text,
    /// Points `XxY` in mm, saved as a list, such as the bed's outline.
    Points,
}

/// The value used when a project does not set a setting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingDefault {
    /// This value.
    Value(&'static str),
    /// Taken from another setting.
    Auto {
        /// What it follows, for people, such as "the layer height".
        follows: &'static str,
        /// A value to start from when someone sets it.
        seed: &'static str,
    },
}

/// One setting, described for people.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SettingDef {
    /// The name project files use, such as `layer_height`.
    pub key: &'static str,
    /// The name people see.
    pub label: &'static str,
    /// What it does, in a sentence.
    pub help: &'static str,
    /// The heading it is listed under.
    pub group: SettingGroup,
    /// Which view it shows in.
    pub mode: SettingMode,
    /// What kind of value it holds.
    pub kind: SettingKind,
    /// The value used when a project does not set it.
    pub default: SettingDefault,
}

impl SettingDef {
    /// The default as a stored value; `None` for one taken from another
    /// setting.
    #[must_use]
    pub fn default_value(&self) -> Option<SettingValue> {
        let SettingDefault::Value(text) = self.default else {
            return None;
        };
        Some(match self.kind {
            SettingKind::Points => SettingValue::List(
                text.split(',')
                    .map(|point| point.trim().to_owned())
                    .collect(),
            ),
            _ => SettingValue::Single(text.to_owned()),
        })
    }

    /// Whether a search finds this setting: every word of `query` appears
    /// in its label, key or help, ignoring case.
    ///
    /// # Arguments
    ///
    /// * `query` - What was typed; blank finds everything.
    ///
    /// # Returns
    ///
    /// Whether it matches.
    #[must_use]
    pub fn matches(&self, query: &str) -> bool {
        query.split_whitespace().all(|word| {
            [self.label, self.key, self.help]
                .iter()
                .any(|text| contains_ignoring_case(text, word))
        })
    }
}

/// Whether `needle` appears in `haystack`, ignoring ASCII case, without
/// allocating lowercase copies (the panel searches on every keystroke).
fn contains_ignoring_case(haystack: &str, needle: &str) -> bool {
    // `windows(n)` walks every run of `n` bytes, like slicing `s[i:i + n]` in a
    // loop; it panics for `n == 0`, so an empty needle is answered first.
    needle.is_empty()
        || haystack
            .as_bytes()
            .windows(needle.len())
            .any(|window| window.eq_ignore_ascii_case(needle.as_bytes()))
}

/// The setting a key names.
///
/// # Arguments
///
/// * `key` - The name project files use.
///
/// # Returns
///
/// Its description, or `None` for a setting not in the catalogue.
#[must_use]
pub fn find(key: &str) -> Option<&'static SettingDef> {
    CATALOGUE.iter().find(|def| def.key == key)
}

/// The settings with every catalogued setting they leave out set to its
/// default. Slicing the result gives the same G-code as slicing the
/// settings as they are.
///
/// # Arguments
///
/// * `settings` - A project's settings.
///
/// # Returns
///
/// The settings with the defaults filled in.
///
/// # Examples
///
/// ```
/// use layerforge_core::Settings;
/// use layerforge_core::catalogue::with_defaults;
///
/// let filled = with_defaults(&Settings::default());
/// assert_eq!(filled.first("layer_height"), Some("0.2"));
/// // Settings that follow others stay out.
/// assert_eq!(filled.first("initial_layer_print_height"), None);
/// ```
#[must_use]
pub fn with_defaults(settings: &Settings) -> Settings {
    let mut filled = settings.clone();
    let missing = CATALOGUE
        .iter()
        .filter(|def| settings.get(def.key).is_none())
        .filter_map(|def| Some((def.key, def.default_value()?)));
    for (key, value) in missing {
        filled.insert(key, value);
    }
    filled
}

const MM: SettingKind = SettingKind::Number {
    unit: "mm",
    min: 0.0,
    max: 1000.0,
    integer: false,
};
const LAYER_MM: SettingKind = SettingKind::Number {
    unit: "mm",
    min: 0.01,
    max: 2.0,
    integer: false,
};
const WIDTH_MM: SettingKind = SettingKind::Number {
    unit: "mm",
    min: 0.0,
    max: 3.0,
    integer: false,
};
const COUNT: SettingKind = SettingKind::Number {
    unit: "",
    min: 0.0,
    max: 1000.0,
    integer: true,
};
const DEGREES: SettingKind = SettingKind::Number {
    unit: "deg",
    min: 0.0,
    max: 360.0,
    integer: false,
};
const SPEED: SettingKind = SettingKind::Number {
    unit: "mm/s",
    min: 0.0,
    max: 1000.0,
    integer: false,
};
const ACCELERATION: SettingKind = SettingKind::Number {
    unit: "mm/s\u{b2}",
    min: 0.0,
    max: 100_000.0,
    integer: false,
};
const CELSIUS: SettingKind = SettingKind::Number {
    unit: "\u{b0}C",
    min: 0.0,
    max: 500.0,
    integer: false,
};
const SECONDS: SettingKind = SettingKind::Number {
    unit: "s",
    min: 0.0,
    max: 1000.0,
    integer: false,
};
const FAN: SettingKind = SettingKind::Number {
    unit: "%",
    min: 0.0,
    max: 100.0,
    integer: false,
};
const RATIO: SettingKind = SettingKind::Number {
    unit: "",
    min: 0.0,
    max: 3.0,
    integer: false,
};
const PERCENT: SettingKind = SettingKind::Percent {
    min: 0.0,
    max: 100.0,
};
const FILL_PATTERNS: &[(&str, &str)] = &[
    ("rectilinear", "Rectilinear"),
    ("alignedrectilinear", "Aligned rectilinear"),
    ("grid", "Grid"),
    ("monotonic", "Monotonic"),
    ("zig-zag", "Zig-zag"),
    ("triangles", "Triangles"),
    ("tri-hexagon", "Tri-hexagon"),
    ("cubic", "Cubic"),
    ("adaptivecubic", "Adaptive cubic"),
    ("supportcubic", "Support cubic"),
    ("lightning", "Lightning"),
    ("gyroid", "Gyroid"),
    ("honeycomb", "Honeycomb"),
    ("3dhoneycomb", "3D honeycomb"),
    ("concentric", "Concentric"),
    ("crosshatch", "Cross hatch"),
    ("hilbertcurve", "Hilbert curve"),
    ("archimedeanchords", "Archimedean chords"),
    ("octagramspiral", "Octagram spiral"),
];
const SURFACE_PATTERNS: &[(&str, &str)] = &[
    ("monotonic", "Monotonic"),
    ("rectilinear", "Rectilinear"),
    ("alignedrectilinear", "Aligned rectilinear"),
    ("concentric", "Concentric"),
    ("hilbertcurve", "Hilbert curve"),
    ("archimedeanchords", "Archimedean chords"),
    ("octagramspiral", "Octagram spiral"),
];

/// Shorthand for a catalogue entry with a fixed default.
macro_rules! setting {
    ($key:literal, $label:literal, $group:ident, $mode:ident, $kind:expr, $default:literal,
     $help:literal) => {
        SettingDef {
            key: $key,
            label: $label,
            help: $help,
            group: SettingGroup::$group,
            mode: SettingMode::$mode,
            kind: $kind,
            default: SettingDefault::Value($default),
        }
    };
}

/// Every setting the catalogue describes, grouped as a panel lists them.
pub const CATALOGUE: &[SettingDef] = &[
    // Machine.
    setting!(
        "printable_area",
        "Bed shape",
        Machine,
        Advanced,
        SettingKind::Points,
        "0x0,220x0,220x220,0x220",
        "The bed's outline as XxY corners in mm."
    ),
    setting!(
        "nozzle_diameter",
        "Nozzle diameter",
        Machine,
        Simple,
        WIDTH_MM,
        "0.4",
        "The nozzle's bore; widths given in percent are of this."
    ),
    setting!(
        "gcode_flavor",
        "G-code flavour",
        Machine,
        Advanced,
        SettingKind::Choice(&[("marlin", "Marlin"), ("klipper", "Klipper")]),
        "marlin",
        "The firmware the G-code is written for."
    ),
    setting!(
        "enable_arc_fitting",
        "Arc fitting",
        Machine,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Replace runs of short moves along curves with G2/G3 arcs."
    ),
    setting!(
        "use_firmware_retraction",
        "Firmware retraction",
        Machine,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Retract with G10/G11 and let the firmware set the amounts."
    ),
    // Retraction.
    setting!(
        "retraction_length",
        "Retraction length",
        Retraction,
        Simple,
        WIDTH_MM,
        "0.8",
        "How much filament to pull back before a travel."
    ),
    setting!(
        "retraction_speed",
        "Retraction speed",
        Retraction,
        Advanced,
        SPEED,
        "30",
        "How fast to pull the filament back."
    ),
    setting!(
        "deretraction_speed",
        "Deretraction speed",
        Retraction,
        Advanced,
        SPEED,
        "0",
        "How fast to push it back again; 0 is the retraction speed."
    ),
    setting!(
        "retraction_minimum_travel",
        "Retract on travels over",
        Retraction,
        Advanced,
        MM,
        "2",
        "Shorter travels do not retract."
    ),
    setting!(
        "retract_when_changing_layer",
        "Retract on layer change",
        Retraction,
        Advanced,
        SettingKind::Toggle,
        "1",
        "Retract before moving up to the next layer."
    ),
    setting!(
        "z_hop",
        "Z hop",
        Retraction,
        Simple,
        WIDTH_MM,
        "0.2",
        "How far to lift the nozzle over the print while travelling."
    ),
    setting!(
        "z_hop_types",
        "Z hop type",
        Retraction,
        Advanced,
        SettingKind::Choice(&[
            ("Slope Lift", "Sloped"),
            ("Normal Lift", "Straight up"),
            ("Spiral Lift", "Spiral"),
        ]),
        "Slope Lift",
        "How the nozzle rises for a travel."
    ),
    setting!(
        "travel_slope",
        "Lift slope",
        Retraction,
        Advanced,
        DEGREES,
        "3",
        "The angle a sloped or spiral lift climbs at."
    ),
    setting!(
        "wipe",
        "Wipe",
        Retraction,
        Advanced,
        SettingKind::Toggle,
        "1",
        "Move along the last line while retracting, to leave no blob."
    ),
    setting!(
        "wipe_distance",
        "Wipe distance",
        Retraction,
        Advanced,
        WIDTH_MM,
        "1",
        "How far to wipe."
    ),
    setting!(
        "retract_before_wipe",
        "Retract before wipe",
        Retraction,
        Advanced,
        PERCENT,
        "70%",
        "How much of the retraction happens before wiping; the rest during it."
    ),
    // Custom G-code.
    setting!(
        "machine_start_gcode",
        "Start G-code",
        CustomGcode,
        Advanced,
        SettingKind::Text,
        "",
        "Sent before the print; [placeholders] are filled in."
    ),
    setting!(
        "machine_end_gcode",
        "End G-code",
        CustomGcode,
        Advanced,
        SettingKind::Text,
        "",
        "Sent after the print."
    ),
    setting!(
        "before_layer_change_gcode",
        "Before layer change",
        CustomGcode,
        Advanced,
        SettingKind::Text,
        "",
        "Sent before each move up to a new layer."
    ),
    setting!(
        "layer_change_gcode",
        "After layer change",
        CustomGcode,
        Advanced,
        SettingKind::Text,
        "",
        "Sent after each move up to a new layer."
    ),
    setting!(
        "change_filament_gcode",
        "Filament change",
        CustomGcode,
        Advanced,
        SettingKind::Text,
        "",
        "Sent to change from one filament to another."
    ),
    // Material.
    setting!(
        "nozzle_temperature",
        "Nozzle temperature",
        Material,
        Simple,
        CELSIUS,
        "220",
        "The nozzle's temperature after the first layer."
    ),
    SettingDef {
        key: "nozzle_temperature_initial_layer",
        label: "First layer nozzle temperature",
        help: "The nozzle's temperature for the first layer.",
        group: SettingGroup::Material,
        mode: SettingMode::Simple,
        kind: CELSIUS,
        default: SettingDefault::Auto {
            follows: "the nozzle temperature",
            seed: "220",
        },
    },
    setting!(
        "hot_plate_temp",
        "Bed temperature (smooth plate)",
        Material,
        Simple,
        CELSIUS,
        "50",
        "The bed's temperature with a smooth or high-temperature plate."
    ),
    setting!(
        "textured_plate_temp",
        "Bed temperature (textured plate)",
        Material,
        Simple,
        CELSIUS,
        "50",
        "The bed's temperature with a textured PEI plate."
    ),
    setting!(
        "filament_diameter",
        "Filament diameter",
        Material,
        Advanced,
        WIDTH_MM,
        "1.75",
        "The filament's thickness."
    ),
    setting!(
        "filament_flow_ratio",
        "Flow ratio",
        Material,
        Advanced,
        RATIO,
        "1",
        "Extrude this many times the calculated amount."
    ),
    setting!(
        "filament_density",
        "Density",
        Material,
        Advanced,
        SettingKind::Number {
            unit: "g/cm\u{b3}",
            min: 0.0,
            max: 10.0,
            integer: false
        },
        "1.24",
        "For the filament weight estimate."
    ),
    // Cooling.
    setting!(
        "fan_min_speed",
        "Fan speed",
        Cooling,
        Simple,
        FAN,
        "100",
        "The part fan's speed for layers that take long enough."
    ),
    setting!(
        "fan_max_speed",
        "Fan speed for quick layers",
        Cooling,
        Advanced,
        FAN,
        "100",
        "The part fan's speed for the quickest layers."
    ),
    setting!(
        "fan_cooling_layer_time",
        "Full fan below layer time",
        Cooling,
        Advanced,
        SECONDS,
        "100",
        "Layers quicker than this run the fan faster."
    ),
    setting!(
        "close_fan_the_first_x_layers",
        "No fan for the first layers",
        Cooling,
        Simple,
        COUNT,
        "1",
        "How many layers print with the fan off."
    ),
    setting!(
        "full_fan_speed_layer",
        "Full fan from layer",
        Cooling,
        Advanced,
        COUNT,
        "0",
        "Ramp the fan up to full by this layer; 0 does not ramp."
    ),
    setting!(
        "enable_overhang_bridge_fan",
        "Overhang and bridge fan",
        Cooling,
        Advanced,
        SettingKind::Toggle,
        "1",
        "Use the overhang fan speed on bridges and overhangs."
    ),
    setting!(
        "overhang_fan_speed",
        "Overhang fan speed",
        Cooling,
        Advanced,
        FAN,
        "100",
        "The part fan's speed on bridges and overhangs."
    ),
    setting!(
        "overhang_fan_threshold",
        "Overhang fan from",
        Cooling,
        Advanced,
        PERCENT,
        "25%",
        "Walls hanging out by more than this share of their width get the overhang fan."
    ),
    setting!(
        "slow_down_for_layer_cooling",
        "Slow down small layers",
        Cooling,
        Advanced,
        SettingKind::Toggle,
        "1",
        "Print quick layers slower so they can cool."
    ),
    setting!(
        "slow_down_layer_time",
        "Minimum layer time",
        Cooling,
        Simple,
        SECONDS,
        "5",
        "Slow layers down to take at least this long."
    ),
    setting!(
        "slow_down_min_speed",
        "Minimum print speed",
        Cooling,
        Advanced,
        SPEED,
        "10",
        "Never slow down below this."
    ),
    setting!(
        "dont_slow_down_outer_wall",
        "Keep outer wall speed",
        Cooling,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Do not slow the outer wall down for cooling."
    ),
    // Quality.
    setting!(
        "layer_height",
        "Layer height",
        Quality,
        Simple,
        LAYER_MM,
        "0.2",
        "How thick each layer is."
    ),
    SettingDef {
        key: "initial_layer_print_height",
        label: "First layer height",
        help: "How thick the first layer is.",
        group: SettingGroup::Quality,
        mode: SettingMode::Simple,
        kind: LAYER_MM,
        default: SettingDefault::Auto {
            follows: "the layer height",
            seed: "0.2",
        },
    },
    setting!(
        "min_layer_height",
        "Adaptive layers: thinnest",
        Quality,
        Advanced,
        LAYER_MM,
        "0.08",
        "The thinnest layer adaptive layer heights use."
    ),
    setting!(
        "max_layer_height",
        "Adaptive layers: thickest",
        Quality,
        Advanced,
        LAYER_MM,
        "0.32",
        "The thickest layer adaptive layer heights use."
    ),
    setting!(
        "line_width",
        "Line width",
        Quality,
        Advanced,
        WIDTH_MM,
        "0.42",
        "Width of every line with no width of its own."
    ),
    setting!(
        "initial_layer_line_width",
        "First layer line width",
        Quality,
        Advanced,
        WIDTH_MM,
        "0",
        "0 uses each line's own width."
    ),
    setting!(
        "outer_wall_line_width",
        "Outer wall line width",
        Quality,
        Advanced,
        WIDTH_MM,
        "0",
        "0 uses the line width."
    ),
    setting!(
        "inner_wall_line_width",
        "Inner wall line width",
        Quality,
        Advanced,
        WIDTH_MM,
        "0",
        "0 uses the line width."
    ),
    setting!(
        "sparse_infill_line_width",
        "Infill line width",
        Quality,
        Advanced,
        WIDTH_MM,
        "0",
        "0 uses the line width."
    ),
    setting!(
        "top_surface_line_width",
        "Top surface line width",
        Quality,
        Advanced,
        WIDTH_MM,
        "0",
        "0 uses the line width."
    ),
    setting!(
        "seam_position",
        "Seam position",
        Quality,
        Simple,
        SettingKind::Choice(&[
            ("aligned", "Aligned"),
            ("nearest", "Nearest"),
            ("back", "Back"),
            ("random", "Random"),
        ]),
        "aligned",
        "Where each outer wall loop starts and ends."
    ),
    setting!(
        "staggered_inner_seams",
        "Stagger inner seams",
        Quality,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Move inner walls' seams apart so they do not line up."
    ),
    setting!(
        "seam_slope_type",
        "Scarf seam",
        Quality,
        Advanced,
        SettingKind::Choice(&[
            ("none", "Off"),
            ("external", "Outer contours"),
            ("all", "Contours and holes"),
        ]),
        "none",
        "Slope the outer wall's start and end into each other to hide the seam."
    ),
    setting!(
        "wall_generator",
        "Wall generator",
        Quality,
        Advanced,
        SettingKind::Choice(&[
            ("arachne", "Arachne (variable width)"),
            ("classic", "Classic")
        ]),
        "arachne",
        "How walls are laid out."
    ),
    setting!(
        "resolution",
        "Resolution",
        Quality,
        Advanced,
        WIDTH_MM,
        "0.012",
        "Outlines are simplified to within this distance."
    ),
    setting!(
        "ironing_type",
        "Ironing",
        Quality,
        Simple,
        SettingKind::Choice(&[
            ("no ironing", "Off"),
            ("top", "Top surfaces"),
            ("topmost", "Topmost surface"),
            ("solid", "All solid surfaces"),
        ]),
        "no ironing",
        "Go over finished surfaces again, barely extruding, to smooth them."
    ),
    setting!(
        "ironing_flow",
        "Ironing flow",
        Quality,
        Advanced,
        PERCENT,
        "15%",
        "How much to extrude while ironing, of a full line."
    ),
    setting!(
        "ironing_spacing",
        "Ironing spacing",
        Quality,
        Advanced,
        WIDTH_MM,
        "0.1",
        "How far apart the ironing lines are."
    ),
    setting!(
        "ironing_angle",
        "Ironing angle",
        Quality,
        Advanced,
        SettingKind::Number {
            unit: "deg",
            min: -1.0,
            max: 360.0,
            integer: false
        },
        "-1",
        "The ironing lines' direction; -1 follows the surface's lines."
    ),
    // Strength.
    setting!(
        "wall_loops",
        "Walls",
        Strength,
        Simple,
        COUNT,
        "2",
        "How many walls go round each outline."
    ),
    setting!(
        "wall_sequence",
        "Wall order",
        Strength,
        Advanced,
        SettingKind::Choice(&[
            ("inner wall/outer wall", "Inner then outer"),
            ("outer wall/inner wall", "Outer then inner"),
            ("inner-outer-inner wall", "Inner, outer, inner"),
        ]),
        "inner wall/outer wall",
        "Which walls print first."
    ),
    setting!(
        "detect_thin_wall",
        "Detect thin walls",
        Strength,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Print walls too thin for two lines as one line (classic walls)."
    ),
    setting!(
        "top_shell_layers",
        "Top layers",
        Strength,
        Simple,
        COUNT,
        "4",
        "How many solid layers close the top."
    ),
    setting!(
        "top_shell_thickness",
        "Top shell thickness",
        Strength,
        Advanced,
        MM,
        "0.8",
        "Add top layers until they are at least this thick."
    ),
    setting!(
        "bottom_shell_layers",
        "Bottom layers",
        Strength,
        Simple,
        COUNT,
        "4",
        "How many solid layers make the bottom."
    ),
    setting!(
        "bottom_shell_thickness",
        "Bottom shell thickness",
        Strength,
        Advanced,
        MM,
        "0",
        "Add bottom layers until they are at least this thick."
    ),
    setting!(
        "top_surface_pattern",
        "Top surface pattern",
        Strength,
        Advanced,
        SettingKind::Choice(SURFACE_PATTERNS),
        "monotonic",
        "How top surfaces are filled."
    ),
    setting!(
        "bottom_surface_pattern",
        "Bottom surface pattern",
        Strength,
        Advanced,
        SettingKind::Choice(SURFACE_PATTERNS),
        "monotonic",
        "How bottom surfaces are filled."
    ),
    setting!(
        "internal_solid_infill_pattern",
        "Solid infill pattern",
        Strength,
        Advanced,
        SettingKind::Choice(SURFACE_PATTERNS),
        "monotonic",
        "How solid layers inside the part are filled."
    ),
    setting!(
        "sparse_infill_density",
        "Infill density",
        Strength,
        Simple,
        PERCENT,
        "15%",
        "How much of the inside is filled."
    ),
    setting!(
        "sparse_infill_pattern",
        "Infill pattern",
        Strength,
        Simple,
        SettingKind::Choice(FILL_PATTERNS),
        "rectilinear",
        "How the inside is filled."
    ),
    setting!(
        "infill_direction",
        "Infill angle",
        Strength,
        Advanced,
        DEGREES,
        "45",
        "The infill lines' direction."
    ),
    setting!(
        "solid_infill_direction",
        "Solid infill angle",
        Strength,
        Advanced,
        DEGREES,
        "45",
        "The solid infill lines' direction."
    ),
    setting!(
        "rotate_solid_infill_direction",
        "Rotate solid infill",
        Strength,
        Advanced,
        SettingKind::Toggle,
        "1",
        "Turn solid infill lines by 90 degrees every layer."
    ),
    setting!(
        "infill_wall_overlap",
        "Infill overlap with walls",
        Strength,
        Advanced,
        PERCENT,
        "30%",
        "How far infill reaches into the walls, of a line width."
    ),
    setting!(
        "top_bottom_infill_wall_overlap",
        "Solid infill overlap with walls",
        Strength,
        Advanced,
        PERCENT,
        "25%",
        "How far solid infill reaches into the walls."
    ),
    setting!(
        "gap_fill_target",
        "Gap fill",
        Strength,
        Advanced,
        SettingKind::Choice(&[
            ("everywhere", "Everywhere"),
            ("topbottom", "Top and bottom only"),
            ("nowhere", "Nowhere"),
        ]),
        "everywhere",
        "Where to fill gaps too narrow for a wall (classic walls)."
    ),
    setting!(
        "filter_out_gap_fill",
        "Skip gaps shorter than",
        Strength,
        Advanced,
        MM,
        "0",
        "Gap fill shorter than this is left out."
    ),
    setting!(
        "bridge_flow",
        "Bridge flow",
        Strength,
        Advanced,
        RATIO,
        "1",
        "Extrude this many times the calculated amount on bridges."
    ),
    setting!(
        "thick_bridges",
        "Thick bridges",
        Strength,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Bridge with round lines as thick as the nozzle."
    ),
    setting!(
        "bridge_angle",
        "Bridge angle",
        Strength,
        Advanced,
        DEGREES,
        "0",
        "The bridge lines' direction; 0 picks the shortest span."
    ),
    // Speed.
    setting!(
        "outer_wall_speed",
        "Outer wall",
        Speed,
        Simple,
        SPEED,
        "200",
        "Speed of the outermost wall."
    ),
    setting!(
        "inner_wall_speed",
        "Inner walls",
        Speed,
        Simple,
        SPEED,
        "300",
        "Speed of the walls inside it."
    ),
    setting!(
        "sparse_infill_speed",
        "Infill",
        Speed,
        Simple,
        SPEED,
        "270",
        "Speed of sparse infill."
    ),
    setting!(
        "internal_solid_infill_speed",
        "Solid infill",
        Speed,
        Advanced,
        SPEED,
        "250",
        "Speed of solid infill inside the part."
    ),
    setting!(
        "top_surface_speed",
        "Top surfaces",
        Speed,
        Advanced,
        SPEED,
        "200",
        "Speed of top surfaces."
    ),
    setting!(
        "gap_infill_speed",
        "Gap fill",
        Speed,
        Advanced,
        SPEED,
        "250",
        "Speed of gap fill."
    ),
    setting!(
        "bridge_speed",
        "Bridges",
        Speed,
        Advanced,
        SPEED,
        "50",
        "Speed over bridges."
    ),
    setting!(
        "ironing_speed",
        "Ironing",
        Speed,
        Advanced,
        SPEED,
        "30",
        "Speed of ironing."
    ),
    setting!(
        "support_speed",
        "Support",
        Speed,
        Advanced,
        SPEED,
        "150",
        "Speed of support."
    ),
    setting!(
        "support_interface_speed",
        "Support interface",
        Speed,
        Advanced,
        SPEED,
        "80",
        "Speed of support interface layers."
    ),
    setting!(
        "initial_layer_speed",
        "First layer",
        Speed,
        Simple,
        SPEED,
        "50",
        "Speed of everything on the first layer."
    ),
    setting!(
        "travel_speed",
        "Travel",
        Speed,
        Simple,
        SPEED,
        "500",
        "Speed of moves that do not print."
    ),
    setting!(
        "slow_down_layers",
        "Ease in over layers",
        Speed,
        Advanced,
        COUNT,
        "0",
        "Ramp speeds up from the first layer's over this many layers."
    ),
    setting!(
        "enable_overhang_speed",
        "Slow down for overhangs",
        Speed,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Print overhanging walls slower the further they hang out."
    ),
    setting!(
        "default_acceleration",
        "Acceleration",
        Speed,
        Advanced,
        ACCELERATION,
        "0",
        "Acceleration for printing; 0 leaves the printer's own."
    ),
    // Support.
    setting!(
        "enable_support",
        "Supports",
        Support,
        Simple,
        SettingKind::Toggle,
        "0",
        "Print supports under overhangs."
    ),
    setting!(
        "support_type",
        "Support type",
        Support,
        Simple,
        SettingKind::Choice(&[
            ("normal(auto)", "Normal (auto)"),
            ("tree(auto)", "Tree (auto)"),
            ("normal(manual)", "Normal (enforcers only)"),
            ("tree(manual)", "Tree (enforcers only)"),
        ]),
        "normal(auto)",
        "The kind of support, and whether it goes under every overhang."
    ),
    setting!(
        "support_threshold_angle",
        "Overhang threshold",
        Support,
        Simple,
        DEGREES,
        "30",
        "Surfaces flatter than this, from horizontal, get support."
    ),
    setting!(
        "support_on_build_plate_only",
        "On the bed only",
        Support,
        Simple,
        SettingKind::Toggle,
        "0",
        "Only support what can stand on the bed."
    ),
    setting!(
        "support_top_z_distance",
        "Top gap",
        Support,
        Advanced,
        WIDTH_MM,
        "0.2",
        "Gap between the support and the part above it."
    ),
    setting!(
        "support_bottom_z_distance",
        "Bottom gap",
        Support,
        Advanced,
        WIDTH_MM,
        "0.2",
        "Gap between the support and the part below it."
    ),
    setting!(
        "support_object_xy_distance",
        "Side gap",
        Support,
        Advanced,
        WIDTH_MM,
        "0.35",
        "Gap between the support and the part beside it."
    ),
    setting!(
        "support_interface_top_layers",
        "Top interface layers",
        Support,
        Advanced,
        COUNT,
        "2",
        "Dense layers at the top of the support."
    ),
    setting!(
        "support_interface_bottom_layers",
        "Bottom interface layers",
        Support,
        Advanced,
        COUNT,
        "2",
        "Dense layers at the bottom of the support."
    ),
    setting!(
        "support_angle",
        "Support line angle",
        Support,
        Advanced,
        DEGREES,
        "0",
        "The support lines' direction."
    ),
    setting!(
        "support_expansion",
        "Expansion",
        Support,
        Advanced,
        MM,
        "0",
        "Grow the support's outline by this much."
    ),
    // Adhesion.
    setting!(
        "brim_type",
        "Brim",
        Adhesion,
        Simple,
        SettingKind::Choice(&[
            ("no_brim", "None"),
            ("auto_brim", "Auto (slender objects)"),
            ("outer_only", "Outer"),
            ("inner_only", "Inner"),
            ("outer_and_inner", "Outer and inner"),
            ("brim_ears", "Mouse ears"),
        ]),
        "no_brim",
        "Lines round the first layer to hold the part down."
    ),
    setting!(
        "brim_width",
        "Brim width",
        Adhesion,
        Simple,
        MM,
        "5",
        "How wide the brim is."
    ),
    setting!(
        "brim_object_gap",
        "Brim gap",
        Adhesion,
        Advanced,
        WIDTH_MM,
        "0.1",
        "Gap between the brim and the part, to snap it off."
    ),
    setting!(
        "skirt_loops",
        "Skirt loops",
        Adhesion,
        Simple,
        COUNT,
        "0",
        "Loops round the objects to prime the nozzle; 0 for none."
    ),
    setting!(
        "skirt_distance",
        "Skirt distance",
        Adhesion,
        Advanced,
        MM,
        "2",
        "Gap between the skirt and the objects."
    ),
    setting!(
        "skirt_height",
        "Skirt layers",
        Adhesion,
        Advanced,
        COUNT,
        "1",
        "How many layers the skirt is."
    ),
    setting!(
        "raft_layers",
        "Raft layers",
        Adhesion,
        Simple,
        COUNT,
        "0",
        "Layers of raft under the parts; 0 for none."
    ),
    // Multi-material.
    setting!(
        "enable_prime_tower",
        "Prime tower",
        MultiMaterial,
        Simple,
        SettingKind::Toggle,
        "0",
        "Purge filament changes on a tower beside the parts."
    ),
    setting!(
        "prime_tower_width",
        "Prime tower width",
        MultiMaterial,
        Advanced,
        MM,
        "35",
        "How wide the prime tower is."
    ),
    setting!(
        "prime_tower_brim_width",
        "Prime tower brim",
        MultiMaterial,
        Advanced,
        MM,
        "3",
        "Brim round the prime tower."
    ),
    setting!(
        "flush_into_infill",
        "Flush into infill",
        MultiMaterial,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Purge into the parts' infill before the tower."
    ),
    setting!(
        "flush_into_objects",
        "Flush into objects",
        MultiMaterial,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Purge by printing whole objects in the new filament."
    ),
    setting!(
        "flush_into_support",
        "Flush into support",
        MultiMaterial,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Purge into the support."
    ),
    // Others.
    setting!(
        "fuzzy_skin",
        "Fuzzy skin",
        Others,
        Simple,
        SettingKind::Choice(&[
            ("none", "Off"),
            ("external", "Outer walls"),
            ("all", "Outer walls and holes"),
            ("allwalls", "All walls"),
        ]),
        "none",
        "Jitter the walls for a rough, textured surface."
    ),
    setting!(
        "fuzzy_skin_thickness",
        "Fuzzy skin thickness",
        Others,
        Advanced,
        WIDTH_MM,
        "0.3",
        "How far the jitter reaches."
    ),
    setting!(
        "fuzzy_skin_point_distance",
        "Fuzzy skin point distance",
        Others,
        Advanced,
        WIDTH_MM,
        "0.8",
        "How far apart the jittered points are."
    ),
    setting!(
        "reduce_crossing_wall",
        "Avoid crossing walls",
        Others,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Route travels round walls instead of over them."
    ),
    setting!(
        "reduce_infill_retraction",
        "Less retraction over infill",
        Others,
        Advanced,
        SettingKind::Toggle,
        "0",
        "Do not retract for travels that stay over infill."
    ),
];

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::*;

    #[test]
    fn keys_are_unique_and_choices_hold_their_defaults() {
        let mut keys = HashSet::new();
        for def in CATALOGUE {
            assert!(keys.insert(def.key), "{} is listed twice", def.key);
            if let (SettingKind::Choice(options), SettingDefault::Value(default)) =
                (def.kind, def.default)
            {
                assert!(
                    options.iter().any(|&(value, _)| value == default),
                    "{}'s default is not one of its options",
                    def.key
                );
            }
        }
        // Every group has something in it.
        for group in SettingGroup::ALL {
            assert!(CATALOGUE.iter().any(|def| def.group == group), "{group:?}");
        }
    }

    #[test]
    fn numeric_defaults_parse_within_their_range() {
        for def in CATALOGUE {
            let (SettingDefault::Value(text) | SettingDefault::Auto { seed: text, .. }) =
                def.default;
            let (min, max, number) = match def.kind {
                SettingKind::Number { min, max, .. } => (min, max, text.parse::<f64>()),
                SettingKind::Percent { min, max } => {
                    (min, max, text.trim_end_matches('%').parse::<f64>())
                }
                _ => continue,
            };
            let number = number.unwrap_or_else(|_| panic!("{}: {text:?}", def.key));
            assert!((min..=max).contains(&number), "{}: {number}", def.key);
        }
    }

    #[test]
    fn defaults_fill_only_what_is_missing() {
        let mut settings = Settings::default();
        settings.insert("layer_height", SettingValue::Single("0.1".into()));

        let filled = with_defaults(&settings);

        assert_eq!(filled.first("layer_height"), Some("0.1"));
        assert_eq!(filled.first("wall_loops"), Some("2"));
        assert_eq!(filled.get("initial_layer_print_height"), None);
        assert_eq!(
            filled.get("printable_area"),
            Some(&SettingValue::List(vec![
                "0x0".into(),
                "220x0".into(),
                "220x220".into(),
                "0x220".into()
            ]))
        );
        assert_eq!(filled.bed_bounds(), crate::DEFAULT_BED);
    }

    #[test]
    fn search_finds_every_word_in_label_key_or_help() {
        let walls = find("wall_loops").expect("catalogued");

        assert!(walls.matches(""));
        assert!(walls.matches("WALLS"));
        assert!(walls.matches("wall_loops"));
        assert!(walls.matches("round outline"));
        assert!(!walls.matches("walls infill"));
        assert_eq!(find("no_such_setting"), None);
    }
}
