//! Reading G-code back into the lines it prints, for the layer preview.
//!
//! [`read_toolpaths`] follows the nozzle through a G-code file and keeps
//! every move that extrudes: where it runs, how wide and tall a line it
//! lays, how fast, what feature it prints (from the `;TYPE:` comments) and
//! which line of the file it came from. Layers start at `;LAYER_CHANGE`,
//! with their height from `;Z:` and `;HEIGHT:`, as LayerForge and the
//! slicers it is modelled on write them. Arcs (`G2`, `G3`) are split into
//! short straight pieces. Travel, retraction and anything else that lays
//! no plastic is followed but not kept.

use std::f32::consts::{FRAC_PI_4, PI, TAU};
use std::ops::Range;

use layerforge_core::glam::{Vec2, Vec3};

use crate::plan::Feature;

/// Most an arc piece turns, in radians (5 degrees): fine enough that arcs
/// read as curves at any zoom the preview allows.
const ARC_STEP: f32 = PI / 36.0;
/// Layer height assumed when the file gives none and no layer below sets
/// one, in mm.
const DEFAULT_LAYER_HEIGHT: f32 = 0.2;
/// Thinnest layer height used for widths, in mm, so a file that never
/// sets one cannot divide by zero.
const MIN_LAYER_HEIGHT: f32 = 0.01;

/// What a printed line is, from the `;TYPE:` comment before it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LineKind {
    /// One of the features LayerForge prints.
    Feature(Feature),
    /// A wall that hangs out over the layer below.
    OverhangWall,
    /// Anything without a known label, such as a purge line in the start
    /// G-code or another slicer's feature names.
    Custom,
}

impl LineKind {
    /// Every kind, in [`LineKind::index`] order.
    pub const ALL: [Self; 16] = [
        Self::Feature(Feature::OuterWall),
        Self::Feature(Feature::InnerWall),
        Self::Feature(Feature::GapFill),
        Self::Feature(Feature::Sparse),
        Self::Feature(Feature::InternalSolid),
        Self::Feature(Feature::Bottom),
        Self::Feature(Feature::Top),
        Self::Feature(Feature::Bridge),
        Self::Feature(Feature::Ironing),
        Self::Feature(Feature::Support),
        Self::Feature(Feature::SupportInterface),
        Self::Feature(Feature::Brim),
        Self::Feature(Feature::Skirt),
        Self::Feature(Feature::PrimeTower),
        Self::OverhangWall,
        Self::Custom,
    ];

    /// The kind's place in [`LineKind::ALL`], for tables of colours or
    /// visibility indexed by kind.
    ///
    /// # Returns
    ///
    /// A number below `LineKind::ALL.len()`.
    #[must_use]
    pub fn index(self) -> usize {
        match self {
            // A fieldless enum casts to its declaration order, which `ALL`
            // follows.
            Self::Feature(feature) => feature as usize,
            Self::OverhangWall => 14,
            Self::Custom => 15,
        }
    }

    /// The name the G-code's `;TYPE:` comments use for the kind.
    ///
    /// # Returns
    ///
    /// The kind's name.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Feature(feature) => feature.label(),
            Self::OverhangWall => "Overhang wall",
            Self::Custom => "Custom",
        }
    }

    /// The kind a `;TYPE:` comment names; unknown names are custom.
    fn from_label(label: &str) -> Self {
        Self::ALL
            .into_iter()
            .find(|kind| kind.label() == label)
            .unwrap_or(Self::Custom)
    }
}

/// One straight piece of extrusion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrintedMove {
    /// Where the nozzle starts, in mm.
    pub from: Vec3,
    /// Where it ends, in mm.
    pub to: Vec3,
    /// How wide a line it lays, in mm, from the plastic it pushes out.
    pub width: f32,
    /// The layer height it prints at, in mm.
    pub height: f32,
    /// How fast the nozzle moves, in mm/s.
    pub speed: f32,
    /// What it prints.
    pub kind: LineKind,
    /// The line of the file it came from, counting from 0.
    pub line: u32,
    /// Where that line starts in the file, in bytes.
    pub offset: usize,
}

impl PrintedMove {
    /// How much plastic the move pushes out each second.
    ///
    /// # Returns
    ///
    /// The volumetric flow in mm^3/s: the line's cross-section, a
    /// rectangle with rounded sides, times its speed.
    #[must_use]
    pub fn flow(&self) -> f32 {
        cross_section(self.width, self.height) * self.speed
    }
}

/// One layer of the preview.
#[derive(Debug, Clone, PartialEq)]
pub struct PreviewLayer {
    /// The height of the layer's top, in mm.
    pub z: f32,
    /// Its printed moves, as a range of [`Toolpaths::moves`].
    pub moves: Range<usize>,
}

/// Everything a G-code file prints, layer by layer.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Toolpaths {
    /// Every printed move, in the order the file prints them.
    pub moves: Vec<PrintedMove>,
    /// The layers, bottom up, each a run of `moves`.
    pub layers: Vec<PreviewLayer>,
}

/// Follow a G-code file and keep the moves that print.
///
/// Positions may be absolute (`G90`) or relative (`G91`), extrusion
/// relative (`M83`) or absolute (`M82`, with `G92` resets). Moves before
/// the first `;LAYER_CHANGE`, such as a purge line, belong to the first
/// layer. A file with no layer comments is one layer.
///
/// # Arguments
///
/// * `gcode` - The file's text.
/// * `filament_diameter` - The filament's diameter in mm, to turn
///   extrusion lengths into line widths.
///
/// # Returns
///
/// The printed moves and the layers they fall into. Lines it does not
/// understand are skipped, so any text gives a result.
///
/// # Examples
///
/// ```
/// use layerforge_gcode::read_toolpaths;
///
/// let gcode = ";LAYER_CHANGE\n;Z:0.2\n;HEIGHT:0.2\n;TYPE:Outer wall\n\
///              G1 X0 Y0 F600\nG1 X10 Y0 E0.5\n";
/// let toolpaths = read_toolpaths(gcode, 1.75);
/// assert_eq!(toolpaths.layers.len(), 1);
/// assert_eq!(toolpaths.moves.len(), 1);
/// assert_eq!(toolpaths.moves[0].speed, 10.0);
/// ```
#[must_use]
pub fn read_toolpaths(gcode: &str, filament_diameter: f64) -> Toolpaths {
    let mut reader = Reader::new(filament_diameter);
    for (index, line) in gcode.lines().enumerate() {
        reader.line = u32::try_from(index).unwrap_or(u32::MAX);
        // Each line is a slice of `gcode`, so the gap between their
        // addresses is the line's offset in the text.
        reader.offset = line.as_ptr().addr() - gcode.as_ptr().addr();
        reader.read_line(line);
    }
    reader.finish()
}

/// The area of a line's cross-section: a rectangle `width` wide and
/// `height` tall whose sides are half circles.
fn cross_section(width: f32, height: f32) -> f32 {
    (width - height) * height + FRAC_PI_4 * height * height
}

/// The nozzle's state while reading a file.
struct Reader {
    toolpaths: Toolpaths,
    position: Vec3,
    /// The extruder's position, for absolute extrusion.
    extruder: f64,
    relative_positions: bool,
    relative_extrusion: bool,
    /// In mm/s.
    speed: f32,
    kind: LineKind,
    /// The current layer's height from `;HEIGHT:`, if given.
    height: Option<f32>,
    /// The top of the layer below, for layers without `;HEIGHT:`.
    below: f32,
    /// Where the open layer's moves start, and its `;Z:` if given; `None`
    /// before the first layer change.
    layer: Option<(usize, Option<f32>)>,
    /// Filament cross-section, in mm^2.
    filament_area: f32,
    line: u32,
    offset: usize,
}

impl Reader {
    fn new(filament_diameter: f64) -> Self {
        // Filament is a couple of mm thick; f32 holds it exactly enough.
        #[allow(clippy::cast_possible_truncation)]
        let radius = (filament_diameter / 2.0) as f32;
        Self {
            toolpaths: Toolpaths::default(),
            position: Vec3::ZERO,
            extruder: 0.0,
            relative_positions: false,
            relative_extrusion: true,
            speed: 0.0,
            kind: LineKind::Custom,
            height: None,
            below: 0.0,
            layer: None,
            filament_area: PI * radius * radius,
            line: 0,
            offset: 0,
        }
    }

    fn read_line(&mut self, line: &str) {
        let (code, comment) = match line.split_once(';') {
            Some((code, comment)) => (code, Some(comment)),
            None => (line, None),
        };
        if let Some(comment) = comment {
            self.read_comment(comment.trim());
        }
        let mut words = code.split_ascii_whitespace();
        let Some(command) = words.next() else {
            return;
        };
        let Some((letter, number)) = split_word(command) else {
            return;
        };
        let Ok(number) = number.parse::<u32>() else {
            return;
        };
        match (letter.to_ascii_uppercase(), number) {
            ('G', 0 | 1) => self.linear(&Words::read(words)),
            ('G', 2) => self.arc(&Words::read(words), true),
            ('G', 3) => self.arc(&Words::read(words), false),
            ('G', 90) => self.relative_positions = false,
            ('G', 91) => self.relative_positions = true,
            ('G', 92) => {
                if let Some(extruder) = Words::read(words).e {
                    self.extruder = extruder;
                }
            }
            ('M', 82) => self.relative_extrusion = false,
            ('M', 83) => self.relative_extrusion = true,
            _ => {}
        }
    }

    fn read_comment(&mut self, comment: &str) {
        if comment == "LAYER_CHANGE" {
            self.change_layer();
        } else if let Some(label) = comment.strip_prefix("TYPE:") {
            self.kind = LineKind::from_label(label.trim());
        } else if let Some(z) = comment.strip_prefix("Z:") {
            if let (Some((_, z_given)), Ok(z)) = (&mut self.layer, z.trim().parse()) {
                *z_given = Some(z);
            }
        } else if let Some(height) = comment.strip_prefix("HEIGHT:") {
            self.height = height.trim().parse().ok();
        }
    }

    /// Close the open layer, if any, and start the next one. The first
    /// change also takes in the moves before it.
    fn change_layer(&mut self) {
        let start = if self.layer.is_some() {
            self.close_layer();
            self.toolpaths.moves.len()
        } else {
            0
        };
        self.layer = Some((start, None));
        self.height = None;
    }

    fn close_layer(&mut self) {
        let Some((start, z)) = self.layer.take() else {
            return;
        };
        let moves = start..self.toolpaths.moves.len();
        let z = z.unwrap_or_else(|| {
            self.toolpaths.moves[moves.clone()]
                .iter()
                .map(|printed| printed.to.z)
                .fold(self.below, f32::max)
        });
        self.below = z;
        self.toolpaths.layers.push(PreviewLayer { z, moves });
    }

    fn finish(mut self) -> Toolpaths {
        if self.layer.is_none() && !self.toolpaths.moves.is_empty() {
            self.layer = Some((0, None));
        }
        self.close_layer();
        self.toolpaths
    }

    /// Where a move's words send the nozzle.
    fn target(&self, words: &Words) -> Vec3 {
        let axis = |given: Option<f32>, now: f32| match given {
            Some(value) if self.relative_positions => now + value,
            Some(value) => value,
            None => now,
        };
        Vec3::new(
            axis(words.x, self.position.x),
            axis(words.y, self.position.y),
            axis(words.z, self.position.z),
        )
    }

    /// How much filament a move's `E` pushes, in mm, moving the extruder.
    fn extruded(&mut self, words: &Words) -> f64 {
        let Some(e) = words.e else {
            return 0.0;
        };
        if self.relative_extrusion {
            self.extruder += e;
            e
        } else {
            let pushed = e - self.extruder;
            self.extruder = e;
            pushed
        }
    }

    fn linear(&mut self, words: &Words) {
        if let Some(feedrate) = words.f {
            self.speed = feedrate / 60.0;
        }
        let target = self.target(words);
        let filament = self.extruded(words);
        self.move_to(target, filament);
    }

    /// A clockwise (`G2`) or anticlockwise (`G3`) arc round the point `I`,
    /// `J` from the start, split into pieces of at most [`ARC_STEP`].
    fn arc(&mut self, words: &Words, clockwise: bool) {
        if let Some(feedrate) = words.f {
            self.speed = feedrate / 60.0;
        }
        let target = self.target(words);
        let filament = self.extruded(words);
        let start = self.position;
        let centre = start.truncate() + Vec2::new(words.i.unwrap_or(0.0), words.j.unwrap_or(0.0));
        let from = start.truncate() - centre;
        let to = target.truncate() - centre;
        let start_angle = from.y.atan2(from.x);
        let mut sweep = to.y.atan2(to.x) - start_angle;
        // Clockwise arcs turn by a negative angle; one ending where it
        // starts goes all the way round.
        if clockwise {
            if sweep >= 0.0 {
                sweep -= TAU;
            }
        } else if sweep <= 0.0 {
            sweep += TAU;
        }
        // At most a full turn, so the count is small and positive. The
        // margin keeps a quarter turn at 18 pieces despite rounding.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let pieces = (sweep.abs() / ARC_STEP - 1e-3).ceil().max(1.0) as u16;
        let radius = from.length();
        for piece in 1..=pieces {
            let fraction = f32::from(piece) / f32::from(pieces);
            let point = if piece == pieces {
                target
            } else {
                let angle = start_angle + sweep * fraction;
                let on_circle = centre + Vec2::new(angle.cos(), angle.sin()) * radius;
                on_circle.extend(start.z + (target.z - start.z) * fraction)
            };
            self.move_to(point, filament / f64::from(pieces));
        }
    }

    /// Move the nozzle, keeping the move if it lays plastic.
    fn move_to(&mut self, target: Vec3, filament: f64) {
        let from = self.position;
        self.position = target;
        let length = from.distance(target);
        if filament <= 0.0 || length <= f32::EPSILON {
            return;
        }
        let height = self
            .height
            .unwrap_or_else(|| {
                let above = target.z - self.below;
                if above > 0.0 {
                    above
                } else {
                    DEFAULT_LAYER_HEIGHT
                }
            })
            .max(MIN_LAYER_HEIGHT);
        // A move pushes millimetres of filament; f32 keeps micrometres.
        #[allow(clippy::cast_possible_truncation)]
        let section = filament as f32 * self.filament_area / length;
        // The inverse of `cross_section`.
        let width = section / height + height * (1.0 - FRAC_PI_4);
        self.toolpaths.moves.push(PrintedMove {
            from,
            to: target,
            width,
            height,
            speed: self.speed,
            kind: self.kind,
            line: self.line,
            offset: self.offset,
        });
    }
}

/// A G-code word split into its letter and the text after it, as `X10.5`
/// into `X` and `10.5`; `None` for an empty word.
fn split_word(word: &str) -> Option<(char, &str)> {
    let letter = word.chars().next()?;
    // `len_utf8` keeps the slice on a character boundary, so a stray
    // multi-byte character cannot make it panic.
    Some((letter, &word[letter.len_utf8()..]))
}

/// The parameters of one move command.
#[derive(Debug, Default)]
struct Words {
    x: Option<f32>,
    y: Option<f32>,
    z: Option<f32>,
    e: Option<f64>,
    f: Option<f32>,
    i: Option<f32>,
    j: Option<f32>,
}

impl Words {
    fn read<'a>(words: impl Iterator<Item = &'a str>) -> Self {
        let mut read = Self::default();
        for (letter, value) in words.filter_map(split_word) {
            match letter.to_ascii_uppercase() {
                'X' => read.x = value.parse().ok(),
                'Y' => read.y = value.parse().ok(),
                'Z' => read.z = value.parse().ok(),
                'E' => read.e = value.parse().ok(),
                'F' => read.f = value.parse().ok(),
                'I' => read.i = value.parse().ok(),
                'J' => read.j = value.parse().ok(),
                _ => {}
            }
        }
        read
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FILAMENT: f64 = 1.75;

    /// Filament in mm that lays a line `width` x `height` x `length`.
    fn filament_for(width: f32, height: f32, length: f32) -> f32 {
        let radius = 1.75 / 2.0;
        cross_section(width, height) * length / (PI * radius * radius)
    }

    #[test]
    fn every_kind_sits_at_its_index_and_reads_back_from_its_label() {
        for (index, kind) in LineKind::ALL.into_iter().enumerate() {
            assert_eq!(kind.index(), index, "{kind:?}");
            if kind != LineKind::Custom {
                assert_eq!(LineKind::from_label(kind.label()), kind);
            }
        }
        assert_eq!(LineKind::from_label("Perimeter"), LineKind::Custom);
    }

    #[test]
    fn widths_speeds_and_flow_come_from_the_moves() {
        let filament = filament_for(0.45, 0.2, 20.0);
        let gcode = format!(
            ";LAYER_CHANGE\n;Z:0.2\n;HEIGHT:0.2\n;TYPE:Inner wall\nG0 X10 Y10 Z0.2 F9000\n\
             G1 X30 Y10 E{filament:.5} F3000 ; a wall\n"
        );

        let toolpaths = read_toolpaths(&gcode, FILAMENT);

        let [printed] = toolpaths.moves.as_slice() else {
            panic!("one move expected, got {:?}", toolpaths.moves);
        };
        assert_eq!(printed.from, Vec3::new(10.0, 10.0, 0.2));
        assert_eq!(printed.to, Vec3::new(30.0, 10.0, 0.2));
        assert!((printed.width - 0.45).abs() < 1e-3, "{}", printed.width);
        assert_eq!(printed.speed, 50.0);
        assert_eq!(printed.kind, LineKind::Feature(Feature::InnerWall));
        assert_eq!(printed.line, 5);
        assert!(gcode[printed.offset..].starts_with("G1 X30 Y10"));
        let flow = cross_section(0.45, 0.2) * 50.0;
        assert!((printed.flow() - flow).abs() < 1e-2);
    }

    #[test]
    fn layers_split_at_layer_changes_and_take_in_a_purge_line() {
        let gcode = "G1 Z0.3 F600\nG1 X0 Y5\nG1 X60 Y5 E5 ; purge\n\
                     ;LAYER_CHANGE\n;Z:0.2\n;TYPE:Outer wall\nG1 X0 Y0 Z0.2 E-1\nG1 X10 Y0 E0.5\n\
                     G1 X10 Y10 E0.5\n;LAYER_CHANGE\n;Z:0.4\n;HEIGHT:0.2\nG1 Z0.4\n\
                     G1 X0 Y10 E0.5\n";

        let toolpaths = read_toolpaths(gcode, FILAMENT);

        assert_eq!(toolpaths.moves.len(), 4);
        assert_eq!(toolpaths.moves[0].kind, LineKind::Custom);
        assert_eq!(
            toolpaths.layers,
            vec![
                PreviewLayer {
                    z: 0.2,
                    moves: 0..3
                },
                PreviewLayer {
                    z: 0.4,
                    moves: 3..4
                },
            ]
        );
        // Without `;HEIGHT:` the first layer is as tall as it stands.
        assert!((toolpaths.moves[1].height - 0.2).abs() < 1e-6);
    }

    #[test]
    fn absolute_extrusion_and_relative_positions_are_followed() {
        let gcode = "M82\nG92 E0\nG1 X10 Y0 Z0.2 E1 F600\nG91\nG1 X5 E2\nG90\nM83\n\
                     G1 X0 Y0 E-0.8\nG92 E0\n";

        let toolpaths = read_toolpaths(gcode, FILAMENT);

        assert_eq!(toolpaths.moves.len(), 2);
        assert_eq!(toolpaths.moves[1].from, Vec3::new(10.0, 0.0, 0.2));
        assert_eq!(toolpaths.moves[1].to, Vec3::new(15.0, 0.0, 0.2));
        // Absolute E 1 then 2: one millimetre each, over 10 and 5 mm.
        assert!(toolpaths.moves[1].width > toolpaths.moves[0].width);
        assert_eq!(toolpaths.layers.len(), 1);
    }

    #[test]
    fn arcs_are_split_into_short_pieces_along_the_circle() {
        // A quarter circle of radius 10 anticlockwise from (10, 0) round
        // the origin, then a clockwise half circle back down.
        let gcode = ";TYPE:Outer wall\nG1 X10 Y0 Z0.2 F600\nG3 X0 Y10 I-10 J0 E1\n\
                     G2 X0 Y-10 I0 J-10 E2\n";

        let toolpaths = read_toolpaths(gcode, FILAMENT);

        let (quarter, half) = toolpaths.moves.split_at(18);
        assert_eq!(half.len(), 36);
        assert!(
            quarter
                .iter()
                .all(|piece| (piece.to.truncate().length() - 10.0).abs() < 1e-3)
        );
        assert_eq!(quarter[17].to, Vec3::new(0.0, 10.0, 0.2));
        // The clockwise half passes through (10, 0) on its way down.
        assert!(
            half.iter()
                .any(|piece| piece.to.truncate().distance(Vec2::new(10.0, 0.0)) < 1e-3)
        );
        assert_eq!(half[35].to, Vec3::new(0.0, -10.0, 0.2));
    }

    #[test]
    fn junk_and_empty_files_read_as_nothing() {
        assert_eq!(read_toolpaths("", FILAMENT), Toolpaths::default());
        assert_eq!(
            read_toolpaths("G1 Xabc E\nGfoo\n;\nM\n\u{e9}1 X2\n", FILAMENT).moves,
            []
        );
    }
}
