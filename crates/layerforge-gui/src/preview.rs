//! The layer preview: what a sliced plate prints, shown up to a chosen
//! layer and move, coloured by feature, speed, flow or line width.
//!
//! The 3D view draws each printed move as one instance of a small tube;
//! [`path_instances`] gives their shapes once per slice, and
//! [`Preview::colours`] their colours whenever the scheme or the hidden
//! features change.

use std::ops::Range;

use eframe::egui::Color32;
use layerforge_core::glam::Vec3;
use layerforge_gcode::{Feature, LineKind, PrintedMove};
use rayon::prelude::*;

use crate::slicing::Sliced;

/// How many kinds of line there are.
const KINDS: usize = LineKind::ALL.len();

/// What the preview's colours show.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ColourScheme {
    /// What each line prints: walls, infill, supports and so on.
    #[default]
    Feature,
    /// How fast the nozzle moves.
    Speed,
    /// How much plastic flows each second.
    Flow,
    /// How wide each line is.
    Width,
}

impl ColourScheme {
    /// Every scheme, in menu order.
    pub const ALL: [Self; 4] = [Self::Feature, Self::Speed, Self::Flow, Self::Width];

    /// The scheme's name for menus.
    ///
    /// # Returns
    ///
    /// The name.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Feature => "Feature",
            Self::Speed => "Speed",
            Self::Flow => "Flow",
            Self::Width => "Line width",
        }
    }

    /// The unit of the values a scale scheme shows.
    ///
    /// # Returns
    ///
    /// The unit, empty for [`ColourScheme::Feature`].
    #[must_use]
    pub fn unit(self) -> &'static str {
        match self {
            Self::Feature => "",
            Self::Speed => "mm/s",
            Self::Flow => "mm^3/s",
            Self::Width => "mm",
        }
    }

    /// The value a scale scheme shows for a move.
    fn value(self, printed: &PrintedMove) -> f32 {
        match self {
            Self::Feature => 0.0,
            Self::Speed => printed.speed,
            Self::Flow => printed.flow(),
            Self::Width => printed.width,
        }
    }
}

/// The shape of one printed move, as the 3D view's tube instances take
/// it: `#[repr(C)]` lays the fields out in this order, as the shader
/// reads them.
#[derive(Debug, Clone, Copy, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
pub struct PathInstance {
    /// Where the move starts, in view mm.
    pub from: [f32; 3],
    /// Line width in mm.
    pub width: f32,
    /// Where it ends, in view mm.
    pub to: [f32; 3],
    /// Layer height in mm.
    pub height: f32,
}

/// The shapes of every printed move, in order.
///
/// # Arguments
///
/// * `moves` - The sliced plate's printed moves.
/// * `shift` - Where the plate sits in the 3D view.
///
/// # Returns
///
/// One instance per move.
#[must_use]
pub fn path_instances(moves: &[PrintedMove], shift: Vec3) -> Vec<PathInstance> {
    moves
        .par_iter()
        .map(|printed| PathInstance {
            from: (printed.from + shift).to_array(),
            width: printed.width,
            to: (printed.to + shift).to_array(),
            height: printed.height,
        })
        .collect()
}

/// The colour a kind of line has in the feature scheme.
///
/// # Arguments
///
/// * `kind` - The kind of line.
///
/// # Returns
///
/// Its colour.
#[must_use]
pub fn kind_colour(kind: LineKind) -> Color32 {
    let [red, green, blue] = match kind {
        LineKind::Feature(feature) => match feature {
            Feature::OuterWall => [255, 140, 20],
            Feature::InnerWall => [250, 210, 80],
            Feature::GapFill => [240, 240, 240],
            Feature::Sparse => [175, 45, 45],
            Feature::InternalSolid => [165, 75, 195],
            Feature::Bottom => [110, 200, 250],
            Feature::Top => [230, 60, 70],
            Feature::Bridge => [70, 140, 235],
            Feature::Ironing => [255, 165, 195],
            Feature::Support => [70, 200, 95],
            Feature::SupportInterface => [25, 135, 65],
            Feature::Brim => [0, 200, 200],
            Feature::Skirt => [0, 150, 160],
            Feature::PrimeTower => [175, 175, 175],
        },
        LineKind::OverhangWall => [40, 70, 220],
        LineKind::Custom => [120, 120, 120],
    };
    Color32::from_rgb(red, green, blue)
}

/// A colour on the scale from slow, thin or little (blue) to fast, wide
/// or much (red), through cyan, green and yellow.
///
/// # Arguments
///
/// * `fraction` - Where on the scale, from 0 to 1; values outside are
///   clamped.
///
/// # Returns
///
/// The colour.
#[must_use]
pub fn scale_colour(fraction: f32) -> Color32 {
    const STOPS: [[f32; 3]; 5] = [
        [40.0, 60.0, 220.0],
        [0.0, 190.0, 230.0],
        [60.0, 200.0, 80.0],
        [250.0, 220.0, 40.0],
        [230.0, 50.0, 40.0],
    ];
    let position = fraction.clamp(0.0, 1.0) * 4.0;
    // `position` is within 0..=4, so the index is too.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let low = (position.floor() as usize).min(3);
    #[allow(clippy::cast_precision_loss)]
    let along = position - low as f32;
    let [red, green, blue] = [0, 1, 2].map(|channel| {
        let (start, end) = (STOPS[low][channel], STOPS[low + 1][channel]);
        // Between two channel values of 0 to 255.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let value = (start + (end - start) * along).round() as u8;
        value
    });
    Color32::from_rgb(red, green, blue)
}

/// A sliced plate being looked through.
#[derive(Debug, Clone)]
pub struct Preview {
    sliced: Sliced,
    plate: usize,
    revision: u64,
    /// The top layer shown.
    layer: usize,
    /// How many of the top layer's moves are shown.
    step: usize,
    /// Whether the layers below the top one are left out.
    only_layer: bool,
    scheme: ColourScheme,
    hidden: [bool; KINDS],
    /// Which kinds of line the plate has.
    present: [bool; KINDS],
    /// The lowest and highest value the scheme shows.
    range: (f32, f32),
}

impl Preview {
    /// Look at a freshly sliced plate: every layer, coloured by feature.
    ///
    /// # Arguments
    ///
    /// * `sliced` - The slice.
    /// * `plate` - The plate it is of, from 0.
    /// * `revision` - The document's revision when it was sliced.
    ///
    /// # Returns
    ///
    /// The preview, showing the whole print.
    #[must_use]
    pub fn new(sliced: Sliced, plate: usize, revision: u64) -> Self {
        let present = sliced
            .toolpaths
            .moves
            .par_iter()
            .fold(
                || [false; KINDS],
                |mut present, printed| {
                    present[printed.kind.index()] = true;
                    present
                },
            )
            .reduce(
                || [false; KINDS],
                |left, right| std::array::from_fn(|index| left[index] || right[index]),
            );
        let mut preview = Self {
            sliced,
            plate,
            revision,
            layer: 0,
            step: 0,
            only_layer: false,
            scheme: ColourScheme::default(),
            hidden: [false; KINDS],
            present,
            range: (0.0, 0.0),
        };
        preview.set_layer(preview.layer_count().saturating_sub(1));
        preview
    }

    /// The slice being shown.
    #[must_use]
    pub fn sliced(&self) -> &Sliced {
        &self.sliced
    }

    /// The plate it is of, from 0.
    #[must_use]
    pub fn plate(&self) -> usize {
        self.plate
    }

    /// The document's revision when the plate was sliced.
    #[must_use]
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// How many layers the print has.
    #[must_use]
    pub fn layer_count(&self) -> usize {
        self.sliced.toolpaths.layers.len()
    }

    /// The top layer shown, from 0.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }

    /// The height of the top layer shown, in mm.
    #[must_use]
    pub fn layer_z(&self) -> Option<f32> {
        Some(self.sliced.toolpaths.layers.get(self.layer)?.z)
    }

    /// Show the print up to a layer, all of it.
    ///
    /// # Arguments
    ///
    /// * `layer` - The top layer, from 0; past the last means the last.
    pub fn set_layer(&mut self, layer: usize) {
        self.layer = layer.min(self.layer_count().saturating_sub(1));
        self.step = self.steps();
    }

    /// How many moves the top layer shown has.
    #[must_use]
    pub fn steps(&self) -> usize {
        self.layer_moves().len()
    }

    /// How many of the top layer's moves are shown.
    #[must_use]
    pub fn step(&self) -> usize {
        self.step
    }

    /// Show the top layer only up to a move, as the nozzle reaches it.
    ///
    /// # Arguments
    ///
    /// * `step` - How many of its moves to show; past the last means all.
    pub fn set_step(&mut self, step: usize) {
        self.step = step.min(self.steps());
    }

    /// Whether the layers below the top one are left out.
    #[must_use]
    pub fn only_layer(&self) -> bool {
        self.only_layer
    }

    /// Show the top layer alone, or with everything below it.
    ///
    /// # Arguments
    ///
    /// * `only_layer` - Whether to leave the layers below out.
    pub fn set_only_layer(&mut self, only_layer: bool) {
        self.only_layer = only_layer;
    }

    /// The printed moves the 3D view draws, as a range of instances.
    ///
    /// # Returns
    ///
    /// From the first layer (or the top one alone) up to the move reached.
    #[must_use]
    pub fn visible(&self) -> Range<u32> {
        let layer = self.layer_moves();
        let start = if self.only_layer { layer.start } else { 0 };
        let end = layer.start + self.step;
        // A preview holds far fewer than 4 billion moves.
        let index = |index: usize| u32::try_from(index).unwrap_or(u32::MAX);
        index(start)..index(end)
    }

    /// The last move shown: where the nozzle has got to.
    #[must_use]
    pub fn current_move(&self) -> Option<&PrintedMove> {
        let index = (self.layer_moves().start + self.step).checked_sub(1)?;
        self.sliced.toolpaths.moves.get(index)
    }

    /// The G-code line of the last move shown.
    #[must_use]
    pub fn current_line(&self) -> Option<&str> {
        let printed = self.current_move()?;
        self.sliced.gcode.get(printed.offset..)?.lines().next()
    }

    /// What the colours show.
    #[must_use]
    pub fn scheme(&self) -> ColourScheme {
        self.scheme
    }

    /// Colour the lines by something else.
    ///
    /// # Arguments
    ///
    /// * `scheme` - What to show.
    pub fn set_scheme(&mut self, scheme: ColourScheme) {
        self.scheme = scheme;
        self.measure_range();
    }

    /// Which kinds of line the plate has, in [`LineKind::ALL`] order.
    pub fn kinds(&self) -> impl Iterator<Item = LineKind> + '_ {
        LineKind::ALL
            .into_iter()
            .filter(|kind| self.present[kind.index()])
    }

    /// Whether a kind of line is left out of the view.
    #[must_use]
    pub fn is_hidden(&self, kind: LineKind) -> bool {
        self.hidden[kind.index()]
    }

    /// Show or leave out a kind of line.
    ///
    /// # Arguments
    ///
    /// * `kind` - The kind of line.
    /// * `hidden` - Whether to leave it out.
    pub fn set_hidden(&mut self, kind: LineKind, hidden: bool) {
        self.hidden[kind.index()] = hidden;
        self.measure_range();
    }

    /// The lowest and highest value a scale scheme shows, over the kinds
    /// of line not left out.
    #[must_use]
    pub fn range(&self) -> (f32, f32) {
        self.range
    }

    /// Every move's colour, as the 3D view's instances take them.
    ///
    /// # Returns
    ///
    /// One sRGB colour per move; left-out moves are fully transparent,
    /// which the shader skips.
    #[must_use]
    pub fn colours(&self) -> Vec<[u8; 4]> {
        let (low, high) = self.range;
        let span = high - low;
        self.sliced
            .toolpaths
            .moves
            .par_iter()
            .map(|printed| {
                if self.hidden[printed.kind.index()] {
                    return [0; 4];
                }
                let colour = match self.scheme {
                    ColourScheme::Feature => kind_colour(printed.kind),
                    scheme if span > 0.0 => scale_colour((scheme.value(printed) - low) / span),
                    _ => scale_colour(0.5),
                };
                colour.to_array()
            })
            .collect()
    }

    /// The moves of the top layer shown, as a range of all moves.
    fn layer_moves(&self) -> Range<usize> {
        self.sliced
            .toolpaths
            .layers
            .get(self.layer)
            .map_or(0..0, |layer| layer.moves.clone())
    }

    /// Find the lowest and highest value of the scheme.
    fn measure_range(&mut self) {
        let scheme = self.scheme;
        let hidden = &self.hidden;
        self.range = self
            .sliced
            .toolpaths
            .moves
            .par_iter()
            .filter(|printed| !hidden[printed.kind.index()])
            .map(|printed| {
                let value = scheme.value(printed);
                (value, value)
            })
            .reduce_with(|left, right| (left.0.min(right.0), left.1.max(right.1)))
            .unwrap_or((0.0, 0.0));
    }
}

#[cfg(test)]
mod tests {
    use layerforge_gcode::{GcodeSummary, read_toolpaths};

    use super::*;

    /// Two layers: a wall and infill on the first, a faster wall on the
    /// second.
    fn preview() -> Preview {
        let gcode = ";LAYER_CHANGE\n;Z:0.2\n;HEIGHT:0.2\n;TYPE:Outer wall\n\
                     G1 X0 Y0 Z0.2 F600\nG1 X10 Y0 E0.4\n;TYPE:Sparse infill\n\
                     G1 X10 Y10 E0.4 F1200\n;LAYER_CHANGE\n;Z:0.4\n;HEIGHT:0.2\n\
                     ;TYPE:Outer wall\nG1 Z0.4\nG1 X0 Y10 E0.4 F3000\n"
            .to_owned();
        let sliced = Sliced {
            toolpaths: read_toolpaths(&gcode, 1.75),
            gcode,
            summary: GcodeSummary::default(),
            notes: Vec::new(),
        };
        Preview::new(sliced, 1, 7)
    }

    #[test]
    fn a_new_preview_shows_every_layer_and_move() {
        let preview = preview();

        assert_eq!((preview.plate(), preview.revision()), (1, 7));
        assert_eq!(preview.layer_count(), 2);
        assert_eq!(preview.layer(), 1);
        assert_eq!(preview.layer_z(), Some(0.4));
        assert_eq!(preview.visible(), 0..3);
        assert_eq!(preview.current_line(), Some("G1 X0 Y10 E0.4 F3000"));
        assert_eq!(
            preview.kinds().collect::<Vec<_>>(),
            [
                LineKind::Feature(Feature::OuterWall),
                LineKind::Feature(Feature::Sparse)
            ]
        );
    }

    #[test]
    fn layers_and_steps_choose_what_shows() {
        let mut preview = preview();

        preview.set_layer(0);
        assert_eq!(preview.visible(), 0..2);
        preview.set_step(1);
        assert_eq!(preview.visible(), 0..1);
        assert_eq!(preview.current_line(), Some("G1 X10 Y0 E0.4"));
        preview.set_step(0);
        assert_eq!(preview.current_move(), None);
        preview.set_step(99);
        assert_eq!(preview.step(), 2);

        preview.set_layer(99);
        preview.set_only_layer(true);
        assert_eq!(preview.layer(), 1);
        assert_eq!(preview.visible(), 2..3);
    }

    #[test]
    fn schemes_colour_by_kind_or_along_a_scale_and_hidden_lines_vanish() {
        let mut preview = preview();
        let wall = LineKind::Feature(Feature::OuterWall);

        assert_eq!(preview.colours()[0], kind_colour(wall).to_array());

        preview.set_scheme(ColourScheme::Speed);
        assert_eq!(preview.range(), (10.0, 50.0));
        let colours = preview.colours();
        assert_eq!(colours[0], scale_colour(0.0).to_array());
        assert_eq!(colours[2], scale_colour(1.0).to_array());

        preview.set_hidden(wall, true);
        assert!(preview.is_hidden(wall));
        assert_eq!(preview.range(), (20.0, 20.0));
        let colours = preview.colours();
        assert_eq!(colours[0], [0; 4]);
        assert_eq!(colours[1], scale_colour(0.5).to_array());
    }

    #[test]
    fn the_scale_runs_from_blue_to_red() {
        assert_eq!(scale_colour(-1.0), Color32::from_rgb(40, 60, 220));
        assert_eq!(scale_colour(0.5), Color32::from_rgb(60, 200, 80));
        assert_eq!(scale_colour(2.0), Color32::from_rgb(230, 50, 40));
    }

    #[test]
    fn instances_carry_the_plate_shift() {
        let preview = preview();

        let instances = path_instances(&preview.sliced().toolpaths.moves, Vec3::X * 100.0);

        assert_eq!(instances.len(), 3);
        assert_eq!(instances[0].from, [100.0, 0.0, 0.2]);
        assert_eq!(instances[0].to, [110.0, 0.0, 0.2]);
        assert!((instances[0].height - 0.2).abs() < 1e-6);
        assert_eq!(std::mem::size_of::<PathInstance>(), 32);
    }
}
