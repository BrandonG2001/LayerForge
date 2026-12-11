//! The shape of one extruded line and how closely lines are packed.

use std::f64::consts::FRAC_PI_4;

use layerforge_core::Coord;

use crate::PathError;

/// The cross-section of an extruded line: a bead `width` wide and `height`
/// tall, squashed against the layer below.
///
/// The bead is modelled as a rectangle with half-round ends: plastic pressed
/// out of a round nozzle onto a flat surface. Neighbouring beads are placed
/// closer than their width so the round edges overlap and leave no gap; the
/// centre-to-centre distance is the [`Flow::spacing`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Flow {
    width: Coord,
    height: Coord,
    spacing: Coord,
}

impl Flow {
    /// The flow of a line of the given size.
    ///
    /// # Arguments
    ///
    /// * `width` - Bead width.
    /// * `height` - Bead height, the layer height.
    ///
    /// # Returns
    ///
    /// The flow.
    ///
    /// # Errors
    ///
    /// Returns [`PathError::InvalidFlow`] if either size is not positive or
    /// the bead is narrower than it is tall.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::Coord;
    /// use layerforge_path::Flow;
    ///
    /// let mm = |value| Coord::from_mm(value).expect("in range");
    /// let flow = Flow::new(mm(0.45), mm(0.2))?;
    ///
    /// // 0.45 - 0.2 * (1 - pi/4): about 0.407 mm between line centres.
    /// assert!((flow.spacing().to_mm() - 0.40708).abs() < 1e-5);
    /// # Ok::<(), layerforge_path::PathError>(())
    /// ```
    pub fn new(width: Coord, height: Coord) -> Result<Self, PathError> {
        let invalid = || PathError::InvalidFlow {
            width_mm: width.to_mm(),
            height_mm: height.to_mm(),
        };
        if height.units() <= 0 || width.units() < height.units() {
            return Err(invalid());
        }
        // The half-round ends make a bead's area `(width - height) * height
        // + pi/4 * height^2`. Packing beads at this spacing fills the layer
        // exactly: spacing * height equals that area.
        let spacing = Coord::from_mm(width.to_mm() - height.to_mm() * (1.0 - FRAC_PI_4))
            .map_err(|_| invalid())?;
        Ok(Self {
            width,
            height,
            spacing,
        })
    }

    /// A round strand `diameter` across, laid side by side with its
    /// neighbours rather than pressed into them: a bridge drawn through
    /// the air at the nozzle's own size.
    ///
    /// # Arguments
    ///
    /// * `diameter` - The strand's diameter, usually the nozzle's.
    ///
    /// # Returns
    ///
    /// A flow as wide as it is tall, spaced by its diameter.
    ///
    /// # Errors
    ///
    /// Returns [`PathError::InvalidFlow`] if the diameter is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::Coord;
    /// use layerforge_path::Flow;
    ///
    /// let strand = Flow::round(Coord::from_mm(0.4).expect("in range"))?;
    ///
    /// assert_eq!(strand.spacing(), strand.width());
    /// // A circle's area: pi/4 * 0.4^2.
    /// assert!((strand.cross_section_mm2() - 0.12566).abs() < 1e-5);
    /// # Ok::<(), layerforge_path::PathError>(())
    /// ```
    pub fn round(diameter: Coord) -> Result<Self, PathError> {
        Ok(Self {
            spacing: diameter,
            ..Self::new(diameter, diameter)?
        })
    }

    /// Bead width.
    #[must_use]
    pub fn width(&self) -> Coord {
        self.width
    }

    /// Bead height.
    #[must_use]
    pub fn height(&self) -> Coord {
        self.height
    }

    /// Distance between the centres of two neighbouring lines of this flow.
    #[must_use]
    pub fn spacing(&self) -> Coord {
        self.spacing
    }

    /// Area of the bead's cross-section in mm^2: the plastic per mm of line.
    #[must_use]
    pub fn cross_section_mm2(&self) -> f64 {
        let (width, height) = (self.width.to_mm(), self.height.to_mm());
        (width - height) * height + FRAC_PI_4 * height * height
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    #[test]
    fn round_bead_spacing_is_its_area_over_height() {
        // A bead as wide as it is tall is a circle.
        let flow = Flow::new(mm(0.4), mm(0.4)).expect("valid");

        // Spacing is held in whole nanometres.
        assert!((flow.spacing().to_mm() - 0.4 * FRAC_PI_4).abs() < 1e-6);
        assert!((flow.cross_section_mm2() - FRAC_PI_4 * 0.16).abs() < 1e-6);
        assert_eq!(flow.width(), mm(0.4));
        assert_eq!(flow.height(), mm(0.4));
    }

    #[test]
    fn unprintable_beads_are_rejected() {
        for (width, height) in [(0.4, 0.0), (0.0, 0.0), (0.2, 0.3), (0.4, -0.2)] {
            assert!(matches!(
                Flow::new(mm(width), mm(height)),
                Err(PathError::InvalidFlow { .. })
            ));
        }
    }
}
