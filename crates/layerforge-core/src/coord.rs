//! Fixed-point coordinates.
//!
//! One [`Coord`] unit is one nanometre. Integer coordinates make polygon
//! clipping exact: two slices of the same model always produce identical
//! output, which floating point cannot promise.

use crate::CoreError;

/// Number of [`Coord`] units in one millimetre (1 unit = 1 nm).
pub const UNITS_PER_MM: i64 = 1_000_000;

/// Largest supported coordinate magnitude, in millimetres (1 km).
///
/// This keeps every coordinate below 10^12 units, so the product of two
/// coordinates (needed for cross products and areas) fits in an `i128` with
/// room to spare, and every coordinate converts to `f64` without rounding.
pub const MAX_ABS_MM: f64 = 1.0e6;

/// A fixed-point length or position along one axis, in nanometres.
///
/// This is a "newtype": a one-field tuple struct that wraps an `i64` so the
/// compiler stops a raw integer (or a millimetre `f64`) being passed where a
/// scaled coordinate is expected. It costs nothing at runtime.
///
/// `Copy` means it is copied on assignment like a Python `int`, instead of
/// being moved.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Coord(i64);

impl Coord {
    /// Wrap a raw value that is already in nanometre units.
    ///
    /// # Arguments
    ///
    /// * `units` - Distance in nanometres.
    ///
    /// # Returns
    ///
    /// The coordinate, unchanged.
    #[must_use]
    pub const fn from_units(units: i64) -> Self {
        Self(units)
    }

    /// Convert millimetres to a coordinate, rounding to the nearest nanometre.
    ///
    /// # Arguments
    ///
    /// * `mm` - Distance in millimetres.
    ///
    /// # Returns
    ///
    /// The coordinate nearest to `mm`.
    ///
    /// # Errors
    ///
    /// Returns [`CoreError::NonFiniteCoordinate`] if `mm` is NaN or infinite.
    /// Returns [`CoreError::CoordinateOutOfRange`] if `|mm|` exceeds [`MAX_ABS_MM`].
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::Coord;
    ///
    /// let width = Coord::from_mm(0.42)?;
    /// assert_eq!(width.units(), 420_000);
    /// assert!(Coord::from_mm(f64::NAN).is_err());
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    pub fn from_mm(mm: f64) -> Result<Self, CoreError> {
        if !mm.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { value_mm: mm });
        }
        if mm.abs() > MAX_ABS_MM {
            return Err(CoreError::CoordinateOutOfRange {
                value_mm: mm,
                max_abs_mm: MAX_ABS_MM,
            });
        }
        // `as` casts never panic in Rust. The range check above bounds the
        // product to +/-10^12, far inside `i64`, so no truncation can happen.
        #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
        let units = (mm * UNITS_PER_MM as f64).round() as i64;
        Ok(Self(units))
    }

    /// The raw value in nanometre units.
    ///
    /// # Returns
    ///
    /// Distance in nanometres.
    #[must_use]
    pub const fn units(self) -> i64 {
        self.0
    }

    /// Convert back to millimetres.
    ///
    /// # Returns
    ///
    /// Distance in millimetres. Exact for every coordinate made by
    /// [`Coord::from_mm`], since those stay below 2^53 units.
    #[must_use]
    pub fn to_mm(self) -> f64 {
        #[allow(clippy::cast_precision_loss)]
        let mm = self.0 as f64 / UNITS_PER_MM as f64;
        mm
    }
}

/// A point in the XY plane of one layer.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct Point2 {
    /// X position.
    pub x: Coord,
    /// Y position.
    pub y: Coord,
}

impl Point2 {
    /// Build a point from two coordinates.
    ///
    /// # Arguments
    ///
    /// * `x` - X position.
    /// * `y` - Y position.
    ///
    /// # Returns
    ///
    /// The point `(x, y)`.
    #[must_use]
    pub const fn new(x: Coord, y: Coord) -> Self {
        Self { x, y }
    }

    /// Build a point from millimetre positions.
    ///
    /// # Arguments
    ///
    /// * `x_mm` - X position in millimetres.
    /// * `y_mm` - Y position in millimetres.
    ///
    /// # Returns
    ///
    /// The point nearest to `(x_mm, y_mm)`.
    ///
    /// # Errors
    ///
    /// Returns the [`CoreError`] from [`Coord::from_mm`] for the first axis
    /// that fails to convert.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::Point2;
    ///
    /// let p = Point2::from_mm(110.0, 110.0)?;
    /// assert_eq!(p.x.to_mm(), 110.0);
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    pub fn from_mm(x_mm: f64, y_mm: f64) -> Result<Self, CoreError> {
        // `?` returns early with the error if the conversion fails, like a
        // Python exception propagating, but visible in the signature.
        Ok(Self::new(Coord::from_mm(x_mm)?, Coord::from_mm(y_mm)?))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn from_mm_scales_to_nanometres() {
        let coord = Coord::from_mm(1.5).expect("1.5 mm is in range");

        assert_eq!(coord.units(), 1_500_000);
    }

    #[test]
    fn from_mm_rounds_to_nearest_unit() {
        let up = Coord::from_mm(0.000_000_6).expect("in range");
        let down = Coord::from_mm(-0.000_000_4).expect("in range");

        assert_eq!(up.units(), 1);
        assert_eq!(down.units(), 0);
    }

    #[test]
    fn round_trip_is_exact_for_whole_nanometres() {
        let values_mm = [0.0, 0.42, -12.345_678, 256.0, MAX_ABS_MM, -MAX_ABS_MM];

        for mm in values_mm {
            let coord = Coord::from_mm(mm).expect("in range");

            assert!(
                (coord.to_mm() - mm).abs() < 1e-9,
                "{mm} mm did not round-trip"
            );
        }
    }

    #[test]
    fn from_mm_rejects_non_finite() {
        for mm in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let result = Coord::from_mm(mm);

            assert!(matches!(result, Err(CoreError::NonFiniteCoordinate { .. })));
        }
    }

    #[test]
    fn from_mm_rejects_out_of_range() {
        let result = Coord::from_mm(MAX_ABS_MM * 2.0);

        assert_eq!(
            result,
            Err(CoreError::CoordinateOutOfRange {
                value_mm: MAX_ABS_MM * 2.0,
                max_abs_mm: MAX_ABS_MM,
            })
        );
    }

    #[test]
    fn from_units_and_units_are_inverse() {
        let coord = Coord::from_units(-42);

        assert_eq!(coord.units(), -42);
    }

    #[test]
    fn point_from_mm_converts_both_axes() {
        let point = Point2::from_mm(1.0, -2.0).expect("in range");

        assert_eq!(
            point,
            Point2::new(Coord::from_units(1_000_000), Coord::from_units(-2_000_000))
        );
    }

    #[test]
    fn point_from_mm_reports_failing_axis() {
        let result = Point2::from_mm(0.0, f64::NAN);

        assert!(matches!(result, Err(CoreError::NonFiniteCoordinate { .. })));
    }
}
