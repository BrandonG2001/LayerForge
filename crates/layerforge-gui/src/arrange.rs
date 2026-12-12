//! Laying objects out on the bed so none overlap: shelf packing of their
//! footprints, tallest-first, with the whole layout centred on the bed.
//!
//! Each footprint is the rectangle the object covers seen from above.
//! Rows ("shelves") fill left to right; a footprint that does not fit in
//! the row starts a new row above it. Sorting by depth first keeps each
//! row's wasted space small; it runs in O(n log n).

use layerforge_core::glam::Vec2;

/// Room left between objects, in mm.
pub const SPACING: f32 = 6.0;

/// Where packed footprints go.
#[derive(Debug, Clone, PartialEq)]
pub struct Layout {
    /// Each footprint's lowest corner (min X, min Y) on the bed, in the
    /// order the sizes were given.
    pub corners: Vec<Vec2>,
    /// Whether every footprint lies on the bed.
    pub fits: bool,
}

/// Pack footprints onto a bed.
///
/// # Arguments
///
/// * `sizes` - Each footprint's width (X) and depth (Y) in mm.
/// * `bed` - The bed's `[low_x, low_y, high_x, high_y]` in mm.
/// * `spacing` - Room to leave between footprints, in mm.
///
/// # Returns
///
/// The layout, centred on the bed. When the footprints do not all fit,
/// the rows run past the bed's edges and `fits` is false.
///
/// # Examples
///
/// ```
/// use layerforge_core::glam::Vec2;
/// use layerforge_gui::arrange::arrange;
///
/// let layout = arrange(&[Vec2::splat(20.0), Vec2::splat(20.0)], [0.0, 0.0, 100.0, 100.0], 10.0);
/// assert!(layout.fits);
/// // Side by side, 50 mm wide in all, centred.
/// assert_eq!(layout.corners, vec![Vec2::new(25.0, 40.0), Vec2::new(55.0, 40.0)]);
/// ```
#[must_use]
pub fn arrange(sizes: &[Vec2], bed: [f64; 4], spacing: f32) -> Layout {
    // A bed is at most a few metres across, well inside f32's precision.
    #[allow(clippy::cast_possible_truncation)]
    let [low_x, low_y, high_x, high_y] = bed.map(|side| side as f32);
    let bed_size = Vec2::new(high_x - low_x, high_y - low_y);
    let mut order: Vec<usize> = (0..sizes.len()).collect();
    order.sort_by(|&a, &b| {
        sizes[b]
            .y
            .total_cmp(&sizes[a].y)
            .then(sizes[b].x.total_cmp(&sizes[a].x))
    });

    let mut corners = vec![Vec2::ZERO; sizes.len()];
    let (mut cursor, mut row_depth, mut extent) = (Vec2::ZERO, 0.0_f32, Vec2::ZERO);
    for index in order {
        let size = sizes[index];
        if cursor.x > 0.0 && cursor.x + size.x > bed_size.x {
            cursor = Vec2::new(0.0, cursor.y + row_depth + spacing);
            row_depth = 0.0;
        }
        corners[index] = cursor;
        extent = extent.max(cursor + size);
        row_depth = row_depth.max(size.y);
        cursor.x += size.x + spacing;
    }

    let shift = Vec2::new(low_x, low_y) + (bed_size - extent) / 2.0;
    for corner in &mut corners {
        *corner += shift;
    }
    Layout {
        corners,
        fits: extent.x <= bed_size.x && extent.y <= bed_size.y,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BED: [f64; 4] = [0.0, 0.0, 220.0, 220.0];

    fn overlap(sizes: &[Vec2], corners: &[Vec2]) -> bool {
        (0..sizes.len()).any(|a| {
            (a + 1..sizes.len()).any(|b| {
                let (a_max, b_max) = (corners[a] + sizes[a], corners[b] + sizes[b]);
                corners[a].x < b_max.x
                    && corners[b].x < a_max.x
                    && corners[a].y < b_max.y
                    && corners[b].y < a_max.y
            })
        })
    }

    #[test]
    fn many_objects_fill_rows_without_overlapping_and_stay_on_the_bed() {
        let sizes: Vec<Vec2> = (0..12_u8)
            .map(|index| {
                Vec2::new(
                    20.0 + f32::from(index % 4) * 5.0,
                    15.0 + f32::from(index % 3) * 10.0,
                )
            })
            .collect();

        let layout = arrange(&sizes, BED, SPACING);

        assert!(layout.fits);
        assert!(!overlap(&sizes, &layout.corners));
        for (corner, size) in layout.corners.iter().zip(&sizes) {
            assert!(corner.min_element() >= 0.0 && (*corner + *size).max_element() <= 220.0);
        }
    }

    #[test]
    fn the_layout_is_centred_and_spaced() {
        let layout = arrange(&[Vec2::new(40.0, 10.0), Vec2::new(30.0, 20.0)], BED, 10.0);

        // The deeper footprint comes first; together 80 x 20 mm, centred.
        assert_eq!(layout.corners[1], Vec2::new(70.0, 100.0));
        assert_eq!(layout.corners[0], Vec2::new(110.0, 100.0));
    }

    #[test]
    fn a_wide_footprint_starts_a_new_row_and_too_many_do_not_fit() {
        let wide = arrange(
            &[Vec2::new(150.0, 10.0), Vec2::new(150.0, 10.0)],
            BED,
            SPACING,
        );
        assert!(wide.fits);
        assert_eq!(wide.corners[0].x, wide.corners[1].x);
        assert!((wide.corners[1].y - wide.corners[0].y).abs() >= 10.0);

        let crowded = arrange(&[Vec2::splat(100.0); 9], BED, SPACING);
        assert!(!crowded.fits);
        assert!(!overlap(&[Vec2::splat(100.0); 9], &crowded.corners));
    }

    #[test]
    fn nothing_to_arrange_fits() {
        assert_eq!(
            arrange(&[], BED, SPACING),
            Layout {
                corners: Vec::new(),
                fits: true
            }
        );
    }
}
