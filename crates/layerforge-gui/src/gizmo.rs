//! The handles drawn round the selected object to move, turn and scale it,
//! and what dragging them does.
//!
//! Handles lie on the bed at the bottom of the object: two arrows to move
//! along X or Y, a ring to turn about the vertical, and a square to scale.
//! Dragging the object itself moves it freely across the bed.

use eframe::egui::{Color32, Painter, Pos2, Shape, Stroke, pos2, vec2};
use layerforge_core::Aabb;
use layerforge_core::glam::{Vec2, Vec3};

use crate::placement::{Placement, SCALE_RANGE};

/// How close to a handle, in points, a press must be to grab it.
const GRAB_DISTANCE: f32 = 8.0;
/// Points on the drawn and tested turning ring.
const RING_POINTS: usize = 64;
/// The handles reach this far past the object, in mm.
const MARGIN: f32 = 5.0;

/// What dragging the selected object's handles does.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Tool {
    /// Arrows along X and Y.
    #[default]
    Move,
    /// A ring about the vertical.
    Rotate,
    /// A square at the ring's corner, scaling evenly.
    Scale,
}

impl Tool {
    /// Every tool, in toolbar order.
    pub const ALL: [Self; 3] = [Self::Move, Self::Rotate, Self::Scale];

    /// The tool's name as the toolbar shows it.
    ///
    /// # Returns
    ///
    /// A short label with its key, such as `"Move (M)"`.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Move => "Move (M)",
            Self::Rotate => "Rotate (R)",
            Self::Scale => "Scale (S)",
        }
    }
}

/// The part of the gizmo, or of the object, being dragged.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Handle {
    /// The object itself: moves it anywhere on the bed.
    Body,
    /// The X arrow: moves along X only.
    AxisX,
    /// The Y arrow: moves along Y only.
    AxisY,
    /// The ring: turns about the vertical.
    Ring,
    /// The square: scales evenly.
    Corner,
}

impl Handle {
    /// The handle's colour, brighter while hovered or dragged.
    fn colour(self, active: bool) -> Color32 {
        let colour = match self {
            Self::AxisX => Color32::from_rgb(220, 60, 60),
            Self::AxisY => Color32::from_rgb(60, 190, 80),
            Self::Ring => Color32::from_rgb(60, 140, 230),
            Self::Corner | Self::Body => Color32::from_rgb(230, 190, 40),
        };
        if active {
            colour.lerp_to_gamma(Color32::WHITE, 0.4)
        } else {
            colour
        }
    }
}

/// The handles round one placed object.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gizmo {
    /// The middle of the bottom of the object, where the handles start.
    pub centre: Vec3,
    /// How far the handles reach from the centre, in mm.
    pub radius: f32,
}

impl Gizmo {
    /// Handles sized to an object.
    ///
    /// # Arguments
    ///
    /// * `bounds` - The object's box where it stands now.
    ///
    /// # Returns
    ///
    /// Handles reaching a little past the object's widest side.
    #[must_use]
    pub fn new(bounds: &Aabb) -> Self {
        let centre = bounds.center();
        let size = bounds.size();
        Self {
            centre: Vec3::new(centre.x, centre.y, bounds.min.z),
            radius: size.x.max(size.y) / 2.0 * std::f32::consts::SQRT_2 + MARGIN,
        }
    }

    /// The tool's handles as lines through points in mm; a handle of one
    /// point is a square.
    fn handles(&self, tool: Tool) -> Vec<(Handle, Vec<Vec3>)> {
        let Self { centre, radius } = *self;
        match tool {
            Tool::Move => vec![
                (Handle::AxisX, vec![centre, centre + Vec3::X * radius]),
                (Handle::AxisY, vec![centre, centre + Vec3::Y * radius]),
            ],
            Tool::Rotate => {
                let ring = (0..=RING_POINTS)
                    .map(|step| {
                        // `as f32` of a count below 100 is exact.
                        #[allow(clippy::cast_precision_loss)]
                        let angle = std::f32::consts::TAU * step as f32 / RING_POINTS as f32;
                        centre + radius * Vec3::new(angle.cos(), angle.sin(), 0.0)
                    })
                    .collect();
                vec![(Handle::Ring, ring)]
            }
            Tool::Scale => {
                let corner = centre + radius * Vec3::new(1.0, -1.0, 0.0).normalize();
                vec![(Handle::Corner, vec![corner])]
            }
        }
    }

    /// The handle under the pointer.
    ///
    /// # Arguments
    ///
    /// * `tool` - The tool whose handles are shown.
    /// * `project` - Where a point in mm shows on screen, or `None` behind
    ///   the camera.
    /// * `pointer` - The pointer on screen.
    ///
    /// # Returns
    ///
    /// The nearest handle within grabbing distance.
    pub fn handle_at(
        &self,
        tool: Tool,
        project: impl Fn(Vec3) -> Option<Pos2>,
        pointer: Pos2,
    ) -> Option<Handle> {
        self.handles(tool)
            .into_iter()
            .filter_map(|(handle, points)| {
                let screen: Vec<Pos2> = points.into_iter().filter_map(&project).collect();
                let distance = match screen.as_slice() {
                    [point] => point.distance(pointer),
                    _ => screen
                        .windows(2)
                        .map(|pair| segment_distance(pointer, pair[0], pair[1]))
                        .fold(f32::INFINITY, f32::min),
                };
                (distance <= GRAB_DISTANCE).then_some((handle, distance))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(handle, _)| handle)
    }

    /// Draw the tool's handles.
    ///
    /// # Arguments
    ///
    /// * `tool` - The tool whose handles to draw.
    /// * `painter` - Where to draw, clipped to the 3D view.
    /// * `project` - Where a point in mm shows on screen.
    /// * `active` - The hovered or dragged handle, drawn brighter.
    pub fn paint(
        &self,
        tool: Tool,
        painter: &Painter,
        project: impl Fn(Vec3) -> Option<Pos2>,
        active: Option<Handle>,
    ) {
        for (handle, points) in self.handles(tool) {
            let lit = active == Some(handle);
            let colour = handle.colour(lit);
            let screen: Vec<Pos2> = points.into_iter().filter_map(&project).collect();
            match screen.as_slice() {
                [point] => {
                    let half = if lit { 7.0 } else { 6.0 };
                    painter.rect_filled(
                        eframe::egui::Rect::from_center_size(*point, vec2(half, half) * 2.0),
                        1.0,
                        colour,
                    );
                }
                [.., tip] if handle != Handle::Ring => {
                    painter.add(Shape::line(
                        screen.clone(),
                        Stroke::new(if lit { 4.0 } else { 3.0 }, colour),
                    ));
                    painter.circle_filled(*tip, if lit { 7.0 } else { 6.0 }, colour);
                }
                _ => {
                    painter.add(Shape::line(
                        screen,
                        Stroke::new(if lit { 4.0 } else { 3.0 }, colour),
                    ));
                }
            }
        }
    }
}

/// A drag of a handle under way.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Drag {
    /// The object being dragged.
    pub object: usize,
    /// What was grabbed.
    pub handle: Handle,
    /// The object's placement when the drag began.
    pub start: Placement,
    /// Where the drag began, on the horizontal plane the drag follows.
    pub grab: Vec3,
    /// The gizmo's centre when the drag began: what turning and scaling
    /// measure from.
    pub centre: Vec3,
}

impl Drag {
    /// The height of the horizontal plane the pointer is followed on: the
    /// grab point's.
    #[must_use]
    pub fn height(&self) -> f32 {
        self.grab.z
    }

    /// The placement with the pointer at a new point of the plane.
    ///
    /// # Arguments
    ///
    /// * `point` - Where the pointer's ray meets the plane at
    ///   [`Drag::height`].
    ///
    /// # Returns
    ///
    /// The object's new placement.
    #[must_use]
    pub fn placement(&self, point: Vec3) -> Placement {
        let moved = (point - self.grab).truncate();
        let mut placement = self.start;
        match self.handle {
            Handle::Body => placement.offset += moved.extend(0.0),
            Handle::AxisX => placement.offset.x += moved.x,
            Handle::AxisY => placement.offset.y += moved.y,
            Handle::Ring => {
                let angle = |at: Vec3| {
                    let arm: Vec2 = (at - self.centre).truncate();
                    arm.y.atan2(arm.x)
                };
                placement.angle = wrap_angle(self.start.angle + angle(point) - angle(self.grab));
            }
            Handle::Corner => {
                let reach = |at: Vec3| (at - self.centre).truncate().length();
                let ratio = reach(point) / reach(self.grab).max(f32::EPSILON);
                placement.scale = (self.start.scale * ratio).clamp(SCALE_RANGE.0, SCALE_RANGE.1);
            }
        }
        placement
    }
}

/// An angle brought into -pi to pi.
fn wrap_angle(angle: f32) -> f32 {
    (angle + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI
}

/// The distance from a point to a line segment, on screen.
fn segment_distance(point: Pos2, start: Pos2, end: Pos2) -> f32 {
    let along = end - start;
    let length_squared = along.length_sq();
    let t = if length_squared > 0.0 {
        ((point - start).dot(along) / length_squared).clamp(0.0, 1.0)
    } else {
        0.0
    };
    point.distance(start + along * t)
}

/// Screen position from a point of the view given as fractions, as the
/// camera's projection gives it.
///
/// # Arguments
///
/// * `rect` - The view on screen.
/// * `fraction` - (0, 0) top left to (1, 1) bottom right.
///
/// # Returns
///
/// The screen position.
#[must_use]
pub fn to_screen(rect: eframe::egui::Rect, fraction: Vec2) -> Pos2 {
    pos2(
        rect.min.x + fraction.x * rect.width(),
        rect.min.y + fraction.y * rect.height(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drag(handle: Handle) -> Drag {
        Drag {
            object: 0,
            handle,
            start: Placement::default(),
            grab: Vec3::new(10.0, 0.0, 0.0),
            centre: Vec3::ZERO,
        }
    }

    /// Straight down onto the bed, 1 mm to 1 point, origin at (500, 500).
    /// An `Option` because handle tests take the camera's projection,
    /// which can miss.
    #[allow(clippy::unnecessary_wraps)]
    fn top_down(point: Vec3) -> Option<Pos2> {
        Some(pos2(500.0 + point.x, 500.0 - point.y))
    }

    #[test]
    fn the_handles_reach_past_the_widest_side() {
        let gizmo = Gizmo::new(&Aabb {
            min: Vec3::new(0.0, 0.0, 2.0),
            max: Vec3::new(20.0, 10.0, 30.0),
        });

        assert_eq!(gizmo.centre, Vec3::new(10.0, 5.0, 2.0));
        assert!((gizmo.radius - (10.0 * std::f32::consts::SQRT_2 + MARGIN)).abs() < 1e-5);
    }

    #[test]
    fn the_handle_under_the_pointer_is_grabbed() {
        let gizmo = Gizmo {
            centre: Vec3::ZERO,
            radius: 50.0,
        };

        assert_eq!(
            gizmo.handle_at(Tool::Move, top_down, pos2(540.0, 503.0)),
            Some(Handle::AxisX)
        );
        assert_eq!(
            gizmo.handle_at(Tool::Move, top_down, pos2(502.0, 470.0)),
            Some(Handle::AxisY)
        );
        assert_eq!(
            gizmo.handle_at(Tool::Move, top_down, pos2(530.0, 470.0)),
            None
        );
        assert_eq!(
            gizmo.handle_at(Tool::Rotate, top_down, pos2(500.0, 551.0)),
            Some(Handle::Ring)
        );
        assert_eq!(
            gizmo.handle_at(Tool::Rotate, top_down, pos2(500.0, 520.0)),
            None
        );
        let corner = 50.0 / std::f32::consts::SQRT_2;
        let at_corner = pos2(500.0 + corner, 500.0 + corner);
        assert_eq!(
            gizmo.handle_at(Tool::Scale, top_down, at_corner),
            Some(Handle::Corner)
        );
    }

    #[test]
    fn moving_follows_the_pointer_or_one_axis() {
        let to = Vec3::new(13.0, 4.0, 0.0);

        assert_eq!(
            drag(Handle::Body).placement(to).offset,
            Vec3::new(3.0, 4.0, 0.0)
        );
        assert_eq!(
            drag(Handle::AxisX).placement(to).offset,
            Vec3::new(3.0, 0.0, 0.0)
        );
        assert_eq!(
            drag(Handle::AxisY).placement(to).offset,
            Vec3::new(0.0, 4.0, 0.0)
        );
    }

    #[test]
    fn the_ring_turns_by_the_pointer_angle_about_the_centre() {
        let turned = drag(Handle::Ring).placement(Vec3::new(0.0, 10.0, 0.0));

        assert!((turned.angle - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
        let quarter = std::f32::consts::FRAC_PI_2;
        assert!((wrap_angle(5.0 * quarter) - quarter).abs() < 1e-5);
    }

    #[test]
    fn the_corner_scales_by_the_reach_within_limits() {
        assert!(
            (drag(Handle::Corner)
                .placement(Vec3::new(0.0, 25.0, 0.0))
                .scale
                - 2.5)
                .abs()
                < 1e-5
        );
        assert!((drag(Handle::Corner).placement(Vec3::ZERO).scale - SCALE_RANGE.0).abs() < 1e-6);
    }

    #[test]
    fn a_point_is_measured_to_the_nearest_point_of_a_segment() {
        let (start, end) = (pos2(0.0, 0.0), pos2(10.0, 0.0));

        assert!((segment_distance(pos2(5.0, 3.0), start, end) - 3.0).abs() < 1e-6);
        assert!((segment_distance(pos2(13.0, 4.0), start, end) - 5.0).abs() < 1e-6);
        assert!((segment_distance(pos2(3.0, 4.0), start, start) - 5.0).abs() < 1e-6);
    }
}
