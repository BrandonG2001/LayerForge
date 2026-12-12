//! The orbit camera of the 3D view: it circles a target point on a sphere,
//! with Z up as on the printer.

use layerforge_core::glam::camera::rh::proj::directx::perspective;
use layerforge_core::glam::camera::rh::view::look_at_mat4;
use layerforge_core::glam::{Mat4, Vec2, Vec3, Vec4};

use crate::pick::Ray;

/// Vertical field of view, in radians (45 degrees).
const FIELD_OF_VIEW: f32 = std::f32::consts::FRAC_PI_4;
/// How far the camera may tilt above or below the target, in radians: just
/// short of straight up or down, where the view would flip.
const PITCH_LIMIT: f32 = 1.55;
/// Radians turned per point of mouse drag.
const ORBIT_SPEED: f32 = 0.008;
/// How fast scrolling zooms: the distance shrinks by `exp(-ZOOM_SPEED)`
/// per point scrolled.
const ZOOM_SPEED: f32 = 0.002;
/// The nearest and farthest the camera may get from its target, in mm.
const DISTANCE_RANGE: (f32, f32) = (5.0, 20_000.0);

/// A camera looking at `target` from `distance` mm away, turned `yaw`
/// radians about Z and tilted `pitch` radians above the XY plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrbitCamera {
    target: Vec3,
    yaw: f32,
    pitch: f32,
    distance: f32,
}

impl Default for OrbitCamera {
    /// Looking at the middle of a 220 mm bed from the front, above.
    fn default() -> Self {
        let mut camera = Self {
            target: Vec3::ZERO,
            yaw: -std::f32::consts::FRAC_PI_2,
            pitch: 0.6,
            distance: 1.0,
        };
        camera.frame(Vec3::ZERO, Vec3::new(220.0, 220.0, 0.0));
        camera
    }
}

impl OrbitCamera {
    /// The point the camera looks at, in mm.
    #[must_use]
    pub fn target(&self) -> Vec3 {
        self.target
    }

    /// How far the camera is from its target, in mm.
    #[must_use]
    pub fn distance(&self) -> f32 {
        self.distance
    }

    /// Where the camera is, in mm.
    #[must_use]
    pub fn eye(&self) -> Vec3 {
        let (sin_pitch, cos_pitch) = self.pitch.sin_cos();
        let (sin_yaw, cos_yaw) = self.yaw.sin_cos();
        self.target + self.distance * Vec3::new(cos_pitch * cos_yaw, cos_pitch * sin_yaw, sin_pitch)
    }

    /// The matrix taking world positions in mm to clip space.
    ///
    /// # Arguments
    ///
    /// * `aspect` - The view's width divided by its height.
    ///
    /// # Returns
    ///
    /// Projection times view, for wgpu's 0 to 1 depth range.
    #[must_use]
    pub fn view_projection(&self, aspect: f32) -> Mat4 {
        // Near and far follow the distance so depth precision stays even
        // whether the camera is close in or far out.
        let projection = perspective(
            FIELD_OF_VIEW,
            aspect.max(f32::EPSILON),
            self.distance * 0.01,
            self.distance * 100.0,
        );
        projection * look_at_mat4(self.eye(), self.target, Vec3::Z)
    }

    /// The ray from the camera through a point of the view.
    ///
    /// # Arguments
    ///
    /// * `point` - The point as fractions of the view: (0, 0) top left,
    ///   (1, 1) bottom right.
    /// * `aspect` - The view's width divided by its height.
    ///
    /// # Returns
    ///
    /// A ray from the near plane, in mm.
    #[must_use]
    pub fn ray(&self, point: Vec2, aspect: f32) -> Ray {
        let inverse = self.view_projection(aspect).inverse();
        let device = Vec2::new(point.x * 2.0 - 1.0, 1.0 - point.y * 2.0);
        let near = inverse.project_point3(device.extend(0.0));
        let far = inverse.project_point3(device.extend(1.0));
        Ray {
            origin: near,
            direction: far - near,
        }
    }

    /// Where a point shows in the view.
    ///
    /// # Arguments
    ///
    /// * `point` - A position in mm.
    /// * `aspect` - The view's width divided by its height.
    ///
    /// # Returns
    ///
    /// The point as fractions of the view, as [`OrbitCamera::ray`] takes
    /// them (outside 0 to 1 when off screen), or `None` when it is behind
    /// the camera.
    #[must_use]
    pub fn project(&self, point: Vec3, aspect: f32) -> Option<Vec2> {
        let clip = self.view_projection(aspect) * Vec4::from((point, 1.0));
        (clip.w > f32::EPSILON).then(|| {
            let device = clip.truncate() / clip.w;
            Vec2::new(f32::midpoint(device.x, 1.0), f32::midpoint(1.0, -device.y))
        })
    }

    /// Turn round the target, as when dragging with the left button.
    ///
    /// # Arguments
    ///
    /// * `drag` - Mouse movement in points; right turns the view right and
    ///   down tilts it to look from higher up.
    pub fn orbit(&mut self, drag: Vec2) {
        self.yaw -= drag.x * ORBIT_SPEED;
        self.pitch = (self.pitch + drag.y * ORBIT_SPEED).clamp(-PITCH_LIMIT, PITCH_LIMIT);
    }

    /// Slide the target across the screen, as when dragging with the right
    /// or middle button: the point under the mouse stays under it.
    ///
    /// # Arguments
    ///
    /// * `drag` - Mouse movement in points.
    /// * `view_height` - The view's height in points.
    pub fn pan(&mut self, drag: Vec2, view_height: f32) {
        let forward = (self.target - self.eye()).normalize();
        let right = forward.cross(Vec3::Z).normalize();
        let up = right.cross(forward);
        // Millimetres per point at the target's depth.
        let scale = 2.0 * self.distance * (FIELD_OF_VIEW / 2.0).tan() / view_height.max(1.0);
        self.target += (up * drag.y - right * drag.x) * scale;
    }

    /// Move towards or away from the target, as when scrolling.
    ///
    /// # Arguments
    ///
    /// * `scroll` - Scroll amount in points; positive moves closer.
    pub fn zoom(&mut self, scroll: f32) {
        self.distance = (self.distance * (-scroll * ZOOM_SPEED).exp())
            .clamp(DISTANCE_RANGE.0, DISTANCE_RANGE.1);
    }

    /// Aim at the middle of a box and back off until all of it is in view,
    /// keeping the current direction.
    ///
    /// # Arguments
    ///
    /// * `min` - The box's lowest corner, in mm.
    /// * `max` - The box's highest corner, in mm.
    pub fn frame(&mut self, min: Vec3, max: Vec3) {
        let radius = (max - min).length() / 2.0;
        self.target = (min + max) / 2.0;
        self.distance =
            (radius / (FIELD_OF_VIEW / 2.0).sin()).clamp(DISTANCE_RANGE.0, DISTANCE_RANGE.1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn clip(camera: &OrbitCamera, point: Vec3) -> Vec3 {
        let clip = camera.view_projection(1.0) * Vec4::from((point, 1.0));
        clip.truncate() / clip.w
    }

    #[test]
    fn the_target_is_in_the_middle_of_the_view() {
        let camera = OrbitCamera::default();

        let centre = clip(&camera, camera.target());

        assert!(centre.x.abs() < 1e-5 && centre.y.abs() < 1e-5);
        assert!((0.0..1.0).contains(&centre.z));
    }

    #[test]
    fn a_framed_box_fits_in_the_view() {
        let mut camera = OrbitCamera::default();
        let (min, max) = (Vec3::new(10.0, 20.0, 0.0), Vec3::new(60.0, 40.0, 30.0));

        camera.frame(min, max);

        for corner in 0..8 {
            let point = Vec3::select(
                layerforge_core::glam::BVec3::new(
                    corner & 1 != 0,
                    corner & 2 != 0,
                    corner & 4 != 0,
                ),
                max,
                min,
            );
            let projected = clip(&camera, point);
            assert!(
                projected.x.abs() <= 1.0 && projected.y.abs() <= 1.0,
                "{point} off screen"
            );
        }
    }

    #[test]
    fn a_ray_through_a_projected_point_passes_through_it() {
        let camera = OrbitCamera::default();
        let point = Vec3::new(40.0, 150.0, 12.0);

        let on_screen = camera.project(point, 1.5).expect("the point is in front");
        let ray = camera.ray(on_screen, 1.5);

        let nearest = ray.origin
            + ray.direction * (point - ray.origin).dot(ray.direction)
                / ray.direction.length_squared();
        assert!(
            nearest.distance(point) < 1e-2,
            "missed by {}",
            nearest.distance(point)
        );
        assert!(
            camera
                .project(camera.eye() * 2.0 - camera.target(), 1.5)
                .is_none()
        );
    }

    #[test]
    fn orbiting_keeps_the_distance_and_stops_short_of_the_pole() {
        let mut camera = OrbitCamera::default();
        let distance = camera.distance();

        camera.orbit(Vec2::new(120.0, 10_000.0));

        assert!((camera.eye().distance(camera.target()) - distance).abs() < 1e-3);
        assert!(camera.eye().z < camera.target().z + distance);
    }

    #[test]
    fn panning_moves_the_target_across_the_view_only() {
        let mut camera = OrbitCamera::default();
        let before = camera.target();
        let forward = (camera.target() - camera.eye()).normalize();

        camera.pan(Vec2::new(40.0, -25.0), 600.0);

        let moved = camera.target() - before;
        assert!(moved.length() > 1.0);
        assert!(moved.dot(forward).abs() < 1e-3);
    }

    #[test]
    fn scrolling_up_moves_closer_within_limits() {
        let mut camera = OrbitCamera::default();
        let distance = camera.distance();

        camera.zoom(100.0);
        assert!(camera.distance() < distance);

        camera.zoom(1e6);
        assert!((camera.distance() - DISTANCE_RANGE.0).abs() < f32::EPSILON);
    }
}
