use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::Vec3;

use super::{CameraPreset, Studio3DState};

/// Default 3D look-at pivot framing engine block, intake, and exhaust assembly.
pub const DEFAULT_TARGET: Vec3 = Vec3::new(0.45, 0.08, 0.0);

/// Fixed virtual camera distance used with zoom-scaled FOV so zooming never clips near geometry.
pub const BASE_CAM_DIST: f32 = 7.8;

pub const MIN_ZOOM: f32 = 0.35;
pub const MAX_ZOOM: f32 = 4.0;
pub const MIN_PROJECTION_DENOM: f32 = 0.05;
pub const MIN_PITCH_RAD: f32 = -1.45;
pub const MAX_PITCH_RAD: f32 = 1.52;

/// Right-handed orthonormal camera basis vectors in world coordinates.
///
/// - `right`: screen `+X` (rightward)
/// - `up`: screen `-Y` (upward in world, flipped when mapping to egui downward `+Y`)
/// - `forward`: viewing direction into the screen (`right.cross(up)`)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraBasis {
    pub right: Vec3,
    pub up: Vec3,
    pub forward: Vec3,
}

/// Deterministic 3D perspective camera built from `(yaw, pitch, zoom, pan_x, pan_y)`.
#[derive(Debug, Clone, Copy)]
pub struct Camera3D {
    pub yaw: f32,
    pub pitch: f32,
    pub zoom: f32,
    pub pan_x: f32,
    pub pan_y: f32,
    pub target: Vec3,
    pub cam_dist: f32,
}

impl Camera3D {
    /// Returns canonical `(yaw, pitch)` angles in radians for each `CameraPreset`.
    pub fn preset_angles(preset: CameraPreset) -> (f32, f32) {
        match preset {
            CameraPreset::Iso => (-0.52, 0.38),
            CameraPreset::Front => (FRAC_PI_2, 0.08),
            CameraPreset::Side => (0.0, 0.04),
            CameraPreset::Top => (0.0, 1.50),
        }
    }

    /// Constructs a sanitized `Camera3D` snapshot from `Studio3DState`.
    pub fn from_state(state: &Studio3DState) -> Self {
        let yaw = if state.yaw.is_finite() {
            wrap_angle_rad(state.yaw)
        } else {
            -0.52
        };
        let pitch = if state.pitch.is_finite() {
            state.pitch.clamp(MIN_PITCH_RAD, MAX_PITCH_RAD)
        } else {
            0.38
        };
        let zoom = if state.zoom.is_finite() {
            state.zoom.clamp(MIN_ZOOM, MAX_ZOOM)
        } else {
            1.0
        };
        let pan_x = if state.pan_x.is_finite() {
            state.pan_x
        } else {
            0.0
        };
        let pan_y = if state.pan_y.is_finite() {
            state.pan_y
        } else {
            0.0
        };

        Self {
            yaw,
            pitch,
            zoom,
            pan_x,
            pan_y,
            target: DEFAULT_TARGET,
            cam_dist: BASE_CAM_DIST,
        }
    }

    /// Computes deterministic orthonormal `(right, up, forward)` vectors from `(yaw, pitch)`.
    #[inline]
    pub fn basis(&self) -> CameraBasis {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();

        let right = Vec3::new(cy, 0.0, -sy);
        let up = Vec3::new(sy * sp, cp, cy * sp);
        let forward = Vec3::new(sy * cp, -sp, cy * cp);

        CameraBasis { right, up, forward }
    }

    /// Projects a world point onto `rect`, returning `(screen_pos, z_cam, scale)`.
    ///
    /// Guards `denom > 0.05` so vertices behind or too close to the camera plane clip safely
    /// without division-by-zero, `NaN`, or `Inf`.
    #[inline]
    pub fn project_3d(&self, world: Vec3, rect: egui::Rect) -> Option<(egui::Pos2, f32, f32)> {
        if !world.is_finite()
            || !rect.min.is_finite()
            || !rect.max.is_finite()
            || rect.width() < 1.0
            || rect.height() < 1.0
        {
            return None;
        }

        let b = self.basis();
        let d = world - self.target;
        let denom = self.cam_dist + d.dot(b.forward);
        if !denom.is_finite() || denom <= MIN_PROJECTION_DENOM {
            return None;
        }

        let fov = rect.width().min(rect.height()) * 1.12 * self.zoom.clamp(MIN_ZOOM, MAX_ZOOM);
        let scale = fov / denom;
        if !scale.is_finite() || scale <= 0.0 {
            return None;
        }

        let x_cam = d.dot(b.right);
        let y_cam = d.dot(b.up);
        let sx = rect.center().x + self.pan_x + x_cam * scale;
        let sy = rect.center().y + self.pan_y - y_cam * scale;

        if !sx.is_finite() || !sy.is_finite() {
            return None;
        }

        Some((egui::pos2(sx, sy), denom, scale))
    }

    /// Exact camera-plane transpose drag: converts screen pointer delta `(dx_px, dy_px)` back
    /// into 3D world displacement `d_world` lying strictly in the camera `(right, up)` plane
    /// scaled by the exact perspective factor at `node_world`'s depth `z_cam`.
    ///
    /// Because `d_world.dot(forward) == 0`, the node's depth `z_cam` and perspective `scale`
    /// remain invariant across the displacement, guaranteeing zero pointer drift at any angle.
    pub fn drag_node_delta(
        &self,
        node_world: Vec3,
        dx_px: f32,
        dy_px: f32,
        rect: egui::Rect,
    ) -> Vec3 {
        if !dx_px.is_finite() || !dy_px.is_finite() {
            return Vec3::ZERO;
        }
        let Some((_, _, scale)) = self.project_3d(node_world, rect) else {
            return Vec3::ZERO;
        };
        if !scale.is_finite() || scale <= 1e-4 {
            return Vec3::ZERO;
        }

        let b = self.basis();
        let move_right = dx_px / scale;
        let move_up = -dy_px / scale;
        let d_world = b.right * move_right + b.up * move_up;

        if d_world.is_finite() {
            d_world
        } else {
            Vec3::ZERO
        }
    }

    /// Projects screen delta `(dx_px, dy_px)` onto a single world axis `axis_dir` at `node_world`.
    pub fn drag_node_axis_delta(
        &self,
        node_world: Vec3,
        axis_dir: Vec3,
        dx_px: f32,
        dy_px: f32,
        rect: egui::Rect,
    ) -> f32 {
        if !dx_px.is_finite() || !dy_px.is_finite() {
            return 0.0;
        }
        let dir = axis_dir.normalize_or_zero();
        if dir.length_squared() < 0.5 {
            return 0.0;
        }
        let Some((_, denom, scale)) = self.project_3d(node_world, rect) else {
            return 0.0;
        };

        // Exact local perspective derivative d(screen_pos)/dt along `dir` at `node_world`
        let b = self.basis();
        let d = node_world - self.target;
        let df = dir.dot(b.forward);
        let vx = scale * (dir.dot(b.right) - d.dot(b.right) * df / denom);
        let vy = -scale * (dir.dot(b.up) - d.dot(b.up) * df / denom);
        let len2 = vx * vx + vy * vy;
        if !len2.is_finite() || len2 <= 1.0 {
            return 0.0;
        }

        let delta = (dx_px * vx + dy_px * vy) / len2;
        if delta.is_finite() { delta } else { 0.0 }
    }

    /// Applies mouse-drag orbit delta to `(yaw, pitch)` without touching any pipe node.
    pub fn apply_orbit_delta(state: &mut Studio3DState, dx_px: f32, dy_px: f32) {
        if dx_px.is_finite() {
            let base_yaw = if state.yaw.is_finite() {
                state.yaw
            } else {
                -0.52
            };
            state.yaw = wrap_angle_rad(base_yaw + dx_px * 0.0085);
        }
        if dy_px.is_finite() {
            let base_pitch = if state.pitch.is_finite() {
                state.pitch
            } else {
                0.38
            };
            state.pitch = (base_pitch + dy_px * 0.008).clamp(MIN_PITCH_RAD, MAX_PITCH_RAD);
        }
    }

    /// Applies viewport pan offset in screen pixels, clamped within sensible viewport limits.
    pub fn apply_pan_delta(state: &mut Studio3DState, dx_px: f32, dy_px: f32, rect: egui::Rect) {
        let max_pan_x = rect.width().max(640.0);
        let max_pan_y = rect.height().max(480.0);
        if dx_px.is_finite() {
            let base = if state.pan_x.is_finite() {
                state.pan_x
            } else {
                0.0
            };
            state.pan_x = (base + dx_px).clamp(-max_pan_x, max_pan_x);
        }
        if dy_px.is_finite() {
            let base = if state.pan_y.is_finite() {
                state.pan_y
            } else {
                0.0
            };
            state.pan_y = (base + dy_px).clamp(-max_pan_y, max_pan_y);
        }
    }

    /// Applies smooth scroll zoom clamped strictly to `0.35..=4.0`.
    pub fn apply_zoom_scroll(state: &mut Studio3DState, scroll_delta_y: f32) {
        if !scroll_delta_y.is_finite() || scroll_delta_y.abs() < 0.01 {
            return;
        }
        let current = if state.zoom.is_finite() {
            state.zoom
        } else {
            1.0
        };
        let factor = (1.0 + scroll_delta_y * 0.0025).clamp(0.65, 1.5);
        state.zoom = (current * factor).clamp(MIN_ZOOM, MAX_ZOOM);
    }
}

#[inline]
fn wrap_angle_rad(angle: f32) -> f32 {
    if !angle.is_finite() {
        return 0.0;
    }
    let mut a = (angle + PI).rem_euclid(TAU) - PI;
    if a <= -PI {
        a += TAU;
    }
    a
}
