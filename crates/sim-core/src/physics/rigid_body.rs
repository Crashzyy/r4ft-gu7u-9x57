use glam::DVec2;

/// Compact kinematic state for RK4 stage buffers (pos, angle, linear vel, angular vel).
#[derive(Debug, Clone, Copy, Default)]
pub struct BodyKinematics {
    pub pos: DVec2,
    pub theta: f64,
    pub vel: DVec2,
    pub omega: f64,
}

/// 2D planar rigid body with mass, rotational inertia, and force/torque accumulators.
///
/// Uses standard right-handed 2D conventions: `+x` right, `+y` up, and `+theta` counter-clockwise.
#[derive(Debug, Clone, Copy)]
pub struct RigidBody2D {
    pub pos: DVec2,
    pub theta: f64,
    pub vel: DVec2,
    pub omega: f64,
    pub mass: f64,
    pub inv_mass: f64,
    pub inertia: f64,
    pub inv_inertia: f64,
    pub force_accum: DVec2,
    pub torque_accum: f64,
}

impl Default for RigidBody2D {
    fn default() -> Self {
        Self::new_static(DVec2::ZERO, 0.0)
    }
}

impl RigidBody2D {
    /// Creates a dynamic 2D rigid body.
    pub fn new(mass: f64, inertia: f64, pos: DVec2, theta: f64) -> Self {
        let safe_mass = if mass.is_finite() && mass > 0.0 {
            mass
        } else {
            1.0
        };
        let safe_inertia = if inertia.is_finite() && inertia > 0.0 {
            inertia
        } else {
            1.0
        };
        Self {
            pos,
            theta,
            vel: DVec2::ZERO,
            omega: 0.0,
            mass: safe_mass,
            inv_mass: 1.0 / safe_mass,
            inertia: safe_inertia,
            inv_inertia: 1.0 / safe_inertia,
            force_accum: DVec2::ZERO,
            torque_accum: 0.0,
        }
    }

    /// Creates a body pinned translationally (`inv_mass = 0`) that still rotates with given inertia.
    pub fn new_pinned_rotator(inertia: f64, pos: DVec2, theta: f64) -> Self {
        let safe_inertia = if inertia.is_finite() && inertia > 0.0 {
            inertia
        } else {
            0.05
        };
        Self {
            pos,
            theta,
            vel: DVec2::ZERO,
            omega: 0.0,
            mass: f64::INFINITY,
            inv_mass: 0.0,
            inertia: safe_inertia,
            inv_inertia: 1.0 / safe_inertia,
            force_accum: DVec2::ZERO,
            torque_accum: 0.0,
        }
    }

    /// Creates a body constrained against rotation (`inv_inertia = 0`) that translates freely.
    pub fn new_non_rotating(mass: f64, pos: DVec2, theta: f64) -> Self {
        let safe_mass = if mass.is_finite() && mass > 0.0 {
            mass
        } else {
            0.5
        };
        Self {
            pos,
            theta,
            vel: DVec2::ZERO,
            omega: 0.0,
            mass: safe_mass,
            inv_mass: 1.0 / safe_mass,
            inertia: f64::INFINITY,
            inv_inertia: 0.0,
            force_accum: DVec2::ZERO,
            torque_accum: 0.0,
        }
    }

    /// Creates an immovable static body (`inv_mass = 0`, `inv_inertia = 0`).
    pub fn new_static(pos: DVec2, theta: f64) -> Self {
        Self {
            pos,
            theta,
            vel: DVec2::ZERO,
            omega: 0.0,
            mass: f64::INFINITY,
            inv_mass: 0.0,
            inertia: f64::INFINITY,
            inv_inertia: 0.0,
            force_accum: DVec2::ZERO,
            torque_accum: 0.0,
        }
    }

    #[inline]
    pub fn kinematics(&self) -> BodyKinematics {
        BodyKinematics {
            pos: self.pos,
            theta: self.theta,
            vel: self.vel,
            omega: self.omega,
        }
    }

    #[inline]
    pub fn set_kinematics(&mut self, k: BodyKinematics) {
        self.pos = k.pos;
        self.theta = k.theta;
        self.vel = k.vel;
        self.omega = k.omega;
    }

    /// Rotates a body-local vector into world space using the body's current orientation.
    #[inline]
    pub fn local_vec_to_world(&self, local_vec: DVec2) -> DVec2 {
        rotate_vec2(local_vec, self.theta)
    }

    /// Transforms a body-local point into world coordinates.
    #[inline]
    pub fn local_to_world(&self, local_pt: DVec2) -> DVec2 {
        self.pos + rotate_vec2(local_pt, self.theta)
    }

    /// Computes world velocity at a point located at world offset `r_world` from the CoM.
    #[inline]
    pub fn world_point_velocity(&self, r_world: DVec2) -> DVec2 {
        self.vel + DVec2::new(-self.omega * r_world.y, self.omega * r_world.x)
    }

    /// Applies an external world-space force at a world-space point.
    #[inline]
    pub fn apply_force_at_world_point(&mut self, force: DVec2, world_pt: DVec2) {
        self.force_accum += force;
        let r = world_pt - self.pos;
        self.torque_accum += r.x * force.y - r.y * force.x;
    }

    /// Applies a pure external torque (counter-clockwise positive).
    #[inline]
    pub fn apply_torque(&mut self, torque: f64) {
        self.torque_accum += torque;
    }

    /// Resets force and torque accumulators.
    #[inline]
    pub fn clear_accumulators(&mut self) {
        self.force_accum = DVec2::ZERO;
        self.torque_accum = 0.0;
    }

    /// Diagonal entries of the inverse mass matrix `W = diag(inv_mass, inv_mass, inv_inertia)`.
    #[inline]
    pub fn inverse_mass_diag(&self) -> (f64, f64, f64) {
        (self.inv_mass, self.inv_mass, self.inv_inertia)
    }

    /// Guards against NaN/Inf in state vectors, returning true if clamping occurred.
    pub fn sanitize(&mut self) -> bool {
        let mut clamped = false;
        if !self.pos.x.is_finite() || !self.pos.y.is_finite() {
            self.pos = DVec2::ZERO;
            clamped = true;
        }
        if !self.theta.is_finite() {
            self.theta = 0.0;
            clamped = true;
        }
        if !self.vel.x.is_finite() || !self.vel.y.is_finite() {
            self.vel = DVec2::ZERO;
            clamped = true;
        }
        if !self.omega.is_finite() {
            self.omega = 0.0;
            clamped = true;
        }
        if !self.force_accum.x.is_finite() || !self.force_accum.y.is_finite() {
            self.force_accum = DVec2::ZERO;
            clamped = true;
        }
        if !self.torque_accum.is_finite() {
            self.torque_accum = 0.0;
            clamped = true;
        }
        clamped
    }
}

/// Rotates a 2D vector counter-clockwise by `angle_rad`.
#[inline]
pub fn rotate_vec2(v: DVec2, angle_rad: f64) -> DVec2 {
    let (s, c) = angle_rad.sin_cos();
    DVec2::new(v.x * c - v.y * s, v.x * s + v.y * c)
}

/// Perpendicular vector `k_hat x v = (-v.y, v.x)`.
#[inline]
pub fn perp_ccw(v: DVec2) -> DVec2 {
    DVec2::new(-v.y, v.x)
}
