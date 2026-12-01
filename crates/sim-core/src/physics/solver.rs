use glam::DVec2;

use crate::physics::rigid_body::{BodyKinematics, RigidBody2D, perp_ccw};
use crate::types::MAX_CYLS;

/// Maximum dynamic bodies supported without heap allocation:
/// 1 crankshaft + up to 2 bodies (conrod + piston) per cylinder.
pub const MAX_BODIES: usize = 1 + 2 * MAX_CYLS;

/// Maximum scalar constraint rows supported without heap allocation:
/// up to 5 scalar rows per cylinder (2 revolute big-end + 2 revolute wrist + 1 bore line).
pub const MAX_CONSTRAINTS: usize = 5 * MAX_CYLS;

/// Sentinel body index indicating a constraint against the stationary engine block.
pub const GROUND_BODY: u16 = u16::MAX;

/// High-level mechanical constraint descriptor between two 2D rigid bodies (or body and ground).
#[derive(Debug, Clone, Copy)]
pub enum ConstraintDesc {
    /// 2-DOF revolute pin joint enforcing `p_a_world - p_b_world = 0`.
    Revolute2D {
        body_a: u16,
        local_a: DVec2,
        body_b: u16,
        local_b: DVec2,
    },
    /// 1-DOF linear slider enforcing `dot(normal, p_a_world) - offset = 0`.
    Line1D {
        body_a: u16,
        local_a: DVec2,
        normal: DVec2,
        offset: f64,
    },
    /// 1-DOF rotational gear ratio enforcing `(theta_a - phase_offset) - ratio * theta_b = 0`.
    GearRatio1D {
        body_a: u16,
        body_b: u16,
        ratio: f64,
        phase_offset: f64,
    },
}

/// Flattened single scalar constraint row used by `JacobianSolver`.
#[derive(Debug, Clone, Copy, Default)]
pub struct JacobianRow {
    pub body_a: u16,
    pub body_b: u16,
    pub ja: [f64; 3],
    pub jb: [f64; 3],
    pub c_val: f64,
    pub jv: f64,
    pub jdot_v: f64,
    pub diag_inv: f64,
}

/// Result metrics from one `JacobianSolver::solve` invocation.
#[derive(Debug, Clone, Copy, Default)]
pub struct SolverMetrics {
    pub iterations_used: usize,
    pub residual_norm: f64,
    pub max_position_error: f64,
    pub nan_clamped: bool,
}

/// Analytical slider-crank cross-check output.
#[derive(Debug, Clone, Copy, Default)]
pub struct AnalyticalSliderCrank {
    pub wrist_y: f64,
    pub d_wrist_d_theta: f64,
    pub rod_angle_rad: f64,
    pub valid: bool,
}

/// Analytical slider-crank position, first derivative w.r.t. crank angle, and connecting-rod tilt.
///
/// `phi_rel_rad = crank_angle_rad + journal_offset_rad - bank_angle_rad`, where `0` is TDC.
#[inline]
pub fn analytical_slider_crank(
    crank_radius_m: f64,
    rod_length_m: f64,
    phi_rel_rad: f64,
) -> AnalyticalSliderCrank {
    let r = crank_radius_m.max(1e-6);
    let l = rod_length_m.max(r * 1.15);
    let (s_phi, c_phi) = phi_rel_rad.sin_cos();
    let r_sin = r * s_phi;
    let radicand = l * l - r_sin * r_sin;
    let valid = radicand > 1e-12;
    let root = radicand.max(1e-12).sqrt();
    let wrist_y = r * c_phi + root;
    let d_wrist_d_theta = -r_sin - (r * r * s_phi * c_phi) / root;
    // Rod points from crank pin (r*sin, r*cos) to wrist pin (0, wrist_y) in bank frame.
    let rod_angle_rad = (-r_sin).atan2((wrist_y - r * c_phi).max(1e-9));
    AnalyticalSliderCrank {
        wrist_y,
        d_wrist_d_theta,
        rod_angle_rad,
        valid,
    }
}

/// Pre-allocated matrix-free Jacobian constraint solver solving `(J W J^T) lambda = b`.
///
/// Uses Jacobi-preconditioned Conjugate Gradient (PCG) up to `max_sle_solver_steps`
/// with zero heap allocations.
pub struct JacobianSolver {
    rows: [JacobianRow; MAX_CONSTRAINTS],
    num_rows: usize,
    prev_num_rows: usize,
    lambda: [f64; MAX_CONSTRAINTS],
    rhs: [f64; MAX_CONSTRAINTS],
    res: [f64; MAX_CONSTRAINTS],
    z_precond: [f64; MAX_CONSTRAINTS],
    p_dir: [f64; MAX_CONSTRAINTS],
    ap_vec: [f64; MAX_CONSTRAINTS],
    body_acc: [[f64; 3]; MAX_BODIES],
    body_sc: [(f64, f64); MAX_BODIES],
    body_sc_valid: [bool; MAX_BODIES],
    piston_cache: [PistonBlockCache; MAX_CYLS],
}

#[derive(Debug, Clone, Copy, Default)]
struct PistonBlockCache {
    ux: f64,
    uy: f64,
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    px: f64,
    py: f64,
    nx: f64,
    ny: f64,
    jt2: f64,
    im_r: f64,
    ii_r: f64,
    im_p: f64,
    ii_p: f64,
    b: [f64; 5],
    y: [f64; 5],
    z: [f64; 5],
}

impl Default for JacobianSolver {
    fn default() -> Self {
        Self::new()
    }
}

impl JacobianSolver {
    pub fn new() -> Self {
        Self {
            rows: [JacobianRow::default(); MAX_CONSTRAINTS],
            num_rows: 0,
            prev_num_rows: 0,
            lambda: [0.0; MAX_CONSTRAINTS],
            rhs: [0.0; MAX_CONSTRAINTS],
            res: [0.0; MAX_CONSTRAINTS],
            z_precond: [0.0; MAX_CONSTRAINTS],
            p_dir: [0.0; MAX_CONSTRAINTS],
            ap_vec: [0.0; MAX_CONSTRAINTS],
            body_acc: [[0.0; 3]; MAX_BODIES],
            body_sc: [(0.0, 1.0); MAX_BODIES],
            body_sc_valid: [false; MAX_BODIES],
            piston_cache: [PistonBlockCache::default(); MAX_CYLS],
        }
    }

    /// Evaluates constraints `C`, Jacobian `J`, `J v`, and `J_dot v` at the given body states,
    /// then solves `(J W J^T) lambda = b` and returns constraint-induced generalized accelerations
    /// added to `out_accel` (which starts as unconstrained `W * F_ext`).
    #[allow(clippy::too_many_arguments)]
    pub fn solve_accelerations(
        &mut self,
        bodies: &[RigidBody2D],
        kin: &[BodyKinematics],
        num_bodies: usize,
        descs: &[ConstraintDesc],
        ext_accel: &[[f64; 3]],
        baumgarte_ks: f64,
        baumgarte_kd: f64,
        max_steps: usize,
        out_accel: &mut [[f64; 3]],
    ) -> SolverMetrics {
        let nb = num_bodies.min(MAX_BODIES).min(bodies.len()).min(kin.len());
        if Self::is_piston_crank_star(bodies, nb, descs)
            && let Some(metrics) = self.solve_piston_sherman_morrison(
                bodies,
                kin,
                nb,
                descs,
                ext_accel,
                baumgarte_ks,
                baumgarte_kd,
                out_accel,
            )
        {
            return metrics;
        }
        self.build_rows(bodies, kin, nb, descs);
        let m = self.num_rows;
        out_accel[..nb].copy_from_slice(&ext_accel[..nb]);
        if m == 0 {
            self.prev_num_rows = 0;
            return SolverMetrics::default();
        }

        // Compute RHS: b = -(J * a_ext + J_dot * v + ks * C + kd * (J * v))
        let mut max_pos_err = 0.0_f64;
        let mut b_norm_sq = 0.0_f64;
        let rows = &self.rows[..m];
        for (r_idx, row) in rows.iter().enumerate() {
            let a_idx = row.body_a as usize;
            let mut j_a_ext = if a_idx < nb {
                row.ja[0] * ext_accel[a_idx][0]
                    + row.ja[1] * ext_accel[a_idx][1]
                    + row.ja[2] * ext_accel[a_idx][2]
            } else {
                0.0
            };
            let b_idx = row.body_b as usize;
            if b_idx < nb {
                j_a_ext += row.jb[0] * ext_accel[b_idx][0]
                    + row.jb[1] * ext_accel[b_idx][1]
                    + row.jb[2] * ext_accel[b_idx][2];
            }
            let b_val =
                -(j_a_ext + row.jdot_v + baumgarte_ks * row.c_val + baumgarte_kd * row.jv);
            self.rhs[r_idx] = b_val;
            max_pos_err = max_pos_err.max(row.c_val.abs());
            b_norm_sq += b_val * b_val;
        }

        if !b_norm_sq.is_finite() {
            self.prev_num_rows = 0;
            return SolverMetrics {
                iterations_used: 0,
                residual_norm: f64::INFINITY,
                max_position_error: max_pos_err,
                nan_clamped: true,
            };
        }

        // Fast exit if system is already satisfied.
        if b_norm_sq <= 1e-24 {
            self.lambda[..m].fill(0.0);
            self.prev_num_rows = m;
            return SolverMetrics {
                iterations_used: 0,
                residual_norm: b_norm_sq.sqrt(),
                max_position_error: max_pos_err,
                nan_clamped: false,
            };
        }

        let max_iters = max_steps.clamp(1, 512);
        let tol_sq = (1e-22 * b_norm_sq).max(1e-28);
        let mut iters_used = 0usize;
        let mut nan_clamped = false;

        // Try warm-starting PCG from the previous stage's lambda if row count matches.
        let mut warm_ok = false;
        if self.prev_num_rows == m {
            self.p_dir[..m].copy_from_slice(&self.lambda[..m]);
            self.apply_jwjt(bodies, nb);
            let mut r0_norm_sq = 0.0_f64;
            for i in 0..m {
                let r_i = self.rhs[i] - self.ap_vec[i];
                self.res[i] = r_i;
                r0_norm_sq += r_i * r_i;
            }
            if r0_norm_sq.is_finite() && r0_norm_sq < b_norm_sq {
                warm_ok = true;
                if r0_norm_sq <= tol_sq {
                    iters_used = 1;
                    // Already converged within tolerance at warm-started lambda.
                    return self.finish_solve(bodies, nb, m, iters_used, max_pos_err, false, out_accel);
                }
            }
        }

        if !warm_ok {
            self.lambda[..m].fill(0.0);
            self.res[..m].copy_from_slice(&self.rhs[..m]);
        }

        let mut rz_old = 0.0_f64;
        for i in 0..m {
            let z_i = self.res[i] * self.rows[i].diag_inv;
            self.z_precond[i] = z_i;
            self.p_dir[i] = z_i;
            rz_old += self.res[i] * z_i;
        }

        for iter in 0..max_iters {
            iters_used = iter + 1;
            self.apply_jwjt(bodies, nb);

            let mut p_ap = 0.0_f64;
            for i in 0..m {
                p_ap += self.p_dir[i] * self.ap_vec[i];
            }
            if !p_ap.is_finite() || p_ap <= 1e-30 {
                if !p_ap.is_finite() {
                    nan_clamped = true;
                }
                break;
            }

            let alpha = rz_old / p_ap;
            if !alpha.is_finite() {
                nan_clamped = true;
                break;
            }

            let mut res_norm_sq = 0.0_f64;
            for i in 0..m {
                self.lambda[i] += alpha * self.p_dir[i];
                let r_new = self.res[i] - alpha * self.ap_vec[i];
                self.res[i] = r_new;
                res_norm_sq += r_new * r_new;
            }
            if !res_norm_sq.is_finite() {
                nan_clamped = true;
                break;
            }
            if res_norm_sq <= tol_sq {
                break;
            }

            let mut rz_new = 0.0_f64;
            for i in 0..m {
                let z_new = self.res[i] * self.rows[i].diag_inv;
                self.z_precond[i] = z_new;
                rz_new += self.res[i] * z_new;
            }
            if !rz_new.is_finite() || rz_old.abs() <= 1e-32 {
                break;
            }

            let beta = rz_new / rz_old;
            for i in 0..m {
                self.p_dir[i] = self.z_precond[i] + beta * self.p_dir[i];
            }
            rz_old = rz_new;
        }

        self.finish_solve(bodies, nb, m, iters_used, max_pos_err, nan_clamped, out_accel)
    }

    #[allow(clippy::too_many_arguments)]
    fn finish_solve(
        &mut self,
        bodies: &[RigidBody2D],
        nb: usize,
        m: usize,
        iters_used: usize,
        max_pos_err: f64,
        mut nan_clamped: bool,
        out_accel: &mut [[f64; 3]],
    ) -> SolverMetrics {
        self.prev_num_rows = if nan_clamped { 0 } else { m };
        // Accumulate F_c = J^T * lambda and add W * F_c to out_accel.
        let body_acc = &mut self.body_acc[..nb];
        body_acc.fill([0.0; 3]);
        for i in 0..m {
            let lam = self.lambda[i];
            if !lam.is_finite() {
                nan_clamped = true;
                continue;
            }
            let row = &self.rows[i];
            let a_idx = row.body_a as usize;
            if a_idx < nb {
                body_acc[a_idx][0] += row.ja[0] * lam;
                body_acc[a_idx][1] += row.ja[1] * lam;
                body_acc[a_idx][2] += row.ja[2] * lam;
            }
            let b_idx = row.body_b as usize;
            if b_idx < nb {
                body_acc[b_idx][0] += row.jb[0] * lam;
                body_acc[b_idx][1] += row.jb[1] * lam;
                body_acc[b_idx][2] += row.jb[2] * lam;
            }
        }

        for b in 0..nb {
            let inv_m = bodies[b].inv_mass;
            let inv_i = bodies[b].inv_inertia;
            let ax = out_accel[b][0] + body_acc[b][0] * inv_m;
            let ay = out_accel[b][1] + body_acc[b][1] * inv_m;
            let aa = out_accel[b][2] + body_acc[b][2] * inv_i;
            if ax.is_finite() && ay.is_finite() && aa.is_finite() {
                out_accel[b] = [ax, ay, aa];
            } else {
                nan_clamped = true;
            }
        }

        let mut res_norm_sq = 0.0_f64;
        for &r_val in &self.res[..m] {
            res_norm_sq += r_val * r_val;
        }
        SolverMetrics {
            iterations_used: iters_used,
            residual_norm: res_norm_sq.sqrt(),
            max_position_error: max_pos_err,
            nan_clamped,
        }
    }

    #[inline]
    fn is_piston_crank_star(
        bodies: &[RigidBody2D],
        nb: usize,
        descs: &[ConstraintDesc],
    ) -> bool {
        if nb < 3 || descs.is_empty() || !descs.len().is_multiple_of(3) {
            return false;
        }
        let n = descs.len() / 3;
        if n > MAX_CYLS || 1 + 2 * n != nb || 5 * n > MAX_CONSTRAINTS {
            return false;
        }
        if bodies[0].inv_mass != 0.0 {
            return false;
        }
        for i in 0..n {
            let rod = (1 + 2 * i) as u16;
            let pis = (2 + 2 * i) as u16;
            match (descs[3 * i], descs[3 * i + 1], descs[3 * i + 2]) {
                (
                    ConstraintDesc::Revolute2D {
                        body_a: 0,
                        body_b: b0,
                        ..
                    },
                    ConstraintDesc::Revolute2D {
                        body_a: a1,
                        body_b: b1,
                        ..
                    },
                    ConstraintDesc::Line1D { body_a: a2, .. },
                ) if b0 == rod && a1 == rod && b1 == pis && a2 == pis => {}
                _ => return false,
            }
        }
        true
    }

    /// Exact `O(N)` block-arrowhead solver via 5x5 per-cylinder LDL^T + Sherman-Morrison rank-1 update
    /// for crank-star piston assemblies `(J W J^T + 1e-12 I) lambda = b`.
    #[allow(clippy::too_many_arguments)]
    fn solve_piston_sherman_morrison(
        &mut self,
        bodies: &[RigidBody2D],
        kin: &[BodyKinematics],
        nb: usize,
        descs: &[ConstraintDesc],
        ext_accel: &[[f64; 3]],
        baumgarte_ks: f64,
        baumgarte_kd: f64,
        out_accel: &mut [[f64; 3]],
    ) -> Option<SolverMetrics> {
        let n = descs.len() / 3;
        let m = 5 * n;
        out_accel[..nb].copy_from_slice(&ext_accel[..nb]);

        let k0 = kin[0];
        let (s0, c0_cos) = k0.theta.sin_cos();
        let w0 = k0.omega;
        let w0_sq = w0 * w0;
        let inv_i0 = bodies[0].inv_inertia;
        let ae0 = ext_accel[0];

        let mut max_pos_err = 0.0_f64;
        let mut b_norm_sq = 0.0_f64;
        let mut u_dot_y = 0.0_f64;
        let mut u_dot_z = 0.0_f64;

        for i in 0..n {
            let ri = 1 + 2 * i;
            let pi = 2 + 2 * i;

            let (la0, lb0) = match descs[3 * i] {
                ConstraintDesc::Revolute2D {
                    local_a, local_b, ..
                } => (local_a, local_b),
                _ => return None,
            };
            let (la1, lb1) = match descs[3 * i + 1] {
                ConstraintDesc::Revolute2D {
                    local_a, local_b, ..
                } => (local_a, local_b),
                _ => return None,
            };
            let (la2, normal, offset) = match descs[3 * i + 2] {
                ConstraintDesc::Line1D {
                    local_a,
                    normal,
                    offset,
                    ..
                } => (local_a, normal, offset),
                _ => return None,
            };

            let kr = kin[ri];
            let (sr, cr) = kr.theta.sin_cos();
            let wr = kr.omega;
            let wr_sq = wr * wr;

            let kp = kin[pi];
            let wp = kp.omega;
            let wp_sq = wp * wp;

            let r0 = DVec2::new(la0.x * c0_cos - la0.y * s0, la0.x * s0 + la0.y * c0_cos);
            let r0_p = perp_ccw(r0);
            let rb0 = DVec2::new(lb0.x * cr - lb0.y * sr, lb0.x * sr + lb0.y * cr);
            let rb0_p = perp_ccw(rb0);
            let ra1 = DVec2::new(la1.x * cr - la1.y * sr, la1.x * sr + la1.y * cr);
            let ra1_p = perp_ccw(ra1);

            let has_pis_rot =
                lb1.x != 0.0 || lb1.y != 0.0 || la2.x != 0.0 || la2.y != 0.0;
            let (rb1, ra2) = if has_pis_rot {
                let (sp, cp) = kp.theta.sin_cos();
                (
                    DVec2::new(lb1.x * cp - lb1.y * sp, lb1.x * sp + lb1.y * cp),
                    DVec2::new(la2.x * cp - la2.y * sp, la2.x * sp + la2.y * cp),
                )
            } else {
                (DVec2::ZERO, DVec2::ZERO)
            };
            let rb1_p = perp_ccw(rb1);
            let ra2_p = perp_ccw(ra2);

            let c0 = (k0.pos + r0) - (kr.pos + rb0);
            let jv0 = (k0.vel + w0 * r0_p) - (kr.vel + wr * rb0_p);
            let jdv0 = -w0_sq * r0 + wr_sq * rb0;

            let c1 = (kr.pos + ra1) - (kp.pos + rb1);
            let jv1 = (kr.vel + wr * ra1_p) - (kp.vel + wp * rb1_p);
            let jdv1 = -wr_sq * ra1 + wp_sq * rb1;

            let pa2 = kp.pos + ra2;
            let va2 = kp.vel + wp * ra2_p;
            let c2 = normal.dot(pa2) - offset;
            let jv2 = normal.dot(va2);
            let jdv2 = normal.dot(-wp_sq * ra2);
            let jt2 = normal.dot(ra2_p);

            max_pos_err = max_pos_err
                .max(c0.x.abs())
                .max(c0.y.abs())
                .max(c1.x.abs())
                .max(c1.y.abs())
                .max(c2.abs());

            let aer = ext_accel[ri];
            let aep = ext_accel[pi];
            let ux = r0_p.x;
            let uy = r0_p.y;
            let ax = -rb0_p.x;
            let ay = -rb0_p.y;
            let bx = ra1_p.x;
            let by = ra1_p.y;
            let px = -rb1_p.x;
            let py = -rb1_p.y;
            let nx = normal.x;
            let ny = normal.y;

            let b0 = -(ae0[0] + ux * ae0[2] - aer[0] + ax * aer[2]
                + jdv0.x
                + baumgarte_ks * c0.x
                + baumgarte_kd * jv0.x);
            let b1 = -(ae0[1] + uy * ae0[2] - aer[1] + ay * aer[2]
                + jdv0.y
                + baumgarte_ks * c0.y
                + baumgarte_kd * jv0.y);
            let b2 = -(aer[0] + bx * aer[2] - aep[0] + px * aep[2]
                + jdv1.x
                + baumgarte_ks * c1.x
                + baumgarte_kd * jv1.x);
            let b3 = -(aer[1] + by * aer[2] - aep[1] + py * aep[2]
                + jdv1.y
                + baumgarte_ks * c1.y
                + baumgarte_kd * jv1.y);
            let b4 = -(nx * aep[0] + ny * aep[1] + jt2 * aep[2]
                + jdv2
                + baumgarte_ks * c2
                + baumgarte_kd * jv2);

            b_norm_sq += b0 * b0 + b1 * b1 + b2 * b2 + b3 * b3 + b4 * b4;

            let im_r = bodies[ri].inv_mass;
            let ii_r = bodies[ri].inv_inertia;
            let im_p = bodies[pi].inv_mass;
            let ii_p = bodies[pi].inv_inertia;

            let m00 = im_r + ii_r * ax * ax + 1e-12;
            let m01 = ii_r * ax * ay;
            let m02 = -im_r + ii_r * ax * bx;
            let m03 = ii_r * ax * by;
            let m11 = im_r + ii_r * ay * ay + 1e-12;
            let m12 = ii_r * ay * bx;
            let m13 = -im_r + ii_r * ay * by;
            let m22 = im_r + ii_r * bx * bx + im_p + ii_p * px * px + 1e-12;
            let m23 = ii_r * bx * by + ii_p * px * py;
            let m24 = -im_p * nx + ii_p * px * jt2;
            let m33 = im_r + ii_r * by * by + im_p + ii_p * py * py + 1e-12;
            let m34 = -im_p * ny + ii_p * py * jt2;
            let m44 = im_p * (nx * nx + ny * ny) + ii_p * jt2 * jt2 + 1e-12;

            // 5x5 LDL^T factorization (exploiting m04 == 0, m14 == 0 -> L40 == 0, L41 == 0)
            let d0 = m00;
            if !d0.is_finite() || d0 <= 1e-24 {
                return None;
            }
            let inv_d0 = 1.0 / d0;
            let l10 = m01 * inv_d0;
            let l20 = m02 * inv_d0;
            let l30 = m03 * inv_d0;

            let l10_d0 = l10 * d0;
            let d1 = m11 - l10 * l10_d0;
            if !d1.is_finite() || d1 <= 1e-24 {
                return None;
            }
            let inv_d1 = 1.0 / d1;
            let l21 = (m12 - l20 * l10_d0) * inv_d1;
            let l31 = (m13 - l30 * l10_d0) * inv_d1;

            let l20_d0 = l20 * d0;
            let l21_d1 = l21 * d1;
            let d2 = m22 - l20 * l20_d0 - l21 * l21_d1;
            if !d2.is_finite() || d2 <= 1e-24 {
                return None;
            }
            let inv_d2 = 1.0 / d2;
            let l32 = (m23 - l30 * l20_d0 - l31 * l21_d1) * inv_d2;
            let l42 = m24 * inv_d2;

            let d3 = m33 - l30 * l30 * d0 - l31 * l31 * d1 - l32 * l32 * d2;
            if !d3.is_finite() || d3 <= 1e-24 {
                return None;
            }
            let inv_d3 = 1.0 / d3;
            let l43 = (m34 - l42 * l32 * d2) * inv_d3;

            let d4 = m44 - l42 * l42 * d2 - l43 * l43 * d3;
            if !d4.is_finite() || d4 <= 1e-24 {
                return None;
            }
            let inv_d4 = 1.0 / d4;

            // Solve B * y = b
            let tb0 = b0;
            let tb1 = b1 - l10 * tb0;
            let tb2 = b2 - l20 * tb0 - l21 * tb1;
            let tb3 = b3 - l30 * tb0 - l31 * tb1 - l32 * tb2;
            let tb4 = b4 - l42 * tb2 - l43 * tb3;

            let y4 = tb4 * inv_d4;
            let y3 = tb3 * inv_d3 - l43 * y4;
            let y2 = tb2 * inv_d2 - l32 * y3 - l42 * y4;
            let y1 = tb1 * inv_d1 - l21 * y2 - l31 * y3;
            let y0 = tb0 * inv_d0 - l10 * y1 - l20 * y2 - l30 * y3;

            // Solve B * z = [ux, uy, 0, 0, 0]
            let tu0 = ux;
            let tu1 = uy - l10 * tu0;
            let tu2 = -(l20 * tu0 + l21 * tu1);
            let tu3 = -(l30 * tu0 + l31 * tu1 + l32 * tu2);
            let tu4 = -(l42 * tu2 + l43 * tu3);

            let z4 = tu4 * inv_d4;
            let z3 = tu3 * inv_d3 - l43 * z4;
            let z2 = tu2 * inv_d2 - l32 * z3 - l42 * z4;
            let z1 = tu1 * inv_d1 - l21 * z2 - l31 * z3;
            let z0 = tu0 * inv_d0 - l10 * z1 - l20 * z2 - l30 * z3;

            u_dot_y += ux * y0 + uy * y1;
            u_dot_z += ux * z0 + uy * z1;

            self.piston_cache[i] = PistonBlockCache {
                ux,
                uy,
                ax,
                ay,
                bx,
                by,
                px,
                py,
                nx,
                ny,
                jt2,
                im_r,
                ii_r,
                im_p,
                ii_p,
                b: [b0, b1, b2, b3, b4],
                y: [y0, y1, y2, y3, y4],
                z: [z0, z1, z2, z3, z4],
            };
        }

        if !b_norm_sq.is_finite() {
            self.prev_num_rows = 0;
            return Some(SolverMetrics {
                iterations_used: 0,
                residual_norm: f64::INFINITY,
                max_position_error: max_pos_err,
                nan_clamped: true,
            });
        }
        if b_norm_sq <= 1e-24 {
            self.lambda[..m].fill(0.0);
            self.prev_num_rows = m;
            return Some(SolverMetrics {
                iterations_used: 0,
                residual_norm: b_norm_sq.sqrt(),
                max_position_error: max_pos_err,
                nan_clamped: false,
            });
        }

        let denom = 1.0 + inv_i0 * u_dot_z;
        if !denom.is_finite() || denom <= 1e-24 {
            return None;
        }
        let gamma = (inv_i0 * u_dot_y) / denom;
        if !gamma.is_finite() {
            return None;
        }

        let mut crank_tau_c = 0.0_f64;
        for c in self.piston_cache.iter().take(n) {
            let l0 = c.y[0] - gamma * c.z[0];
            let l1 = c.y[1] - gamma * c.z[1];
            crank_tau_c += c.ux * l0 + c.uy * l1;
        }
        let da_0_theta = crank_tau_c * inv_i0;
        if !da_0_theta.is_finite() {
            return None;
        }
        let next_crank_aa = out_accel[0][2] + da_0_theta;
        let mut nan_clamped = false;
        if next_crank_aa.is_finite() {
            out_accel[0][2] = next_crank_aa;
        } else {
            nan_clamped = true;
        }

        let mut res_norm_sq = 0.0_f64;
        for i in 0..n {
            let c = &self.piston_cache[i];
            let l0 = c.y[0] - gamma * c.z[0];
            let l1 = c.y[1] - gamma * c.z[1];
            let l2 = c.y[2] - gamma * c.z[2];
            let l3 = c.y[3] - gamma * c.z[3];
            let l4 = c.y[4] - gamma * c.z[4];
            let base = 5 * i;
            self.lambda[base] = l0;
            self.lambda[base + 1] = l1;
            self.lambda[base + 2] = l2;
            self.lambda[base + 3] = l3;
            self.lambda[base + 4] = l4;

            if !(l0.is_finite()
                && l1.is_finite()
                && l2.is_finite()
                && l3.is_finite()
                && l4.is_finite())
            {
                nan_clamped = true;
                continue;
            }

            let da_rx = (-l0 + l2) * c.im_r;
            let da_ry = (-l1 + l3) * c.im_r;
            let da_ra = (c.ax * l0 + c.ay * l1 + c.bx * l2 + c.by * l3) * c.ii_r;

            let da_px = (-l2 + c.nx * l4) * c.im_p;
            let da_py = (-l3 + c.ny * l4) * c.im_p;
            let da_pa = (c.px * l2 + c.py * l3 + c.jt2 * l4) * c.ii_p;

            let ri = 1 + 2 * i;
            let pi = 2 + 2 * i;
            let rax = out_accel[ri][0] + da_rx;
            let ray = out_accel[ri][1] + da_ry;
            let raa = out_accel[ri][2] + da_ra;
            if rax.is_finite() && ray.is_finite() && raa.is_finite() {
                out_accel[ri] = [rax, ray, raa];
            } else {
                nan_clamped = true;
            }

            let pax = out_accel[pi][0] + da_px;
            let pay = out_accel[pi][1] + da_py;
            let paa = out_accel[pi][2] + da_pa;
            if pax.is_finite() && pay.is_finite() && paa.is_finite() {
                out_accel[pi] = [pax, pay, paa];
            } else {
                nan_clamped = true;
            }

            let r0 = (c.ux * da_0_theta - da_rx + c.ax * da_ra) + 1e-12 * l0 - c.b[0];
            let r1 = (c.uy * da_0_theta - da_ry + c.ay * da_ra) + 1e-12 * l1 - c.b[1];
            let r2 = (da_rx + c.bx * da_ra - da_px + c.px * da_pa) + 1e-12 * l2 - c.b[2];
            let r3 = (da_ry + c.by * da_ra - da_py + c.py * da_pa) + 1e-12 * l3 - c.b[3];
            let r4 = (c.nx * da_px + c.ny * da_py + c.jt2 * da_pa) + 1e-12 * l4 - c.b[4];
            res_norm_sq += r0 * r0 + r1 * r1 + r2 * r2 + r3 * r3 + r4 * r4;
        }

        self.num_rows = m;
        self.prev_num_rows = if nan_clamped { 0 } else { m };
        Some(SolverMetrics {
            iterations_used: 1,
            residual_norm: res_norm_sq.sqrt(),
            max_position_error: max_pos_err,
            nan_clamped,
        })
    }

    #[inline]
    fn rotate_body_vec(&mut self, body_idx: usize, theta: f64, local: DVec2) -> DVec2 {
        if local.x == 0.0 && local.y == 0.0 {
            return DVec2::ZERO;
        }
        let (s, c) = if self.body_sc_valid[body_idx] {
            self.body_sc[body_idx]
        } else {
            let sc = theta.sin_cos();
            self.body_sc[body_idx] = sc;
            self.body_sc_valid[body_idx] = true;
            sc
        };
        DVec2::new(local.x * c - local.y * s, local.x * s + local.y * c)
    }

    fn build_rows(
        &mut self,
        bodies: &[RigidBody2D],
        kin: &[BodyKinematics],
        nb: usize,
        descs: &[ConstraintDesc],
    ) {
        self.body_sc_valid[..nb].fill(false);
        let mut r_count = 0usize;
        for desc in descs {
            match *desc {
                ConstraintDesc::Revolute2D {
                    body_a,
                    local_a,
                    body_b,
                    local_b,
                } => {
                    if r_count + 2 > MAX_CONSTRAINTS {
                        break;
                    }
                    let ai = body_a as usize;
                    let bi = body_b as usize;
                    if ai >= nb || (body_b != GROUND_BODY && bi >= nb) {
                        continue;
                    }
                    let ka = kin[ai];
                    let ra = self.rotate_body_vec(ai, ka.theta, local_a);
                    let ra_perp = perp_ccw(ra);
                    let pa = ka.pos + ra;
                    let va = ka.vel + ka.omega * ra_perp;

                    let (pb, vb, rb, omega_b, jb_inv_m, jb_inv_i, rb_perp) =
                        if body_b != GROUND_BODY {
                            let kb = kin[bi];
                            let rb = self.rotate_body_vec(bi, kb.theta, local_b);
                            let rb_perp = perp_ccw(rb);
                            let pb = kb.pos + rb;
                            let vb = kb.vel + kb.omega * rb_perp;
                            (
                                pb,
                                vb,
                                rb,
                                kb.omega,
                                bodies[bi].inv_mass,
                                bodies[bi].inv_inertia,
                                rb_perp,
                            )
                        } else {
                            (local_b, DVec2::ZERO, DVec2::ZERO, 0.0, 0.0, 0.0, DVec2::ZERO)
                        };

                    let c = pa - pb;
                    let jv = va - vb;
                    let jdot_v = -ka.omega * ka.omega * ra + omega_b * omega_b * rb;
                    let ia_m = bodies[ai].inv_mass;
                    let ia_i = bodies[ai].inv_inertia;

                    let diag_x = ia_m
                        + ia_i * ra_perp.x * ra_perp.x
                        + jb_inv_m
                        + jb_inv_i * rb_perp.x * rb_perp.x
                        + 1e-12;
                    let diag_y = ia_m
                        + ia_i * ra_perp.y * ra_perp.y
                        + jb_inv_m
                        + jb_inv_i * rb_perp.y * rb_perp.y
                        + 1e-12;

                    self.rows[r_count] = JacobianRow {
                        body_a,
                        body_b,
                        ja: [1.0, 0.0, ra_perp.x],
                        jb: [-1.0, 0.0, -rb_perp.x],
                        c_val: c.x,
                        jv: jv.x,
                        jdot_v: jdot_v.x,
                        diag_inv: 1.0 / diag_x,
                    };
                    self.rows[r_count + 1] = JacobianRow {
                        body_a,
                        body_b,
                        ja: [0.0, 1.0, ra_perp.y],
                        jb: [0.0, -1.0, -rb_perp.y],
                        c_val: c.y,
                        jv: jv.y,
                        jdot_v: jdot_v.y,
                        diag_inv: 1.0 / diag_y,
                    };
                    r_count += 2;
                }
                ConstraintDesc::Line1D {
                    body_a,
                    local_a,
                    normal,
                    offset,
                } => {
                    if r_count + 1 > MAX_CONSTRAINTS {
                        break;
                    }
                    let ai = body_a as usize;
                    if ai >= nb {
                        continue;
                    }
                    let ka = kin[ai];
                    let ra = self.rotate_body_vec(ai, ka.theta, local_a);
                    let ra_perp = perp_ccw(ra);
                    let pa = ka.pos + ra;
                    let va = ka.vel + ka.omega * ra_perp;
                    let c_val = normal.dot(pa) - offset;
                    let jv = normal.dot(va);
                    let jdot_v = normal.dot(-ka.omega * ka.omega * ra);
                    let j_theta = normal.dot(ra_perp);
                    let ia_m = bodies[ai].inv_mass;
                    let ia_i = bodies[ai].inv_inertia;
                    let diag = ia_m * normal.length_squared() + ia_i * j_theta * j_theta + 1e-12;

                    self.rows[r_count] = JacobianRow {
                        body_a,
                        body_b: GROUND_BODY,
                        ja: [normal.x, normal.y, j_theta],
                        jb: [0.0; 3],
                        c_val,
                        jv,
                        jdot_v,
                        diag_inv: 1.0 / diag,
                    };
                    r_count += 1;
                }
                ConstraintDesc::GearRatio1D {
                    body_a,
                    body_b,
                    ratio,
                    phase_offset,
                } => {
                    if r_count + 1 > MAX_CONSTRAINTS {
                        break;
                    }
                    let ai = body_a as usize;
                    let bi = body_b as usize;
                    if ai >= nb || (body_b != GROUND_BODY && bi >= nb) {
                        continue;
                    }
                    let ka = kin[ai];
                    let (theta_b, omega_b, jb_inv_i) = if body_b != GROUND_BODY {
                        (kin[bi].theta, kin[bi].omega, bodies[bi].inv_inertia)
                    } else {
                        (0.0, 0.0, 0.0)
                    };
                    let c_val = (ka.theta - phase_offset) - ratio * theta_b;
                    let jv = ka.omega - ratio * omega_b;
                    let diag = bodies[ai].inv_inertia + ratio * ratio * jb_inv_i + 1e-12;

                    self.rows[r_count] = JacobianRow {
                        body_a,
                        body_b,
                        ja: [0.0, 0.0, 1.0],
                        jb: [0.0, 0.0, -ratio],
                        c_val,
                        jv,
                        jdot_v: 0.0,
                        diag_inv: 1.0 / diag,
                    };
                    r_count += 1;
                }
            }
        }
        self.num_rows = r_count;
    }

    /// Matrix-free operator `ap_vec = (J W J^T + 1e-12 I) * p_dir`.
    fn apply_jwjt(&mut self, bodies: &[RigidBody2D], nb: usize) {
        let body_acc = &mut self.body_acc[..nb];
        body_acc.fill([0.0; 3]);
        let m = self.num_rows;
        let rows = &self.rows[..m];
        let p_dir = &self.p_dir[..m];
        for i in 0..m {
            let p = p_dir[i];
            let row = &rows[i];
            let a_idx = row.body_a as usize;
            if a_idx < nb {
                body_acc[a_idx][0] += row.ja[0] * p;
                body_acc[a_idx][1] += row.ja[1] * p;
                body_acc[a_idx][2] += row.ja[2] * p;
            }
            let b_idx = row.body_b as usize;
            if b_idx < nb {
                body_acc[b_idx][0] += row.jb[0] * p;
                body_acc[b_idx][1] += row.jb[1] * p;
                body_acc[b_idx][2] += row.jb[2] * p;
            }
        }

        for b in 0..nb {
            let inv_m = bodies[b].inv_mass;
            let inv_i = bodies[b].inv_inertia;
            body_acc[b][0] *= inv_m;
            body_acc[b][1] *= inv_m;
            body_acc[b][2] *= inv_i;
        }

        let ap_vec = &mut self.ap_vec[..m];
        for i in 0..m {
            let row = &rows[i];
            let a_idx = row.body_a as usize;
            let mut sum = if a_idx < nb {
                row.ja[0] * body_acc[a_idx][0]
                    + row.ja[1] * body_acc[a_idx][1]
                    + row.ja[2] * body_acc[a_idx][2]
            } else {
                0.0
            };
            let b_idx = row.body_b as usize;
            if b_idx < nb {
                sum += row.jb[0] * body_acc[b_idx][0]
                    + row.jb[1] * body_acc[b_idx][1]
                    + row.jb[2] * body_acc[b_idx][2];
            }
            ap_vec[i] = sum + 1e-12 * p_dir[i];
        }
    }
}

/// Pre-allocated 4-stage Runge-Kutta (RK4) integrator coupled with `JacobianSolver`.
pub struct Rk4Integrator {
    y0: [BodyKinematics; MAX_BODIES],
    y_stage: [BodyKinematics; MAX_BODIES],
    k_vel: [[BodyKinematics; MAX_BODIES]; 4],
    k_acc: [[[f64; 3]; MAX_BODIES]; 4],
    ext_accel: [[f64; 3]; MAX_BODIES],
    stage_accel: [[f64; 3]; MAX_BODIES],
}

impl Default for Rk4Integrator {
    fn default() -> Self {
        Self::new()
    }
}

impl Rk4Integrator {
    pub fn new() -> Self {
        Self {
            y0: [BodyKinematics::default(); MAX_BODIES],
            y_stage: [BodyKinematics::default(); MAX_BODIES],
            k_vel: [[BodyKinematics::default(); MAX_BODIES]; 4],
            k_acc: [[[0.0; 3]; MAX_BODIES]; 4],
            ext_accel: [[0.0; 3]; MAX_BODIES],
            stage_accel: [[0.0; 3]; MAX_BODIES],
        }
    }

    /// Advances `bodies[0..num_bodies]` by `dt` seconds using RK4 and `JacobianSolver`.
    ///
    /// `crank_torque_fn(crank_omega_ccw)` supplies the velocity-dependent external crank torque
    /// (in CCW `RigidBody2D` sign convention) at each RK4 stage so friction/starter damping is
    /// integrated at full 4th-order accuracy.
    #[allow(clippy::too_many_arguments)]
    pub fn integrate_step<F>(
        &mut self,
        bodies: &mut [RigidBody2D],
        num_bodies: usize,
        descs: &[ConstraintDesc],
        solver: &mut JacobianSolver,
        dt: f64,
        max_sle_steps: usize,
        mut crank_torque_fn: F,
    ) -> SolverMetrics
    where
        F: FnMut(f64) -> f64,
    {
        let nb = num_bodies.min(MAX_BODIES).min(bodies.len());
        if nb == 0 || !dt.is_finite() || dt <= 0.0 {
            return SolverMetrics::default();
        }

        // Critically damped Baumgarte stabilization well inside the RK4 stability region.
        let omega_n = 0.45 / dt;
        let baumgarte_ks = omega_n * omega_n;
        let baumgarte_kd = 2.0 * omega_n;

        for b in 0..nb {
            self.y0[b] = bodies[b].kinematics();
        }

        let stage_weights = [0.0, 0.5, 0.5, 1.0];
        let mut last_metrics = SolverMetrics::default();

        for stage in 0..4 {
            let h = stage_weights[stage] * dt;
            if stage == 0 {
                for b in 0..nb {
                    self.y_stage[b] = self.y0[b];
                }
            } else {
                let prev = stage - 1;
                for b in 0..nb {
                    let y = self.y0[b];
                    let kv = self.k_vel[prev][b];
                    let ka = self.k_acc[prev][b];
                    self.y_stage[b] = BodyKinematics {
                        pos: y.pos + kv.vel * h,
                        theta: y.theta + kv.omega * h,
                        vel: y.vel + DVec2::new(ka[0], ka[1]) * h,
                        omega: y.omega + ka[2] * h,
                    };
                }
            }

            for b in 0..nb {
                let inv_m = bodies[b].inv_mass;
                let inv_i = bodies[b].inv_inertia;
                let torque = if b == 0 {
                    crank_torque_fn(self.y_stage[0].omega)
                } else {
                    bodies[b].torque_accum
                };
                self.ext_accel[b] = [
                    bodies[b].force_accum.x * inv_m,
                    bodies[b].force_accum.y * inv_m,
                    torque * inv_i,
                ];
            }

            last_metrics = solver.solve_accelerations(
                bodies,
                &self.y_stage[..nb],
                nb,
                descs,
                &self.ext_accel[..nb],
                baumgarte_ks,
                baumgarte_kd,
                max_sle_steps,
                &mut self.stage_accel[..nb],
            );

            for b in 0..nb {
                self.k_vel[stage][b] = self.y_stage[b];
                self.k_acc[stage][b] = self.stage_accel[b];
            }
        }

        // Combine RK4 stages and guard against non-finite drift.
        let sixth = dt / 6.0;
        let mut any_nan = last_metrics.nan_clamped;
        for b in 0..nb {
            let y0 = self.y0[b];
            let dv = (self.k_vel[0][b].vel
                + 2.0 * self.k_vel[1][b].vel
                + 2.0 * self.k_vel[2][b].vel
                + self.k_vel[3][b].vel)
                * sixth;
            let dtheta = (self.k_vel[0][b].omega
                + 2.0 * self.k_vel[1][b].omega
                + 2.0 * self.k_vel[2][b].omega
                + self.k_vel[3][b].omega)
                * sixth;
            let dvel_x = (self.k_acc[0][b][0]
                + 2.0 * self.k_acc[1][b][0]
                + 2.0 * self.k_acc[2][b][0]
                + self.k_acc[3][b][0])
                * sixth;
            let dvel_y = (self.k_acc[0][b][1]
                + 2.0 * self.k_acc[1][b][1]
                + 2.0 * self.k_acc[2][b][1]
                + self.k_acc[3][b][1])
                * sixth;
            let domega = (self.k_acc[0][b][2]
                + 2.0 * self.k_acc[1][b][2]
                + 2.0 * self.k_acc[2][b][2]
                + self.k_acc[3][b][2])
                * sixth;

            let next = BodyKinematics {
                pos: y0.pos + dv,
                theta: y0.theta + dtheta,
                vel: y0.vel + DVec2::new(dvel_x, dvel_y),
                omega: y0.omega + domega,
            };

            if next.pos.x.is_finite()
                && next.pos.y.is_finite()
                && next.theta.is_finite()
                && next.vel.x.is_finite()
                && next.vel.y.is_finite()
                && next.omega.is_finite()
            {
                bodies[b].set_kinematics(next);
            } else {
                any_nan = true;
                bodies[b].set_kinematics(y0);
                bodies[b].sanitize();
            }
        }

        last_metrics.nan_clamped = any_nan;
        last_metrics
    }
}
