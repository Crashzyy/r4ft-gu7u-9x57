use std::f64::consts::PI;

use glam::DVec2;

use crate::physics::continuity::{ContinuityState, StateContinuityManager};
use crate::physics::rigid_body::{RigidBody2D, rotate_vec2};
use crate::physics::rotary::RotaryGeometry;
use crate::physics::solver::{
    ConstraintDesc, JacobianSolver, MAX_BODIES, MAX_CONSTRAINTS, Rk4Integrator,
    analytical_slider_crank,
};
use crate::schema::{CrankPlane, DerivedPhysics, EngineConfig, EngineLayout};
use crate::types::{CylinderTelemetry, MAX_CYLS};

pub const CRANK_BODY_IDX: usize = 0;

/// Structure-of-Arrays (SoA) per-cylinder/per-rotor kinematic and geometric state.
///
/// Pre-allocated to `MAX_CYLS` (64) for cache-friendly, zero-heap-allocation stepping.
#[derive(Debug, Clone)]
pub struct CylinderSoA {
    pub count: usize,
    pub bank_idx: [u16; MAX_CYLS],
    pub bank_angle_rad: [f64; MAX_CYLS],
    pub bank_unit_x: [f64; MAX_CYLS],
    pub bank_unit_y: [f64; MAX_CYLS],
    pub bank_normal_x: [f64; MAX_CYLS],
    pub bank_normal_y: [f64; MAX_CYLS],
    pub journal_offset_rad: [f64; MAX_CYLS],
    pub bore_m: [f64; MAX_CYLS],
    pub bore_area_m2: [f64; MAX_CYLS],
    pub clearance_vol_m3: [f64; MAX_CYLS],
    pub rod_length_m: [f64; MAX_CYLS],
    pub tdc_wrist_y: [f64; MAX_CYLS],
    pub crank_pin_x: [f64; MAX_CYLS],
    pub crank_pin_y: [f64; MAX_CYLS],
    pub wrist_y: [f64; MAX_CYLS],
    pub wrist_vel: [f64; MAX_CYLS],
    pub rod_angle_rad: [f64; MAX_CYLS],
    pub volume_m3: [f64; MAX_CYLS],
    pub dvol_dtheta_m3: [f64; MAX_CYLS],
    pub cycle_phase_offset_rad: [f64; MAX_CYLS],
    pub cycle_total_offset_rad: [f64; MAX_CYLS],
    pub crank_pin_local_x: [f64; MAX_CYLS],
    pub crank_pin_local_y: [f64; MAX_CYLS],
    pub is_master_rod: [bool; MAX_CYLS],
    pub link_pin_local_x: [f64; MAX_CYLS],
    pub link_pin_local_y: [f64; MAX_CYLS],
    pub rotary_chamber_areas_m2: [[f64; 3]; MAX_CYLS],
    pub rotary_chamber_volumes_m3: [[f64; 3]; MAX_CYLS],
}

impl Default for CylinderSoA {
    fn default() -> Self {
        Self {
            count: 0,
            bank_idx: [0; MAX_CYLS],
            bank_angle_rad: [0.0; MAX_CYLS],
            bank_unit_x: [0.0; MAX_CYLS],
            bank_unit_y: [1.0; MAX_CYLS],
            bank_normal_x: [1.0; MAX_CYLS],
            bank_normal_y: [0.0; MAX_CYLS],
            journal_offset_rad: [0.0; MAX_CYLS],
            bore_m: [0.08; MAX_CYLS],
            bore_area_m2: [0.005; MAX_CYLS],
            clearance_vol_m3: [5e-5; MAX_CYLS],
            rod_length_m: [0.14; MAX_CYLS],
            tdc_wrist_y: [0.18; MAX_CYLS],
            crank_pin_x: [0.0; MAX_CYLS],
            crank_pin_y: [0.04; MAX_CYLS],
            wrist_y: [0.18; MAX_CYLS],
            wrist_vel: [0.0; MAX_CYLS],
            rod_angle_rad: [0.0; MAX_CYLS],
            volume_m3: [5e-5; MAX_CYLS],
            dvol_dtheta_m3: [0.0; MAX_CYLS],
            cycle_phase_offset_rad: [0.0; MAX_CYLS],
            cycle_total_offset_rad: [0.0; MAX_CYLS],
            crank_pin_local_x: [0.0; MAX_CYLS],
            crank_pin_local_y: [0.04; MAX_CYLS],
            is_master_rod: [false; MAX_CYLS],
            link_pin_local_x: [0.0; MAX_CYLS],
            link_pin_local_y: [0.0; MAX_CYLS],
            rotary_chamber_areas_m2: [[0.0; 3]; MAX_CYLS],
            rotary_chamber_volumes_m3: [[0.0; 3]; MAX_CYLS],
        }
    }
}

/// Output metrics produced by one `PhysicsEngineState::step` call.
#[derive(Debug, Clone, Copy, Default)]
pub struct PhysicsStepOutput {
    pub crank_angle_rad: f64,
    pub crank_omega_rad_s: f64,
    pub rpm: f64,
    pub rotary_rotor_angle_rad: f64,
    pub indicated_torque_nm: f64,
    pub friction_torque_nm: f64,
    pub starter_torque_nm: f64,
    pub net_crank_torque_nm: f64,
    pub effective_inertia_kg_m2: f64,
    pub max_constraint_error: f64,
    pub sle_iterations_used: usize,
    pub sle_residual: f64,
    pub nan_clamped_count: u64,
}

/// Geometric crank/constraint assembly parameters derived from `EngineConfig` + `DerivedPhysics`.
#[derive(Debug, Clone)]
pub struct CrankAssembly {
    pub layout: EngineLayout,
    pub crank_plane: CrankPlane,
    pub crank_radius_m: f64,
    pub master_rod_length_m: f64,
    pub master_cyl_idx: usize,
    pub link_pin_radius_m: f64,
    pub piston_mass_kg: f64,
    pub conrod_mass_kg: f64,
    pub conrod_inertia: f64,
    pub target_crank_inertia: f64,
    pub starter_torque_nm: f64,
    pub friction_scale: f64,
    pub disp_cc: f64,
    pub max_sle_solver_steps: usize,
    pub rotary_geom: Option<RotaryGeometry>,
}

const ROTARY_LUT_THIRD: usize = 720;
const ROTARY_LUT_LEN: usize = ROTARY_LUT_THIRD * 3; // 2160 intervals over 6*PI (0.5 deg eccentric)

#[derive(Debug, Clone)]
struct RotaryChamberLut {
    area: [f64; ROTARY_LUT_LEN + 1],
    darea_decc: [f64; ROTARY_LUT_LEN + 1],
    width_m: f64,
    inv_h: f64,
}

impl RotaryChamberLut {
    fn from_geom(rg: &RotaryGeometry) -> Box<Self> {
        let period = 6.0 * PI;
        let h = period / ROTARY_LUT_LEN as f64;
        let eps = 1e-5;
        let inv_2eps = 1.0 / (2.0 * eps);
        let mut area = [0.0_f64; ROTARY_LUT_LEN + 1];
        let mut darea_decc = [0.0_f64; ROTARY_LUT_LEN + 1];

        for k in 0..ROTARY_LUT_THIRD {
            let theta = k as f64 * h;
            let (a0, _) = rg.compute_chambers(theta);
            let (ap, _) = rg.compute_chambers(theta + eps);
            let (am, _) = rg.compute_chambers(theta - eps);
            for ch in 0..3 {
                let idx = k + ch * ROTARY_LUT_THIRD;
                area[idx] = a0[ch];
                darea_decc[idx] = (ap[ch] - am[ch]) * inv_2eps;
            }
        }
        area[ROTARY_LUT_LEN] = area[0];
        darea_decc[ROTARY_LUT_LEN] = darea_decc[0];

        Box::new(Self {
            area,
            darea_decc,
            width_m: rg.rotor_width_m,
            inv_h: 1.0 / h,
        })
    }

    #[inline]
    fn sample_area_and_deriv(&self, ecc_phase_mod_6pi: f64) -> (f64, f64) {
        let u = ecc_phase_mod_6pi * self.inv_h;
        let idx = (u as usize).min(ROTARY_LUT_LEN - 1);
        let t = u - idx as f64;
        let t2 = t * t;
        let t3 = t2 * t;

        let f0 = self.area[idx];
        let f1 = self.area[idx + 1];
        let h = 1.0 / self.inv_h;
        let m0 = self.darea_decc[idx] * h;
        let m1 = self.darea_decc[idx + 1] * h;

        let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        let h10 = t3 - 2.0 * t2 + t;
        let h01 = -2.0 * t3 + 3.0 * t2;
        let h11 = t3 - t2;
        let area = h00 * f0 + h10 * m0 + h01 * f1 + h11 * m1;

        let dh00 = 6.0 * (t2 - t);
        let dh10 = 3.0 * t2 - 4.0 * t + 1.0;
        let dh01 = -dh00;
        let dh11 = 3.0 * t2 - 2.0 * t;
        let darea = (dh00 * f0 + dh10 * m0 + dh01 * f1 + dh11 * m1) * self.inv_h;
        (area, darea)
    }

    #[inline]
    fn compute_chambers_fast(&self, ecc_phase_rad: f64) -> ([f64; 3], [f64; 3], f64) {
        let period = 6.0 * PI;
        let two_pi = 2.0 * PI;
        let mut ph0 = if ecc_phase_rad >= 0.0 && ecc_phase_rad < period {
            ecc_phase_rad
        } else {
            ecc_phase_rad.rem_euclid(period)
        };
        let mut ph1 = ph0 + two_pi;
        if ph1 >= period {
            ph1 -= period;
        }
        let mut ph2 = ph1 + two_pi;
        if ph2 >= period {
            ph2 -= period;
        }
        if ph0 >= period {
            ph0 -= period;
        }
        let (a0, da0) = self.sample_area_and_deriv(ph0);
        let (a1, _) = self.sample_area_and_deriv(ph1);
        let (a2, _) = self.sample_area_and_deriv(ph2);
        let w = self.width_m;
        ([a0, a1, a2], [a0 * w, a1 * w, a2 * w], da0 * w)
    }
}

/// Complete 2D rigid-body engine physics simulation state (zero heap allocations in `step`).
pub struct PhysicsEngineState {
    pub assembly: CrankAssembly,
    pub soa: CylinderSoA,
    pub bodies: [RigidBody2D; MAX_BODIES],
    pub num_bodies: usize,
    pub constraints: [ConstraintDesc; MAX_CONSTRAINTS],
    pub num_constraints: usize,
    pub solver: JacobianSolver,
    pub rk4: Rk4Integrator,
    pub continuity: StateContinuityManager,
    rotary_lut: Option<Box<RotaryChamberLut>>,
    crank_angle_rad: f64,
    total_crank_angle_rad: f64,
    crank_omega_rad_s: f64,
    rotary_angle_rad: f64,
    nan_clamped_count: u64,
}

impl PhysicsEngineState {
    /// Builds a new zero-allocation `PhysicsEngineState` from validated `EngineConfig` and `DerivedPhysics`.
    pub fn new(config: &EngineConfig, derived: &DerivedPhysics) -> Self {
        let active_cyls = derived.total_cyls.clamp(1, MAX_CYLS);
        let crank_radius_m = derived.crank_radius_m.max(0.005);
        let master_rod_length_m = derived.rod_length_m.max(crank_radius_m * 2.05);

        let rotary_geom = if config.layout == EngineLayout::Rotary {
            let rcfg = config.rotary.clone().unwrap_or_default();
            Some(RotaryGeometry::new(&rcfg, config.chamber_cc))
        } else {
            None
        };

        let link_pin_radius_m = if config.layout == EngineLayout::Radial {
            let r_link = config
                .radial
                .as_ref()
                .map(|r| r.link_pin_radius_mm * 1e-3)
                .unwrap_or(0.032);
            r_link.clamp(0.004, (master_rod_length_m - 1.35 * crank_radius_m).max(0.004))
        } else {
            0.0
        };

        let master_cyl_idx = if config.layout == EngineLayout::Radial {
            config
                .radial
                .as_ref()
                .map(|r| r.master_rod_cyl % active_cyls)
                .unwrap_or(0)
        } else {
            0
        };

        let effective_crank_r = rotary_geom
            .as_ref()
            .map(|rg| rg.eccentricity_m)
            .unwrap_or(crank_radius_m);

        let assembly = CrankAssembly {
            layout: config.layout,
            crank_plane: config.crank_plane,
            crank_radius_m: effective_crank_r,
            master_rod_length_m,
            master_cyl_idx,
            link_pin_radius_m,
            piston_mass_kg: derived.piston_mass_kg.max(0.05),
            conrod_mass_kg: derived.conrod_mass_kg.max(0.05),
            conrod_inertia: derived.conrod_inertia.max(1e-5),
            target_crank_inertia: derived.crank_flywheel_inertia.max(0.005),
            starter_torque_nm: derived.starter_torque_nm.max(5.0),
            friction_scale: if derived.friction_scale.is_finite() {
                derived.friction_scale.clamp(0.05, 10.0)
            } else {
                1.0
            },
            disp_cc: derived.disp_cc.max(25.0),
            max_sle_solver_steps: derived.max_sle_solver_steps.clamp(16, 512),
            rotary_geom,
        };

        let mut soa = CylinderSoA {
            count: active_cyls,
            ..CylinderSoA::default()
        };

        // Populate bank, bore, journal throw, and rod geometry into SoA.
        if config.layout == EngineLayout::Rotary {
            let rg = assembly.rotary_geom.as_ref().expect("rotary geometry");
            for i in 0..active_cyls {
                let phase_deg = (360.0 / active_cyls as f64) * i as f64;
                let j_rad = phase_deg.to_radians();
                soa.bank_idx[i] = i as u16;
                soa.bank_angle_rad[i] = 0.0;
                soa.bank_unit_x[i] = 0.0;
                soa.bank_unit_y[i] = 1.0;
                soa.bank_normal_x[i] = 1.0;
                soa.bank_normal_y[i] = 0.0;
                soa.journal_offset_rad[i] = j_rad;
                let (sj, cj) = j_rad.sin_cos();
                soa.crank_pin_local_x[i] = rg.eccentricity_m * sj;
                soa.crank_pin_local_y[i] = rg.eccentricity_m * cj;
                soa.bore_m[i] = rg.generating_radius_m * 2.0;
                soa.bore_area_m2[i] = rg.rotor_width_m * rg.generating_radius_m;
                soa.clearance_vol_m3[i] = (config.chamber_cc.max(1.0)) * 1e-6;
                soa.rod_length_m[i] = rg.generating_radius_m;
                soa.cycle_phase_offset_rad[i] = j_rad;
                soa.cycle_total_offset_rad[i] = (2.0 * j_rad).rem_euclid(6.0 * PI);
            }
        } else {
            populate_piston_radial_soa(config, &assembly, active_cyls, &mut soa);
        }

        let rotary_lut = assembly
            .rotary_geom
            .as_ref()
            .map(RotaryChamberLut::from_geom);

        let dummy_desc = ConstraintDesc::Line1D {
            body_a: 0,
            local_a: DVec2::ZERO,
            normal: DVec2::X,
            offset: 0.0,
        };

        let mut state = Self {
            assembly,
            soa,
            bodies: [RigidBody2D::default(); MAX_BODIES],
            num_bodies: 1,
            constraints: [dummy_desc; MAX_CONSTRAINTS],
            num_constraints: 0,
            solver: JacobianSolver::new(),
            rk4: Rk4Integrator::new(),
            continuity: StateContinuityManager::default(),
            rotary_lut,
            crank_angle_rad: 0.0,
            total_crank_angle_rad: 0.0,
            crank_omega_rad_s: 0.0,
            rotary_angle_rad: 0.0,
            nan_clamped_count: 0,
        };

        state.continuity.target_inertia_kg_m2 = state.assembly.target_crank_inertia;
        state.continuity.current_inertia_kg_m2 = state.assembly.target_crank_inertia;
        state.build_bodies_and_constraints();
        state.project_kinematics_from_crank(0.0, 0.0);
        state
    }

    #[inline]
    pub fn cyl_count(&self) -> usize {
        self.soa.count
    }

    #[inline]
    pub fn crank_angle_rad(&self) -> f64 {
        self.crank_angle_rad
    }

    #[inline]
    pub fn total_crank_angle_rad(&self) -> f64 {
        self.total_crank_angle_rad
    }

    #[inline]
    pub fn crank_omega_rad_s(&self) -> f64 {
        self.crank_omega_rad_s
    }

    #[inline]
    pub fn rpm(&self) -> f64 {
        self.crank_omega_rad_s * (60.0 / (2.0 * PI))
    }

    #[inline]
    pub fn rotary_rotor_angle_rad(&self) -> f64 {
        self.rotary_angle_rad
    }

    /// Instantaneous chamber volume (m^3) for cylinder `cyl_idx` computed from integrated 2D rigid-body state.
    #[inline]
    pub fn cylinder_volume_m3(&self, cyl_idx: usize) -> f64 {
        if cyl_idx >= self.soa.count {
            return 0.0;
        }
        self.soa.volume_m3[cyl_idx]
    }

    /// Instantaneous `dV/dtheta` (m^3/rad) for cylinder `cyl_idx`.
    #[inline]
    pub fn cylinder_volume_derivative_m3_per_rad(&self, cyl_idx: usize) -> f64 {
        if cyl_idx >= self.soa.count {
            return 0.0;
        }
        self.soa.dvol_dtheta_m3[cyl_idx]
    }

    /// Analytical piston chamber volume (m^3) for cross-checking against rigid-body integration.
    pub fn analytical_piston_volume_m3(&self, cyl_idx: usize, crank_angle_rad: f64) -> f64 {
        if cyl_idx >= self.soa.count {
            return 0.0;
        }
        if self.assembly.layout == EngineLayout::Rotary {
            let Some(ref rg) = self.assembly.rotary_geom else {
                return self.soa.clearance_vol_m3[cyl_idx];
            };
            let phase = crank_angle_rad + self.soa.journal_offset_rad[cyl_idx];
            let (_, vols) = rg.compute_chambers(phase);
            return vols[0];
        }
        let phi_rel =
            crank_angle_rad + self.soa.journal_offset_rad[cyl_idx] - self.soa.bank_angle_rad[cyl_idx];
        let ana = analytical_slider_crank(
            self.assembly.crank_radius_m,
            self.soa.rod_length_m[cyl_idx],
            phi_rel,
        );
        let disp_from_tdc = (self.soa.tdc_wrist_y[cyl_idx] - ana.wrist_y).max(0.0);
        self.soa.clearance_vol_m3[cyl_idx] + self.soa.bore_area_m2[cyl_idx] * disp_from_tdc
    }

    /// Converts an axial cylinder gas force `force_n` (positive pushing piston downward toward crank)
    /// into instantaneous crank torque (N*m) via virtual work `F * dV/dtheta / A`.
    #[inline]
    pub fn piston_force_to_torque(&self, cyl_idx: usize, force_n: f64) -> f64 {
        if cyl_idx >= self.soa.count {
            return 0.0;
        }
        let area = self.soa.bore_area_m2[cyl_idx];
        if area <= 1e-9 {
            return 0.0;
        }
        force_n * (self.soa.dvol_dtheta_m3[cyl_idx] / area)
    }

    /// Returns the 3 combustion chamber volumes (m^3) for rotary `rotor_idx`.
    #[inline]
    pub fn rotary_chamber_volumes_m3(&self, rotor_idx: usize) -> [f64; 3] {
        if rotor_idx >= self.soa.count {
            return [0.0; 3];
        }
        self.soa.rotary_chamber_volumes_m3[rotor_idx]
    }

    /// Returns the 3 combustion chamber cross-sectional areas (m^2) for rotary `rotor_idx`.
    #[inline]
    pub fn rotary_chamber_areas_m2(&self, rotor_idx: usize) -> [f64; 3] {
        if rotor_idx >= self.soa.count {
            return [0.0; 3];
        }
        self.soa.rotary_chamber_areas_m2[rotor_idx]
    }

    /// Returns 4-stroke cycle angle in `[0, 4*PI)` for cylinder `cyl_idx` (`0` = firing TDC).
    #[inline]
    pub fn cylinder_cycle_angle_rad(&self, cyl_idx: usize) -> f64 {
        if cyl_idx >= self.soa.count {
            return 0.0;
        }
        let four_pi = 4.0 * PI;
        let mut raw = self.crank_angle_rad + self.soa.cycle_total_offset_rad[cyl_idx];
        if (0.0..16.0 * PI).contains(&raw) {
            let eight_pi = 8.0 * PI;
            if raw >= eight_pi {
                raw -= eight_pi;
            }
            if raw >= four_pi {
                raw -= four_pi;
            }
            raw
        } else {
            raw.rem_euclid(four_pi)
        }
    }

    /// Captures current kinematic and momentum state for live editing or JSON hot-reload.
    pub fn capture_continuity(&self) -> ContinuityState {
        let inertia = self.bodies[CRANK_BODY_IDX].inertia;
        ContinuityState {
            crank_angle_rad: self.crank_angle_rad,
            crank_omega_rad_s: self.crank_omega_rad_s,
            rotary_angle_rad: self.rotary_angle_rad,
            flywheel_inertia_kg_m2: inertia,
            flywheel_angular_momentum: inertia * self.crank_omega_rad_s,
            vehicle_mass_kg: 1350.0,
            vehicle_speed_mps: 0.0,
            vehicle_linear_momentum: 0.0,
            drivetrain_twist_rad: 0.0,
            drivetrain_twist_vel_rad_s: 0.0,
            gear_index: 0,
            clutch_engagement: 1.0,
            valid: true,
        }
    }

    /// Applies preserved continuity state after rebuilding or editing parameters.
    ///
    /// Preserves crank angle `theta`, angular velocity `omega` (never resets to 0 RPM),
    /// rotary rotor angle, and smoothly ramps inertia/friction deltas.
    pub fn apply_continuity(&mut self, prev: &ContinuityState) {
        let clean = self
            .continuity
            .begin_transition(prev, self.assembly.target_crank_inertia);
        self.nan_clamped_count = self.nan_clamped_count.saturating_add(self.continuity.nan_clamped_total);

        let preserved_theta = clean.crank_angle_rad;
        let preserved_omega = clean.crank_omega_rad_s;
        self.crank_angle_rad = preserved_theta;
        self.total_crank_angle_rad = preserved_theta;
        self.crank_omega_rad_s = preserved_omega;
        self.rotary_angle_rad = if self.assembly.layout == EngineLayout::Rotary {
            if clean.rotary_angle_rad.is_finite() {
                clean.rotary_angle_rad
            } else {
                preserved_theta / 3.0
            }
        } else {
            preserved_theta / 3.0
        };

        // Start crank inertia at ramped initial value so inertia step doesn't spike torque.
        let init_i = self.continuity.current_inertia_kg_m2.max(0.005);
        self.bodies[CRANK_BODY_IDX].inertia = init_i;
        self.bodies[CRANK_BODY_IDX].inv_inertia = 1.0 / init_i;

        // Re-project every piston/conrod/rotor analytically onto the new geometry at preserved (theta, omega).
        self.project_kinematics_from_crank(preserved_theta, preserved_omega);
    }

    /// Rebuilds the physics state for a hot-reloaded `EngineConfig` while keeping continuity intact.
    pub fn rebuild_with_continuity(&mut self, config: &EngineConfig, derived: &DerivedPhysics) {
        let prev = self.capture_continuity();
        *self = Self::new(config, derived);
        self.apply_continuity(&prev);
    }

    /// Returns internal RK4 substep count for caller step `dt` (1 for `dt <= 100 us`).
    #[inline]
    pub(crate) fn substep_count_for_dt(dt: f64) -> usize {
        if !dt.is_finite() || dt <= 0.0 {
            return 1;
        }
        // Sub-step internally only if caller passes a coarse dt > 100 us so RK4 remains stable.
        let max_sub_dt = 1.0 / 10_000.0;
        ((dt / max_sub_dt).ceil() as usize).clamp(1, 64)
    }

    /// Advances the 2D multi-body physics simulation by `dt` seconds with zero heap allocations.
    pub fn step(
        &mut self,
        dt: f64,
        cylinder_torques_nm: &[f64],
        external_load_nm: f64,
        starter_active: bool,
        starter_rpm_target: f64,
        valvetrain_friction_coeff: f64,
    ) -> PhysicsStepOutput {
        if !dt.is_finite() || dt <= 0.0 {
            return PhysicsStepOutput {
                crank_angle_rad: self.crank_angle_rad,
                crank_omega_rad_s: self.crank_omega_rad_s,
                rpm: self.rpm(),
                rotary_rotor_angle_rad: self.rotary_angle_rad,
                nan_clamped_count: self.nan_clamped_count,
                ..Default::default()
            };
        }

        let substeps = Self::substep_count_for_dt(dt);
        let sub_dt = dt / substeps as f64;

        let mut indicated_torque_nm = 0.0_f64;
        let active_n = self.soa.count.min(cylinder_torques_nm.len());
        for &t in &cylinder_torques_nm[..active_n] {
            if t.is_finite() {
                indicated_torque_nm += t;
            } else {
                self.nan_clamped_count += 1;
            }
        }
        let safe_ext_load = if external_load_nm.is_finite() {
            external_load_nm
        } else {
            self.nan_clamped_count += 1;
            0.0
        };
        let safe_vt_fric = if valvetrain_friction_coeff.is_finite() {
            valvetrain_friction_coeff.max(0.0)
        } else {
            self.nan_clamped_count += 1;
            0.8
        };
        let safe_starter_target_rpm = if starter_rpm_target.is_finite() {
            starter_rpm_target.clamp(50.0, 2000.0)
        } else {
            250.0
        };
        let starter_target_omega = safe_starter_target_rpm * (2.0 * PI / 60.0);

        let disp_liters = (self.assembly.disp_cc * 1e-3).max(0.025);
        let cyl_count = self.soa.count;
        let is_rotary = self.assembly.layout == EngineLayout::Rotary;
        let (fric_c0, fric_c1, fric_c2) = engine_friction_coeffs(disp_liters, cyl_count, is_rotary);
        let base_fric_gain = if safe_vt_fric > 0.0 && self.assembly.friction_scale > 0.0 {
            safe_vt_fric * self.assembly.friction_scale
        } else {
            0.0
        };
        let starter_cap_nm = self.assembly.starter_torque_nm;
        let starter_inv_span = 1.0 / (0.35 * starter_target_omega);
        let max_sle = self.assembly.max_sle_solver_steps;
        let nb = self.num_bodies;
        let nc = self.num_constraints;

        let mut last_metrics = crate::physics::solver::SolverMetrics::default();
        let mut last_friction_nm = 0.0_f64;
        let mut last_starter_nm = 0.0_f64;
        let mut last_net_nm = 0.0_f64;

        for _ in 0..substeps {
            let was_ramping = self.continuity.active_ramp;
            let (ramped_inertia, ramped_fric_scale) = self.continuity.advance_ramp(sub_dt);
            if was_ramping {
                let safe_inertia = ramped_inertia.max(0.005);
                self.bodies[CRANK_BODY_IDX].inertia = safe_inertia;
                self.bodies[CRANK_BODY_IDX].inv_inertia = 1.0 / safe_inertia;
            }
            let fric_gain = base_fric_gain * ramped_fric_scale;

            let mut stage_fric = 0.0;
            let mut stage_starter = 0.0;
            let mut stage_net = 0.0;

            last_metrics = self.rk4.integrate_step(
                &mut self.bodies,
                nb,
                &self.constraints[..nc],
                &mut self.solver,
                sub_dt,
                max_sle,
                |crank_omega_ccw| {
                    // Convert CCW body omega to CW engine crank omega.
                    let omega_cw = -crank_omega_ccw;
                    let fric = compute_engine_friction_nm(
                        omega_cw,
                        fric_c0,
                        fric_c1,
                        fric_c2,
                        fric_gain,
                    );
                    let starter = if starter_active && omega_cw < starter_target_omega {
                        let ramp = ((starter_target_omega - omega_cw) * starter_inv_span)
                            .clamp(0.0, 1.0);
                        starter_cap_nm * ramp
                    } else {
                        0.0
                    };
                    let net_cw = indicated_torque_nm + starter - safe_ext_load - fric;
                    stage_fric = fric;
                    stage_starter = starter;
                    stage_net = net_cw;
                    // RigidBody2D torque is CCW-positive.
                    -net_cw
                },
            );

            last_friction_nm = stage_fric;
            last_starter_nm = stage_starter;
            last_net_nm = stage_net;
            if last_metrics.nan_clamped {
                self.nan_clamped_count += 1;
            }

            // Advance unwrapped crank angle and wrap body angles modulo 12*PI (LCM of 4*PI and 6*PI).
            let raw_cw_theta = -self.bodies[CRANK_BODY_IDX].theta;
            let raw_cw_omega = -self.bodies[CRANK_BODY_IDX].omega;
            if !raw_cw_theta.is_finite() || !raw_cw_omega.is_finite() {
                self.nan_clamped_count += 1;
                self.project_kinematics_from_crank(self.crank_angle_rad, 0.0);
            } else {
                let mut dtheta = raw_cw_theta - self.crank_angle_rad;
                if !dtheta.is_finite() {
                    dtheta = 0.0;
                    self.nan_clamped_count += 1;
                }
                self.total_crank_angle_rad += dtheta;
                self.crank_angle_rad = raw_cw_theta;
                self.crank_omega_rad_s = raw_cw_omega.clamp(-3665.0, 3665.0);
                if (raw_cw_omega - self.crank_omega_rad_s).abs() > 1e-6 {
                    self.bodies[CRANK_BODY_IDX].omega = -self.crank_omega_rad_s;
                }
            }

            self.wrap_angles_if_needed();
        }

        // Update SoA telemetry, cylinder volumes, and rotary Shoelace chambers from integrated bodies.
        self.sync_soa_from_bodies();

        let eff_inertia = self.estimate_effective_inertia();
        PhysicsStepOutput {
            crank_angle_rad: self.crank_angle_rad,
            crank_omega_rad_s: self.crank_omega_rad_s,
            rpm: self.rpm(),
            rotary_rotor_angle_rad: self.rotary_angle_rad,
            indicated_torque_nm,
            friction_torque_nm: last_friction_nm,
            starter_torque_nm: last_starter_nm,
            net_crank_torque_nm: last_net_nm,
            effective_inertia_kg_m2: eff_inertia,
            max_constraint_error: last_metrics.max_position_error,
            sle_iterations_used: last_metrics.iterations_used,
            sle_residual: last_metrics.residual_norm,
            nan_clamped_count: self.nan_clamped_count,
        }
    }

    /// Populates `CylinderTelemetry` slice `[0..MAX_CYLS]` for `TelemetrySnapshot` without allocations.
    pub fn fill_cylinder_kinematics(&self, out: &mut [CylinderTelemetry; MAX_CYLS]) {
        let n = self.soa.count.min(MAX_CYLS);
        for (i, slot) in out.iter_mut().enumerate().take(n) {
            slot.bank_idx = self.soa.bank_idx[i];
            slot.bank_angle_rad = self.soa.bank_angle_rad[i] as f32;
            slot.crank_pin_x = self.soa.crank_pin_x[i] as f32;
            slot.crank_pin_y = self.soa.crank_pin_y[i] as f32;
            slot.wrist_y = self.soa.wrist_y[i] as f32;
        }
    }

    fn wrap_angles_if_needed(&mut self) {
        let cycle = 12.0 * PI;
        if self.crank_angle_rad >= cycle || self.crank_angle_rad < 0.0 {
            let wraps = (self.crank_angle_rad / cycle).floor();
            let shift_cw = wraps * cycle;
            self.crank_angle_rad -= shift_cw;
            // Crank body theta is CCW (-crank_angle_rad).
            self.bodies[CRANK_BODY_IDX].theta += shift_cw;
            if self.assembly.layout == EngineLayout::Rotary {
                let rotor_shift = shift_cw / 3.0;
                for i in 0..self.soa.count {
                    let rb = 1 + i;
                    if rb < self.num_bodies {
                        self.bodies[rb].theta += rotor_shift;
                    }
                }
            }
        }
        let two_pi = 2.0 * PI;
        let r = if self.assembly.layout == EngineLayout::Rotary && self.soa.count > 0 {
            -self.bodies[1].theta
        } else {
            self.crank_angle_rad / 3.0
        };
        self.rotary_angle_rad = if (0.0..4.0 * PI).contains(&r) {
            if r >= two_pi { r - two_pi } else { r }
        } else {
            r.rem_euclid(two_pi)
        };
    }

    fn build_bodies_and_constraints(&mut self) {
        let n = self.soa.count;
        self.bodies[CRANK_BODY_IDX] =
            RigidBody2D::new_pinned_rotator(self.assembly.target_crank_inertia, DVec2::ZERO, 0.0);

        if self.assembly.layout == EngineLayout::Rotary {
            let rg = self.assembly.rotary_geom.as_ref().expect("rotary geom");
            let mut c_idx = 0usize;
            for i in 0..n {
                let rotor_body_idx = 1 + i;
                self.bodies[rotor_body_idx] = RigidBody2D::new(
                    rg.rotor_mass_kg,
                    rg.rotor_inertia_kg_m2,
                    DVec2::ZERO,
                    0.0,
                );
                let j_ang = self.soa.journal_offset_rad[i];
                let ecc_local = DVec2::new(
                    rg.eccentricity_m * j_ang.sin(),
                    rg.eccentricity_m * j_ang.cos(),
                );
                self.constraints[c_idx] = ConstraintDesc::Revolute2D {
                    body_a: CRANK_BODY_IDX as u16,
                    local_a: ecc_local,
                    body_b: rotor_body_idx as u16,
                    local_b: DVec2::ZERO,
                };
                self.constraints[c_idx + 1] = ConstraintDesc::GearRatio1D {
                    body_a: rotor_body_idx as u16,
                    body_b: CRANK_BODY_IDX as u16,
                    ratio: 1.0 / 3.0,
                    phase_offset: -j_ang / 3.0,
                };
                c_idx += 2;
            }
            self.num_bodies = 1 + n;
            self.num_constraints = c_idx;
            return;
        }

        // Piston or Radial layout: 2 bodies (conrod, piston) + 3 constraint primitives (5 scalar rows) per cyl.
        let r = self.assembly.crank_radius_m;
        let master_idx = self.assembly.master_cyl_idx;
        let master_rod_body = (1 + 2 * master_idx) as u16;
        let mut c_idx = 0usize;

        for i in 0..n {
            let rod_body = (1 + 2 * i) as u16;
            let piston_body = (1 + 2 * i + 1) as u16;
            let l_rod = self.soa.rod_length_m[i];
            let rod_inertia = (self.assembly.conrod_mass_kg * l_rod * l_rod) / 12.0;

            self.bodies[rod_body as usize] = RigidBody2D::new(
                self.assembly.conrod_mass_kg,
                rod_inertia.max(1e-5),
                DVec2::ZERO,
                0.0,
            );
            self.bodies[piston_body as usize] =
                RigidBody2D::new_non_rotating(self.assembly.piston_mass_kg, DVec2::ZERO, 0.0);

            if self.assembly.layout == EngineLayout::Radial && i != master_idx {
                let link_local = DVec2::new(
                    self.soa.link_pin_local_x[i],
                    self.soa.link_pin_local_y[i],
                );
                self.constraints[c_idx] = ConstraintDesc::Revolute2D {
                    body_a: master_rod_body,
                    local_a: link_local,
                    body_b: rod_body,
                    local_b: DVec2::new(0.0, -0.5 * l_rod),
                };
            } else {
                let j_ang = self.soa.journal_offset_rad[i];
                let crank_local = DVec2::new(r * j_ang.sin(), r * j_ang.cos());
                self.constraints[c_idx] = ConstraintDesc::Revolute2D {
                    body_a: CRANK_BODY_IDX as u16,
                    local_a: crank_local,
                    body_b: rod_body,
                    local_b: DVec2::new(0.0, -0.5 * l_rod),
                };
            }
            self.constraints[c_idx + 1] = ConstraintDesc::Revolute2D {
                body_a: rod_body,
                local_a: DVec2::new(0.0, 0.5 * l_rod),
                body_b: piston_body,
                local_b: DVec2::ZERO,
            };
            self.constraints[c_idx + 2] = ConstraintDesc::Line1D {
                body_a: piston_body,
                local_a: DVec2::ZERO,
                normal: DVec2::new(self.soa.bank_normal_x[i], self.soa.bank_normal_y[i]),
                offset: 0.0,
            };
            c_idx += 3;
        }

        self.num_bodies = 1 + 2 * n;
        self.num_constraints = c_idx;
    }

    /// Analytically initializes/re-projects all rigid bodies so `C(q) = 0` and `J*v = 0`
    /// at the specified `theta_cw` and `omega_cw`.
    pub fn project_kinematics_from_crank(&mut self, theta_cw: f64, omega_cw: f64) {
        let safe_theta = if theta_cw.is_finite() { theta_cw } else { 0.0 };
        let safe_omega = if omega_cw.is_finite() {
            omega_cw.clamp(-3665.0, 3665.0)
        } else {
            0.0
        };
        let n = self.soa.count;
        self.crank_angle_rad = safe_theta.rem_euclid(12.0 * PI);
        self.crank_omega_rad_s = safe_omega;

        self.bodies[CRANK_BODY_IDX].pos = DVec2::ZERO;
        self.bodies[CRANK_BODY_IDX].theta = -self.crank_angle_rad;
        self.bodies[CRANK_BODY_IDX].vel = DVec2::ZERO;
        self.bodies[CRANK_BODY_IDX].omega = -safe_omega;

        if self.assembly.layout == EngineLayout::Rotary {
            let e = self.assembly.crank_radius_m;
            for i in 0..n {
                let phi = self.crank_angle_rad + self.soa.journal_offset_rad[i];
                let pos = DVec2::new(e * phi.sin(), e * phi.cos());
                let vel = DVec2::new(safe_omega * e * phi.cos(), -safe_omega * e * phi.sin());
                let rb = 1 + i;
                let phase_off = -self.soa.journal_offset_rad[i] / 3.0;
                self.bodies[rb].pos = pos;
                self.bodies[rb].vel = vel;
                self.bodies[rb].theta = phase_off + self.bodies[CRANK_BODY_IDX].theta / 3.0;
                self.bodies[rb].omega = -safe_omega / 3.0;
            }
            self.rotary_angle_rad = (-self.bodies[1].theta).rem_euclid(2.0 * PI);
            self.sync_soa_from_bodies();
            return;
        }

        let r = self.assembly.crank_radius_m;
        if self.assembly.layout == EngineLayout::Radial {
            // Project master cylinder first.
            let m_idx = self.assembly.master_cyl_idx;
            self.project_single_slider_crank(m_idx, self.crank_angle_rad, safe_omega, r);

            // Then project every articulated slave cylinder from the master rod's link pins.
            let master_rod = self.bodies[1 + 2 * m_idx];
            for i in 0..n {
                if i == m_idx {
                    continue;
                }
                let link_local =
                    DVec2::new(self.soa.link_pin_local_x[i], self.soa.link_pin_local_y[i]);
                let link_r_world = rotate_vec2(link_local, master_rod.theta);
                let pin_pos = master_rod.pos + link_r_world;
                let pin_vel = master_rod.world_point_velocity(link_r_world);

                let u = DVec2::new(self.soa.bank_unit_x[i], self.soa.bank_unit_y[i]);
                let n_vec = DVec2::new(self.soa.bank_normal_x[i], self.soa.bank_normal_y[i]);
                let l_link = self.soa.rod_length_m[i];

                let pu = pin_pos.dot(u);
                let pn = pin_pos.dot(n_vec);
                let dpu = pin_vel.dot(u);
                let dpn = pin_vel.dot(n_vec);
                let h = (l_link * l_link - pn * pn).max(1e-8).sqrt();
                let s = pu + h;
                let ds = dpu - (pn * dpn) / h;

                let wrist_pos = s * u;
                let wrist_vel = ds * u;
                self.set_rod_and_piston_from_pins(i, pin_pos, pin_vel, wrist_pos, wrist_vel, l_link);
            }
        } else {
            for i in 0..n {
                self.project_single_slider_crank(i, self.crank_angle_rad, safe_omega, r);
            }
        }

        self.sync_soa_from_bodies();
    }

    fn project_single_slider_crank(&mut self, i: usize, theta_cw: f64, omega_cw: f64, r: f64) {
        let phi = theta_cw + self.soa.journal_offset_rad[i];
        let pin_pos = DVec2::new(r * phi.sin(), r * phi.cos());
        let pin_vel = DVec2::new(omega_cw * r * phi.cos(), -omega_cw * r * phi.sin());

        let beta = self.soa.bank_angle_rad[i];
        let l = self.soa.rod_length_m[i];
        let ana = analytical_slider_crank(r, l, phi - beta);

        let u = DVec2::new(self.soa.bank_unit_x[i], self.soa.bank_unit_y[i]);
        let wrist_pos = ana.wrist_y * u;
        let wrist_vel = (ana.d_wrist_d_theta * omega_cw) * u;
        self.set_rod_and_piston_from_pins(i, pin_pos, pin_vel, wrist_pos, wrist_vel, l);
    }

    fn set_rod_and_piston_from_pins(
        &mut self,
        i: usize,
        pin_pos: DVec2,
        pin_vel: DVec2,
        wrist_pos: DVec2,
        wrist_vel: DVec2,
        l_rod: f64,
    ) {
        let rod_vec = wrist_pos - pin_pos;
        let rod_vel_diff = wrist_vel - pin_vel;
        let rod_theta = (-rod_vec.x).atan2(rod_vec.y);
        let rod_omega = (rod_vel_diff.x * (-rod_vec.y) + rod_vel_diff.y * rod_vec.x)
            / (l_rod * l_rod).max(1e-8);

        let rod_idx = 1 + 2 * i;
        let piston_idx = 1 + 2 * i + 1;
        self.bodies[rod_idx].pos = 0.5 * (pin_pos + wrist_pos);
        self.bodies[rod_idx].vel = 0.5 * (pin_vel + wrist_vel);
        self.bodies[rod_idx].theta = rod_theta;
        self.bodies[rod_idx].omega = rod_omega;

        self.bodies[piston_idx].pos = wrist_pos;
        self.bodies[piston_idx].vel = wrist_vel;
        self.bodies[piston_idx].theta = -self.soa.bank_angle_rad[i];
        self.bodies[piston_idx].omega = 0.0;
    }

    fn sync_soa_from_bodies(&mut self) {
        let n = self.soa.count;
        let crank = self.bodies[CRANK_BODY_IDX];

        if self.assembly.layout == EngineLayout::Rotary {
            let Some(ref rg) = self.assembly.rotary_geom else {
                return;
            };
            if let Some(ref lut) = self.rotary_lut {
                for i in 0..n {
                    let rotor = self.bodies[1 + i];
                    let ecc_phase = self.crank_angle_rad + self.soa.journal_offset_rad[i];
                    let (areas, vols, dv_dtheta) = lut.compute_chambers_fast(ecc_phase);
                    self.soa.crank_pin_x[i] = rotor.pos.x;
                    self.soa.crank_pin_y[i] = rotor.pos.y;
                    self.soa.wrist_y[i] = rg.generating_radius_m;
                    self.soa.wrist_vel[i] = 0.0;
                    self.soa.rod_angle_rad[i] = -rotor.theta;
                    self.soa.rotary_chamber_areas_m2[i] = areas;
                    self.soa.rotary_chamber_volumes_m3[i] = vols;
                    self.soa.volume_m3[i] = vols[0];
                    self.soa.dvol_dtheta_m3[i] = dv_dtheta;
                }
            }
            return;
        }

        let r = self.assembly.crank_radius_m;
        let is_radial = self.assembly.layout == EngineLayout::Radial;
        let m_idx = self.assembly.master_cyl_idx;
        let master_rod = self.bodies[1 + 2 * m_idx];
        let (s_crank, c_crank) = crank.theta.sin_cos();
        let (s_master, c_master) = if is_radial {
            master_rod.theta.sin_cos()
        } else {
            (0.0, 1.0)
        };
        let use_vel_deriv = self.crank_omega_rad_s.abs() > 1e-3;
        let inv_omega = if use_vel_deriv {
            1.0 / self.crank_omega_rad_s
        } else {
            0.0
        };

        for i in 0..n {
            let rod = self.bodies[1 + 2 * i];
            let piston = self.bodies[1 + 2 * i + 1];

            let pin_world = if is_radial && i != m_idx {
                let lx = self.soa.link_pin_local_x[i];
                let ly = self.soa.link_pin_local_y[i];
                DVec2::new(
                    master_rod.pos.x + lx * c_master - ly * s_master,
                    master_rod.pos.y + lx * s_master + ly * c_master,
                )
            } else {
                let lx = self.soa.crank_pin_local_x[i];
                let ly = self.soa.crank_pin_local_y[i];
                DVec2::new(
                    crank.pos.x + lx * c_crank - ly * s_crank,
                    crank.pos.y + lx * s_crank + ly * c_crank,
                )
            };

            let ux = self.soa.bank_unit_x[i];
            let uy = self.soa.bank_unit_y[i];
            let wy = piston.pos.x * ux + piston.pos.y * uy;
            let wv = piston.vel.x * ux + piston.vel.y * uy;
            let stroke_pos = (self.soa.tdc_wrist_y[i] - wy).max(0.0);

            self.soa.crank_pin_x[i] = pin_world.x;
            self.soa.crank_pin_y[i] = pin_world.y;
            self.soa.wrist_y[i] = wy;
            self.soa.wrist_vel[i] = wv;
            self.soa.rod_angle_rad[i] = rod.theta;
            self.soa.volume_m3[i] =
                self.soa.clearance_vol_m3[i] + self.soa.bore_area_m2[i] * stroke_pos;

            // Compute exact dV/dtheta = -bore_area * d(wrist_y)/dtheta.
            if use_vel_deriv {
                self.soa.dvol_dtheta_m3[i] =
                    -self.soa.bore_area_m2[i] * (wv * inv_omega);
            } else {
                let phi_rel = self.crank_angle_rad + self.soa.journal_offset_rad[i]
                    - self.soa.bank_angle_rad[i];
                let ana = analytical_slider_crank(r, self.soa.rod_length_m[i], phi_rel);
                self.soa.dvol_dtheta_m3[i] = -self.soa.bore_area_m2[i] * ana.d_wrist_d_theta;
            }
        }
    }

    fn estimate_effective_inertia(&self) -> f64 {
        let base = self.bodies[CRANK_BODY_IDX].inertia;
        if self.assembly.layout == EngineLayout::Rotary {
            let Some(ref rg) = self.assembly.rotary_geom else {
                return base;
            };
            let per_rotor = rg.rotor_mass_kg * rg.eccentricity_m * rg.eccentricity_m
                + rg.rotor_inertia_kg_m2 / 9.0;
            return base + per_rotor * self.soa.count as f64;
        }
        let r = self.assembly.crank_radius_m;
        let recip_est = 0.5 * (self.assembly.piston_mass_kg + self.assembly.conrod_mass_kg) * r * r;
        base + recip_est * self.soa.count as f64
    }
}

#[inline]
fn engine_friction_coeffs(disp_liters: f64, cyl_count: usize, is_rotary: bool) -> (f64, f64, f64) {
    let cyls = cyl_count.max(1) as f64;
    // Wankel rotary fires once per eccentric rev per rotor (2x 4-stroke breathing rate per swept L).
    let eff_disp = if is_rotary {
        disp_liters * 1.95
    } else {
        disp_liters
    };

    // Explicit FMEP-calibrated mechanical drag:
    // c0: piston ring / apex seal dry + oil-pump/accessory boundary friction (N*m)
    // c1: oil film viscous shear + pumping drag (N*m / (rad/s))
    // c2: crank windage & high-RPM valvetrain/pumping quadratic drag (N*m / (rad/s)^2)
    let c0 = 0.32 + 4.2 * eff_disp + 0.18 * cyls;
    let c1 = 0.0006 + 0.0105 * eff_disp + 0.00022 * cyls;
    let c2 = 0.85e-5 * eff_disp + 0.18e-6 * cyls;
    (c0, c1, c2)
}

#[inline]
fn compute_engine_friction_nm(
    omega_cw: f64,
    c0: f64,
    c1: f64,
    c2: f64,
    fric_gain: f64,
) -> f64 {
    if fric_gain <= 0.0 || !omega_cw.is_finite() {
        return 0.0;
    }
    let abs_w = omega_cw.abs();
    let sign_smooth = (omega_cw * 0.2).tanh();
    sign_smooth * (c0 + c1 * abs_w + c2 * abs_w * abs_w) * fric_gain
}

fn populate_piston_radial_soa(
    config: &EngineConfig,
    assembly: &CrankAssembly,
    active_cyls: usize,
    soa: &mut CylinderSoA,
) {
    let r = assembly.crank_radius_m;
    let l_master = assembly.master_rod_length_m;
    let mut cyl_idx = 0usize;
    let bank_count = config.banks.len().max(1);

    for (b_idx, bank) in config.banks.iter().enumerate() {
        let bank_cyls = bank.cyls.max(1);
        let bore_m = (bank.bore_mm.max(10.0)) * 1e-3;
        let bore_area_m2 = PI * (0.5 * bore_m).powi(2);

        for c in 0..bank_cyls {
            if cyl_idx >= active_cyls {
                break;
            }
            let cyl_angle_deg = if config.layout == EngineLayout::Radial && bank_cyls > 1 {
                bank.angle_deg + (c as f64) * (360.0 / bank_cyls as f64)
            } else {
                bank.angle_deg
            };
            let beta = cyl_angle_deg.to_radians();
            let ux = beta.sin();
            let uy = beta.cos();
            let nx = beta.cos();
            let ny = -beta.sin();

            let throw_deg = compute_bank_throw_deg(
                config.crank_plane,
                bank_cyls,
                c,
                bank_count,
                b_idx,
            );
            let explicit_offset = bank.rod_journal_offset_deg.unwrap_or(0.0);
            let journal_rad = (throw_deg + explicit_offset).to_radians();
            let (sj, cj) = journal_rad.sin_cos();

            soa.bank_idx[cyl_idx] = b_idx as u16;
            soa.bank_angle_rad[cyl_idx] = beta;
            soa.bank_unit_x[cyl_idx] = ux;
            soa.bank_unit_y[cyl_idx] = uy;
            soa.bank_normal_x[cyl_idx] = nx;
            soa.bank_normal_y[cyl_idx] = ny;
            soa.journal_offset_rad[cyl_idx] = journal_rad;
            soa.crank_pin_local_x[cyl_idx] = r * sj;
            soa.crank_pin_local_y[cyl_idx] = r * cj;
            soa.bore_m[cyl_idx] = bore_m;
            soa.bore_area_m2[cyl_idx] = bore_area_m2;
            soa.clearance_vol_m3[cyl_idx] = (config.chamber_cc.max(0.5)) * 1e-6;
            soa.rod_length_m[cyl_idx] = l_master;
            soa.tdc_wrist_y[cyl_idx] = r + l_master;
            soa.is_master_rod[cyl_idx] =
                config.layout == EngineLayout::Radial && cyl_idx == assembly.master_cyl_idx;

            cyl_idx += 1;
        }
    }

    // Configure articulated master-slave geometry for Radial engines.
    if config.layout == EngineLayout::Radial && active_cyls > 1 {
        let m_idx = assembly.master_cyl_idx;
        let master_beta = soa.bank_angle_rad[m_idx];
        let r_link = assembly.link_pin_radius_m;
        let l_link = (l_master - r_link).max(1.35 * r);

        for i in 0..active_cyls {
            if i == m_idx {
                continue;
            }
            let delta_beta = soa.bank_angle_rad[i] - master_beta;
            soa.link_pin_local_x[i] = r_link * delta_beta.sin();
            soa.link_pin_local_y[i] = -0.5 * l_master + r_link * delta_beta.cos();
            soa.rod_length_m[i] = l_link;

            // Scan exact slave TDC wrist_y across one revolution so clearance volume stays positive.
            let m_journal = soa.journal_offset_rad[m_idx];
            let m_u = DVec2::new(soa.bank_unit_x[m_idx], soa.bank_unit_y[m_idx]);
            let s_u = DVec2::new(soa.bank_unit_x[i], soa.bank_unit_y[i]);
            let s_n = DVec2::new(soa.bank_normal_x[i], soa.bank_normal_y[i]);
            let link_loc = DVec2::new(soa.link_pin_local_x[i], soa.link_pin_local_y[i]);

            let mut max_wrist = 0.0_f64;
            for step in 0..360 {
                let th = (2.0 * PI * step as f64) / 360.0;
                let phi = th + m_journal;
                let pin_pos = DVec2::new(r * phi.sin(), r * phi.cos());
                let ana = analytical_slider_crank(r, l_master, phi - master_beta);
                let wrist_m = ana.wrist_y * m_u;
                let d_m = wrist_m - pin_pos;
                let m_com = 0.5 * (pin_pos + wrist_m);
                let m_theta = (-d_m.x).atan2(d_m.y);
                let link_world = m_com + rotate_vec2(link_loc, m_theta);
                let pu = link_world.dot(s_u);
                let pn = link_world.dot(s_n);
                let s_y = pu + (l_link * l_link - pn * pn).max(1e-8).sqrt();
                if s_y > max_wrist {
                    max_wrist = s_y;
                }
            }
            soa.tdc_wrist_y[i] = max_wrist;
        }
    }

    // Assign 4-stroke cycle phase offsets (`0` or `2*PI`) using `firing_order` or de-duplication.
    assign_four_stroke_phases(config, active_cyls, soa);
}

fn compute_bank_throw_deg(
    crank_plane: CrankPlane,
    bank_cyls: usize,
    cyl_in_bank: usize,
    _bank_count: usize,
    _bank_idx: usize,
) -> f64 {
    match crank_plane {
        CrankPlane::RadialMaster | CrankPlane::Rotary2to3 => 0.0,
        CrankPlane::FlatPlane => {
            if bank_cyls == 4 {
                [0.0, 180.0, 180.0, 0.0][cyl_in_bank]
            } else if bank_cyls.is_multiple_of(2) {
                (cyl_in_bank % 2) as f64 * 180.0
            } else {
                (cyl_in_bank as f64) * 360.0 / (bank_cyls as f64)
            }
        }
        CrankPlane::CrossPlane => {
            if bank_cyls == 4 {
                [0.0, 90.0, 270.0, 180.0][cyl_in_bank]
            } else if bank_cyls == 2 {
                [0.0, 90.0][cyl_in_bank]
            } else {
                (cyl_in_bank as f64) * 360.0 / (bank_cyls as f64)
            }
        }
        CrankPlane::EvenFire => {
            if bank_cyls == 1 {
                0.0
            } else if bank_cyls == 4 {
                [0.0, 180.0, 180.0, 0.0][cyl_in_bank]
            } else if bank_cyls == 6 {
                [0.0, 240.0, 120.0, 120.0, 240.0, 0.0][cyl_in_bank]
            } else {
                (cyl_in_bank as f64) * 360.0 / (bank_cyls as f64)
            }
        }
    }
}

#[inline]
fn cylinder_firing_tdc_candidates(soa: &CylinderSoA, cyl: usize) -> (f64, f64) {
    // `cylinder_cycle_angle_rad` evaluates:
    //   (crank + journal_offset - bank_angle + cycle_phase_offset) mod (4*PI)
    // Firing TDC (cycle == 0) occurs at crank angle:
    //   offset = 0.0    -> theta_0 = (bank_angle - journal_offset) mod (4*PI)
    //   offset = 2.0*PI -> theta_1 = (theta_0 + 2.0*PI) mod (4*PI)
    let theta_0 = (soa.bank_angle_rad[cyl] - soa.journal_offset_rad[cyl]).rem_euclid(4.0 * PI);
    let theta_1 = (theta_0 + 2.0 * PI).rem_euclid(4.0 * PI);
    (theta_0, theta_1)
}

fn pick_four_stroke_offset(
    soa: &CylinderSoA,
    cyl: usize,
    active_cyls: usize,
    assigned: &[bool; MAX_CYLS],
    assigned_firing_theta: &[f64; MAX_CYLS],
    target_theta: Option<f64>,
) -> (f64, f64) {
    let (theta_0, theta_1) = cylinder_firing_tdc_candidates(soa, cyl);
    let mut count_0 = 0usize;
    let mut count_1 = 0usize;
    for j in 0..active_cyls {
        if !assigned[j] {
            continue;
        }
        if angular_dist_4stroke(theta_0, assigned_firing_theta[j]) < 0.09 {
            count_0 += 1;
        }
        if angular_dist_4stroke(theta_1, assigned_firing_theta[j]) < 0.09 {
            count_1 += 1;
        }
    }

    let choose_2pi = if count_0 != count_1 {
        // Always separate shared-TDC cylinders across the two 360-deg revolutions of the 4-stroke cycle.
        count_1 < count_0
    } else if let Some(target) = target_theta {
        let err0 = angular_dist_4stroke(theta_0, target);
        let err1 = angular_dist_4stroke(theta_1, target);
        if (err1 - err0).abs() > 1e-9 {
            err1 < err0
        } else {
            theta_1 < theta_0
        }
    } else {
        theta_1 < theta_0
    };

    if choose_2pi {
        (2.0 * PI, theta_1)
    } else {
        (0.0, theta_0)
    }
}

fn assign_four_stroke_phases(config: &EngineConfig, active_cyls: usize, soa: &mut CylinderSoA) {
    let n = active_cyls.min(MAX_CYLS);
    let mut assigned = [false; MAX_CYLS];
    let mut assigned_firing_theta = [0.0_f64; MAX_CYLS];

    if let Some(ref order) = config.firing_order
        && !order.is_empty()
    {
        let has_zero = order.contains(&0);
        let one_based = !has_zero && order.iter().all(|&x| x >= 1 && x <= n);
        let first_valid = order.iter().find_map(|&raw_cyl| {
            let cyl = if one_based { raw_cyl - 1 } else { raw_cyl };
            (cyl < n).then_some(cyl)
        });

        if let Some(first_cyl) = first_valid {
            let (a0, a1) = cylinder_firing_tdc_candidates(soa, first_cyl);
            let anchor_theta = a0.min(a1);
            let slot_step = (4.0 * PI) / (order.len() as f64);

            for (slot, &raw_cyl) in order.iter().enumerate() {
                let cyl = if one_based { raw_cyl - 1 } else { raw_cyl };
                if cyl >= n || assigned[cyl] {
                    continue;
                }
                let target_theta = (anchor_theta + slot as f64 * slot_step).rem_euclid(4.0 * PI);
                let (offset, firing_theta) = pick_four_stroke_offset(
                    soa,
                    cyl,
                    n,
                    &assigned,
                    &assigned_firing_theta,
                    Some(target_theta),
                );
                soa.cycle_phase_offset_rad[cyl] = offset;
                assigned[cyl] = true;
                assigned_firing_theta[cyl] = firing_theta;
            }
        }
    }

    // Assign any remaining or unordered cylinders with automatic shared-TDC separation.
    for cyl in 0..n {
        if assigned[cyl] {
            continue;
        }
        let (offset, firing_theta) =
            pick_four_stroke_offset(soa, cyl, n, &assigned, &assigned_firing_theta, None);
        soa.cycle_phase_offset_rad[cyl] = offset;
        assigned[cyl] = true;
        assigned_firing_theta[cyl] = firing_theta;
    }

    for cyl in 0..n {
        soa.cycle_total_offset_rad[cyl] = (soa.journal_offset_rad[cyl]
            - soa.bank_angle_rad[cyl]
            + soa.cycle_phase_offset_rad[cyl])
            .rem_euclid(4.0 * PI);
    }
}

#[inline]
fn angular_dist_4stroke(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(4.0 * PI);
    d.min(4.0 * PI - d)
}
