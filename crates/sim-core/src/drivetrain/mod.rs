pub mod clutch;
pub mod dyno;
pub mod flex_load;
pub mod transmission;

pub use clutch::{ClutchModel, TorqueConverterModel};
pub use dyno::VirtualDynoPid;
pub use flex_load::{DrivetrainFlexCoupling, VehicleLoadModel};
pub use transmission::{MAX_GEARS, TransmissionState};

use std::f64::consts::PI;

use crate::schema::{DerivedPhysics, EngineConfig, TransmissionType};
use crate::types::ShiftSfxKind;

/// Telemetry and coupling output returned by `DrivetrainSystem::step`.
#[derive(Debug, Clone, Copy, Default)]
pub struct DrivetrainStepOutput {
    pub load_torque_on_engine_nm: f64,
    pub engine_ignition_cut: bool,
    pub wheel_omega_rad_s: f64,
    pub output_shaft_rpm: f64,
    pub vehicle_speed_mps: f64,
    pub vehicle_speed_kmh: f64,
    pub vehicle_speed_mph: f64,
    pub effective_gear_ratio: f64,
    pub final_drive_ratio: f64,
    pub drivetrain_efficiency: f64,
    pub clutch_engagement: f64,
    pub gear_index: i8,
    pub shift_in_progress: bool,
    pub shift_sfx_seq: u64,
    pub last_shift_kind: ShiftSfxKind,
    pub gear_whine_level: f32,
    pub flex_twist_rad: f64,
    pub flex_torque_nm: f64,
    pub dyno_load_nm: f64,
    pub torque_nm: f64,
    pub torque_lbft: f64,
    pub power_hp: f64,
    pub power_kw: f64,
    pub nan_clamped_count: u64,
}

/// Integrated Car & Motorcycle drivetrain, flex coupling, vehicle load, and Virtual Dyno PID.
///
/// Executes zero heap allocations inside `step(...)`.
#[derive(Debug, Clone)]
pub struct DrivetrainSystem {
    pub clutch: ClutchModel,
    pub torque_converter: TorqueConverterModel,
    pub transmission: TransmissionState,
    pub flex: DrivetrainFlexCoupling,
    pub vehicle_load: VehicleLoadModel,
    pub dyno: VirtualDynoPid,
    pub input_shaft_omega_rad_s: f64,
    pub input_shaft_inertia_kg_m2: f64,
    pub wheel_omega_rad_s: f64,
    pub throttle_norm: f64,
    pub brake_norm: f64,
    nan_clamped_count: u64,
}

impl DrivetrainSystem {
    pub fn new(config: &EngineConfig, derived: &DerivedPhysics) -> Self {
        let transmission = TransmissionState::new(config, derived.effective_final_drive);
        let clutch = ClutchModel::new(derived.max_clutch_torque_nm);
        let torque_converter = TorqueConverterModel::new(derived.max_clutch_torque_nm * 0.45);
        let flex = DrivetrainFlexCoupling::new(derived.flex_stiffness_nm_rad, derived.flex_damping);
        let vehicle_load = VehicleLoadModel::new(
            config,
            derived.rolling_resistance_n,
            transmission.wheel_radius_m,
        );
        let dyno = VirtualDynoPid::new(
            derived.crank_flywheel_inertia,
            derived.max_clutch_torque_nm,
        );

        Self {
            clutch,
            torque_converter,
            transmission,
            flex,
            vehicle_load,
            dyno,
            input_shaft_omega_rad_s: 0.0,
            input_shaft_inertia_kg_m2: (derived.crank_flywheel_inertia * 0.12).clamp(0.003, 0.018),
            wheel_omega_rad_s: 0.0,
            throttle_norm: 0.0,
            brake_norm: 0.0,
            nan_clamped_count: 0,
        }
    }

    /// Rebuilds drivetrain config on live edit / JSON hot-reload while preserving vehicle
    /// velocity, gear selection, clutch engagement, flex twist, and dyno settings.
    pub fn rebuild_with_continuity(&mut self, config: &EngineConfig, derived: &DerivedPhysics) {
        let prev_speed_mps = self.vehicle_speed_mps();
        let prev_gear = self.transmission.gear_index;
        let prev_user_clutch = self.clutch.user_engagement;
        let prev_twist = self.flex.twist_rad;
        let prev_twist_vel = self.flex.twist_vel_rad_s;
        let prev_dyno_on = self.dyno.enabled;
        let prev_dyno_hold = self.dyno.hold_enabled;
        let prev_dyno_rpm = self.dyno.target_rpm;
        let prev_sfx_seq = self.transmission.shift_sfx_seq;

        *self = Self::new(config, derived);

        let safe_speed = if prev_speed_mps.is_finite() {
            prev_speed_mps
        } else {
            self.nan_clamped_count += 1;
            0.0
        };
        self.wheel_omega_rad_s = safe_speed / self.transmission.wheel_radius_m.max(0.05);
        let max_g = self.transmission.num_gears as i8;
        self.transmission.gear_index = prev_gear.clamp(-1, max_g);
        self.transmission.shift_sfx_seq = prev_sfx_seq;
        self.clutch.set_user_engagement(prev_user_clutch);
        self.flex.twist_rad = if prev_twist.is_finite() {
            prev_twist.clamp(-1.5, 1.5)
        } else {
            0.0
        };
        self.flex.twist_vel_rad_s = if prev_twist_vel.is_finite() {
            prev_twist_vel
        } else {
            0.0
        };
        self.dyno.set_enabled(prev_dyno_on);
        self.dyno.set_hold_enabled(prev_dyno_hold);
        self.dyno.set_target_rpm(prev_dyno_rpm);

        let ratio = self.transmission.total_ratio();
        if ratio.abs() > 1e-6 {
            self.input_shaft_omega_rad_s = self.wheel_omega_rad_s * ratio;
        }
    }

    pub fn set_clutch_pct(&mut self, pct: f32) {
        if pct.is_finite() {
            self.clutch.set_user_engagement((pct as f64) * 0.01);
        }
    }

    pub fn set_throttle_norm(&mut self, throttle_0_to_1: f64) {
        if throttle_0_to_1.is_finite() {
            self.throttle_norm = throttle_0_to_1.clamp(0.0, 1.0);
        }
    }

    pub fn set_brake(&mut self, brake_0_to_1: f64) {
        if brake_0_to_1.is_finite() {
            self.brake_norm = brake_0_to_1.clamp(0.0, 1.0);
        }
    }

    pub fn shift_up(&mut self) {
        self.transmission.request_shift_up();
    }

    pub fn shift_down(&mut self) {
        self.transmission.request_shift_down();
    }

    pub fn set_gear(&mut self, gear: i8) {
        self.transmission.set_gear(gear);
    }

    pub fn set_dyno(&mut self, on: bool) {
        self.dyno.set_enabled(on);
    }

    pub fn set_dyno_hold(&mut self, hold: bool) {
        self.dyno.set_hold_enabled(hold);
    }

    pub fn set_dyno_hold_rpm(&mut self, rpm: f64) {
        self.dyno.set_target_rpm(rpm);
    }

    #[inline]
    pub fn vehicle_speed_mps(&self) -> f64 {
        if !self.wheel_omega_rad_s.is_finite() || !self.transmission.wheel_radius_m.is_finite() {
            return 0.0;
        }
        let v = self.wheel_omega_rad_s * self.transmission.wheel_radius_m;
        if v.abs() < 0.005 { 0.0 } else { v }
    }

    /// Advances clutch, transmission, flex coupling, vehicle load, and Virtual Dyno PID
    /// by `dt` seconds with zero heap allocations.
    pub fn step(
        &mut self,
        dt: f64,
        engine_omega_rad_s: f64,
        engine_inertia_kg_m2: f64,
        indicated_torque_nm: f64,
    ) -> DrivetrainStepOutput {
        if !dt.is_finite() || dt <= 0.0 {
            return self.build_output(0.0, 0.0);
        }
        let safe_eng_omega = if engine_omega_rad_s.is_finite() {
            engine_omega_rad_s
        } else {
            self.nan_clamped_count += 1;
            0.0
        };
        let safe_eng_inertia = if engine_inertia_kg_m2.is_finite() && engine_inertia_kg_m2 > 0.0 {
            engine_inertia_kg_m2
        } else {
            0.05
        };

        // 1. Advance transmission shift / CVT state.
        self.transmission
            .step(dt, self.wheel_omega_rad_s, self.throttle_norm);
        self.clutch.shift_engagement = self.transmission.shift_clutch_override;

        let gear_ratio = self.transmission.current_gear_ratio();
        let final_drive = self.transmission.final_drive_ratio;
        let total_ratio = gear_ratio * final_drive;
        let gear_engaged = self.transmission.gear_index != 0
            && gear_ratio.abs() > 0.05
            && total_ratio.abs() > 0.05;

        // 2. Compute engine-to-transmission coupling torque (Auto Torque Converter vs Friction Clutch).
        let (engine_coupling_load_nm, trans_input_drive_nm) =
            if self.transmission.trans_type == TransmissionType::Auto {
                self.torque_converter.compute_torques(
                    safe_eng_omega,
                    self.input_shaft_omega_rad_s,
                    gear_engaged,
                    self.clutch.effective_engagement(),
                )
            } else {
                let t_clutch = self.clutch.compute_torque(
                    dt,
                    safe_eng_omega,
                    self.input_shaft_omega_rad_s,
                    safe_eng_inertia,
                    self.input_shaft_inertia_kg_m2,
                );
                (t_clutch, t_clutch)
            };

        // 3. Step driveshaft flex coupling & integrate input shaft + wheel angular velocities.
        let eff = self.transmission.total_efficiency;
        let wheel_equiv_inertia = self.vehicle_load.equivalent_wheel_inertia();
        let gear_inertia_at_shaft =
            (self.input_shaft_inertia_kg_m2 * gear_ratio * gear_ratio).max(1e-4);
        let wheel_inertia_at_shaft =
            (wheel_equiv_inertia / (final_drive * final_drive * eff.max(0.1))).max(1e-4);
        let min_inertia = gear_inertia_at_shaft.min(wheel_inertia_at_shaft);
        let reduced_inertia = (gear_inertia_at_shaft * wheel_inertia_at_shaft)
            / (gear_inertia_at_shaft + wheel_inertia_at_shaft);

        // Sub-step torsional flex coupling based on natural frequency `omega_n = sqrt(k / min_inertia)`
        // and damping rate so 16-20 kHz runs in 1-2 substeps while coarse 400 Hz stays rock-solid.
        let flex_substeps = compute_flex_substeps(
            dt,
            gear_engaged,
            self.flex.stiffness_nm_rad,
            self.flex.damping_nm_s_rad,
            min_inertia,
        );
        let sub_dt = dt / flex_substeps as f64;
        let mut last_flex_torque = 0.0_f64;

        for _ in 0..flex_substeps {
            let gearbox_out_omega = if gear_engaged {
                self.input_shaft_omega_rad_s / gear_ratio
            } else {
                self.wheel_omega_rad_s * final_drive
            };
            let diff_pinion_omega = self.wheel_omega_rad_s * final_drive;

            let flex_torque_driveshaft = self.flex.step_with_reduced_inertia(
                sub_dt,
                gearbox_out_omega,
                diff_pinion_omega,
                gear_engaged,
                reduced_inertia,
            );
            last_flex_torque = flex_torque_driveshaft;

            // Input shaft dynamics: driven by clutch/TC, loaded by reflected driveshaft reaction.
            let reaction_on_input = if gear_engaged {
                flex_torque_driveshaft / gear_ratio
            } else {
                0.0
            };
            let input_drag = 0.002 * self.input_shaft_omega_rad_s;
            let net_input_torque = trans_input_drive_nm - reaction_on_input - input_drag;
            self.input_shaft_omega_rad_s +=
                (net_input_torque / self.input_shaft_inertia_kg_m2) * sub_dt;

            // Wheel + vehicle dynamics: driven by driveshaft * final_drive * efficiency.
            let prev_wheel_omega = self.wheel_omega_rad_s;
            let wheel_drive = if gear_engaged {
                flex_torque_driveshaft * final_drive * eff
            } else {
                0.0
            };
            let wheel_load = self
                .vehicle_load
                .compute_wheel_load_torque_nm(self.wheel_omega_rad_s, self.brake_norm);
            let net_wheel_torque = wheel_drive - wheel_load;
            let next_wheel_omega =
                self.wheel_omega_rad_s + (net_wheel_torque / wheel_equiv_inertia) * sub_dt;
            let wheel_radius_m = self.transmission.wheel_radius_m.max(0.05);
            let coasting_or_braking = !gear_engaged
                || self.clutch.effective_engagement() <= 1e-3
                || (self.brake_norm > 0.05 && wheel_drive.abs() < wheel_load.abs());
            if coasting_or_braking
                && ((prev_wheel_omega != 0.0 && prev_wheel_omega * next_wheel_omega <= 0.0)
                    || ((next_wheel_omega * wheel_radius_m).abs() < 0.005
                        && net_wheel_torque * next_wheel_omega <= 0.0))
            {
                self.wheel_omega_rad_s = 0.0;
            } else {
                self.wheel_omega_rad_s = next_wheel_omega;
            }

            // Guard against NaN/Inf.
            if !self.input_shaft_omega_rad_s.is_finite() || !self.wheel_omega_rad_s.is_finite() {
                self.input_shaft_omega_rad_s = 0.0;
                self.wheel_omega_rad_s = 0.0;
                self.flex.twist_rad = 0.0;
                self.flex.twist_vel_rad_s = 0.0;
                self.nan_clamped_count += 1;
            }
        }

        // 4. Virtual Dyno PID (computes absorbing brake load + Torque/HP metrics).
        let shaft_torque_est = if gear_engaged {
            engine_coupling_load_nm
        } else if safe_eng_omega.abs() < 0.5 {
            0.0
        } else if indicated_torque_nm.is_finite() {
            indicated_torque_nm
        } else {
            0.0
        };
        let dyno_load_nm = self.dyno.step(dt, safe_eng_omega, shaft_torque_est);

        let total_engine_load = engine_coupling_load_nm + dyno_load_nm;
        self.build_output(total_engine_load, last_flex_torque)
    }

    fn build_output(&self, load_torque_on_engine_nm: f64, flex_torque_nm: f64) -> DrivetrainStepOutput {
        let v_mps = clean_zero(self.vehicle_speed_mps(), 0.005);
        let v_kmh = clean_zero(v_mps * 3.6, 1e-6);
        let v_mph = clean_zero(v_mps * 2.236_936_29, 1e-6);
        let out_shaft_omega = if self.transmission.gear_index != 0 {
            self.wheel_omega_rad_s * self.transmission.final_drive_ratio
        } else {
            self.input_shaft_omega_rad_s
        };
        let output_shaft_rpm = clean_zero(out_shaft_omega * (60.0 / (2.0 * PI)), 1e-4);

        DrivetrainStepOutput {
            load_torque_on_engine_nm: clean_zero(load_torque_on_engine_nm, 1e-9),
            engine_ignition_cut: self.transmission.ignition_cut_active,
            wheel_omega_rad_s: clean_zero(self.wheel_omega_rad_s, 1e-6),
            output_shaft_rpm,
            vehicle_speed_mps: v_mps,
            vehicle_speed_kmh: v_kmh,
            vehicle_speed_mph: v_mph,
            effective_gear_ratio: self.transmission.current_gear_ratio(),
            final_drive_ratio: self.transmission.final_drive_ratio,
            drivetrain_efficiency: self.transmission.total_efficiency,
            clutch_engagement: self.clutch.effective_engagement(),
            gear_index: self.transmission.gear_index,
            shift_in_progress: self.transmission.shift_in_progress,
            shift_sfx_seq: self.transmission.shift_sfx_seq,
            last_shift_kind: self.transmission.last_shift_kind,
            gear_whine_level: self.transmission.gear_whine_level,
            flex_twist_rad: clean_zero(self.flex.twist_rad, 1e-9),
            flex_torque_nm: clean_zero(flex_torque_nm, 1e-9),
            dyno_load_nm: clean_zero(self.dyno.last_load_nm, 1e-9),
            torque_nm: clean_zero(self.dyno.filtered_torque_nm, 1e-6),
            torque_lbft: clean_zero(self.dyno.torque_lbft, 1e-6),
            power_hp: clean_zero(self.dyno.power_hp, 1e-6),
            power_kw: clean_zero(self.dyno.power_kw, 1e-6),
            nan_clamped_count: self.nan_clamped_count,
        }
    }
}

/// Computes adaptive torsional flex substep count from natural frequency `omega_n = sqrt(k / min_inertia)`
/// and damping rate so 16-20 kHz runs in 1-2 substeps while coarse dt down to 400 Hz remains stable.
#[inline]
pub(crate) fn compute_flex_substeps(
    dt: f64,
    gear_engaged: bool,
    stiffness_nm_rad: f64,
    damping_nm_s_rad: f64,
    min_inertia_kg_m2: f64,
) -> usize {
    if !dt.is_finite() || dt <= 0.0 {
        return 1;
    }
    if !gear_engaged {
        return ((dt / 0.000_25).ceil() as usize).clamp(1, 16);
    }
    let safe_inertia = min_inertia_kg_m2.max(1e-4);
    let omega_n = (stiffness_nm_rad.max(0.0) / safe_inertia).sqrt();
    let damp_rate = damping_nm_s_rad.max(0.0) / safe_inertia;
    if !omega_n.is_finite() || !damp_rate.is_finite() {
        return 4;
    }
    let steps_osc = (omega_n * dt / 0.25).ceil();
    let steps_damp = (damp_rate * dt / 1.35).ceil();
    let steps_coarse = (dt / 0.000_25).ceil();
    (steps_osc.max(steps_damp).max(steps_coarse) as usize).clamp(1, 32)
}

#[inline]
fn clean_zero(v: f64, eps: f64) -> f64 {
    if !v.is_finite() || v.abs() < eps {
        0.0
    } else {
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::{
        BankConfig, CrankPlane, DriveType, EngineConfig, EngineLayout, InductionConfig,
        TransmissionType, ValvetrainConfig, VehicleConfig, VehicleType,
    };

    fn base_config_with_vehicle(vehicle: VehicleConfig) -> EngineConfig {
        EngineConfig {
            name: "Drivetrain Test Engine".into(),
            layout: EngineLayout::Piston,
            stroke_mm: 86.0,
            chamber_cc: 48.0,
            redline_rpm: 8500.0,
            idle_rpm: 900.0,
            banks: vec![BankConfig {
                id: "main".into(),
                angle_deg: 0.0,
                bore_mm: 86.0,
                cyls: 4,
                rod_journal_offset_deg: None,
            }],
            firing_order: None,
            crank_plane: CrankPlane::EvenFire,
            rotary: None,
            radial: None,
            valvetrain: ValvetrainConfig::default(),
            induction: InductionConfig::default(),
            turbo_pos: Default::default(),
            intake_nodes: Vec::new(),
            exhaust_topology: Default::default(),
            header_style: Default::default(),
            header_arch: Default::default(),
            exhaust_material: Default::default(),
            exhaust_nodes: Vec::new(),
            vehicle,
            overrides: None,
            flywheel_inertia: None,
            idle_throttle_plate: None,
            target_idle_rpm: None,
            friction_scale: None,
            valvetrain_type: None,
            cam_pattern: None,
            exhaust_acoustics: None,
            ..Default::default()
        }
    }

    #[test]
    fn motorcycle_sprocket_ratio_and_wheel_speed_calculation() {
        let mut bike = VehicleConfig {
            vehicle_type: VehicleType::Motor,
            mass_kg: 195.0,
            rider_kg: 75.0,
            drive: DriveType::Chain,
            trans_type: TransmissionType::Quickshifter,
            front_sprocket: 16,
            rear_sprocket: 43,
            wheel_in: 17.0,
            diff_ratio: 3.73,
            gears: vec![2.6, 1.9, 1.5, 1.25, 1.08, 0.96],
            flex_stiffness_nm_rad: None,
            flex_damping: None,
        };
        let cfg = base_config_with_vehicle(bike.clone());
        let derived = cfg.auto_physics();
        let mut dt_sys = DrivetrainSystem::new(&cfg, &derived);

        // 43 / 16 = 2.6875 exact final sprocket ratio.
        assert!((dt_sys.transmission.final_drive_ratio - 2.6875).abs() < 1e-12);
        assert!((dt_sys.transmission.final_drive_efficiency - 0.96).abs() < 1e-12);

        // Verify Belt, Shaft, and CVT motorcycle drive efficiencies.
        bike.drive = DriveType::Belt;
        let belt_sys = DrivetrainSystem::new(&base_config_with_vehicle(bike.clone()), &derived);
        assert!((belt_sys.transmission.final_drive_efficiency - 0.94).abs() < 1e-12);

        bike.drive = DriveType::Shaft;
        let shaft_sys = DrivetrainSystem::new(&base_config_with_vehicle(bike.clone()), &derived);
        assert!((shaft_sys.transmission.final_drive_efficiency - 0.91).abs() < 1e-12);

        bike.drive = DriveType::Cvt;
        bike.trans_type = TransmissionType::Cvt;
        let cvt_sys = DrivetrainSystem::new(&base_config_with_vehicle(bike), &derived);
        assert!((cvt_sys.transmission.total_efficiency - 0.86).abs() < 1e-12);

        // Engage 6th gear (0.96) and spin engine at 9000 RPM to check wheel speed math.
        dt_sys.set_gear(6);
        let dt = 1.0 / 15_000.0;
        let eng_omega = 9000.0 * (2.0 * PI / 60.0);
        // Set steady-state wheel speed matching ratio and verify vehicle_speed_kmh formula.
        let total_ratio = 0.96 * 2.6875;
        dt_sys.wheel_omega_rad_s = eng_omega / total_ratio;
        dt_sys.input_shaft_omega_rad_s = eng_omega;
        let out = dt_sys.step(dt, eng_omega, derived.crank_flywheel_inertia, 80.0);

        let wheel_radius_m = (17.0 * 0.0254) * 0.5;
        let expected_mps = (eng_omega / total_ratio) * wheel_radius_m;
        assert!((out.vehicle_speed_mps - expected_mps).abs() < 0.1);
        assert!((out.vehicle_speed_kmh - expected_mps * 3.6).abs() < 0.36);

        // Quickshifter shift from 1->2 triggers ~35ms ignition cut and QuickshifterCut SFX.
        dt_sys.set_gear(1);
        for _ in 0..1000 {
            dt_sys.step(dt, eng_omega, derived.crank_flywheel_inertia, 80.0);
        }
        dt_sys.shift_up();
        let mut saw_cut = false;
        let mut shift_steps = 0usize;
        for _ in 0..2000 {
            let s = dt_sys.step(dt, eng_omega, derived.crank_flywheel_inertia, 80.0);
            if s.engine_ignition_cut {
                saw_cut = true;
            }
            if s.shift_in_progress {
                shift_steps += 1;
            } else {
                break;
            }
        }
        let shift_time = shift_steps as f64 * dt;
        assert!(saw_cut);
        assert_eq!(dt_sys.transmission.last_shift_kind, ShiftSfxKind::QuickshifterCut);
        assert!(
            (shift_time - 0.035).abs() < 0.003,
            "quickshifter shift time {}s != ~0.035s",
            shift_time
        );
    }

    #[test]
    fn car_dct_vs_manual_shift_duration_and_efficiency_differences() {
        let car_manual = VehicleConfig {
            vehicle_type: VehicleType::Mobil,
            drive: DriveType::Rwd,
            trans_type: TransmissionType::Manual,
            ..Default::default()
        };

        let mut car_dct = car_manual.clone();
        car_dct.trans_type = TransmissionType::Dct;

        let mut car_seq = car_manual.clone();
        car_seq.trans_type = TransmissionType::Sequential;

        let mut car_auto = car_manual.clone();
        car_auto.trans_type = TransmissionType::Auto;

        let cfg_man = base_config_with_vehicle(car_manual);
        let cfg_dct = base_config_with_vehicle(car_dct);
        let cfg_seq = base_config_with_vehicle(car_seq);
        let cfg_auto = base_config_with_vehicle(car_auto);

        let d_man = cfg_man.auto_physics();
        let d_dct = cfg_dct.auto_physics();
        let d_seq = cfg_seq.auto_physics();
        let d_auto = cfg_auto.auto_physics();

        let mut sys_man = DrivetrainSystem::new(&cfg_man, &d_man);
        let mut sys_dct = DrivetrainSystem::new(&cfg_dct, &d_dct);
        let sys_seq = DrivetrainSystem::new(&cfg_seq, &d_seq);
        let sys_auto = DrivetrainSystem::new(&cfg_auto, &d_auto);

        // Efficiency hierarchy checks.
        assert!((sys_dct.transmission.trans_efficiency - 0.94).abs() < 1e-12);
        assert!((sys_man.transmission.trans_efficiency - 0.92).abs() < 1e-12);
        assert!((sys_auto.transmission.trans_efficiency - 0.86).abs() < 1e-12);
        assert!((sys_seq.transmission.trans_efficiency - 0.95).abs() < 1e-12);
        assert!(sys_dct.transmission.total_efficiency > sys_man.transmission.total_efficiency);

        // Put both in gear 1, settle, then command ShiftUp -> 2 and measure shift durations.
        sys_man.transmission.gear_index = 1;
        sys_dct.transmission.gear_index = 1;
        sys_man.shift_up();
        sys_dct.shift_up();

        let dt = 1.0 / 15_000.0;
        let omega = 4500.0 * (2.0 * PI / 60.0);

        let mut man_steps = 0usize;
        for _ in 0..10_000 {
            let out = sys_man.step(dt, omega, d_man.crank_flywheel_inertia, 160.0);
            if out.shift_in_progress {
                man_steps += 1;
            } else {
                break;
            }
        }
        let man_dur = man_steps as f64 * dt;

        let mut dct_steps = 0usize;
        let mut dct_saw_cut = false;
        for _ in 0..10_000 {
            let out = sys_dct.step(dt, omega, d_dct.crank_flywheel_inertia, 160.0);
            if out.engine_ignition_cut {
                dct_saw_cut = true;
            }
            if out.shift_in_progress {
                dct_steps += 1;
            } else {
                break;
            }
        }
        let dct_dur = dct_steps as f64 * dt;

        assert!(
            (man_dur - 0.300).abs() < 0.005,
            "manual shift dur {} != ~0.300s",
            man_dur
        );
        assert!(
            (dct_dur - 0.040).abs() < 0.003,
            "dct shift dur {} != ~0.040s",
            dct_dur
        );
        assert!(dct_dur * 5.0 < man_dur);
        assert!(dct_saw_cut);
        assert_eq!(sys_man.transmission.last_shift_kind, ShiftSfxKind::ManualClunk);
        assert_eq!(sys_dct.transmission.last_shift_kind, ShiftSfxKind::DctPop);
    }

    #[test]
    fn virtual_dyno_pid_rpm_hold_convergence_without_nan() {
        let cfg = base_config_with_vehicle(VehicleConfig::default());
        let derived = cfg.auto_physics();
        let mut dt_sys = DrivetrainSystem::new(&cfg, &derived);

        let target_rpm = 4500.0;
        dt_sys.set_dyno(true);
        dt_sys.set_dyno_hold(true);
        dt_sys.set_dyno_hold_rpm(target_rpm);

        // Simulate an engine producing 180 Nm coupled to the dyno at 15 kHz for 2.0 seconds.
        let dt = 1.0 / 15_000.0;
        let inertia = derived.crank_flywheel_inertia;
        let mut omega = 1800.0 * (2.0 * PI / 60.0);
        let applied_engine_torque = 180.0;

        let mut last_out = DrivetrainStepOutput::default();
        for _ in 0..30_000 {
            last_out = dt_sys.step(dt, omega, inertia, applied_engine_torque);
            assert!(last_out.dyno_load_nm.is_finite());
            assert!(last_out.torque_nm.is_finite());
            assert!(last_out.power_hp.is_finite());
            assert_eq!(last_out.nan_clamped_count, 0);

            let net = applied_engine_torque - last_out.load_torque_on_engine_nm;
            omega = (omega + (net / inertia) * dt).max(0.0);
        }

        let final_rpm = omega * (60.0 / (2.0 * PI));
        assert!(
            (final_rpm - target_rpm).abs() < 25.0,
            "Dyno failed to converge to {} RPM: got {} RPM",
            target_rpm,
            final_rpm
        );
        assert!(
            (last_out.torque_nm - applied_engine_torque).abs() < 5.0,
            "Dyno torque {} != {}",
            last_out.torque_nm,
            applied_engine_torque
        );
        // Verify unit consistency: lb-ft and HP = torque_lbft * RPM / 5252.
        let expected_lbft = last_out.torque_nm * 0.737_562_149;
        let expected_hp = expected_lbft * final_rpm / 5252.113;
        assert!((last_out.torque_lbft - expected_lbft).abs() < 1e-3);
        assert!((last_out.power_hp - expected_hp).abs() < 1.0);
    }

    #[test]
    fn flex_coupling_power_shift_and_neutral_reverse_decoupling() {
        let veh = VehicleConfig {
            flex_stiffness_nm_rad: Some(3200.0),
            flex_damping: Some(90.0),
            ..Default::default()
        };
        let cfg = base_config_with_vehicle(veh);
        let derived = cfg.auto_physics();
        let mut dt_sys = DrivetrainSystem::new(&cfg, &derived);

        let dt = 1.0 / 15_000.0;
        let eng_omega = 5000.0 * (2.0 * PI / 60.0);

        // Engage 1st gear (300ms Manual shift + launch) and apply sudden clutch dump / throttle snap.
        dt_sys.set_gear(1);
        dt_sys.set_clutch_pct(100.0);
        let mut peak_twist = 0.0_f64;
        for _ in 0..10_000 {
            let out = dt_sys.step(dt, eng_omega, derived.crank_flywheel_inertia, 240.0);
            assert!(out.flex_twist_rad.is_finite());
            assert!(out.vehicle_speed_mps.is_finite());
            peak_twist = peak_twist.max(out.flex_twist_rad.abs());
        }
        assert!(peak_twist > 0.01 && peak_twist <= 1.5);
        let forward_speed = dt_sys.vehicle_speed_mps();
        assert!(forward_speed > 1.0, "forward_speed={}", forward_speed);

        // Shift to Neutral: engine torque must NOT drive wheels (flex torque = 0 and speed coasts down).
        dt_sys.transmission.gear_index = 0;
        dt_sys.transmission.shift_in_progress = false;
        let speed_before_neutral = dt_sys.vehicle_speed_mps();
        let out_n = dt_sys.step(dt, eng_omega, derived.crank_flywheel_inertia, 300.0);
        assert!((out_n.flex_torque_nm).abs() < 1e-9);
        for _ in 0..2000 {
            dt_sys.step(dt, eng_omega, derived.crank_flywheel_inertia, 300.0);
        }
        assert!(dt_sys.vehicle_speed_mps() < speed_before_neutral);

        // Shift to Reverse from rest: vehicle moves backward (`vehicle_speed_mps < 0`).
        dt_sys.wheel_omega_rad_s = 0.0;
        dt_sys.input_shaft_omega_rad_s = 0.0;
        dt_sys.transmission.gear_index = -1;
        for _ in 0..4000 {
            dt_sys.step(dt, eng_omega, derived.crank_flywheel_inertia, 180.0);
        }
        assert!(dt_sys.vehicle_speed_mps() < -0.5);
    }

    #[test]
    fn auto_tc_sequential_whine_cvt_and_awd_fwd_rwd_variants() {
        // 1. Auto torque converter stall multiplication at launch + 86% efficiency.
        let auto_v = VehicleConfig {
            trans_type: TransmissionType::Auto,
            drive: DriveType::Awd,
            ..Default::default()
        };
        let cfg_auto = base_config_with_vehicle(auto_v);
        let d_auto = cfg_auto.auto_physics();
        let mut sys_auto = DrivetrainSystem::new(&cfg_auto, &d_auto);
        assert!((sys_auto.transmission.trans_efficiency - 0.86).abs() < 1e-12);
        let (imp, turb) = sys_auto
            .torque_converter
            .compute_torques(250.0, 20.0, true, 1.0);
        assert!(turb > imp * 1.8, "expected stall multiplication: turb={} imp={}", turb, imp);
        sys_auto.transmission.gear_index = 1;
        let out_a = sys_auto.step(1.0 / 15_000.0, 250.0, d_auto.crank_flywheel_inertia, 180.0);
        assert!(out_a.load_torque_on_engine_nm > 0.0);

        // 2. Sequential ~55ms shift, 95% eff, SequentialClunk, and straight-cut gear whine.
        let seq_v = VehicleConfig {
            trans_type: TransmissionType::Sequential,
            drive: DriveType::Fwd,
            ..Default::default()
        };
        let cfg_seq = base_config_with_vehicle(seq_v);
        let d_seq = cfg_seq.auto_physics();
        let mut sys_seq = DrivetrainSystem::new(&cfg_seq, &d_seq);
        assert!((sys_seq.transmission.trans_efficiency - 0.95).abs() < 1e-12);
        sys_seq.transmission.gear_index = 1;
        sys_seq.wheel_omega_rad_s = 60.0;
        sys_seq.shift_up();
        let dt = 1.0 / 15_000.0;
        let mut seq_steps = 0usize;
        let mut max_whine = 0.0_f32;
        for _ in 0..5000 {
            let o = sys_seq.step(dt, 500.0, d_seq.crank_flywheel_inertia, 180.0);
            max_whine = max_whine.max(o.gear_whine_level);
            if o.shift_in_progress {
                seq_steps += 1;
            } else {
                break;
            }
        }
        let seq_dur = seq_steps as f64 * dt;
        assert!((seq_dur - 0.055).abs() < 0.004, "seq_dur={}", seq_dur);
        assert_eq!(sys_seq.transmission.last_shift_kind, ShiftSfxKind::SequentialClunk);
        assert!(max_whine > 0.3);

        // 3. Car CVT continuous ratio targeting + 85% eff.
        let cvt_v = VehicleConfig {
            trans_type: TransmissionType::Cvt,
            ..Default::default()
        };
        let cfg_cvt = base_config_with_vehicle(cvt_v);
        let d_cvt = cfg_cvt.auto_physics();
        let mut sys_cvt = DrivetrainSystem::new(&cfg_cvt, &d_cvt);
        assert!((sys_cvt.transmission.total_efficiency - 0.85).abs() < 1e-12);
        sys_cvt.transmission.gear_index = 1;
        sys_cvt.set_throttle_norm(0.25);
        sys_cvt.wheel_omega_rad_s = 90.0;
        sys_cvt.input_shaft_omega_rad_s = 90.0 * sys_cvt.transmission.total_ratio();
        let init_ratio = sys_cvt.transmission.cvt_ratio;
        for _ in 0..8000 {
            sys_cvt.step(dt, 450.0, d_cvt.crank_flywheel_inertia, 120.0);
        }
        let cruise_ratio = sys_cvt.transmission.cvt_ratio;
        assert!(cruise_ratio < init_ratio, "cruise_ratio={} init={}", cruise_ratio, init_ratio);

        sys_cvt.set_throttle_norm(1.0);
        for _ in 0..8000 {
            sys_cvt.step(dt, 600.0, d_cvt.crank_flywheel_inertia, 180.0);
        }
        assert!(sys_cvt.transmission.cvt_ratio > cruise_ratio);
    }

    #[test]
    fn dyno_off_forces_zero_torque_and_power_in_neutral_and_in_gear() {
        let cfg = base_config_with_vehicle(VehicleConfig::default());
        let derived = cfg.auto_physics();
        let mut dt_sys = DrivetrainSystem::new(&cfg, &derived);
        let dt = 1.0 / 20_000.0;
        let omega = 3500.0 * (2.0 * PI / 60.0);
        let inertia = derived.crank_flywheel_inertia;

        // 1. Neutral with dyno OFF and oscillating combustion torque input -> strict +0.0 readouts.
        assert!(!dt_sys.dyno.enabled);
        for i in 0..2_000 {
            let pulse = if i % 2 == 0 { 220.0 } else { -85.0 };
            let out = dt_sys.step(dt, omega, inertia, pulse);
            assert_eq!(out.dyno_load_nm.to_bits(), 0.0_f64.to_bits());
            assert_eq!(out.torque_nm.to_bits(), 0.0_f64.to_bits());
            assert_eq!(out.torque_lbft.to_bits(), 0.0_f64.to_bits());
            assert_eq!(out.power_hp.to_bits(), 0.0_f64.to_bits());
            assert_eq!(out.power_kw.to_bits(), 0.0_f64.to_bits());
        }

        // 2. In 1st gear with clutch engaged and dyno OFF -> still strict +0.0 torque & power.
        dt_sys.transmission.gear_index = 1;
        dt_sys.set_clutch_pct(100.0);
        for _ in 0..2_000 {
            let out = dt_sys.step(dt, omega, inertia, 180.0);
            assert_eq!(out.dyno_load_nm.to_bits(), 0.0_f64.to_bits());
            assert_eq!(out.torque_nm.to_bits(), 0.0_f64.to_bits());
            assert_eq!(out.torque_lbft.to_bits(), 0.0_f64.to_bits());
            assert_eq!(out.power_hp.to_bits(), 0.0_f64.to_bits());
            assert_eq!(out.power_kw.to_bits(), 0.0_f64.to_bits());
        }

        // 3. Enable dyno briefly so readouts become positive, then disable -> immediate reset to 0.0.
        dt_sys.set_dyno(true);
        dt_sys.set_dyno_hold(false);
        for _ in 0..4_000 {
            dt_sys.step(dt, omega, inertia, 180.0);
        }
        assert!(dt_sys.dyno.filtered_torque_nm > 10.0);
        assert!(dt_sys.dyno.power_hp > 1.0);

        dt_sys.set_dyno(false);
        assert_eq!(dt_sys.dyno.last_load_nm.to_bits(), 0.0_f64.to_bits());
        assert_eq!(dt_sys.dyno.filtered_torque_nm.to_bits(), 0.0_f64.to_bits());
        assert_eq!(dt_sys.dyno.torque_lbft.to_bits(), 0.0_f64.to_bits());
        assert_eq!(dt_sys.dyno.power_kw.to_bits(), 0.0_f64.to_bits());
        assert_eq!(dt_sys.dyno.power_hp.to_bits(), 0.0_f64.to_bits());

        let out_after_off = dt_sys.step(dt, omega, inertia, 180.0);
        assert_eq!(out_after_off.torque_nm.to_bits(), 0.0_f64.to_bits());
        assert_eq!(out_after_off.torque_lbft.to_bits(), 0.0_f64.to_bits());
        assert_eq!(out_after_off.power_hp.to_bits(), 0.0_f64.to_bits());
        assert_eq!(out_after_off.power_kw.to_bits(), 0.0_f64.to_bits());
    }

    #[test]
    fn dyno_on_measures_positive_smoothly_filtered_torque_and_power() {
        let cfg = base_config_with_vehicle(VehicleConfig::default());
        let derived = cfg.auto_physics();
        let mut dt_sys = DrivetrainSystem::new(&cfg, &derived);
        let dt = 1.0 / 20_000.0;
        let omega = 4000.0 * (2.0 * PI / 60.0);
        let inertia = derived.crank_flywheel_inertia;

        dt_sys.set_dyno(true);
        dt_sys.set_dyno_hold(false);

        // Apply sudden step + alternating firing pulses; LPF must ramp smoothly without wild spikes.
        let mut prev_tq = 0.0_f64;
        let mut max_step_delta = 0.0_f64;
        let mut last_out = DrivetrainStepOutput::default();
        for i in 0..8_000 {
            // Mean torque = 120 Nm with +/- 80 Nm firing ripple.
            let pulse = if i % 2 == 0 { 200.0 } else { 40.0 };
            last_out = dt_sys.step(dt, omega, inertia, pulse);
            max_step_delta = max_step_delta.max((last_out.torque_nm - prev_tq).abs());
            prev_tq = last_out.torque_nm;
        }
        assert!(
            max_step_delta < 0.25,
            "torque LPF jumped too abruptly per 50us step: max_delta={}",
            max_step_delta
        );
        assert!(
            (last_out.torque_nm - 120.0).abs() < 3.0,
            "expected filtered mean torque ~120 Nm, got {}",
            last_out.torque_nm
        );
        assert!(last_out.torque_lbft > 80.0);
        assert!(last_out.power_hp > 60.0);
        assert!(last_out.power_kw > 45.0);
    }

    #[test]
    fn flex_substeps_adaptive_1_to_2_at_16k_20k_and_stable_at_400_hz() {
        let cfg = base_config_with_vehicle(VehicleConfig::default());
        let derived = cfg.auto_physics();
        let mut dt_sys = DrivetrainSystem::new(&cfg, &derived);

        let eff = dt_sys.transmission.total_efficiency;
        let wheel_equiv = dt_sys.vehicle_load.equivalent_wheel_inertia();
        let final_drive = dt_sys.transmission.final_drive_ratio;
        let wheel_at_shaft = wheel_equiv / (final_drive * final_drive * eff);

        for freq in [16_000.0_f64, 20_000.0_f64] {
            let dt = 1.0 / freq;
            let n_sub_neutral = compute_flex_substeps(
                dt,
                false,
                dt_sys.flex.stiffness_nm_rad,
                dt_sys.flex.damping_nm_s_rad,
                dt_sys.input_shaft_inertia_kg_m2,
            );
            assert_eq!(n_sub_neutral, 1, "neutral at {freq} Hz should take 1 substep");

            for g in 1..=dt_sys.transmission.num_gears {
                let ratio = dt_sys.transmission.gears[g - 1];
                let min_inertia = (dt_sys.input_shaft_inertia_kg_m2 * ratio * ratio)
                    .min(wheel_at_shaft)
                    .max(1e-4);
                let n_sub = compute_flex_substeps(
                    dt,
                    true,
                    dt_sys.flex.stiffness_nm_rad,
                    dt_sys.flex.damping_nm_s_rad,
                    min_inertia,
                );
                assert!(
                    (1..=2).contains(&n_sub),
                    "freq={freq} Hz gear={g} ratio={ratio}: expected 1..=2 flex substeps, got {n_sub}"
                );
            }
        }

        // Coarse 400 Hz stress check in top gear (6th) with high stiffness/damping -> 0 NaN & stable.
        dt_sys.transmission.gear_index = dt_sys.transmission.num_gears as i8;
        dt_sys.set_clutch_pct(100.0);
        let coarse_dt = 1.0 / 400.0;
        let eng_omega = 5000.0 * (2.0 * PI / 60.0);
        for _ in 0..400 {
            let out = dt_sys.step(coarse_dt, eng_omega, derived.crank_flywheel_inertia, 200.0);
            assert!(out.flex_twist_rad.is_finite());
            assert!(out.flex_torque_nm.is_finite());
            assert!(out.vehicle_speed_mps.is_finite());
            assert_eq!(out.nan_clamped_count, 0);
        }
    }
}
