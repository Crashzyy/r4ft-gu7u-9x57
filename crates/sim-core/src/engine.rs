use std::f64::consts::PI;

use crate::acoustics::{AcousticRadiatorInput, MonopoleRadiator};
use crate::drivetrain::{DrivetrainStepOutput, DrivetrainSystem};
use crate::fluid::{
    exchange_reservoirs_conservative, FluidSubstepEngine, GasReservoir, P_ATM_PA, P_MIN_PA,
    T_AMB_K,
};
use crate::induction::InductionSystem;
use crate::physics::{FixedTimestep, PhysicsEngineState, PhysicsStepOutput};
use crate::schema::{DerivedPhysics, EngineConfig, EngineLayout};
use crate::types::{
    AcousticSampleFrame, ControlCommand, MAX_CYLS, SfxTriggerState, SUB_WAVE_LEN,
    TelemetrySnapshot, WAVEFORM_LEN,
};
use crate::valvetrain::{CombustionState, ValvetrainSystem};

const GASOLINE_DENSITY_KG_L: f64 = 0.745;
const STOICH_AFR: f64 = 14.7;

/// End-to-end pure-Rust engine simulation kernel coupling:
/// - `PhysicsEngineState` (2D rigid-body RK4 + Jacobian SLE + Continuity)
/// - `ValvetrainSystem` (SOHC 2V/4V, DOHC 4V, Rotary porting, VTEC/VVA, Wiebe burn)
/// - `FluidSubstepEngine` (1D FVM Euler/MUSCL/Minmod pipes + Benson orifices)
/// - `InductionSystem` (Turbo/TwinTurbo/SC/Twincharged + Helmholtz plenum)
/// - `MonopoleRadiator` (Exhaust + intake + mechanical pressure wave radiation)
/// - `DrivetrainSystem` (Clutch/TorqueConverter + Car/Motor gears + flex + Virtual Dyno PID)
///
/// Strictly zero heap allocations inside `step_substep` and `step_frame`.
pub struct SimulationEngine {
    pub config: EngineConfig,
    pub derived: DerivedPhysics,
    pub timestep: FixedTimestep,

    pub physics: PhysicsEngineState,
    pub valvetrain: ValvetrainSystem,
    pub fluid: FluidSubstepEngine,
    pub induction: InductionSystem,
    pub radiator: MonopoleRadiator,
    pub drivetrain: DrivetrainSystem,

    pub ignition_on: bool,
    pub starter_on: bool,
    pub throttle_norm: f64,
    pub brake_norm: f64,
    pub iac_trim: f64,
    iac_integral: f64,
    dfco_resume_blend: f64,
    pub rev_limiter_cut: bool,
    rev_limiter_timer_s: f64,
    pub decel_fuel_cut: bool,

    pub fuel_liters_consumed: f64,
    pub fuel_rate_kg_s: f64,
    pub distance_km: f64,
    pub avg_in_afr: f32,
    pub avg_ex_o2_pct: f32,

    pub sfx: SfxTriggerState,
    prev_drivetrain_shift_seq: u64,
    prev_bov_flutter_seq: u64,

    // Pre-allocated per-cylinder scratch buffers (zero inner-loop allocations)
    cycle_degs_buf: [f64; MAX_CYLS],
    cyl_torques_buf: [f64; MAX_CYLS],
    intake_areas_buf: [f64; MAX_CYLS],
    exhaust_areas_buf: [f64; MAX_CYLS],
    prev_cyl_mass_buf: [f64; MAX_CYLS],
    gas_temps_buf: [f64; MAX_CYLS],
    volumes_buf: [f64; MAX_CYLS],
    cyl_fresh_air_kg: [f64; MAX_CYLS],
    cyl_trapped_fuel_kg: [f64; MAX_CYLS],
    heat_out_buf: [(f64, f64); MAX_CYLS],
    cyl_afrs: [f32; MAX_CYLS],

    // Rotary multi-chamber support (faces 1 and 2 per rotor; face 0 uses `fluid.cylinders[r]`)
    rotary_extra_gas: [[GasReservoir; 2]; MAX_CYLS],
    rotary_extra_comb: [[CombustionState; 2]; MAX_CYLS],
    rotary_extra_prev_deg: [[f64; 2]; MAX_CYLS],
    rotary_extra_air: [[f64; 2]; MAX_CYLS],
    rotary_extra_fuel: [[f64; 2]; MAX_CYLS],

    // Cached step telemetry & decimated oscilloscope waveforms
    last_phys: PhysicsStepOutput,
    last_drivetrain: DrivetrainStepOutput,
    last_acoustic: AcousticSampleFrame,
    main_waveform: [f32; WAVEFORM_LEN],
    sub_waveforms: [[f32; SUB_WAVE_LEN]; 6],
    wave_decim_counter: usize,
    substep_counter: u64,
}

impl SimulationEngine {
    /// Builds a complete runnable simulation engine from a validated `EngineConfig`.
    pub fn new(config: EngineConfig) -> Self {
        let derived = config.auto_physics();
        let timestep = FixedTimestep::new(derived.sim_freq_hz);
        let physics = PhysicsEngineState::new(&config, &derived);
        let eff_vt_cfg = effective_valvetrain_config(&config);
        let mut valvetrain = ValvetrainSystem::from_config(&eff_vt_cfg);
        if let Some(ref fuel) = config.fuel {
            valvetrain.combustion.apply_fuel(fuel);
        }
        let mut fluid = FluidSubstepEngine::from_config(&config);
        let induction = InductionSystem::from_config(&config);
        let radiator = MonopoleRadiator::new();
        let drivetrain = DrivetrainSystem::new(&config, &derived);

        let n = physics.cyl_count().clamp(1, MAX_CYLS);
        for (i, cyl_gas) in fluid.cylinders.iter_mut().enumerate().take(n) {
            let v_init = physics.cylinder_volume_m3(i).max(1e-6);
            *cyl_gas = GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, v_init, 1.36);
        }

        let mut rotary_extra_gas =
            [[GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, 2.5e-4, 1.36); 2]; MAX_CYLS];
        let mut rotary_extra_prev_deg = [[0.0_f64; 2]; MAX_CYLS];
        if config.layout == EngineLayout::Rotary {
            for r in 0..n {
                let vols = physics.rotary_chamber_volumes_m3(r);
                let ecc_deg = (physics.crank_angle_rad() + physics.soa.journal_offset_rad[r]).to_degrees();
                rotary_extra_gas[r][0] =
                    GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, vols[1].max(1e-6), 1.36);
                rotary_extra_gas[r][1] =
                    GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, vols[2].max(1e-6), 1.36);
                rotary_extra_prev_deg[r][0] = (ecc_deg - 90.0 + 360.0).rem_euclid(1080.0);
                rotary_extra_prev_deg[r][1] = (ecc_deg - 90.0 + 720.0).rem_euclid(1080.0);
            }
        }

        let mut cycle_degs_buf = [0.0; MAX_CYLS];
        let mut gas_temps_buf = [T_AMB_K; MAX_CYLS];
        let mut volumes_buf = [5e-5; MAX_CYLS];
        let mut prev_cyl_mass_buf = [1e-4; MAX_CYLS];
        for i in 0..n {
            let deg = initial_cycle_deg(&physics, config.layout, i);
            valvetrain.cylinders[i].prev_cycle_deg = deg;
            valvetrain.cylinders[i].curr_cycle_deg = deg;
            cycle_degs_buf[i] = deg;
            gas_temps_buf[i] = fluid.cylinders[i].temperature_k();
            volumes_buf[i] = physics.cylinder_volume_m3(i);
            prev_cyl_mass_buf[i] = fluid.cylinders[i].mass_kg();
        }

        let last_phys = PhysicsStepOutput {
            crank_angle_rad: physics.crank_angle_rad(),
            crank_omega_rad_s: physics.crank_omega_rad_s(),
            rpm: physics.rpm(),
            rotary_rotor_angle_rad: physics.rotary_rotor_angle_rad(),
            ..Default::default()
        };

        Self {
            config,
            derived,
            timestep,
            physics,
            valvetrain,
            fluid,
            induction,
            radiator,
            drivetrain,
            ignition_on: false,
            starter_on: false,
            throttle_norm: 0.0,
            brake_norm: 0.0,
            iac_trim: 0.0,
            iac_integral: 0.0,
            dfco_resume_blend: 1.0,
            rev_limiter_cut: false,
            rev_limiter_timer_s: 0.0,
            decel_fuel_cut: false,
            fuel_liters_consumed: 0.0,
            fuel_rate_kg_s: 0.0,
            distance_km: 0.0,
            avg_in_afr: 14.7,
            avg_ex_o2_pct: 20.9,
            sfx: SfxTriggerState::default(),
            prev_drivetrain_shift_seq: 0,
            prev_bov_flutter_seq: 0,
            cycle_degs_buf,
            cyl_torques_buf: [0.0; MAX_CYLS],
            intake_areas_buf: [0.0; MAX_CYLS],
            exhaust_areas_buf: [0.0; MAX_CYLS],
            prev_cyl_mass_buf,
            gas_temps_buf,
            volumes_buf,
            cyl_fresh_air_kg: [0.0; MAX_CYLS],
            cyl_trapped_fuel_kg: [0.0; MAX_CYLS],
            heat_out_buf: [(0.0, 0.0); MAX_CYLS],
            cyl_afrs: [14.7; MAX_CYLS],
            rotary_extra_gas,
            rotary_extra_comb: [[CombustionState::default(); 2]; MAX_CYLS],
            rotary_extra_prev_deg,
            rotary_extra_air: [[0.0; 2]; MAX_CYLS],
            rotary_extra_fuel: [[0.0; 2]; MAX_CYLS],
            last_phys,
            last_drivetrain: DrivetrainStepOutput::default(),
            last_acoustic: AcousticSampleFrame::default(),
            main_waveform: [0.0; WAVEFORM_LEN],
            sub_waveforms: [[0.0; SUB_WAVE_LEN]; 6],
            wave_decim_counter: 0,
            substep_counter: 0,
        }
    }

    /// Applies one UI / hotkey `ControlCommand`.
    pub fn apply_command(&mut self, cmd: ControlCommand) {
        match cmd {
            ControlCommand::SetIgnition(on) => {
                if self.ignition_on != on {
                    self.ignition_on = on;
                    self.sfx.ignition_click_seq = self.sfx.ignition_click_seq.saturating_add(1);
                }
            }
            ControlCommand::ToggleIgnition => {
                self.ignition_on = !self.ignition_on;
                self.sfx.ignition_click_seq = self.sfx.ignition_click_seq.saturating_add(1);
            }
            ControlCommand::SetStarter(on) => {
                self.starter_on = on;
            }
            ControlCommand::SetThrottle(pct) => {
                if pct.is_finite() {
                    let norm = (pct as f64 * 0.01).clamp(0.0, 1.0);
                    self.throttle_norm = norm;
                    self.drivetrain.set_throttle_norm(norm);
                }
            }
            ControlCommand::SetBrake(brake) => {
                if brake.is_finite() {
                    let norm = (brake as f64).clamp(0.0, 1.0);
                    self.brake_norm = norm;
                    self.drivetrain.set_brake(norm);
                }
            }
            ControlCommand::SetClutch(pct) => {
                if pct.is_finite() {
                    self.drivetrain.set_clutch_pct(pct.clamp(0.0, 100.0));
                }
            }
            ControlCommand::ShiftUp => self.drivetrain.shift_up(),
            ControlCommand::ShiftDown => self.drivetrain.shift_down(),
            ControlCommand::SetGear(g) => self.drivetrain.set_gear(g),
            ControlCommand::SetDyno(on) => self.drivetrain.set_dyno(on),
            ControlCommand::ToggleDyno => {
                let on = !self.drivetrain.dyno.enabled;
                self.drivetrain.set_dyno(on);
            }
            ControlCommand::SetDynoHold(hold) => self.drivetrain.set_dyno_hold(hold),
            ControlCommand::ToggleDynoHold => {
                let hold = !self.drivetrain.dyno.hold_enabled;
                self.drivetrain.set_dyno_hold(hold);
            }
            ControlCommand::SetDynoHoldRpm(rpm) => {
                if rpm.is_finite() {
                    self.drivetrain.set_dyno_hold_rpm((rpm as f64).clamp(500.0, 22_000.0));
                }
            }
            ControlCommand::SetTimeWarp(w) => {
                if w.is_finite() {
                    self.timestep.set_time_warp(w as f64);
                }
            }
            ControlCommand::SetSimFrequency(freq) => {
                if freq.is_finite() {
                    self.timestep.set_sim_frequency(freq as f64);
                }
            }
            ControlCommand::ResetSimulation => {
                let saved_ign = self.ignition_on;
                let saved_dyno = self.drivetrain.dyno.enabled;
                let saved_hold = self.drivetrain.dyno.hold_enabled;
                let saved_hold_rpm = self.drivetrain.dyno.target_rpm;
                let mut fresh = Self::new(self.config.clone());
                fresh.ignition_on = saved_ign;
                fresh.drivetrain.set_dyno(saved_dyno);
                fresh.drivetrain.set_dyno_hold(saved_hold);
                fresh.drivetrain.set_dyno_hold_rpm(saved_hold_rpm);
                *self = fresh;
            }
            ControlCommand::HotReloadConfig(new_cfg) => {
                self.reload_config(*new_cfg);
            }
        }
    }

    /// Rebuilds subsystems from an edited / hot-reloaded `EngineConfig` while preserving crank phase,
    /// RPM, vehicle momentum, gear, clutch, dyno state, and avoiding acoustic/thermodynamic spikes.
    pub fn reload_config(&mut self, new_config: EngineConfig) {
        if new_config.validate().is_err() {
            return;
        }
        let new_derived = new_config.auto_physics();
        self.config = new_config.clone();
        self.derived = new_derived.clone();

        self.timestep.set_sim_frequency(new_derived.sim_freq_hz);
        self.physics.rebuild_with_continuity(&new_config, &new_derived);
        self.drivetrain.rebuild_with_continuity(&new_config, &new_derived);

        // Capture old chamber thermodynamic baselines cleanly before rebuilding valvetrain/fluid
        let prev_ign = self.ignition_on;
        let prev_starter = self.starter_on;
        let prev_throttle = self.throttle_norm;
        let prev_brake = self.brake_norm;

        let eff_vt_cfg = effective_valvetrain_config(&new_config);
        self.valvetrain = ValvetrainSystem::from_config(&eff_vt_cfg);
        if let Some(ref fuel) = new_config.fuel {
            self.valvetrain.combustion.apply_fuel(fuel);
        }
        self.valvetrain.spark.ignition_on = prev_ign;
        self.fluid = FluidSubstepEngine::from_config(&new_config);
        self.induction = InductionSystem::from_config(&new_config);

        let n = self.physics.cyl_count().clamp(1, MAX_CYLS);
        for i in 0..n {
            let vol_i = self.physics.cylinder_volume_m3(i).max(1e-6);
            self.fluid.cylinders[i] = GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, vol_i, 1.36);
            let deg = initial_cycle_deg(&self.physics, new_config.layout, i);
            self.valvetrain.cylinders[i].prev_cycle_deg = deg;
            self.valvetrain.cylinders[i].curr_cycle_deg = deg;
            self.cycle_degs_buf[i] = deg;
            self.volumes_buf[i] = vol_i;
            self.gas_temps_buf[i] = T_AMB_K;
            self.prev_cyl_mass_buf[i] = self.fluid.cylinders[i].mass_kg();
        }
        if new_config.layout == EngineLayout::Rotary {
            for r in 0..n {
                let vols = self.physics.rotary_chamber_volumes_m3(r);
                let ecc_deg = (self.physics.crank_angle_rad() + self.physics.soa.journal_offset_rad[r]).to_degrees();
                for f in 0..2 {
                    self.rotary_extra_gas[r][f] =
                        GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, vols[f + 1].max(1e-6), 1.36);
                    self.rotary_extra_comb[r][f] = CombustionState::default();
                    self.rotary_extra_prev_deg[r][f] =
                        (ecc_deg - 90.0 + ((f + 1) as f64) * 360.0).rem_euclid(1080.0);
                    self.rotary_extra_air[r][f] = 0.0;
                    self.rotary_extra_fuel[r][f] = 0.0;
                }
            }
        }

        self.ignition_on = prev_ign;
        self.starter_on = prev_starter;
        self.throttle_norm = prev_throttle;
        self.brake_norm = prev_brake;
        self.drivetrain.set_throttle_norm(prev_throttle);
        self.drivetrain.set_brake(prev_brake);
    }

    /// Advances the simulation over real frame delta `wall_dt_s`, emitting every synthesized
    /// `AcousticSampleFrame` + substep `dt` into `on_sample` without allocating on the heap.
    pub fn step_frame<F>(&mut self, wall_dt_s: f64, mut on_sample: F) -> usize
    where
        F: FnMut(AcousticSampleFrame, f64),
    {
        let substeps = self.timestep.advance_frame(wall_dt_s);
        let dt = self.timestep.dt();
        for _ in 0..substeps {
            let sample = self.step_substep(dt);
            on_sample(sample, dt);
        }
        substeps
    }

    /// Executes one fixed-timestep physics + fluid + valvetrain + acoustics substep (`dt`).
    /// Rejects non-finite or non-positive `dt` as a safe no-op returning the sanitized last sample.
    /// Coarse steps (`dt > 125 us`, e.g., down to 400 Hz UI frequency) are internally sub-stepped
    /// so FVM pipes, RK4 constraints, and spark/valve timing remain strictly stable.
    /// Strictly zero heap allocation.
    pub fn step_substep(&mut self, dt: f64) -> AcousticSampleFrame {
        if !dt.is_finite() || dt <= 0.0 {
            self.last_acoustic = sanitize_acoustic_frame(self.last_acoustic);
            return self.last_acoustic;
        }
        let clamped_dt = dt.clamp(1e-6, 0.0025);
        let max_inner_dt = 1.0 / 8_000.0;
        let substeps = ((clamped_dt / max_inner_dt).ceil() as usize).clamp(1, 32);
        let sub_dt = clamped_dt / substeps as f64;
        let mut last = self.last_acoustic;
        for _ in 0..substeps {
            last = self.step_substep_inner(sub_dt);
        }
        last
    }

    fn step_substep_inner(&mut self, dt: f64) -> AcousticSampleFrame {
        let dt = dt.clamp(1e-6, 0.0025);
        let n = self.physics.cyl_count().clamp(1, MAX_CYLS);
        let phys_rpm = self.physics.rpm();
        let rpm = if phys_rpm.is_finite() {
            phys_rpm.clamp(0.0, 35_000.0)
        } else {
            0.0
        };
        let omega = if self.physics.crank_omega_rad_s().is_finite() {
            self.physics.crank_omega_rad_s().clamp(-3665.0, 3665.0)
        } else {
            0.0
        };

        // 1. Rev limiter hysteresis (`>= redline_rpm` with 150 RPM hysteresis + optional limiter hold duration)
        let limit_rpm = self.config.redline_rpm.max(1200.0);
        let resume_rpm = (limit_rpm - 150.0).max(800.0);
        if rpm >= limit_rpm {
            self.rev_limiter_cut = true;
            if let Some(hold_s) = self.config.limiter_duration_s
                && hold_s.is_finite()
                && hold_s > 0.0
            {
                self.rev_limiter_timer_s = hold_s.clamp(0.015, 0.35);
            }
        } else if self.rev_limiter_timer_s > 0.0 {
            self.rev_limiter_timer_s = (self.rev_limiter_timer_s - dt).max(0.0);
            if self.rev_limiter_timer_s <= 0.0 && rpm <= resume_rpm {
                self.rev_limiter_cut = false;
            }
        } else if rpm <= resume_rpm {
            self.rev_limiter_cut = false;
        }
        let is_boosted = self.induction.forced.boost_psi > 2.0 || self.induction.forced.sc_boost_psi > 1.0;
        let rev_soft_span = if is_boosted { 260.0 } else { 150.0 };
        let rev_soft_start = (limit_rpm - rev_soft_span).max(600.0);
        let rev_soft_frac = if rpm > rev_soft_start && !self.rev_limiter_cut {
            ((rpm - rev_soft_start) / rev_soft_span).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let rev_fuel_scale = if self.rev_limiter_cut {
            0.0
        } else if rev_soft_frac > 0.0 && n == 1 {
            // Single-cylinder smooth torque softening just before hard cut
            (1.0 - 0.25 * rev_soft_frac).clamp(0.75, 1.0)
        } else {
            1.0
        };

        // Stall & deceleration fuel cut (DFCO) checks
        let stall_rpm = (self.derived.starter_target_rpm * 0.30).clamp(85.0, 130.0);
        let stall_cut = !self.starter_on && self.throttle_norm < 0.02 && rpm < stall_rpm;

        let idle_target = self.derived.target_idle_rpm.max(500.0);
        let dfco_enter_rpm = idle_target + 250.0;
        let dfco_exit_rpm = idle_target + 40.0;
        if self.ignition_on
            && self.throttle_norm < 0.01
            && (!self.starter_on || rpm > dfco_enter_rpm)
        {
            if rpm > dfco_enter_rpm {
                self.decel_fuel_cut = true;
            } else if rpm <= dfco_exit_rpm {
                self.decel_fuel_cut = false;
            }
        } else {
            self.decel_fuel_cut = false;
        }
        if self.decel_fuel_cut {
            self.dfco_resume_blend = 0.0;
        } else if self.dfco_resume_blend < 1.0 {
            if rpm < idle_target * 0.90 || self.throttle_norm >= 0.02 {
                self.dfco_resume_blend = 1.0;
            } else {
                self.dfco_resume_blend = (self.dfco_resume_blend + dt / 0.045).min(1.0);
            }
        }
        let dfco_stagger_half = !self.decel_fuel_cut && self.dfco_resume_blend < 1.0 && n >= 2;

        let spark_enabled = self.ignition_on
            && !self.rev_limiter_cut
            && !self.last_drivetrain.engine_ignition_cut
            && !self.decel_fuel_cut
            && !stall_cut;

        // 2. Idle Air Control (IAC) PI bypass trim when pedal is released
        if !self.iac_trim.is_finite() || !self.iac_integral.is_finite() {
            self.iac_trim = 0.0;
            self.iac_integral = 0.0;
        }
        let crank_assist_ceiling = (idle_target * 0.78).max(self.derived.starter_target_rpm * 1.05);
        if !self.ignition_on || stall_cut {
            self.iac_trim = 0.0;
            self.iac_integral = 0.0;
        } else if self.decel_fuel_cut {
            // Close IAC completely during overrun/overspeed while preserving learned idle integral
            self.iac_trim = 0.0;
        } else if self.starter_on && rpm < crank_assist_ceiling {
            self.iac_trim = 0.025;
            self.iac_integral = 0.0;
        } else if self.throttle_norm < 0.015 {
            let idle_err = (idle_target - rpm) / idle_target;
            let anti_stall_p = if rpm < idle_target * 0.90 {
                ((idle_target * 0.90 - rpm) / idle_target) * 0.12
            } else {
                0.0
            };
            self.iac_integral = (self.iac_integral + idle_err * 0.055 * dt).clamp(-0.004, 0.065);
            self.iac_trim = (self.iac_integral + idle_err * 0.045 + anti_stall_p).clamp(0.0, 0.090);
        } else {
            let decay = (1.0 - 10.0 * dt).max(0.0);
            self.iac_trim *= decay;
            self.iac_integral *= decay;
        }
        let eff_throttle = if self.decel_fuel_cut || !self.ignition_on || stall_cut {
            0.0
        } else {
            (self.throttle_norm + self.iac_trim).clamp(0.0, 1.0)
        };

        // 3. Induction (Turbo / SC / Twincharged + Helmholtz Plenum)
        let last_exh_flow = self.fluid.exhaust.last_stats.turbine_mass_flow_kg_s;
        let last_exh_temp = self.fluid.exhaust.last_stats.turbine_inlet_temp_k;
        let safe_ind_torque = if self.last_phys.indicated_torque_nm.is_finite() {
            self.last_phys.indicated_torque_nm
        } else {
            0.0
        };
        self.induction.step(
            rpm,
            safe_ind_torque,
            eff_throttle,
            last_exh_flow,
            last_exh_temp,
            dt,
        );
        if self.induction.forced.bov_flutter_seq != self.prev_bov_flutter_seq {
            self.prev_bov_flutter_seq = self.induction.forced.bov_flutter_seq;
            self.sfx.bov_flutter_seq = self.sfx.bov_flutter_seq.saturating_add(1);
        }

        // 4. Valvetrain kinematics + cycle-angle synchronization
        let map_inhg = if self.induction.plenum.manifold_pressure_inhg.is_finite() {
            self.induction.plenum.manifold_pressure_inhg
        } else {
            29.92
        };
        let engine_load = ((map_inhg / 29.92) + eff_throttle * 0.35).clamp(0.05, 2.5);
        if self.config.layout == EngineLayout::Rotary {
            for r in 0..n {
                let ecc_deg = (self.physics.crank_angle_rad() + self.physics.soa.journal_offset_rad[r]).to_degrees();
                // Chamber 0 hits Firing TDC at ecc_phase = +90 deg in RotaryGeometry::compute_chambers
                self.cycle_degs_buf[r] = (ecc_deg - 90.0).rem_euclid(1080.0);
            }
            self.valvetrain.step_kinematics_with_angles(
                self.physics.crank_angle_rad(),
                omega,
                Some(&self.cycle_degs_buf[..n]),
                engine_load,
                spark_enabled,
                dt,
            );
        } else {
            for i in 0..n {
                self.cycle_degs_buf[i] = self.physics.cylinder_cycle_angle_rad(i).to_degrees();
            }
            self.valvetrain.step_kinematics_with_angles(
                self.physics.crank_angle_rad(),
                omega,
                Some(&self.cycle_degs_buf[..n]),
                engine_load,
                spark_enabled,
                dt,
            );
        }

        let mut total_valve_lift_vel = 0.0;
        let mut peak_intake_valve_vel = 0.0_f64;
        // Mechanical centrifugal decompressor on 1-2 cyl motors relieves initial cranking compression kickback
        let cyl_disp_cc = (self.derived.disp_cc / n as f64).max(50.0);
        let decomp_area_open = (cyl_disp_cc / 250.0).clamp(0.35, 2.0) * 3.0e-6;
        let decomp_active =
            n <= 2 && self.starter_on && rpm < 310.0 && self.config.layout != EngineLayout::Rotary;
        for i in 0..n {
            let v = self.valvetrain.cylinders[i].valve;
            self.intake_areas_buf[i] = v.intake_eff_area_m2;
            let decomp_area = if decomp_active
                && self.valvetrain.cylinders[i].curr_cycle_deg > 550.0
                && self.valvetrain.cylinders[i].curr_cycle_deg < 675.0
            {
                decomp_area_open
            } else {
                0.0
            };
            self.exhaust_areas_buf[i] = v.exhaust_eff_area_m2.max(decomp_area);
            self.prev_cyl_mass_buf[i] = self.fluid.cylinders[i].mass_kg();
            self.volumes_buf[i] = self.physics.cylinder_volume_m3(i).max(1e-7);
            self.gas_temps_buf[i] = self.fluid.cylinders[i].temperature_k();
            total_valve_lift_vel += v.intake_lift_vel_m_s.abs() + v.exhaust_lift_vel_m_s.abs();
            peak_intake_valve_vel = peak_intake_valve_vel.max(v.intake_lift_vel_m_s.abs());
        }

        // 5. 1D FVM Fluid Exchange (Intake Plenums <-> Cylinders <-> Exhaust Pipes)
        let turb_bp = self.induction.forced.turbine_backpressure_pa;
        self.fluid.step_substeps(
            self.induction.plenum.active_plenums_mut(),
            &self.intake_areas_buf[..n],
            &self.exhaust_areas_buf[..n],
            turb_bp,
            dt,
        );

        // Target AFR curve scaled by active fuel stoich AFR (Gasoline 14.7, E85 9.8, Nitro 1.7)
        let stoich_afr = self
            .config
            .induction
            .molecular_afr
            .filter(|v| v.is_finite() && *v >= 1.0)
            .unwrap_or(self.valvetrain.combustion.stoich_afr)
            .clamp(1.0, 35.0);
        let boost_rich = (self.induction.forced.boost_psi / 25.0).clamp(0.0, 1.0) * 0.9;
        let fuel_trim_scale = rev_fuel_scale.clamp(0.0, 1.0);
        let soft_cut_mode = if n >= 2 && rev_soft_frac > 0.0 {
            if rev_soft_frac > 0.55 && (is_boosted || rpm >= limit_rpm - 45.0) {
                2 // cut 3 in 4 cylinders (keep i % 4 == 0)
            } else {
                1 // cut 1 in 2 cylinders (keep i % 2 == 0)
            }
        } else {
            0
        };
        let target_afr = if !spark_enabled || fuel_trim_scale <= 1e-4 {
            30.0
        } else {
            let rich_mult = (1.0 - (2.0 / STOICH_AFR) * eff_throttle.powf(1.3))
                - (boost_rich / STOICH_AFR);
            ((stoich_afr * rich_mult) / fuel_trim_scale).clamp(stoich_afr * 0.72, 35.0)
        };
        let blowby_var = self
            .config
            .per_cyl_blowby_var
            .filter(|v| v.is_finite() && *v > 0.002)
            .unwrap_or(0.0)
            .clamp(0.0, 0.25);

        // Update fresh air / injected fuel mass per cylinder from mass exchange
        let mut step_fuel_kg = 0.0_f64;
        let mut afr_sum = 0.0_f64;
        let mut afr_count = 0usize;
        for i in 0..n {
            let rev_skip = match soft_cut_mode {
                1 => i % 2 == 1,
                2 => if n >= 4 { i % 4 != 0 } else { i % 2 == 1 },
                _ => false,
            };
            let dfco_skip = dfco_stagger_half && (i % 2 == 1);
            let cyl_spark_ok = spark_enabled && !rev_skip && !dfco_skip;
            let new_mass = self.fluid.cylinders[i].mass_kg();
            let old_mass = self.prev_cyl_mass_buf[i].max(1e-10);
            let dm = new_mass - old_mass;
            let v = self.valvetrain.cylinders[i].valve;
            if v.intake_eff_area_m2 > 1e-11 && dm > 0.0 {
                let blowby_keep = if blowby_var > 0.0 {
                    1.0 - blowby_var * (((i * 5 + 1) % 4) as f64 / 3.0)
                } else {
                    1.0
                };
                self.cyl_fresh_air_kg[i] =
                    (self.cyl_fresh_air_kg[i] + dm * blowby_keep).min(new_mass * 1.05);
                if cyl_spark_ok && fuel_trim_scale > 1e-4 {
                    let df = (dm * blowby_keep) / target_afr;
                    self.cyl_trapped_fuel_kg[i] += df;
                    step_fuel_kg += df;
                }
            } else if dm < 0.0 {
                let ratio = (new_mass / old_mass).clamp(0.0, 1.0);
                self.cyl_fresh_air_kg[i] *= ratio;
                self.cyl_trapped_fuel_kg[i] *= ratio;
            }
            if v.exhaust_eff_area_m2 > 1e-10 {
                // Scavenging during exhaust stroke bleeds residual charge smoothly
                let decay = (1.0 - 8.0 * dt).clamp(0.0, 1.0);
                self.cyl_fresh_air_kg[i] *= decay;
                self.cyl_trapped_fuel_kg[i] *= decay;
            }
            if !cyl_spark_ok {
                self.cyl_trapped_fuel_kg[i] = 0.0;
            }

            let c_afr = if self.cyl_trapped_fuel_kg[i] > 1e-10 {
                (self.cyl_fresh_air_kg[i].max(1e-9) / self.cyl_trapped_fuel_kg[i]).clamp(8.0, 35.0)
            } else {
                target_afr
            };
            self.cyl_afrs[i] = c_afr as f32;
            afr_sum += c_afr;
            afr_count += 1;

            // Refresh updated temp after fluid flow
            self.gas_temps_buf[i] = self.fluid.cylinders[i].temperature_k();
        }

        // Seed starter charge on very first crank if a cylinder is currently in compression before spark
        if self.starter_on && spark_enabled && rpm < 420.0 {
            if self.config.layout == EngineLayout::Rotary {
                for r in 0..n {
                    let deg0 = self.valvetrain.cylinders[r].curr_cycle_deg;
                    if deg0 > 880.0 && deg0 < 1065.0 && self.cyl_trapped_fuel_kg[r] < 1e-9 {
                        let seed_air = self.fluid.cylinders[r].mass_kg() * 0.78;
                        self.cyl_fresh_air_kg[r] = seed_air;
                        self.cyl_trapped_fuel_kg[r] = seed_air / target_afr;
                    }
                    for f_idx in 0..2 {
                        let deg_f = self.rotary_extra_prev_deg[r][f_idx];
                        if deg_f > 880.0
                            && deg_f < 1065.0
                            && self.rotary_extra_fuel[r][f_idx] < 1e-9
                        {
                            let seed_air = self.rotary_extra_gas[r][f_idx].mass_kg() * 0.78;
                            self.rotary_extra_air[r][f_idx] = seed_air;
                            self.rotary_extra_fuel[r][f_idx] = seed_air / target_afr;
                        }
                    }
                }
            } else {
                for i in 0..n {
                    let deg = self.valvetrain.cylinders[i].curr_cycle_deg;
                    if deg > 540.0 && deg < 710.0 && self.cyl_trapped_fuel_kg[i] < 1e-9 {
                        let seed_air = self.fluid.cylinders[i].mass_kg() * 0.78;
                        self.cyl_fresh_air_kg[i] = seed_air;
                        self.cyl_trapped_fuel_kg[i] = seed_air / target_afr;
                    }
                }
            }
        }

        // 6. Spark ignition & Wiebe combustion + convective wall heat transfer
        self.valvetrain.step_combustion(
            &self.gas_temps_buf[..n],
            &self.volumes_buf[..n],
            &self.cyl_fresh_air_kg[..n],
            &self.cyl_trapped_fuel_kg[..n],
            dt,
            &mut self.heat_out_buf[..n],
        );

        let max_cyl_torque_guard =
            (25_000.0 * (self.derived.disp_cc / (1000.0 * n as f64)).max(0.05)).max(1200.0);

        for i in 0..n {
            if self.valvetrain.cylinders[i].spark_fired_this_step {
                self.cyl_fresh_air_kg[i] = 0.0;
                self.cyl_trapped_fuel_kg[i] = 0.0;
            }
            let (q_comb, q_wall) = self.heat_out_buf[i];
            let effective_q_comb = if self.rev_limiter_cut { 0.0 } else { q_comb };
            self.fluid.cylinders[i].add_heat_j(effective_q_comb + q_wall);

            let p_cyl = self.fluid.cylinders[i].pressure_pa();
            let dv_dtheta = self.physics.cylinder_volume_derivative_m3_per_rad(i);
            let mut tau = (p_cyl - P_ATM_PA) * dv_dtheta;
            if !tau.is_finite() {
                tau = 0.0;
            }
            self.cyl_torques_buf[i] = tau.clamp(-max_cyl_torque_guard, max_cyl_torque_guard);
        }

        // Rotary chambers 1 and 2 per rotor (coupled to same intake plenums & exhaust collectors)
        if self.config.layout == EngineLayout::Rotary {
            let rg = self.physics.assembly.rotary_geom.as_ref();
            let advance_deg = self
                .valvetrain
                .spark
                .spark_advance_deg(self.valvetrain.sensor.rpm, engine_load);

            for r in 0..n {
                let ecc_phase =
                    self.physics.crank_angle_rad() + self.physics.soa.journal_offset_rad[r];
                let vols = self.physics.rotary_chamber_volumes_m3(r);
                let mut dv_faces = [0.0_f64; 3];
                if let Some(geom) = rg {
                    let eps = 1e-4;
                    let (_, vp) = geom.compute_chambers(ecc_phase + eps);
                    let (_, vm) = geom.compute_chambers(ecc_phase - eps);
                    for f in 0..3 {
                        dv_faces[f] = (vp[f] - vm[f]) / (2.0 * eps);
                    }
                }

                for f_idx in 0..2 {
                    let face = f_idx + 1;
                    let curr_deg = (ecc_phase.to_degrees() - 90.0 + (face as f64) * 360.0).rem_euclid(1080.0);
                    let prev_deg = self.rotary_extra_prev_deg[r][f_idx];
                    self.rotary_extra_prev_deg[r][f_idx] = curr_deg;

                    let vs = self.valvetrain.controller.evaluate_at_cycle_deg(
                        curr_deg,
                        self.valvetrain.sensor.rpm,
                        omega,
                    );
                    let rev_skip = match soft_cut_mode {
                        1 => (r + f_idx) % 2 == 1,
                        2 => (r + f_idx) % 2 == 1,
                        _ => false,
                    };
                    let dfco_skip = dfco_stagger_half && ((r + f_idx) % 2 == 1);
                    let face_spark_ok = spark_enabled && !rev_skip && !dfco_skip;
                    let spark = face_spark_ok
                        && self
                            .valvetrain
                            .spark
                            .check_spark_trigger(prev_deg, curr_deg, advance_deg);

                    let m_before = self.rotary_extra_gas[r][f_idx].mass_kg();
                    if vs.intake_eff_area_m2 > 1e-11 {
                        let plenums = self.induction.plenum.active_plenums_mut();
                        let p_idx = r % plenums.len().max(1);
                        exchange_reservoirs_conservative(
                            &mut plenums[p_idx],
                            &mut self.rotary_extra_gas[r][f_idx],
                            vs.intake_eff_area_m2,
                            dt,
                        );
                    }
                    if vs.exhaust_eff_area_m2 > 1e-11 {
                        let col_idx = r % 2;
                        exchange_reservoirs_conservative(
                            &mut self.rotary_extra_gas[r][f_idx],
                            &mut self.fluid.exhaust.collectors[col_idx],
                            vs.exhaust_eff_area_m2,
                            dt,
                        );
                    }
                    let m_after = self.rotary_extra_gas[r][f_idx].mass_kg();
                    let dm = m_after - m_before;
                    if vs.intake_eff_area_m2 > 1e-11 && dm > 0.0 {
                        self.rotary_extra_air[r][f_idx] =
                            (self.rotary_extra_air[r][f_idx] + dm).min(m_after * 1.05);
                        if face_spark_ok && fuel_trim_scale > 1e-4 {
                            let df = dm / target_afr;
                            self.rotary_extra_fuel[r][f_idx] += df;
                            step_fuel_kg += df;
                        }
                    } else if dm < 0.0 {
                        let ratio = (m_after / m_before.max(1e-10)).clamp(0.0, 1.0);
                        self.rotary_extra_air[r][f_idx] *= ratio;
                        self.rotary_extra_fuel[r][f_idx] *= ratio;
                    }
                    if vs.exhaust_eff_area_m2 > 1e-10 {
                        let decay = (1.0 - 8.0 * dt).clamp(0.0, 1.0);
                        self.rotary_extra_air[r][f_idx] *= decay;
                        self.rotary_extra_fuel[r][f_idx] *= decay;
                    }
                    if !face_spark_ok {
                        self.rotary_extra_fuel[r][f_idx] = 0.0;
                    }

                    if spark {
                        let air = self.rotary_extra_air[r][f_idx];
                        let fuel = self.rotary_extra_fuel[r][f_idx];
                        self.valvetrain.combustion.ignite(
                            &mut self.rotary_extra_comb[r][f_idx],
                            curr_deg,
                            rpm,
                            air,
                            fuel,
                        );
                        self.rotary_extra_air[r][f_idx] = 0.0;
                        self.rotary_extra_fuel[r][f_idx] = 0.0;
                    }

                    let t_g = self.rotary_extra_gas[r][f_idx].temperature_k();
                    let (qb, qw) = self.valvetrain.combustion.step_cylinder(
                        &mut self.rotary_extra_comb[r][f_idx],
                        curr_deg,
                        rpm,
                        t_g,
                        vols[face].max(1e-7),
                        dt,
                    );
                    let eff_qb = if self.rev_limiter_cut { 0.0 } else { qb };
                    self.rotary_extra_gas[r][f_idx].add_heat_j(eff_qb + qw);
                    let pf = self.rotary_extra_gas[r][f_idx].pressure_pa();
                    let tau_f = ((pf - P_ATM_PA) * dv_faces[face])
                        .clamp(-max_cyl_torque_guard, max_cyl_torque_guard);
                    self.cyl_torques_buf[r] = (self.cyl_torques_buf[r] + tau_f)
                        .clamp(-max_cyl_torque_guard * 2.5, max_cyl_torque_guard * 2.5);
                }
            }
        }

        // Fuel telemetry & consumption integration
        if step_fuel_kg.is_finite() && step_fuel_kg >= 0.0 {
            self.fuel_liters_consumed =
                finite_f64(self.fuel_liters_consumed, 0.0) + step_fuel_kg / GASOLINE_DENSITY_KG_L;
        }
        let alpha_f = (dt / 0.12).clamp(0.001, 0.25);
        let inst_fuel_rate = if step_fuel_kg.is_finite() {
            (step_fuel_kg / dt).max(0.0)
        } else {
            0.0
        };
        let prev_fuel_rate = finite_f64(self.fuel_rate_kg_s, 0.0);
        self.fuel_rate_kg_s = prev_fuel_rate + alpha_f * (inst_fuel_rate - prev_fuel_rate);
        let mean_afr = if afr_count > 0 && afr_sum.is_finite() {
            (afr_sum / afr_count as f64).clamp(1.0, 40.0)
        } else {
            stoich_afr
        };
        let prev_in_afr = finite_f32(self.avg_in_afr, stoich_afr as f32);
        self.avg_in_afr = prev_in_afr + (alpha_f as f32) * (mean_afr as f32 - prev_in_afr);
        let lambda = (mean_afr / stoich_afr).max(0.5);
        let o2_target = if !spark_enabled {
            20.9
        } else if lambda > 1.0 {
            (20.9 * (1.0 - 1.0 / lambda)).clamp(0.4, 20.9)
        } else {
            (1.1 * lambda).clamp(0.2, 1.5)
        };
        let prev_o2 = finite_f32(self.avg_ex_o2_pct, 20.9);
        self.avg_ex_o2_pct = prev_o2 + (alpha_f as f32) * (o2_target as f32 - prev_o2);

        // 7. Drivetrain + Virtual Dyno PID
        let indicated_sum: f64 = self.cyl_torques_buf[..n]
            .iter()
            .copied()
            .filter(|t| t.is_finite())
            .sum();
        let eff_inertia = finite_f64(self.last_phys.effective_inertia_kg_m2, 0.05).max(0.02);
        self.last_drivetrain = self.drivetrain.step(dt, omega, eff_inertia, indicated_sum);
        if self.last_drivetrain.shift_sfx_seq != self.prev_drivetrain_shift_seq {
            self.prev_drivetrain_shift_seq = self.last_drivetrain.shift_sfx_seq;
            self.sfx.shift_clunk_seq = self.sfx.shift_clunk_seq.saturating_add(1);
            self.sfx.last_shift_kind = self.last_drivetrain.last_shift_kind;
        }
        if self.last_drivetrain.vehicle_speed_mps.is_finite() {
            self.distance_km = finite_f64(self.distance_km, 0.0)
                + (self.last_drivetrain.vehicle_speed_mps.abs() * dt) * 1e-3;
        }

        // 8. 2D Rigid-Body Physics Integration
        let dt_load = finite_f64(self.last_drivetrain.load_torque_on_engine_nm, 0.0);
        let sc_load = finite_f64(self.induction.forced.sc_parasitic_torque_nm, 0.0);
        let ext_load = dt_load + sc_load;
        let starter_engaged = self.starter_on && rpm < self.derived.starter_target_rpm * 1.15;
        self.last_phys = self.physics.step(
            dt,
            &self.cyl_torques_buf[..n],
            ext_load,
            starter_engaged,
            self.derived.starter_target_rpm,
            self.derived.valvetrain_friction_coeff,
        );

        // 9. Update cylinder / rotary chamber volumes adiabatically after piston motion
        for i in 0..n {
            let v_next = self.physics.cylinder_volume_m3(i).max(1e-7);
            self.fluid.cylinders[i].set_volume_adiabatic(v_next);
        }
        if self.config.layout == EngineLayout::Rotary {
            for r in 0..n {
                let vols = self.physics.rotary_chamber_volumes_m3(r);
                self.rotary_extra_gas[r][0].set_volume_adiabatic(vols[1].max(1e-7));
                self.rotary_extra_gas[r][1].set_volume_adiabatic(vols[2].max(1e-7));
            }
        }

        // 10. Monopole aeroacoustic + mechanical wave synthesis
        let stats = &self.fluid.exhaust.last_stats;
        let is_itb = matches!(
            self.config.induction.plenum_shape,
            crate::schema::PlenumShape::Itb | crate::schema::PlenumShape::ItbPlenum
        );
        let rad_in = AcousticRadiatorInput {
            exh_mass_flux_kg_s: stats.total_mass_flux_kg_s,
            int_mass_flux_kg_s: self.induction.plenum.intake_exit_mass_flux_kg_s,
            exh_exit_vel_m_s: stats.peak_exit_vel_m_s,
            int_exit_vel_m_s: self.induction.plenum.intake_exit_vel_m_s,
            exh_valve_vel_m_s: stats.peak_valve_vel_m_s,
            int_valve_vel_m_s: peak_intake_valve_vel,
            total_valve_lift_vel_m_s: total_valve_lift_vel,
            dp_dt_sharpness: self.valvetrain.controller.dp_dt_sharpness,
            engine_rpm: self.last_phys.rpm,
            crank_angle_rad: self.last_phys.crank_angle_rad,
            valvetrain_type: self.config.effective_valvetrain_type(),
            cyl_count: n,
            is_itb,
            muffler_cutoff_hz: self.fluid.exhaust.muffler_cutoff_hz,
            chamber_damping: self.fluid.exhaust.chamber_damping,
            dt,
        };
        let acoustic = sanitize_acoustic_frame(self.radiator.process_step(&rad_in));
        self.last_acoustic = acoustic;

        // 11. Decimated waveform capture for real-time oscilloscopes
        self.substep_counter = self.substep_counter.saturating_add(1);
        self.wave_decim_counter += 1;
        if self.wave_decim_counter >= 4 {
            self.wave_decim_counter = 0;
            self.push_waveform_samples(acoustic, n);
        }

        acoustic
    }

    fn push_waveform_samples(&mut self, acoustic: AcousticSampleFrame, cyl_count: usize) {
        self.main_waveform.copy_within(1..WAVEFORM_LEN, 0);
        self.main_waveform[WAVEFORM_LEN - 1] = finite_f32(acoustic.mixed_sample, 0.0).clamp(-1.5, 1.5);

        let p0_norm = ((self.fluid.cylinders[0].pressure_pa() - P_ATM_PA) / 4_000_000.0)
            .clamp(-0.2, 1.2) as f32;
        let exh0_norm = (self.fluid.exhaust.cyl_exhaust_pulse_pa[0] / 80_000.0).clamp(-1.0, 1.0);
        let intake_vac_norm =
            ((P_ATM_PA - self.induction.plenum.plenums[0].pressure_pa()) / P_ATM_PA).clamp(-1.5, 1.0)
                as f32;
        let torque_norm = (self.last_phys.indicated_torque_nm
            / self.derived.max_clutch_torque_nm.max(50.0))
        .clamp(-1.2, 1.2) as f32;
        let spark_pulse: f32 = if (0..cyl_count.min(MAX_CYLS))
            .any(|i| self.valvetrain.cylinders[i].combustion.combustion_glow > 0.35)
        {
            0.85
        } else {
            -0.15
        };
        let sixth = acoustic.mechanical_sample * 4.0 + (self.induction.forced.boost_psi as f32 / 25.0);

        let vals = [
            acoustic.exhaust_sample,
            acoustic.intake_sample,
            p0_norm,
            exh0_norm,
            spark_pulse.clamp(-1.0, 1.0),
            (intake_vac_norm + torque_norm * 0.4 + sixth * 0.25).clamp(-1.2, 1.2),
        ];
        for (ch, val) in vals.into_iter().enumerate() {
            self.sub_waveforms[ch].copy_within(1..SUB_WAVE_LEN, 0);
            self.sub_waveforms[ch][SUB_WAVE_LEN - 1] = finite_f32(val, 0.0);
        }
    }

    /// Populates a `TelemetrySnapshot` cleanly with zero heap allocation.
    pub fn build_snapshot(&self, out: &mut TelemetrySnapshot) {
        out.set_engine_name(&self.config.name);
        out.disp_cc = finite_f64(self.derived.disp_cc, 0.0);
        out.disp_ci = finite_f64(self.derived.disp_ci, 0.0);
        let n = self.physics.cyl_count().clamp(1, MAX_CYLS);
        out.cyl_count = n;

        self.physics.fill_cylinder_kinematics(&mut out.cyls);
        let is_rotary = self.config.layout == EngineLayout::Rotary;
        let two_pi = 2.0 * PI;
        for (i, slot) in out.cyls.iter_mut().enumerate().take(n) {
            let v = &self.valvetrain.cylinders[i].valve;
            let c = &self.valvetrain.cylinders[i].combustion;
            slot.intake_lift_mm = clean_zero_f32(v.intake_lift_mm as f32, 0.0, 1e-5);
            slot.exhaust_lift_mm = clean_zero_f32(v.exhaust_lift_mm as f32, 0.0, 1e-5);
            let cam_angle = (v.intake_cam_angle_rad + v.exhaust_cam_angle_rad) * 0.5;
            slot.cam_angle_rad = clean_zero_f32(cam_angle.rem_euclid(two_pi) as f32, 0.0, 1e-6);
            slot.intake_cam_angle_rad =
                clean_zero_f32(v.intake_cam_angle_rad.rem_euclid(two_pi) as f32, 0.0, 1e-6);
            slot.exhaust_cam_angle_rad =
                clean_zero_f32(v.exhaust_cam_angle_rad.rem_euclid(two_pi) as f32, 0.0, 1e-6);

            let p_pa = self.fluid.cylinders[i].pressure_pa();
            let t_k = self.fluid.cylinders[i].temperature_k();
            slot.chamber_pressure_bar = finite_f32((p_pa * 1e-5) as f32, 1.01325);
            slot.chamber_temp_k = finite_f32(t_k as f32, T_AMB_K as f32);
            let glow = if is_rotary {
                c.combustion_glow
                    .max(self.rotary_extra_comb[i][0].combustion_glow)
                    .max(self.rotary_extra_comb[i][1].combustion_glow)
            } else {
                c.combustion_glow
            };
            slot.combustion_glow = clean_zero_f32(glow, 0.0, 1e-5);
            slot.firing_active = if is_rotary {
                c.active
                    || self.rotary_extra_comb[i][0].active
                    || self.rotary_extra_comb[i][1].active
                    || slot.combustion_glow > 0.12
            } else {
                c.active || slot.combustion_glow > 0.12
            };
            slot.afr = finite_f32(self.cyl_afrs[i], 14.7);
            slot.exhaust_pulse_pa =
                clean_zero_f32(self.fluid.exhaust.cyl_exhaust_pulse_pa[i], 0.0, 1e-3);
        }

        let raw_rpm = clean_zero_f64(self.last_phys.rpm, 0.0, 1e-6).max(0.0);
        let engine_stopped =
            !self.starter_on && (raw_rpm < 1.0 || (!self.ignition_on && raw_rpm < 5.0));
        out.rpm = if engine_stopped { 0.0 } else { raw_rpm };
        out.redline_rpm = finite_f64(self.config.redline_rpm, 7000.0);
        out.max_gauge_rpm = ((out.redline_rpm * 1.18) / 1000.0).ceil() * 1000.0;
        out.crank_angle_rad = clean_zero_f64(self.last_phys.crank_angle_rad, 0.0, 1e-9);
        out.rotary_rotor_angle_rad = clean_zero_f64(self.last_phys.rotary_rotor_angle_rad, 0.0, 1e-9);
        out.vehicle_speed_mph = if self.last_drivetrain.vehicle_speed_mph.is_finite()
            && self.last_drivetrain.vehicle_speed_mph.abs() >= 0.05
        {
            clean_zero_f64(self.last_drivetrain.vehicle_speed_mph, 0.0, 0.05)
        } else {
            0.0
        };
        out.vehicle_speed_kmh = if self.last_drivetrain.vehicle_speed_kmh.is_finite()
            && self.last_drivetrain.vehicle_speed_kmh.abs() >= 0.08
        {
            clean_zero_f64(self.last_drivetrain.vehicle_speed_kmh, 0.0, 0.08)
        } else {
            0.0
        };
        if engine_stopped || !self.drivetrain.dyno.enabled {
            out.torque_nm = 0.0;
            out.torque_lbft = 0.0;
            out.power_hp = 0.0;
            out.power_kw = 0.0;
        } else {
            out.torque_nm = clean_zero_f64(self.last_drivetrain.torque_nm, 0.0, 1e-4);
            out.torque_lbft = clean_zero_f64(self.last_drivetrain.torque_lbft, 0.0, 1e-4);
            out.power_hp = clean_zero_f64(self.last_drivetrain.power_hp, 0.0, 1e-4);
            out.power_kw = clean_zero_f64(self.last_drivetrain.power_kw, 0.0, 1e-4);
        }
        out.clutch_pct = clean_zero_f32((self.last_drivetrain.clutch_engagement * 100.0) as f32, 100.0, 1e-4);
        out.gear_index = self.last_drivetrain.gear_index;
        out.shift_in_progress = self.last_drivetrain.shift_in_progress;
        out.throttle_pct = clean_zero_f32((self.throttle_norm * 100.0) as f32, 0.0, 1e-4);
        let brake_raw = if self.drivetrain.brake_norm.is_finite() {
            (self.drivetrain.brake_norm.clamp(0.0, 1.0) * 100.0) as f32
        } else {
            0.0
        };
        out.brake_pct = clean_zero_f32(brake_raw, 0.0, 1e-4);
        out.ignition_on = self.ignition_on;
        out.starter_on = self.starter_on;
        out.dyno_on = self.drivetrain.dyno.enabled;
        out.dyno_hold_on = self.drivetrain.dyno.hold_enabled;
        out.dyno_hold_rpm = finite_f32(self.drivetrain.dyno.target_rpm as f32, 2000.0);

        // Gauge shows gauge pressure (inhg vacuum / positive pressure) centered or absolute inhg
        let manifold_pa = self.induction.plenum.plenums[0].pressure_pa().max(P_MIN_PA);
        if engine_stopped {
            out.manifold_pressure_inhg = 0.0;
            out.boost_psi = 0.0;
            out.turbo_rpm = 0.0;
            out.max_turbo_rpm = finite_f32(self.induction.forced.max_turbo_rpm as f32, 160_000.0);
            out.sc_boost_psi = 0.0;
            out.turbo_can_spool = self.induction.forced.turbo_can_spool;
            out.has_turbo = self.induction.forced.has_turbo;
            out.has_supercharger = self.induction.forced.has_supercharger;
            out.air_scfm = 0.0;
            out.volumetric_eff_pct = 0.0;
        } else {
            out.manifold_pressure_inhg =
                clean_zero_f32(((manifold_pa - P_ATM_PA) * 0.000_295_299_83) as f32, 0.0, 1e-3);
            // Under open exhaust without turbo spool, turbo boost stays 0.0, while supercharger contributes directly
            out.boost_psi = clean_zero_f32(self.induction.forced.boost_psi as f32, 0.0, 1e-3);
            out.turbo_rpm = clean_zero_f32(self.induction.forced.turbo_rpm as f32, 0.0, 1.0);
            out.max_turbo_rpm = finite_f32(self.induction.forced.max_turbo_rpm as f32, 160_000.0);
            out.sc_boost_psi = clean_zero_f32(self.induction.forced.sc_boost_psi as f32, 0.0, 1e-3);
            out.turbo_can_spool = self.induction.forced.turbo_can_spool;
            out.has_turbo = self.induction.forced.has_turbo;
            out.has_supercharger = self.induction.forced.has_supercharger;
            out.air_scfm = clean_zero_f32(self.induction.plenum.air_scfm as f32, 0.0, 1e-3);
            out.volumetric_eff_pct =
                clean_zero_f32(self.induction.plenum.volumetric_eff_pct as f32, 0.0, 1e-3);
        }
        out.in_afr = finite_f32(self.avg_in_afr, 14.7);
        out.ex_o2_pct = clean_zero_f32(self.avg_ex_o2_pct, 20.9, 1e-4);
        out.fuel_liters = clean_zero_f64(self.fuel_liters_consumed, 0.0, 1e-9);

        let l_per_s = finite_f64(self.fuel_rate_kg_s, 0.0) / GASOLINE_DENSITY_KG_L;
        let speed_mps = finite_f64(self.last_drivetrain.vehicle_speed_mps, 0.0).abs();
        let (l_per_100km, mpg) = if l_per_s > 1e-7 && speed_mps > 0.5 {
            let l100 = ((l_per_s * 100_000.0) / speed_mps).clamp(0.1, 99.9);
            let mpg_val = (235.214_583 / l100).clamp(0.1, 150.0);
            (l100 as f32, mpg_val as f32)
        } else {
            (0.0, 0.0)
        };
        out.fuel_l_per_100km = l_per_100km;
        out.fuel_mpg = mpg;

        out.sim_freq_hz = finite_f32(self.timestep.sim_freq_hz as f32, 24_000.0);
        out.rt_dt_ratio = clean_zero_f32(self.timestep.rt_dt_ratio as f32, 1.0, 1e-4);
        out.time_warp = finite_f32(self.timestep.time_warp as f32, 1.0);
        out.output_shaft_rpm = if engine_stopped && self.last_drivetrain.vehicle_speed_mph.abs() < 0.05 {
            0.0
        } else {
            clean_zero_f32(self.last_drivetrain.output_shaft_rpm as f32, 0.0, 0.05)
        };
        out.engine_load_norm = if engine_stopped {
            0.0
        } else {
            clean_zero_f32((manifold_pa / P_ATM_PA).clamp(0.0, 3.0) as f32, 1.0, 1e-4)
        };
        out.vtec_engaged = self.valvetrain.controller.vtec_engaged;
        out.valvetrain_type = self.config.effective_valvetrain_type();
        out.engine_layout = self.config.layout;

        out.main_waveform = self.main_waveform;
        out.sub_waveforms = self.sub_waveforms;
        out.sfx = self.sfx;
        out.warning_nan_clamped = self
            .last_phys
            .nan_clamped_count
            .saturating_add(self.last_drivetrain.nan_clamped_count);
    }
}

#[inline]
fn finite_f64(v: f64, fallback: f64) -> f64 {
    if v.is_finite() { v } else { fallback }
}

#[inline]
fn finite_f32(v: f32, fallback: f32) -> f32 {
    if v.is_finite() { v } else { fallback }
}

#[inline]
fn clean_zero_f64(v: f64, fallback: f64, eps: f64) -> f64 {
    if !v.is_finite() {
        fallback
    } else if v.abs() < eps {
        0.0
    } else {
        v
    }
}

#[inline]
fn clean_zero_f32(v: f32, fallback: f32, eps: f32) -> f32 {
    if !v.is_finite() {
        fallback
    } else if v.abs() < eps {
        0.0
    } else {
        v
    }
}

#[inline]
fn sanitize_acoustic_frame(frame: AcousticSampleFrame) -> AcousticSampleFrame {
    AcousticSampleFrame {
        exhaust_sample: finite_f32(frame.exhaust_sample, 0.0),
        intake_sample: finite_f32(frame.intake_sample, 0.0),
        mechanical_sample: finite_f32(frame.mechanical_sample, 0.0),
        mixed_sample: finite_f32(frame.mixed_sample, 0.0),
    }
}

#[inline]
fn effective_valvetrain_config(config: &EngineConfig) -> EngineConfig {
    let mut eff = config.clone();
    eff.valvetrain.architecture = config.effective_valvetrain_type();
    eff.valvetrain.link_intake_exhaust = config.effective_link_intake_exhaust();
    if let Some(btdc) = config.idle_timing_btdc
        && btdc.is_finite()
    {
        let clamped = btdc.clamp(-10.0, 45.0);
        eff.valvetrain.spark_advance_base_deg = clamped;
        if eff.valvetrain.spark_advance_max_deg < clamped {
            eff.valvetrain.spark_advance_max_deg = clamped;
        }
    }
    eff
}

#[inline]
fn initial_cycle_deg(physics: &PhysicsEngineState, layout: EngineLayout, cyl: usize) -> f64 {
    if layout == EngineLayout::Rotary {
        let ecc_deg = (physics.crank_angle_rad() + physics.soa.journal_offset_rad[cyl]).to_degrees();
        (ecc_deg - 90.0).rem_euclid(1080.0)
    } else {
        physics.cylinder_cycle_angle_rad(cyl).to_degrees()
    }
}
