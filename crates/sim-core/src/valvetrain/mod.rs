pub mod cam;
pub mod combustion;
pub mod sensor;

pub use cam::{cfm_to_eff_area, eff_area_to_cfm, EngineController, ValveSample};
pub use combustion::{CombustionModel, CombustionState, SparkSource};
pub use sensor::RotationSensor;

use crate::schema::EngineConfig;
use crate::types::MAX_CYLS;

/// Pre-allocated per-cylinder valvetrain + thermal state (zero heap allocation in hot loops).
#[derive(Debug, Clone, Copy, Default)]
pub struct CylinderValvetrainState {
    pub cyl_idx: usize,
    pub prev_cycle_deg: f64,
    pub curr_cycle_deg: f64,
    pub valve: ValveSample,
    pub spark_fired_this_step: bool,
    pub combustion: CombustionState,
}

/// Complete digital valvetrain, ignition, and combustion sub-system supporting 1..=64 cylinders.
#[derive(Debug, Clone)]
pub struct ValvetrainSystem {
    pub sensor: RotationSensor,
    pub controller: EngineController,
    pub spark: SparkSource,
    pub combustion: CombustionModel,
    pub cyl_count: usize,
    pub cylinders: [CylinderValvetrainState; MAX_CYLS],
}

impl ValvetrainSystem {
    pub fn from_config(config: &EngineConfig) -> Self {
        let sensor = RotationSensor::from_config(config);
        let controller = EngineController::from_config(config);
        let spark = SparkSource::from_config(config);
        let combustion = CombustionModel::from_config(config, controller.pent_roof_flame_bonus);
        let cyl_count = sensor.cyl_count;

        let mut cylinders = [CylinderValvetrainState::default(); MAX_CYLS];
        for (i, cyl) in cylinders.iter_mut().enumerate().take(cyl_count) {
            cyl.cyl_idx = i;
            cyl.prev_cycle_deg = sensor.cylinder_cycle_deg(i);
            cyl.curr_cycle_deg = cyl.prev_cycle_deg;
        }

        Self {
            sensor,
            controller,
            spark,
            combustion,
            cyl_count,
            cylinders,
        }
    }

    /// Evaluates valve kinematics, VTEC crossover, and spark trigger state for all active cylinders.
    /// Zero heap allocation; uses `rayon` across cylinders for large multi-bank engines (>= 12 cyls).
    pub fn step_kinematics(
        &mut self,
        crank_angle_rad: f64,
        omega_rad_s: f64,
        engine_load_norm: f64,
        ignition_on: bool,
        dt: f64,
    ) {
        self.step_kinematics_with_angles(
            crank_angle_rad,
            omega_rad_s,
            None,
            engine_load_norm,
            ignition_on,
            dt,
        );
    }

    /// Evaluates valve kinematics, VTEC crossover, and spark trigger state for all active cylinders,
    /// optionally using externally supplied per-cylinder 4-stroke cycle angles (degrees `[0, 720)`).
    /// Zero heap allocation; uses `rayon` across cylinders for large multi-bank engines (>= 12 cyls).
    pub fn step_kinematics_with_angles(
        &mut self,
        crank_angle_rad: f64,
        omega_rad_s: f64,
        external_cycle_degs: Option<&[f64]>,
        engine_load_norm: f64,
        ignition_on: bool,
        dt: f64,
    ) {
        self.sensor.update(crank_angle_rad, omega_rad_s);
        self.spark.ignition_on = ignition_on;
        self.controller.update_vtec_state(self.sensor.rpm, dt);

        let advance_deg = self
            .spark
            .spark_advance_deg(self.sensor.rpm, engine_load_norm);

        let n = self.cyl_count.min(MAX_CYLS);
        let sensor = &self.sensor;
        let controller = &self.controller;
        let spark = &self.spark;
        let rpm = sensor.rpm;
        let omega = sensor.omega_rad_s;

        let cycle_deg = sensor.cycle_deg;
        let cam_cache = controller.prepare_step_cache(rpm, omega);

        self.cylinders[..n].iter_mut().for_each(|cyl| {
            let idx = cyl.cyl_idx;
            cyl.prev_cycle_deg = cyl.curr_cycle_deg;
            let curr_deg = if let Some(angles) = external_cycle_degs {
                if let Some(&d) = angles.get(idx) {
                    if d >= 0.0 && d < cycle_deg {
                        d
                    } else {
                        d.rem_euclid(cycle_deg)
                    }
                } else {
                    sensor.cylinder_cycle_deg(idx)
                }
            } else {
                sensor.cylinder_cycle_deg(idx)
            };
            cyl.curr_cycle_deg = curr_deg;
            cyl.valve = controller.evaluate_with_cache(&cam_cache, curr_deg);
            cyl.spark_fired_this_step =
                spark.check_spark_trigger(cyl.prev_cycle_deg, curr_deg, advance_deg);
        });
    }

    /// Evaluates port timing for a specific rotary chamber face (`face in 0..3`) on rotor `rotor_idx`.
    #[inline]
    pub fn evaluate_rotary_chamber(&self, rotor_idx: usize, face: usize) -> ValveSample {
        let deg = self.sensor.rotary_chamber_cycle_deg(rotor_idx, face % 3);
        self.controller
            .evaluate_at_cycle_deg(deg, self.sensor.rpm, self.sensor.omega_rad_s)
    }

    /// Advances combustion heat release and charge heating for all cylinders in parallel (when >= 12 cyls).
    /// Expects `gas_temps_k`, `volumes_m3`, `trapped_air_kg`, and `trapped_fuel_kg` of length >= `cyl_count`,
    /// writing `(heat_release_j, wall_heat_to_gas_j)` into `out_heat_j[..cyl_count]` without allocating.
    pub fn step_combustion(
        &mut self,
        gas_temps_k: &[f64],
        volumes_m3: &[f64],
        trapped_air_kg: &[f64],
        trapped_fuel_kg: &[f64],
        dt: f64,
        out_heat_j: &mut [(f64, f64)],
    ) {
        let n = self
            .cyl_count
            .min(MAX_CYLS)
            .min(gas_temps_k.len())
            .min(volumes_m3.len())
            .min(trapped_air_kg.len())
            .min(trapped_fuel_kg.len())
            .min(out_heat_j.len());

        let rpm = self.sensor.rpm;
        let combustion = &self.combustion;

        let step_one = |(cyl, out): (&mut CylinderValvetrainState, &mut (f64, f64))| {
            let idx = cyl.cyl_idx;
            if cyl.spark_fired_this_step {
                combustion.ignite(
                    &mut cyl.combustion,
                    cyl.curr_cycle_deg,
                    rpm,
                    trapped_air_kg[idx],
                    trapped_fuel_kg[idx],
                );
            }
            *out = combustion.step_cylinder(
                &mut cyl.combustion,
                cyl.curr_cycle_deg,
                rpm,
                gas_temps_k[idx],
                volumes_m3[idx],
                dt,
            );
        };

        self.cylinders[..n]
            .iter_mut()
            .zip(out_heat_j[..n].iter_mut())
            .for_each(step_one);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::{
        BankConfig, CamMode, EngineConfig, EngineLayout, ExhaustMaterial, ExhaustTopology,
        HeaderStyle, InductionConfig, RotaryConfig, RotaryPorting, ValvetrainConfig,
        ValvetrainType, VehicleConfig,
    };
    use std::f64::consts::PI;

    fn make_base_config(arch: ValvetrainType) -> EngineConfig {
        EngineConfig {
            name: "Test I4".into(),
            layout: EngineLayout::Piston,
            stroke_mm: 86.0,
            chamber_cc: 48.0,
            redline_rpm: 8000.0,
            idle_rpm: 900.0,
            banks: vec![BankConfig {
                id: "b0".into(),
                angle_deg: 0.0,
                bore_mm: 86.0,
                cyls: 4,
                rod_journal_offset_deg: None,
            }],
            firing_order: Some(vec![1, 3, 4, 2]),
            crank_plane: Default::default(),
            rotary: None,
            radial: None,
            valvetrain: ValvetrainConfig {
                architecture: arch,
                mode: CamMode::Standard,
                vtec_rpm: 5800.0,
                link_intake_exhaust: true,
                intake_duration_deg: 248.0,
                intake_lift_mm: 10.5,
                intake_base_radius_mm: 16.0,
                exhaust_duration_deg: 240.0,
                exhaust_lift_mm: 9.5,
                exhaust_base_radius_mm: 16.0,
                lsa_deg: 110.0,
                dual_vvt_enabled: false,
                intake_cam_advance_deg: 0.0,
                exhaust_cam_retard_deg: 0.0,
                spark_advance_base_deg: 12.0,
                spark_advance_max_deg: 34.0,
                block_temperature_c: 92.0,
                heat_transfer_coefficient: 185.0,
                ..Default::default()
            },
            induction: InductionConfig::default(),
            turbo_pos: Default::default(),
            intake_nodes: vec![],
            exhaust_topology: ExhaustTopology::SingleMerge,
            header_style: HeaderStyle::Equal,
            header_arch: Default::default(),
            exhaust_material: ExhaustMaterial::Stainless,
            exhaust_nodes: vec![],
            vehicle: VehicleConfig::default(),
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
    fn test_sohc2v_vs_sohc4v_vs_dohc4v_flow_float_and_vvt_gating() {
        let mut cfg_2v = make_base_config(ValvetrainType::Sohc2V);
        cfg_2v.valvetrain.dual_vvt_enabled = true;
        cfg_2v.valvetrain.intake_cam_advance_deg = 18.0;
        cfg_2v.valvetrain.exhaust_cam_retard_deg = 14.0;

        let mut cfg_4v = make_base_config(ValvetrainType::Sohc4V);
        cfg_4v.valvetrain.dual_vvt_enabled = true;
        cfg_4v.valvetrain.intake_cam_advance_deg = 18.0;
        cfg_4v.valvetrain.exhaust_cam_retard_deg = 14.0;

        let mut cfg_dohc = make_base_config(ValvetrainType::Dohc4V);
        cfg_dohc.valvetrain.dual_vvt_enabled = true;
        cfg_dohc.valvetrain.intake_cam_advance_deg = 18.0;
        cfg_dohc.valvetrain.exhaust_cam_retard_deg = 14.0;

        let ctrl_2v = EngineController::from_config(&cfg_2v);
        let ctrl_4v = EngineController::from_config(&cfg_4v);
        let ctrl_dohc = EngineController::from_config(&cfg_dohc);

        // 1. Flow CFM & curtain area ranking: DOHC-4V > SOHC-4V > SOHC-2V
        let cfm_2v = ctrl_2v.peak_head_cfm(true);
        let cfm_4v = ctrl_4v.peak_head_cfm(true);
        let cfm_dohc = ctrl_dohc.peak_head_cfm(true);
        assert!(cfm_dohc > cfm_4v && cfm_4v > cfm_2v, "cfm: dohc={cfm_dohc}, 4v={cfm_4v}, 2v={cfm_2v}");

        // 2. Dual VVT gating: LSA locked on SOHC-2V & SOHC-4V, unlocked on DOHC-4V
        assert_eq!(ctrl_2v.effective_vvt_offsets(), (0.0, 0.0));
        assert_eq!(ctrl_4v.effective_vvt_offsets(), (0.0, 0.0));
        assert_eq!(ctrl_dohc.effective_vvt_offsets(), (18.0, 14.0));

        // 3. Valve float ceiling: SOHC-4V triggers ~2000 RPM earlier than DOHC-4V
        let diff = ctrl_dohc.valve_float_rpm - ctrl_4v.valve_float_rpm;
        assert!((diff - 2000.0).abs() < 200.0, "float diff = {diff}");
        assert!(ctrl_4v.valve_float_rpm > ctrl_2v.valve_float_rpm);

        // Evaluate mid-closing flank at RPM between SOHC-4V float and DOHC-4V float
        let test_rpm = ctrl_4v.valve_float_rpm + 600.0;
        assert!(test_rpm < ctrl_dohc.valve_float_rpm);
        let omega = test_rpm * 2.0 * PI / 60.0;
        let sample_4v = ctrl_4v.evaluate_at_cycle_deg(610.0, test_rpm, omega);
        let sample_dohc = ctrl_dohc.evaluate_at_cycle_deg(610.0, test_rpm, omega);
        assert!(sample_4v.valve_float_active);
        assert!(!sample_dohc.valve_float_active);

        // 4. Low-RPM port velocity boost on SOHC-2V & steeper dP/dt sharpness on DOHC-4V
        assert!(ctrl_2v.low_rpm_velocity_factor(1800.0) > ctrl_dohc.low_rpm_velocity_factor(1800.0));
        assert!(ctrl_dohc.dp_dt_sharpness > ctrl_2v.dp_dt_sharpness);

        // 5. Pent-roof central spark flame speed advantage on DOHC-4V
        let comb_2v = CombustionModel::from_config(&cfg_2v, ctrl_2v.pent_roof_flame_bonus);
        let comb_dohc = CombustionModel::from_config(&cfg_dohc, ctrl_dohc.pent_roof_flame_bonus);
        let (dur_2v, spd_2v) = comb_2v.burn_duration_deg(5000.0, 13.0);
        let (dur_dohc, spd_dohc) = comb_dohc.burn_duration_deg(5000.0, 13.0);
        assert!(spd_dohc > spd_2v && dur_dohc < dur_2v);
    }

    #[test]
    fn test_vtec_crossover_and_split_pattern() {
        let mut cfg = make_base_config(ValvetrainType::Sohc4V);
        cfg.valvetrain.mode = CamMode::VtecVva;
        cfg.valvetrain.vtec_rpm = 5600.0;
        cfg.valvetrain.link_intake_exhaust = false;
        cfg.valvetrain.intake_lift_mm = 11.0;
        cfg.valvetrain.exhaust_lift_mm = 9.0;

        let mut ctrl = EngineController::from_config(&cfg);
        assert!((ctrl.exhaust_lift_mm - 9.0).abs() < 1e-6);

        // Below VTEC
        for _ in 0..50 {
            ctrl.update_vtec_state(4500.0, 0.001);
        }
        assert!(!ctrl.vtec_engaged);
        let (_, low_in_lift, _, _) = ctrl.effective_cam_specs();

        // Above VTEC
        for _ in 0..50 {
            ctrl.update_vtec_state(6800.0, 0.001);
        }
        assert!(ctrl.vtec_engaged);
        let (_, high_in_lift, _, _) = ctrl.effective_cam_specs();
        assert!(high_in_lift > low_in_lift * 1.25);
    }

    #[test]
    fn test_rotary_side_vs_peripheral_port_and_60_cyl_rayon() {
        let mut side_cfg = make_base_config(ValvetrainType::RotaryPort);
        side_cfg.layout = EngineLayout::Rotary;
        side_cfg.rotary = Some(RotaryConfig {
            porting: RotaryPorting::SidePort,
            ..Default::default()
        });
        let mut peri_cfg = side_cfg.clone();
        peri_cfg.rotary = Some(RotaryConfig {
            porting: RotaryPorting::PeripheralPort,
            ..Default::default()
        });

        let side_ctrl = EngineController::from_config(&side_cfg);
        let peri_ctrl = EngineController::from_config(&peri_cfg);
        // At 540 deg eccentric overlap TDC, PeripheralPort has wide intake+exhaust overlap while SidePort does not
        let s_overlap = side_ctrl.evaluate_at_cycle_deg(540.0, 4000.0, 418.88);
        let p_overlap = peri_ctrl.evaluate_at_cycle_deg(540.0, 4000.0, 418.88);
        assert_eq!(s_overlap.intake_eff_area_m2, 0.0);
        assert_eq!(s_overlap.exhaust_eff_area_m2, 0.0);
        assert!(p_overlap.intake_eff_area_m2 > 0.0 && p_overlap.exhaust_eff_area_m2 > 0.0);

        // 60-cylinder parallel valvetrain + Wiebe combustion test
        let mut w60 = make_base_config(ValvetrainType::Dohc4V);
        w60.banks = (0..6)
            .map(|i| BankConfig {
                id: format!("b{i}"),
                angle_deg: -75.0 + i as f64 * 30.0,
                bore_mm: 72.0,
                cyls: 10,
                rod_journal_offset_deg: None,
            })
            .collect();
        w60.firing_order = None;

        let mut vt = ValvetrainSystem::from_config(&w60);
        assert_eq!(vt.cyl_count, 60);
        let omega = 6000.0 * 2.0 * PI / 60.0;
        let dt = 1.0 / 15_000.0;
        let temps = [750.0; 60];
        let vols = [5.0e-5; 60];
        let air = [3.5e-4; 60];
        let fuel = [2.6e-5; 60];
        let mut heats = [(0.0, 0.0); 60];
        let mut angle = 0.0;
        let mut total_sparks = 0usize;
        for _ in 0..360 {
            angle += omega * dt;
            vt.step_kinematics(angle, omega, 0.85, true, dt);
            vt.step_combustion(&temps, &vols, &air, &fuel, dt, &mut heats);
            for c in &vt.cylinders[..60] {
                if c.spark_fired_this_step {
                    total_sparks += 1;
                }
            }
            for &(q_c, q_w) in &heats {
                assert!(q_c.is_finite() && q_w.is_finite());
            }
        }
        assert!(total_sparks > 0);
    }

    #[test]
    fn test_combustion_glow_dt_independence_hot_expansion_and_zero_rpm_extinguish() {
        let cfg = make_base_config(ValvetrainType::Dohc4V);
        let model = CombustionModel::from_config(&cfg, 1.16);

        let run_decay = |sim_freq_hz: f64, gas_temp_k: f64, total_s: f64| -> f32 {
            let dt = 1.0 / sim_freq_hz;
            let mut st = CombustionState::default();
            model.ignite(&mut st, 348.0, 1200.0, 4.0e-4, 2.7e-5);
            // Step through active burn at 1200 RPM (~42 deg -> ~5.8 ms), then expand
            let steps = (total_s / dt).round() as usize;
            let omega_deg_s = 1200.0 * 6.0;
            let mut deg = 348.0;
            for _ in 0..steps {
                deg = (deg + omega_deg_s * dt).rem_euclid(720.0);
                model.step_cylinder(&mut st, deg, 1200.0, gas_temp_k, 2.0e-4, dt);
            }
            st.combustion_glow
        };

        // 1. After 15 ms (well into power stroke at 1200 RPM, ~108 deg), glow stays alive
        //    and matches closely between 16 kHz and 48 kHz (rate-independent dt decay).
        let glow_16k = run_decay(16_000.0, 1500.0, 0.015);
        let glow_48k = run_decay(48_000.0, 1500.0, 0.015);
        assert!(
            glow_16k > 0.25 && glow_48k > 0.25,
            "hot expansion glow decayed too fast: 16k={glow_16k}, 48k={glow_48k}"
        );
        assert!(
            (glow_16k - glow_48k).abs() < 0.03,
            "combustion_glow must be dt-based (16k={glow_16k} vs 48k={glow_48k})"
        );

        // 2. Cold gas (< 1100 K) decays cleanly without hanging
        let glow_cold = run_decay(20_000.0, 650.0, 0.120);
        assert!(glow_cold < 0.02, "expected cold decay < 0.02, got {glow_cold}");

        // 3. Stopped engine (rpm < 2.0 && !active) extinguishes immediately to 0.0
        let mut st_stop = CombustionState {
            active: false,
            combustion_glow: 0.75,
            ..Default::default()
        };
        model.step_cylinder(&mut st_stop, 90.0, 0.5, 1400.0, 2.0e-4, 1.0 / 20_000.0);
        assert_eq!(st_stop.combustion_glow, 0.0);
    }

    #[test]
    fn test_fuel_config_randomness_dilution_and_flow_attenuation() {
        use crate::schema::FuelConfig;

        let cfg = make_base_config(ValvetrainType::Dohc4V);
        let fuel_ron92 = FuelConfig::from_preset_id("ron92");
        let mut fuel_rand = FuelConfig::from_preset_id("nitro");
        fuel_rand.burning_efficiency_randomness = 0.45;

        let m_ron = CombustionModel::from_config(&cfg, 1.16).with_fuel(&fuel_ron92);
        let m_nitro = CombustionModel::from_config(&cfg, 1.16).with_fuel(&fuel_rand);

        // Nitro ignites cleanly at AFR 1.7 whereas RON92 would misfire at AFR 1.7
        let (dur_nitro, spd_nitro) = m_nitro.burn_duration_deg(3000.0, 1.7);
        let (_, spd_ron_at_17) = m_ron.burn_duration_deg(3000.0, 1.7);
        assert!(spd_nitro > 0.0 && dur_nitro < 95.0);
        assert_eq!(spd_ron_at_17, 0.0);

        // Randomness causes cycle-to-cycle variation on `ignite()`
        let mut st = CombustionState::default();
        let mut effs = Vec::new();
        for cyc in 0..8 {
            m_nitro.ignite(&mut st, 348.0 + cyc as f64 * 0.1, 1200.0, 4.0e-4, 2.3e-4);
            effs.push(st.cycle_efficiency);
        }
        let min_e = effs.iter().copied().fold(f64::INFINITY, f64::min);
        let max_e = effs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        assert!(max_e > min_e + 0.01, "expected cycle variance, got {effs:?}");

        // Flow attenuation scales port CFM proportionally
        let ctrl_base = EngineController::from_config(&cfg);
        let ctrl_ported = EngineController::from_config(&cfg).with_flow_attenuation(1.25);
        let cfm_base = ctrl_base.peak_head_cfm(true);
        let cfm_ported = ctrl_ported.peak_head_cfm(true);
        assert!((cfm_ported / cfm_base - 1.25).abs() < 1e-6);
    }
}
