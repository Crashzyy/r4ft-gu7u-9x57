use std::fs;
use std::path::PathBuf;

use sim_core::{
    CamProfileEntry, ControlCommand, EngineConfig, ExhaustTopology, HeadFlowCurve,
    SimulationEngine, TelemetrySnapshot,
};

fn assets_dir() -> PathBuf {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    manifest.join("..").join("..").join("assets")
}

fn load_preset(filename: &str) -> EngineConfig {
    let path = assets_dir().join("engines").join(filename);
    let raw = fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("failed reading preset {}: {e}", path.display()));
    let cfg: EngineConfig = serde_json::from_str(&raw)
        .unwrap_or_else(|e| panic!("failed parsing preset {}: {e}", path.display()));
    cfg.validate()
        .unwrap_or_else(|e| panic!("preset {} failed validation: {e}", path.display()));
    cfg
}

fn step_duration(engine: &mut SimulationEngine, seconds: f64, dt: f64) -> TelemetrySnapshot {
    let steps = (seconds / dt).round() as usize;
    for _ in 0..steps {
        let sample = engine.step_substep(dt);
        assert!(sample.exhaust_sample.is_finite());
        assert!(sample.intake_sample.is_finite());
        assert!(sample.mechanical_sample.is_finite());
        assert!(sample.mixed_sample.is_finite());
    }
    let mut snap = TelemetrySnapshot::default();
    engine.build_snapshot(&mut snap);
    assert!(snap.rpm.is_finite());
    assert!(snap.torque_nm.is_finite());
    assert!(snap.power_hp.is_finite());
    assert_eq!(snap.warning_nan_clamped, 0);
    snap
}

#[test]
fn all_8_presets_and_parts_load_and_rotary_displacement_is_1308cc() {
    let parts_dir = assets_dir().join("parts");
    let cams_raw = fs::read_to_string(parts_dir.join("cam_profiles.json")).unwrap();
    let cams: Vec<CamProfileEntry> = serde_json::from_str(&cams_raw).unwrap();
    assert!(cams.len() >= 4);

    let flows_raw = fs::read_to_string(parts_dir.join("head_flow_tables.json")).unwrap();
    let flows: Vec<HeadFlowCurve> = serde_json::from_str(&flows_raw).unwrap();
    assert!(flows.len() >= 3);

    let presets = [
        "moto_155_sohc_vva.json",
        "moto_250_single_dohc.json",
        "moto_1000_i4_superbike.json",
        "car_v8_xpipe.json",
        "car_boxer_ej25_turbo.json",
        "car_v8_twinturbo_dct.json",
        "car_rotary_2rotor.json",
        "car_60cyl_stress.json",
    ];
    for name in presets {
        let cfg = load_preset(name);
        let derived = cfg.auto_physics();
        assert!(derived.disp_cc.is_finite() && derived.disp_cc > 50.0);
        if name == "car_rotary_2rotor.json" {
            assert!(
                (1250.0..=1380.0).contains(&derived.disp_cc),
                "13B 2-rotor displacement expected ~1309 cc, got {}",
                derived.disp_cc
            );
        }
        if name == "car_60cyl_stress.json" {
            assert_eq!(derived.total_cyls, 60);
        }
        if name == "car_boxer_ej25_turbo.json" {
            let eng = SimulationEngine::new(cfg);
            let expected_tdcs = [90.0, 270.0, 450.0, 630.0];
            for (c, exp_deg) in expected_tdcs.into_iter().enumerate() {
                let cyc0 = eng.physics.cylinder_cycle_angle_rad(c).to_degrees();
                let firing_tdc = (720.0 - cyc0).rem_euclid(720.0);
                assert!(
                    (firing_tdc - exp_deg).abs() < 1e-6,
                    "Boxer EJ25 cyl {c} expected firing TDC {exp_deg} deg, got {firing_tdc}"
                );
            }
        }
    }
}

#[test]
fn starter_ignition_idle_and_rev_work_on_core_presets() {
    let presets = [
        "moto_155_sohc_vva.json",
        "moto_250_single_dohc.json",
        "moto_1000_i4_superbike.json",
        "car_v8_xpipe.json",
        "car_boxer_ej25_turbo.json",
        "car_v8_twinturbo_dct.json",
        "car_rotary_2rotor.json",
    ];
    let dt = 1.0 / 15_000.0;

    for name in presets {
        let cfg = load_preset(name);
        let mut eng = SimulationEngine::new(cfg.clone());
        eng.apply_command(ControlCommand::SetIgnition(true));
        eng.apply_command(ControlCommand::SetStarter(true));
        let snap_crank = step_duration(&mut eng, 0.60, dt);
        assert!(
            snap_crank.rpm > 120.0,
            "{name}: failed to crank on starter (rpm={})",
            snap_crank.rpm
        );

        eng.apply_command(ControlCommand::SetStarter(false));
        let snap_idle = step_duration(&mut eng, 0.70, dt);
        assert!(
            snap_idle.rpm > 350.0,
            "{name}: failed to catch/sustain idle after starter release (rpm={})",
            snap_idle.rpm
        );

        // Open throttle & engage virtual dyno load briefly to confirm positive power/torque
        eng.apply_command(ControlCommand::SetDyno(true));
        eng.apply_command(ControlCommand::SetDynoHold(false));
        eng.apply_command(ControlCommand::SetThrottle(85.0));
        let snap_rev = step_duration(&mut eng, 0.55, dt);
        assert!(
            snap_rev.rpm > snap_idle.rpm * 1.15 || snap_rev.power_hp > 1.0,
            "{name}: throttle failed to accelerate/produce power (idle={}, rev={}, hp={})",
            snap_idle.rpm,
            snap_rev.rpm,
            snap_rev.power_hp
        );
    }
}

#[test]
fn turbo_physical_coupling_requires_exhaust_flow_through_turbine() {
    let dt = 1.0 / 15_000.0;

    // 1. With SingleMerge exhaust, turbo spools and builds positive boost
    let cfg_turbo = load_preset("car_boxer_ej25_turbo.json");
    let mut eng = SimulationEngine::new(cfg_turbo);
    eng.apply_command(ControlCommand::SetIgnition(true));
    eng.apply_command(ControlCommand::SetStarter(true));
    step_duration(&mut eng, 0.45, dt);
    eng.apply_command(ControlCommand::SetStarter(false));
    eng.apply_command(ControlCommand::SetThrottle(100.0));
    let snap_spool = step_duration(&mut eng, 1.25, dt);
    assert!(snap_spool.turbo_can_spool);
    assert!(
        snap_spool.boost_psi > 1.5,
        "expected positive turbo boost under WOT, got {} PSI at {} RPM",
        snap_spool.boost_psi,
        snap_spool.rpm
    );

    // 2. With ExhaustTopology::None or Zoomies, exhaust bypasses turbine -> 0.0 PSI boost
    for open_topo in [ExhaustTopology::None, ExhaustTopology::Zoomies] {
        let mut cfg_open = load_preset("car_boxer_ej25_turbo.json");
        cfg_open.exhaust_topology = open_topo;
        let mut eng_open = SimulationEngine::new(cfg_open);
        eng_open.apply_command(ControlCommand::SetIgnition(true));
        eng_open.apply_command(ControlCommand::SetStarter(true));
        step_duration(&mut eng_open, 0.45, dt);
        eng_open.apply_command(ControlCommand::SetStarter(false));
        eng_open.apply_command(ControlCommand::SetThrottle(100.0));
        let snap_open = step_duration(&mut eng_open, 0.85, dt);
        assert!(!snap_open.turbo_can_spool);
        assert_eq!(
            snap_open.boost_psi, 0.0,
            "turbo must remain 0 PSI under open topology {open_topo:?}"
        );
    }
}

#[test]
fn sohc_vva_crossover_dohc_ceiling_and_hot_reload_continuity() {
    let cfg_sohc = load_preset("moto_155_sohc_vva.json");
    let cfg_dohc = load_preset("moto_250_single_dohc.json");
    assert!(cfg_dohc.redline_rpm > cfg_sohc.redline_rpm);
    assert!(cfg_dohc.auto_physics().valve_float_rpm > cfg_sohc.auto_physics().valve_float_rpm);

    let mut eng = SimulationEngine::new(cfg_sohc);
    let dt = 1.0 / 15_000.0;
    eng.physics.project_kinematics_from_crank(0.0, 5000.0 * 2.0 * std::f64::consts::PI / 60.0);
    let snap_low = step_duration(&mut eng, 0.08, dt);
    assert!(!snap_low.vtec_engaged);

    eng.apply_command(ControlCommand::SetIgnition(true));
    eng.apply_command(ControlCommand::SetThrottle(100.0));
    let w_high = 8200.0 * 2.0 * std::f64::consts::PI / 60.0;
    eng.physics.project_kinematics_from_crank(0.0, w_high);
    eng.drivetrain.input_shaft_omega_rad_s = w_high;
    let snap_high = step_duration(&mut eng, 0.12, dt);
    assert!(
        snap_high.vtec_engaged,
        "VTEC expected engaged at high RPM: rpm={}, map_inhg={}, torque={}, hp={}",
        snap_high.rpm,
        snap_high.manifold_pressure_inhg,
        snap_high.torque_nm,
        snap_high.power_hp
    );

    // Hot-reload continuity test on V8
    let v8 = load_preset("car_v8_xpipe.json");
    let mut v8_eng = SimulationEngine::new(v8.clone());
    let w_v8 = 3400.0 * 2.0 * std::f64::consts::PI / 60.0;
    v8_eng.physics.project_kinematics_from_crank(1.1, w_v8);
    v8_eng.drivetrain.input_shaft_omega_rad_s = w_v8;
    v8_eng.apply_command(ControlCommand::SetIgnition(true));
    let before = step_duration(&mut v8_eng, 0.05, dt);
    assert!(before.rpm > 2500.0);

    let mut edited = v8;
    edited.stroke_mm += 4.0;
    edited.exhaust_topology = ExhaustTopology::TrueDual;
    v8_eng.apply_command(ControlCommand::HotReloadConfig(Box::new(edited)));
    let after = step_duration(&mut v8_eng, 0.05, dt);
    assert!(
        after.rpm > 1800.0,
        "RPM must remain continuous across hot-reload, got {}",
        after.rpm
    );
}

#[test]
fn sixty_cylinder_stress_preset_runs_with_zero_nan() {
    let cfg = load_preset("car_60cyl_stress.json");
    let mut eng = SimulationEngine::new(cfg);
    let dt = 1.0 / 12_000.0;
    eng.apply_command(ControlCommand::SetIgnition(true));
    eng.apply_command(ControlCommand::SetStarter(true));
    let crank = step_duration(&mut eng, 0.35, dt);
    assert_eq!(crank.cyl_count, 60);
    assert!(crank.rpm > 100.0);

    eng.apply_command(ControlCommand::SetStarter(false));
    eng.apply_command(ControlCommand::SetThrottle(45.0));
    let run = step_duration(&mut eng, 0.40, dt);
    assert!(run.rpm > 350.0, "60-cyl failed to run smoothly: {}", run.rpm);
    for c in &run.cyls[..60] {
        assert!(c.chamber_pressure_bar.is_finite() && c.chamber_pressure_bar > 0.0);
        assert!(c.crank_pin_x.is_finite() && c.crank_pin_y.is_finite());
        assert!(c.wrist_y.is_finite());
    }
}

#[test]
fn idle_stability_all_8_presets_tps_zero() {
    use sim_core::VehicleType;
    let presets = [
        "moto_155_sohc_vva.json",
        "moto_250_single_dohc.json",
        "moto_1000_i4_superbike.json",
        "car_v8_xpipe.json",
        "car_boxer_ej25_turbo.json",
        "car_v8_twinturbo_dct.json",
        "car_rotary_2rotor.json",
        "car_60cyl_stress.json",
    ];
    let mut failures = Vec::new();
    for name in presets {
        let cfg = load_preset(name);
        let mut eng = SimulationEngine::new(cfg.clone());
        let dt = eng.timestep.dt();
        eng.apply_command(ControlCommand::SetIgnition(true));
        eng.apply_command(ControlCommand::SetStarter(true));
        let crank = step_duration(&mut eng, 0.70, dt);

        eng.apply_command(ControlCommand::SetStarter(false));
        eng.apply_command(ControlCommand::SetThrottle(0.0));
        let idle = step_duration(&mut eng, 5.0, dt);
        println!(
            "[IDLE] {name}: crank_rpm={:.1} target={:.0} rpm={:.1} mph={:.2} map={:.2} scfm={:.2} iac={:.4} dfco={}",
            crank.rpm,
            cfg.idle_rpm,
            idle.rpm,
            idle.vehicle_speed_mph,
            idle.manifold_pressure_inhg,
            idle.air_scfm,
            eng.iac_trim,
            eng.decel_fuel_cut
        );
        let ok = match cfg.vehicle.vehicle_type {
            VehicleType::Mobil => (600.0..=1500.0).contains(&idle.rpm),
            VehicleType::Motor => (1000.0..=2500.0).contains(&idle.rpm),
        };
        if crank.rpm <= 120.0 || !ok || idle.vehicle_speed_mph.abs() >= 0.05 {
            failures.push(format!("{name}: crank={:.1} idle={:.1} mph={:.2}", crank.rpm, idle.rpm, idle.vehicle_speed_mph));
        }
    }
    assert!(failures.is_empty(), "Idle failures: {failures:?}");
}

#[test]
fn rev_limiter_all_8_presets_wot_neutral() {
    let presets = [
        "moto_155_sohc_vva.json",
        "moto_250_single_dohc.json",
        "moto_1000_i4_superbike.json",
        "car_v8_xpipe.json",
        "car_boxer_ej25_turbo.json",
        "car_v8_twinturbo_dct.json",
        "car_rotary_2rotor.json",
        "car_60cyl_stress.json",
    ];
    let mut failures = Vec::new();
    for name in presets {
        let cfg = load_preset(name);
        let mut eng = SimulationEngine::new(cfg.clone());
        let dt = eng.timestep.dt();
        eng.apply_command(ControlCommand::SetIgnition(true));
        eng.apply_command(ControlCommand::SetStarter(true));
        let crank = step_duration(&mut eng, 0.70, dt);
        eng.apply_command(ControlCommand::SetStarter(false));
        eng.apply_command(ControlCommand::SetThrottle(100.0));

        let steps = (2.5 / dt).round() as usize;
        let mut peak_rpm = 0.0_f64;
        for _ in 0..steps {
            let s = eng.step_substep(dt);
            assert!(s.mixed_sample.is_finite());
            peak_rpm = peak_rpm.max(eng.physics.rpm());
        }
        let mut snap = TelemetrySnapshot::default();
        eng.build_snapshot(&mut snap);
        println!(
            "[WOT] {name}: crank_rpm={:.1} redline={:.0} peak_rpm={:.1} final_rpm={:.1}",
            crank.rpm, cfg.redline_rpm, peak_rpm, snap.rpm
        );
        if peak_rpm < cfg.redline_rpm * 0.85 || peak_rpm > cfg.redline_rpm + 250.0 || snap.rpm > cfg.redline_rpm + 250.0 {
            failures.push(format!("{name}: crank={:.1} peak={:.1} final={:.1} redline={:.0}", crank.rpm, peak_rpm, snap.rpm, cfg.redline_rpm));
        }
    }
    assert!(failures.is_empty(), "WOT failures: {failures:?}");
}

#[test]
fn diag_three_presets() {
    for name in [
        "moto_155_sohc_vva.json",
        "car_boxer_ej25_turbo.json",
        "car_60cyl_stress.json",
    ] {
        let cfg = load_preset(name);
        let mut eng = SimulationEngine::new(cfg.clone());
        let dt = eng.timestep.dt();
        eng.apply_command(ControlCommand::SetIgnition(true));
        eng.apply_command(ControlCommand::SetStarter(true));
        for step_ms in 0..20 {
            if step_ms == 7 {
                eng.apply_command(ControlCommand::SetStarter(false));
            }
            let snap = step_duration(&mut eng, 0.10, dt);
            println!(
                "{name} t={:.1}s rpm={:.1} iac={:.4} dfco={} map={:.2} p0={:.2} scfm={:.2}",
                (step_ms + 1) as f64 * 0.1,
                snap.rpm,
                eng.iac_trim,
                eng.decel_fuel_cut,
                snap.manifold_pressure_inhg,
                snap.cyls[0].chamber_pressure_bar,
                snap.air_scfm
            );
        }
    }
}

#[test]
fn heavy_gear_clutch_engaged_tps_zero_stalls_engine() {
    let presets = [
        "moto_155_sohc_vva.json",
        "moto_250_single_dohc.json",
        "moto_1000_i4_superbike.json",
        "car_v8_xpipe.json",
        "car_boxer_ej25_turbo.json",
        "car_v8_twinturbo_dct.json",
        "car_rotary_2rotor.json",
        "car_60cyl_stress.json",
    ];
    let mut failures = Vec::new();
    for name in presets {
        let cfg = load_preset(name);
        let mut eng = SimulationEngine::new(cfg.clone());
        let dt = eng.timestep.dt();
        eng.apply_command(ControlCommand::SetIgnition(true));
        eng.apply_command(ControlCommand::SetStarter(true));
        step_duration(&mut eng, 0.70, dt);
        eng.apply_command(ControlCommand::SetStarter(false));
        eng.apply_command(ControlCommand::SetThrottle(0.0));
        let pre = step_duration(&mut eng, 1.50, dt);

        // Engage heavy 4th gear with clutch released (100%) and TPS = 0%.
        eng.apply_command(ControlCommand::SetClutch(100.0));
        eng.apply_command(ControlCommand::SetGear(4));
        let stalled = step_duration(&mut eng, 2.50, dt);
        println!(
            "[STALL] {name}: pre_rpm={:.1} post_rpm={:.1} mph={:.2}",
            pre.rpm, stalled.rpm, stalled.vehicle_speed_mph
        );
        if pre.rpm <= 450.0 || stalled.rpm >= 150.0 {
            failures.push(format!("{name}: pre={:.1} post={:.1}", pre.rpm, stalled.rpm));
        }
    }
    assert!(failures.is_empty(), "Stall failures: {failures:?}");
}

#[test]
fn zero_rpm_telemetry_clean_and_brake_and_sim_freq_clamp_bounds() {
    let cfg = load_preset("car_v8_xpipe.json");
    let mut eng = SimulationEngine::new(cfg);

    // 1. Wide FixedTimestep sim_freq clamp [400.0, 400_000.0] Hz and coarse 400 Hz stability.
    eng.apply_command(ControlCommand::SetSimFrequency(100.0));
    assert!((eng.timestep.sim_freq_hz - 400.0).abs() < 1e-6);
    eng.apply_command(ControlCommand::SetSimFrequency(900_000.0));
    assert!((eng.timestep.sim_freq_hz - 400_000.0).abs() < 1e-6);
    eng.apply_command(ControlCommand::SetSimFrequency(400.0));
    let coarse_dt = eng.timestep.dt();
    let rest = step_duration(&mut eng, 0.25, coarse_dt);

    // 2. At rest (rpm < 1.0 && !starter_on): exact +0.0 telemetry (no signed zeros, no speed spike).
    assert_eq!(rest.rpm.to_bits(), 0.0_f64.to_bits());
    assert_eq!(rest.vehicle_speed_mph.to_bits(), 0.0_f64.to_bits());
    assert_eq!(rest.vehicle_speed_kmh.to_bits(), 0.0_f64.to_bits());
    assert_eq!(rest.torque_nm.to_bits(), 0.0_f64.to_bits());
    assert_eq!(rest.power_hp.to_bits(), 0.0_f64.to_bits());
    assert_eq!(rest.air_scfm.to_bits(), 0.0_f32.to_bits());
    assert_eq!(rest.manifold_pressure_inhg.to_bits(), 0.0_f32.to_bits());
    assert_eq!(rest.boost_psi.to_bits(), 0.0_f32.to_bits());
    assert_eq!(rest.output_shaft_rpm.to_bits(), 0.0_f32.to_bits());

    // 3. Crank, rev, launch in 1st gear, then clutch=0 + SetBrake(1.0) -> stops cleanly to 0.0 MPH.
    // Reuse `eng` after 400 Hz coarse stepping to prove 400 Hz leaves state 100% healthy.
    eng.apply_command(ControlCommand::SetSimFrequency(24_000.0));
    let dt = eng.timestep.dt();
    eng.apply_command(ControlCommand::SetIgnition(true));
    eng.apply_command(ControlCommand::SetStarter(true));
    let s1 = step_duration(&mut eng, 0.65, dt);
    eng.apply_command(ControlCommand::SetStarter(false));
    eng.apply_command(ControlCommand::SetThrottle(70.0));
    let s2 = step_duration(&mut eng, 0.35, dt);
    assert!(s1.rpm > 200.0 && s2.rpm > 1500.0, "after_crank={} after_rev={}", s1.rpm, s2.rpm);
    eng.apply_command(ControlCommand::SetGear(1));
    let moving = step_duration(&mut eng, 1.20, dt);
    assert!(
        moving.vehicle_speed_mph > 5.0,
        "expected positive launch speed in 1st gear, got {} (rpm={}, gear={}, clutch={}, wheel_omega={})",
        moving.vehicle_speed_mph,
        moving.rpm,
        moving.gear_index,
        moving.clutch_pct,
        eng.drivetrain.wheel_omega_rad_s
    );

    eng.apply_command(ControlCommand::SetThrottle(0.0));
    eng.apply_command(ControlCommand::SetClutch(0.0));
    eng.apply_command(ControlCommand::SetBrake(1.0));
    let braked = step_duration(&mut eng, 2.00, dt);
    assert_eq!(
        braked.vehicle_speed_mph.to_bits(),
        0.0_f64.to_bits(),
        "expected handbrake SetBrake(1.0) to stop vehicle cleanly to +0.0 MPH, got {}",
        braked.vehicle_speed_mph
    );

    // 4. Also verify running engine directly at 400 Hz remains finite with zero NaN clamps.
    eng.apply_command(ControlCommand::SetSimFrequency(400.0));
    eng.apply_command(ControlCommand::SetBrake(0.0));
    eng.apply_command(ControlCommand::SetGear(0));
    let dt_400 = eng.timestep.dt();
    step_duration(&mut eng, 0.35, dt_400); // Finish manual 1 -> N shift while clutch depressed
    eng.apply_command(ControlCommand::SetClutch(100.0));
    eng.apply_command(ControlCommand::SetThrottle(40.0));
    let run_400hz = step_duration(&mut eng, 0.25, dt_400);
    assert!(
        run_400hz.rpm > 500.0 && run_400hz.warning_nan_clamped == 0,
        "expected stable 400 Hz run, got rpm={} nan={}",
        run_400hz.rpm,
        run_400hz.warning_nan_clamped
    );
}

#[test]
fn honda_k20a_type_r_official_bundle_idle_vtec_and_dyno() {
    let bundle_dir = assets_dir().join("engines").join("honda-k20a-type-r");
    let cfg = EngineConfig::load_from_bundle_dir(&bundle_dir)
        .expect("honda-k20a-type-r modular bundle should load cleanly");
    cfg.validate().expect("k20a config valid");

    let derived = cfg.auto_physics();
    assert_eq!(derived.total_cyls, 4);
    assert!((derived.disp_cc - 1998.23).abs() < 0.5, "disp={}", derived.disp_cc);
    assert!((derived.compression_ratio - 11.5).abs() < 0.02, "cr={}", derived.compression_ratio);
    assert!((derived.rod_length_m - 0.139).abs() < 1e-4, "rod={}", derived.rod_length_m);
    assert_eq!(cfg.flywheel_mass_kg, Some(4.75));
    assert!((cfg.valvetrain.vtec_rpm - 5800.0).abs() < 1e-6);
    assert!((cfg.redline_rpm - 8600.0).abs() < 1e-6);
    assert!((cfg.idle_rpm - 800.0).abs() < 1e-6);
    assert_eq!(cfg.firing_order.as_deref(), Some(&[0, 2, 3, 1][..]));
    assert!((cfg.vehicle.diff_ratio - 4.764).abs() < 1e-4);
    assert_eq!(cfg.vehicle.gears, vec![3.266, 2.13, 1.517, 1.212, 0.972, 0.78]);

    let mut eng = SimulationEngine::new(cfg.clone());
    let dt = eng.timestep.dt();
    eng.apply_command(ControlCommand::SetIgnition(true));
    eng.apply_command(ControlCommand::SetStarter(true));
    let crank = step_duration(&mut eng, 0.70, dt);
    assert!(crank.rpm > 200.0, "k20a failed crank: {}", crank.rpm);
    eng.apply_command(ControlCommand::SetStarter(false));
    eng.apply_command(ControlCommand::SetThrottle(0.0));
    let idle = step_duration(&mut eng, 3.0, dt);
    assert!(
        (600.0..=1250.0).contains(&idle.rpm),
        "k20a idle out of band: {}",
        idle.rpm
    );

    // Virtual Dyno verification across low-cam and high-cam i-VTEC @ 7000 & 8000 RPM
    let mut dyno_eng = SimulationEngine::new(cfg.clone());
    dyno_eng.apply_command(ControlCommand::SetIgnition(true));
    dyno_eng.apply_command(ControlCommand::SetStarter(true));
    dyno_eng.apply_command(ControlCommand::SetThrottle(35.0));
    step_duration(&mut dyno_eng, 0.70, dt);
    dyno_eng.apply_command(ControlCommand::SetStarter(false));
    step_duration(&mut dyno_eng, 0.30, dt);
    dyno_eng.apply_command(ControlCommand::SetDyno(true));
    dyno_eng.apply_command(ControlCommand::SetDynoHold(true));
    dyno_eng.apply_command(ControlCommand::SetThrottle(100.0));

    dyno_eng.apply_command(ControlCommand::SetDynoHoldRpm(4500.0));
    let s4500 = step_duration(&mut dyno_eng, 1.3, dt);
    assert!(!s4500.vtec_engaged, "VTEC should remain off at 4500 RPM");

    dyno_eng.apply_command(ControlCommand::SetDynoHoldRpm(7000.0));
    let s7000 = step_duration(&mut dyno_eng, 1.3, dt);
    assert!(s7000.vtec_engaged, "VTEC must engage by 7000 RPM");
    assert!(
        (185.0..=230.0).contains(&s7000.torque_nm),
        "expected ~206 Nm @ 7000 RPM, got {:.1}",
        s7000.torque_nm
    );

    dyno_eng.apply_command(ControlCommand::SetDynoHoldRpm(8000.0));
    let s8000 = step_duration(&mut dyno_eng, 1.3, dt);
    assert!(
        (200.0..=245.0).contains(&s8000.power_hp),
        "expected ~217 HP / 220 PS @ 8000 RPM, got {:.1}",
        s8000.power_hp
    );

    // WOT Neutral rev limiter check (~8600 RPM cut)
    let mut rev_eng = SimulationEngine::new(cfg);
    rev_eng.apply_command(ControlCommand::SetIgnition(true));
    rev_eng.apply_command(ControlCommand::SetStarter(true));
    step_duration(&mut rev_eng, 0.70, dt);
    rev_eng.apply_command(ControlCommand::SetStarter(false));
    rev_eng.apply_command(ControlCommand::SetThrottle(100.0));
    let mut peak = 0.0_f64;
    for _ in 0..140 {
        let s = step_duration(&mut rev_eng, 1.0 / 60.0, dt);
        peak = peak.max(s.rpm);
    }
    assert!(
        (8400.0..=8900.0).contains(&peak),
        "k20a rev limiter peak out of band: {peak:.1}"
    );
}

#[test]
fn pro_mod_v8_nitro_drag_bundle_reaches_600_kmh() {
    let bundle_dir = assets_dir().join("engines").join("pro-mod-v8-nitro-600");
    let cfg = EngineConfig::load_from_bundle_dir(&bundle_dir)
        .expect("pro-mod-v8-nitro-600 modular bundle should load cleanly");
    cfg.validate().expect("pro-mod-v8-nitro-600 config valid");

    let derived = cfg.auto_physics();
    assert_eq!(derived.total_cyls, 8);
    assert!(
        (derived.disp_cc - 12_954.67).abs() < 2.0,
        "disp={}",
        derived.disp_cc
    );
    assert!(
        derived.max_clutch_torque_nm > 20_000.0,
        "clutch_cap={}",
        derived.max_clutch_torque_nm
    );

    // 1. Clean idle without stalling
    let mut idle_eng = SimulationEngine::new(cfg.clone());
    let dt = idle_eng.timestep.dt();
    idle_eng.apply_command(ControlCommand::SetIgnition(true));
    idle_eng.apply_command(ControlCommand::SetStarter(true));
    let crank = step_duration(&mut idle_eng, 0.70, dt);
    assert!(crank.rpm > 200.0, "drag v8 failed crank: {}", crank.rpm);
    idle_eng.apply_command(ControlCommand::SetStarter(false));
    idle_eng.apply_command(ControlCommand::SetThrottle(0.0));
    let idle = step_duration(&mut idle_eng, 3.0, dt);
    assert!(
        (900.0..=1850.0).contains(&idle.rpm),
        "drag v8 idle out of band: {}",
        idle.rpm
    );

    // 2. Dyno hold @ 9000 RPM confirms > 6000 HP and full twin-turbo boost
    let mut dyno_eng = SimulationEngine::new(cfg.clone());
    dyno_eng.apply_command(ControlCommand::SetIgnition(true));
    dyno_eng.apply_command(ControlCommand::SetStarter(true));
    dyno_eng.apply_command(ControlCommand::SetThrottle(35.0));
    step_duration(&mut dyno_eng, 0.70, dt);
    dyno_eng.apply_command(ControlCommand::SetStarter(false));
    step_duration(&mut dyno_eng, 0.30, dt);
    dyno_eng.apply_command(ControlCommand::SetDyno(true));
    dyno_eng.apply_command(ControlCommand::SetDynoHold(true));
    dyno_eng.apply_command(ControlCommand::SetThrottle(100.0));
    dyno_eng.apply_command(ControlCommand::SetDynoHoldRpm(9000.0));
    let dyno9k = step_duration(&mut dyno_eng, 1.5, dt);
    assert!(
        dyno9k.power_hp > 6_000.0,
        "expected > 6000 HP @ 9000 RPM, got {:.1}",
        dyno9k.power_hp
    );
    assert!(
        dyno9k.boost_psi > 30.0,
        "expected > 30 psi boost @ 9000 RPM WOT, got {:.1}",
        dyno9k.boost_psi
    );

    // 3. Full 0 -> 600+ km/h drag acceleration through sequential gears 1..=6
    let mut drag_eng = SimulationEngine::new(cfg);
    drag_eng.apply_command(ControlCommand::SetIgnition(true));
    drag_eng.apply_command(ControlCommand::SetStarter(true));
    drag_eng.apply_command(ControlCommand::SetThrottle(25.0));
    step_duration(&mut drag_eng, 0.70, dt);
    drag_eng.apply_command(ControlCommand::SetStarter(false));
    step_duration(&mut drag_eng, 0.30, dt);
    drag_eng.apply_command(ControlCommand::SetGear(1));
    drag_eng.apply_command(ControlCommand::SetThrottle(100.0));

    let mut peak_kmh = 0.0_f64;
    let mut next_shift_step = 0_usize;
    for step_idx in 0..120 {
        let snap = step_duration(&mut drag_eng, 0.05, dt);
        peak_kmh = peak_kmh.max(snap.vehicle_speed_kmh);
        if snap.rpm >= 8800.0
            && (1..6).contains(&snap.gear_index)
            && step_idx >= next_shift_step
        {
            drag_eng.apply_command(ControlCommand::ShiftUp);
            next_shift_step = step_idx + 4;
        }
    }
    assert!(
        peak_kmh >= 600.0,
        "pro-mod-v8-nitro-600 failed to reach 600 km/h (peak={peak_kmh:.2} km/h)"
    );
}
