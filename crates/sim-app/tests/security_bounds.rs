use std::fs;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use egui::Color32;
use sim_app::app::sanitize_preset_filename;
use sim_app::assets::{
    list_engine_presets, load_engine_config, resolve_assets_dir, resolve_safe_preset_path,
    save_engine_config, save_preset_in_engines_dir,
};
use sim_app::theme::{UiTheme, parse_hex_color};
use sim_core::{
    ControlCommand, EngineConfig, EngineLayout, MAX_CYLS, PipeNode3D, PipeNodeType, RotaryConfig,
    SimulationEngine, TelemetrySnapshot,
};

fn unique_temp_dir(label: &str) -> PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    std::env::temp_dir().join(format!(
        "engine_sim_sec_{label}_{}_{nanos}",
        std::process::id()
    ))
}

fn load_valid_sample_config() -> (String, EngineConfig) {
    let assets = resolve_assets_dir();
    let path = assets.join("engines").join("car_v8_xpipe.json");
    let raw = fs::read_to_string(&path).expect("sample preset readable");
    let cfg = EngineConfig::from_json_str(&raw).expect("sample preset valid");
    (raw, cfg)
}

fn assert_snapshot_strictly_finite(snap: &TelemetrySnapshot) {
    assert!(snap.disp_cc.is_finite());
    assert!(snap.disp_ci.is_finite());
    assert!(snap.rpm.is_finite());
    assert!(snap.redline_rpm.is_finite());
    assert!(snap.max_gauge_rpm.is_finite());
    assert!(snap.crank_angle_rad.is_finite());
    assert!(snap.rotary_rotor_angle_rad.is_finite());
    assert!(snap.vehicle_speed_mph.is_finite());
    assert!(snap.vehicle_speed_kmh.is_finite());
    assert!(snap.torque_nm.is_finite());
    assert!(snap.torque_lbft.is_finite());
    assert!(snap.power_hp.is_finite());
    assert!(snap.power_kw.is_finite());
    assert!(snap.clutch_pct.is_finite());
    assert!(snap.throttle_pct.is_finite());
    assert!(snap.dyno_hold_rpm.is_finite());
    assert!(snap.manifold_pressure_inhg.is_finite());
    assert!(snap.boost_psi.is_finite());
    assert!(snap.turbo_rpm.is_finite());
    assert!(snap.max_turbo_rpm.is_finite());
    assert!(snap.sc_boost_psi.is_finite());
    assert!(snap.air_scfm.is_finite());
    assert!(snap.volumetric_eff_pct.is_finite());
    assert!(snap.in_afr.is_finite());
    assert!(snap.ex_o2_pct.is_finite());
    assert!(snap.fuel_liters.is_finite());
    assert!(snap.fuel_mpg.is_finite());
    assert!(snap.fuel_l_per_100km.is_finite());
    assert!(snap.sim_freq_hz.is_finite());
    assert!(snap.rt_dt_ratio.is_finite());
    assert!(snap.time_warp.is_finite());
    assert!(snap.output_shaft_rpm.is_finite());
    assert!(snap.engine_load_norm.is_finite());

    for cyl in &snap.cyls[..snap.cyl_count.min(MAX_CYLS)] {
        assert!(cyl.bank_angle_rad.is_finite());
        assert!(cyl.crank_pin_x.is_finite());
        assert!(cyl.crank_pin_y.is_finite());
        assert!(cyl.wrist_y.is_finite());
        assert!(cyl.intake_lift_mm.is_finite());
        assert!(cyl.exhaust_lift_mm.is_finite());
        assert!(cyl.cam_angle_rad.is_finite());
        assert!(cyl.intake_cam_angle_rad.is_finite());
        assert!(cyl.exhaust_cam_angle_rad.is_finite());
        assert!(cyl.chamber_pressure_bar.is_finite());
        assert!(cyl.chamber_temp_k.is_finite());
        assert!(cyl.combustion_glow.is_finite());
        assert!(cyl.afr.is_finite());
        assert!(cyl.exhaust_pulse_pa.is_finite());
    }

    for &v in &snap.main_waveform {
        assert!(v.is_finite());
    }
    for ch in &snap.sub_waveforms {
        for &v in ch {
            assert!(v.is_finite());
        }
    }
}

#[test]
fn rejects_path_traversal_hidden_dotfiles_null_bytes_and_symlinks() {
    let (_, cfg) = load_valid_sample_config();
    let temp_root = unique_temp_dir("path_safety");
    let assets_dir = temp_root.join("assets");
    let engines_dir = assets_dir.join("engines");
    fs::create_dir_all(&engines_dir).expect("create temp engines dir");

    let adversarial_inputs = [
        "../evil.json",
        "/etc/passwd",
        r"a\b.json",
        "\0",
        "evil\0.json",
        "",
        ".hidden.json",
        ".json",
        "..",
        ".",
    ];

    for raw in adversarial_inputs {
        // 1. Strict preset resolver & saver in assets.rs must reject all traversal/escape paths.
        assert!(
            resolve_safe_preset_path(&assets_dir, raw).is_err(),
            "resolve_safe_preset_path must reject {raw:?}"
        );
        assert!(
            save_preset_in_engines_dir(&assets_dir, raw, &cfg).is_err(),
            "save_preset_in_engines_dir must reject {raw:?}"
        );

        // 2. Direct save_engine_config must also reject traversal, backslashes, NUL, empty, dotfiles, non-.json.
        assert!(
            save_engine_config(Path::new(raw), &cfg).is_err(),
            "save_engine_config must reject {raw:?}"
        );
        assert!(
            save_engine_config(&engines_dir.join(raw), &cfg).is_err(),
            "save_engine_config inside engines_dir must reject {raw:?}"
        );

        // 3. UI sanitizer must always output a safe non-hidden single .json leaf name.
        let sanitized = sanitize_preset_filename(raw);
        assert!(sanitized.ends_with(".json"), "got {sanitized:?}");
        assert!(!sanitized.starts_with('.'), "got {sanitized:?}");
        assert!(!sanitized.contains('/'), "got {sanitized:?}");
        assert!(!sanitized.contains('\\'), "got {sanitized:?}");
        assert!(!sanitized.contains('\0'), "got {sanitized:?}");
        assert!(!sanitized.contains(".."), "got {sanitized:?}");
    }

    // Valid leaf filename succeeds cleanly inside engines_dir.
    let saved_ok = save_preset_in_engines_dir(&assets_dir, "safe_custom_v8.json", &cfg)
        .expect("valid preset save should succeed");
    assert_eq!(saved_ok, engines_dir.join("safe_custom_v8.json"));
    assert!(saved_ok.is_file());

    // Symlink escape defenses (Unix).
    #[cfg(unix)]
    {
        use std::os::unix::fs::symlink;

        let outside_target = temp_root.join("outside_secret.json");
        fs::write(&outside_target, "DO_NOT_OVERWRITE").expect("write outside sentinel");

        let link_file = engines_dir.join("symlink_escape.json");
        symlink(&outside_target, &link_file).expect("create symlink file");
        assert!(
            resolve_safe_preset_path(&assets_dir, "symlink_escape.json").is_err(),
            "must reject symlink file inside engines/"
        );
        assert!(
            save_preset_in_engines_dir(&assets_dir, "symlink_escape.json", &cfg).is_err(),
            "must refuse overwriting symlink file inside engines/"
        );
        assert!(
            save_engine_config(&link_file, &cfg).is_err(),
            "save_engine_config must refuse overwriting symlink file"
        );
        assert!(
            load_engine_config(&link_file).is_err(),
            "load_engine_config must refuse following symlink file"
        );
        assert_eq!(
            fs::read_to_string(&outside_target).unwrap(),
            "DO_NOT_OVERWRITE"
        );

        // Symlinked directory escape: assets_link/engines -> outside_dir
        let outside_dir = temp_root.join("outside_dir");
        fs::create_dir_all(&outside_dir).expect("create outside dir");
        let symlinked_assets = temp_root.join("symlinked_assets");
        fs::create_dir_all(&symlinked_assets).expect("create symlinked_assets");
        symlink(&outside_dir, symlinked_assets.join("engines")).expect("create symlinked engines");
        assert!(
            save_preset_in_engines_dir(&symlinked_assets, "escaped.json", &cfg).is_err(),
            "must reject symlinked engines directory"
        );
        assert!(!outside_dir.join("escaped.json").exists());
    }

    let _ = fs::remove_dir_all(&temp_root);
}

#[test]
fn rejects_malformed_and_adversarial_engine_and_theme_configs() {
    let (_, valid_cfg) = load_valid_sample_config();

    // 1. Malformed / truncated / out-of-range JSON strings.
    for bad_json in [
        "",
        "{",
        "[]",
        "null",
        r#"{"name": "overflow", "stroke_mm": 1e500}"#,
    ] {
        assert!(
            EngineConfig::from_json_str(bad_json).is_err(),
            "must reject malformed JSON: {bad_json:?}"
        );
    }

    // 2. Empty name, 0 gears, negative/zero diff_ratio, > MAX_CYLS (64), empty/0-cyl, bad PipeNode3D.
    let mut empty_name = valid_cfg.clone();
    empty_name.name = "   ".to_owned();
    assert!(EngineConfig::from_json_str(&empty_name.to_json_pretty().unwrap()).is_err());

    let mut zero_gears = valid_cfg.clone();
    zero_gears.vehicle.gears.clear();
    assert!(EngineConfig::from_json_str(&zero_gears.to_json_pretty().unwrap()).is_err());

    let mut non_pos_gear = valid_cfg.clone();
    non_pos_gear.vehicle.gears = vec![3.1, 0.0, -1.2];
    assert!(EngineConfig::from_json_str(&non_pos_gear.to_json_pretty().unwrap()).is_err());

    let mut neg_diff = valid_cfg.clone();
    neg_diff.vehicle.diff_ratio = -3.73;
    assert!(EngineConfig::from_json_str(&neg_diff.to_json_pretty().unwrap()).is_err());

    let mut zero_diff = valid_cfg.clone();
    zero_diff.vehicle.diff_ratio = 0.0;
    assert!(EngineConfig::from_json_str(&zero_diff.to_json_pretty().unwrap()).is_err());

    let mut too_many_cyls = valid_cfg.clone();
    too_many_cyls.banks[0].cyls = 61; // 61 + 4 = 65 > MAX_CYLS (64)
    assert!(EngineConfig::from_json_str(&too_many_cyls.to_json_pretty().unwrap()).is_err());

    let mut single_bank_65 = valid_cfg.clone();
    single_bank_65.banks.truncate(1);
    single_bank_65.banks[0].cyls = MAX_CYLS + 1;
    assert!(EngineConfig::from_json_str(&single_bank_65.to_json_pretty().unwrap()).is_err());

    let mut zero_cyls_bank = valid_cfg.clone();
    zero_cyls_bank.banks[0].cyls = 0;
    assert!(EngineConfig::from_json_str(&zero_cyls_bank.to_json_pretty().unwrap()).is_err());

    let mut empty_banks = valid_cfg.clone();
    empty_banks.banks.clear();
    assert!(EngineConfig::from_json_str(&empty_banks.to_json_pretty().unwrap()).is_err());

    let mut empty_rotary = valid_cfg.clone();
    empty_rotary.layout = EngineLayout::Rotary;
    empty_rotary.banks.clear();
    empty_rotary.rotary = None;
    assert!(EngineConfig::from_json_str(&empty_rotary.to_json_pretty().unwrap()).is_err());

    let mut zero_rotor = valid_cfg.clone();
    zero_rotor.layout = EngineLayout::Rotary;
    zero_rotor.banks.clear();
    zero_rotor.rotary = Some(RotaryConfig {
        rotor_count: 0,
        ..Default::default()
    });
    assert!(EngineConfig::from_json_str(&zero_rotor.to_json_pretty().unwrap()).is_err());

    let mut bad_pipe_dia = valid_cfg.clone();
    bad_pipe_dia.exhaust_nodes.push(PipeNode3D {
        id: "bad".to_owned(),
        node_type: PipeNodeType::Bend,
        label: "bad".to_owned(),
        x: 1.0,
        y: 0.0,
        z: 0.0,
        diameter_mm: 0.0,
        muffler_style: None,
        damping_db: None,
    });
    assert!(EngineConfig::from_json_str(&bad_pipe_dia.to_json_pretty().unwrap()).is_err());

    // 3. Direct validate() & auto_physics() with NaN / Inf values (not representable in JSON).
    let mut nan_stroke = valid_cfg.clone();
    nan_stroke.stroke_mm = f64::NAN;
    assert!(nan_stroke.validate().is_err());

    let mut inf_bore = valid_cfg.clone();
    inf_bore.banks[0].bore_mm = f64::INFINITY;
    assert!(inf_bore.validate().is_err());

    let mut nan_pipe_coord = valid_cfg.clone();
    nan_pipe_coord.intake_nodes[0].x = f64::NAN;
    assert!(nan_pipe_coord.validate().is_err());

    let mut inf_pipe_coord = valid_cfg.clone();
    inf_pipe_coord.exhaust_nodes[0].z = f64::NEG_INFINITY;
    assert!(inf_pipe_coord.validate().is_err());

    let mut nan_gear = valid_cfg.clone();
    nan_gear.vehicle.gears[0] = f64::NAN;
    assert!(nan_gear.validate().is_err());

    // auto_physics() stays strictly finite even on corrupted unvalidated struct fields.
    let mut corrupted = valid_cfg.clone();
    corrupted.stroke_mm = f64::NAN;
    corrupted.chamber_cc = f64::INFINITY;
    corrupted.redline_rpm = f64::NAN;
    corrupted.idle_rpm = f64::NAN;
    corrupted.banks[0].bore_mm = f64::NAN;
    corrupted.vehicle.diff_ratio = f64::NAN;
    corrupted.vehicle.mass_kg = f64::INFINITY;
    let derived = corrupted.auto_physics();
    assert!(derived.disp_cc.is_finite());
    assert!(derived.sim_freq_hz.is_finite());
    assert!(derived.crank_flywheel_inertia.is_finite());
    assert!(derived.idle_throttle_plate.is_finite());
    assert!(derived.effective_final_drive.is_finite());

    // 4. Giant JSON payload rejected before full deserialization OOM.
    let huge_payload = format!("{{\"name\":\"{}\"}}", "a".repeat(5 * 1024 * 1024));
    assert!(EngineConfig::from_json_str(&huge_payload).is_err());

    // 5. UiTheme::from_json_str adversarial inputs.
    assert!(UiTheme::from_json_str("").is_err());
    assert!(UiTheme::from_json_str("{").is_err());

    let mut bad_theme = UiTheme::default_classic_black();
    bad_theme.name = "   ".to_owned();
    assert!(UiTheme::from_json_str(&serde_json::to_string(&bad_theme).unwrap()).is_err());

    let mut bad_hex_theme = UiTheme::default_classic_black();
    bad_hex_theme.bg = "🚀aa".to_owned(); // 6 UTF-8 bytes, multi-byte boundary test
    assert!(UiTheme::from_json_str(&serde_json::to_string(&bad_hex_theme).unwrap()).is_err());
    // Direct parse_hex_color must never panic on multi-byte UTF-8 of len 6 or 8.
    assert_eq!(parse_hex_color("🚀aa", Color32::BLACK), Color32::BLACK);
    assert_eq!(parse_hex_color("€€", Color32::BLACK), Color32::BLACK);
    assert_eq!(parse_hex_color("😀😀", Color32::BLACK), Color32::BLACK);

    let mut neg_radius = UiTheme::default_classic_black();
    neg_radius.border_radius = -4.0;
    assert!(UiTheme::from_json_str(&serde_json::to_string(&neg_radius).unwrap()).is_err());
    let huge_theme = format!("{{\"name\":\"{}\"}}", "x".repeat(600 * 1024));
    assert!(UiTheme::from_json_str(&huge_theme).is_err());
}

#[test]
fn step_substep_and_control_commands_stay_finite_under_invalid_inputs() {
    let assets = resolve_assets_dir();
    for preset in [
        "car_v8_xpipe.json",
        "car_rotary_2rotor.json",
        "moto_155_sohc_vva.json",
    ] {
        let cfg = load_engine_config(&assets.join("engines").join(preset)).unwrap();
        let mut engine = SimulationEngine::new(cfg.clone());

        // Apply adversarial / out-of-range ControlCommands.
        for cmd in [
            ControlCommand::SetIgnition(true),
            ControlCommand::SetStarter(true),
            ControlCommand::SetThrottle(f32::NAN),
            ControlCommand::SetThrottle(f32::INFINITY),
            ControlCommand::SetThrottle(-50.0),
            ControlCommand::SetThrottle(999.0),
            ControlCommand::SetClutch(999.0),
            ControlCommand::SetClutch(f32::NAN),
            ControlCommand::SetClutch(-25.0),
            ControlCommand::SetSimFrequency(-5.0),
            ControlCommand::SetSimFrequency(f32::NAN),
            ControlCommand::SetSimFrequency(1_000_000.0),
            ControlCommand::SetTimeWarp(-1.0),
            ControlCommand::SetTimeWarp(f32::NAN),
            ControlCommand::SetTimeWarp(500.0),
            ControlCommand::SetDyno(true),
            ControlCommand::SetDynoHold(true),
            ControlCommand::SetDynoHoldRpm(f32::NAN),
            ControlCommand::SetDynoHoldRpm(-1000.0),
            ControlCommand::SetGear(127),
            ControlCommand::SetGear(-127),
        ] {
            engine.apply_command(cmd);
        }

        // Invalid HotReloadConfig must be ignored cleanly.
        let mut bad_cfg = cfg;
        bad_cfg.stroke_mm = f64::NAN;
        engine.apply_command(ControlCommand::HotReloadConfig(Box::new(bad_cfg)));

        // Step with invalid dt values + extreme positive dt.
        for bad_dt in [
            0.0,
            -1.0,
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::MAX,
        ] {
            let sample = engine.step_substep(bad_dt);
            assert!(sample.exhaust_sample.is_finite());
            assert!(sample.intake_sample.is_finite());
            assert!(sample.mechanical_sample.is_finite());
            assert!(sample.mixed_sample.is_finite());
        }

        // Follow up with normal stepping to verify full recovery & strictly finite telemetry.
        let valid_dt = engine.timestep.dt();
        for _ in 0..200 {
            let sample = engine.step_substep(valid_dt);
            assert!(sample.exhaust_sample.is_finite());
            assert!(sample.intake_sample.is_finite());
            assert!(sample.mechanical_sample.is_finite());
            assert!(sample.mixed_sample.is_finite());
        }

        let mut snap = TelemetrySnapshot::default();
        engine.build_snapshot(&mut snap);
        assert_snapshot_strictly_finite(&snap);
    }
}

#[test]
fn all_8_repo_presets_load_and_validate() {
    let assets_dir = resolve_assets_dir();
    let expected = [
        "moto_155_sohc_vva.json",
        "moto_250_single_dohc.json",
        "moto_1000_i4_superbike.json",
        "car_v8_xpipe.json",
        "car_boxer_ej25_turbo.json",
        "car_v8_twinturbo_dct.json",
        "car_rotary_2rotor.json",
        "car_60cyl_stress.json",
    ];

    for file_name in expected {
        let path = assets_dir.join("engines").join(file_name);
        let cfg = load_engine_config(&path)
            .unwrap_or_else(|e| panic!("repo preset {file_name} failed to load: {e}"));
        cfg.validate()
            .unwrap_or_else(|e| panic!("repo preset {file_name} failed validation: {e}"));
    }

    let listed = list_engine_presets(&assets_dir);
    for file_name in expected {
        assert!(
            listed.iter().any(|p| p.file_name == file_name),
            "list_engine_presets missing {file_name}"
        );
    }
}
