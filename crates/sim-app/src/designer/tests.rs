use super::*;
use json_modal::{apply_json_buffer_to_state, refresh_json_buffer_from_draft};
use sim_core::schema::{
    BankConfig, CamMode, CrankPlane, DriveType, ExhaustMaterial, FuelConfig, HeaderStyle,
    InductionConfig, TransmissionType, ValvetrainConfig, Vec3Pos, VehicleConfig,
};

fn sample_v8_config() -> EngineConfig {
    EngineConfig {
        name: "Test V8 Street".to_owned(),
        layout: EngineLayout::Piston,
        stroke_mm: 92.0,
        chamber_cc: 68.0,
        redline_rpm: 7200.0,
        idle_rpm: 850.0,
        banks: vec![
            BankConfig {
                id: "b0".to_owned(),
                angle_deg: -45.0,
                bore_mm: 99.0,
                cyls: 4,
                rod_journal_offset_deg: None,
            },
            BankConfig {
                id: "b1".to_owned(),
                angle_deg: 45.0,
                bore_mm: 99.0,
                cyls: 4,
                rod_journal_offset_deg: None,
            },
        ],
        firing_order: Some(vec![0, 7, 3, 4, 2, 5, 1, 6]),
        crank_plane: CrankPlane::CrossPlane,
        rotary: None,
        radial: None,
        valvetrain: ValvetrainConfig::default(),
        induction: InductionConfig::default(),
        turbo_pos: Vec3Pos {
            x: 0.96,
            y: -0.06,
            z: -0.48,
        },
        intake_nodes: default_intake_nodes_for(InductionType::Na),
        exhaust_topology: ExhaustTopology::XPipe,
        header_style: HeaderStyle::Equal,
        header_arch: Vec3Pos {
            x: 0.55,
            y: -0.46,
            z: 0.35,
        },
        exhaust_material: ExhaustMaterial::Stainless,
        exhaust_nodes: default_exhaust_nodes_for(false),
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

fn sample_cam_profiles() -> Vec<sim_core::CamProfileEntry> {
    vec![
        sim_core::CamProfileEntry {
            id: "sohc2v_street".into(),
            name: "SOHC 2V Street".into(),
            architecture: ValvetrainType::Sohc2V,
            intake_duration_deg: 218.0,
            intake_lift_mm: 7.4,
            exhaust_duration_deg: 214.0,
            exhaust_lift_mm: 7.1,
            lsa_deg: 109.0,
        },
        sim_core::CamProfileEntry {
            id: "dohc4v_race".into(),
            name: "DOHC 4V Race".into(),
            architecture: ValvetrainType::Dohc4V,
            intake_duration_deg: 268.0,
            intake_lift_mm: 11.8,
            exhaust_duration_deg: 262.0,
            exhaust_lift_mm: 11.2,
            lsa_deg: 106.0,
        },
    ]
}

fn sample_head_flows() -> Vec<sim_core::HeadFlowCurve> {
    vec![sim_core::HeadFlowCurve {
        id: "head_dohc4v_street".into(),
        architecture: ValvetrainType::Dohc4V,
        lift_mm: vec![0.0, 3.0, 6.0, 9.0, 12.0],
        intake_cfm: vec![0.0, 96.0, 190.0, 252.0, 281.0],
        exhaust_cfm: vec![0.0, 75.0, 148.0, 196.0, 219.0],
    }]
}

fn assert_shape_finite(shape: &egui::Shape) {
    match shape {
        egui::Shape::Noop => {}
        egui::Shape::Vec(list) => {
            for s in list {
                assert_shape_finite(s);
            }
        }
        egui::Shape::Circle(c) => {
            assert!(c.center.x.is_finite() && c.center.y.is_finite());
            assert!(c.radius.is_finite());
        }
        egui::Shape::LineSegment { points, .. } => {
            assert!(points[0].x.is_finite() && points[0].y.is_finite());
            assert!(points[1].x.is_finite() && points[1].y.is_finite());
        }
        egui::Shape::Path(p) => {
            for pt in &p.points {
                assert!(pt.x.is_finite() && pt.y.is_finite());
            }
        }
        egui::Shape::Rect(r) => {
            assert!(r.rect.min.is_finite() && r.rect.max.is_finite());
        }
        egui::Shape::Text(t) => {
            assert!(t.pos.x.is_finite() && t.pos.y.is_finite());
        }
        egui::Shape::Mesh(m) => {
            for v in &m.vertices {
                assert!(v.pos.x.is_finite() && v.pos.y.is_finite());
            }
        }
        _ => {}
    }
}

fn assert_full_shapes_finite(full: &egui::FullOutput, label: &str) {
    assert!(!full.shapes.is_empty(), "{label}: must emit shapes");
    for clipped in &full.shapes {
        assert!(
            clipped.clip_rect.min.is_finite() && clipped.clip_rect.max.is_finite(),
            "{label}: non-finite clip_rect"
        );
        assert_shape_finite(&clipped.shape);
    }
}

#[test]
fn renders_all_six_tabs_pemula_and_tuner_and_bundle_modal_at_1440x900() {
    let ctx = egui::Context::default();
    let themes = UiTheme::builtin_themes();
    let theme_names: Vec<String> = themes.iter().map(|t| t.name.clone()).collect();
    let preset_names = vec!["V8 X-Pipe".to_owned(), "Motor 1000cc".to_owned()];
    let cams = sample_cam_profiles();
    let heads = sample_head_flows();

    let mut snap = TelemetrySnapshot::default();
    snap.set_engine_name("Test V8 Street");
    snap.rpm = 3400.0;
    snap.ignition_on = true;
    snap.torque_nm = 420.0;
    snap.power_hp = 200.0;

    let mut cfg = sample_v8_config();
    cfg.induction.induction_type = InductionType::Turbo;
    cfg.fuel = Some(FuelConfig::from_preset_id("e85"));
    let mut state = EngineDesignerState::from_config(cfg, Some("custom_v8"));
    assert_eq!(state.save_filename, "custom_v8.json");
    assert!(state.beginner_mode);
    assert_eq!(state.selected_bundle_file_idx, 0);
    assert!(!state.studio_anim_paused);
    assert!(state.studio_show_labels);
    assert!((state.studio_anim_speed - 1.0).abs() < 1e-6);

    for (t_idx, theme) in themes.iter().enumerate() {
        theme.apply_to_egui(&ctx);
        for beginner in [true, false] {
            state.beginner_mode = beginner;
            for tab in [
                DesignerTab::MesinSilinder,
                DesignerTab::KepalaValve,
                DesignerTab::InduksiTurbo,
                DesignerTab::IntakeKnalpot3D,
                DesignerTab::BensinApi,
                DesignerTab::KendaraanTransmisi,
            ] {
                state.active_tab = tab;
                state.viewport_tab = if tab == DesignerTab::MesinSilinder {
                    DesignerViewportTab::PistonCutaway2D
                } else {
                    DesignerViewportTab::PipeStudio3D
                };

                let raw_input = egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
                    ..Default::default()
                };
                let mut vp_called = false;
                let full = ctx.run_ui(raw_input, |ui| {
                    let out = draw_engine_designer_screen(
                        ui,
                        &mut state,
                        &snap,
                        theme,
                        &cams,
                        &heads,
                        &preset_names,
                        &theme_names,
                        0,
                        t_idx,
                        (1420.0, 3.25, 47, 38.5, 0.24, 5200.0),
                        |_ui, rect, _vp_tab, _cfg| {
                            vp_called = rect.width() > 50.0 && rect.height() > 50.0;
                        },
                    );
                    assert!(!out.switch_to_simulator);
                });
                assert!(vp_called, "viewport callback must execute for tab {tab:?}");
                assert_full_shapes_finite(
                    &full,
                    &format!("theme={} beginner={beginner} tab={tab:?}", theme.name),
                );
                full.drop_without_applying_deltas();
            }
        }
    }

    // Verify all 8 files in the Save Bundle Modal render cleanly at 1440x900
    let studio = UiTheme::default_flat_dark();
    studio.apply_to_egui(&ctx);
    state.json_modal_open = true;
    state.active_tab = DesignerTab::BensinApi;
    for file_idx in 0..8 {
        state.selected_bundle_file_idx = file_idx;
        let raw_input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
            ..Default::default()
        };
        let full = ctx.run_ui(raw_input, |ui| {
            let _ = draw_engine_designer_screen(
                ui,
                &mut state,
                &snap,
                &studio,
                &cams,
                &heads,
                &preset_names,
                &theme_names,
                0,
                0,
                (1420.0, 3.25, 47, 38.5, 0.24, 5200.0),
                |_ui, _rect, _vp_tab, _cfg| {},
            );
        });
        assert_full_shapes_finite(&full, &format!("bundle_modal_file_idx={file_idx}"));
        full.drop_without_applying_deltas();
    }
}

#[test]
fn bensin_api_fuel_presets_and_derived_angles_wiring() {
    let mut cfg = sample_v8_config();
    assert!(cfg.fuel.is_none());

    for id in ["ron92", "ron98", "e85", "meth", "nitro"] {
        let fuel = FuelConfig::from_preset_id(id);
        assert_eq!(fuel.preset_id, id);
        cfg.fuel = Some(fuel);
        assert!(cfg.validate().is_ok());
        let bundle_files = cfg
            .to_modular_bundle()
            .to_json_files()
            .expect("8 bundle files must serialize");
        assert_eq!(bundle_files.len(), 8);
    }

    cfg.governor_mode = Some("SparkCut".to_owned());
    cfg.limiter_duration_s = Some(0.055);
    cfg.idle_timing_btdc = Some(14.0);
    cfg.per_cyl_blowby_var = Some(0.004);
    assert!(cfg.validate().is_ok());
    let derived = cfg.auto_physics();
    assert_eq!(derived.ignition_wire_angles_deg.len(), 8);
}

#[test]
fn car_vs_motor_mode_and_sprocket_ratio_computation() {
    let mut cfg = sample_v8_config();
    assert_eq!(cfg.vehicle.vehicle_type, VehicleType::Mobil);

    tabs_fluid_vehicle_switch_check(&mut cfg);
    assert_eq!(cfg.vehicle.vehicle_type, VehicleType::Motor);
    assert_eq!(cfg.vehicle.drive, DriveType::Chain);

    cfg.vehicle.front_sprocket = 14;
    cfg.vehicle.rear_sprocket = 49;
    let derived = cfg.auto_physics();
    assert!((derived.effective_final_drive - 3.5).abs() < 1e-6);

    let ctx = egui::Context::default();
    let theme = UiTheme::default_flat_dark();
    theme.apply_to_egui(&ctx);
    let mut state = EngineDesignerState::from_config(cfg, None);
    state.active_tab = DesignerTab::KendaraanTransmisi;
    let snap = TelemetrySnapshot::default();
    let raw_input = egui::RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1024.0, 640.0))),
        ..Default::default()
    };
    let full = ctx.run_ui(raw_input, |ui| {
        let _ = draw_engine_designer_screen(
            ui,
            &mut state,
            &snap,
            &theme,
            &[],
            &[],
            &[],
            &[],
            0,
            0,
            (900.0, 2.1, 30, 22.0, 0.12, 8500.0),
            |_ui, _r, _t, _c| {},
        );
    });
    assert_full_shapes_finite(&full, "car_vs_motor");
    full.drop_without_applying_deltas();
}

fn tabs_fluid_vehicle_switch_check(cfg: &mut EngineConfig) {
    cfg.vehicle.vehicle_type = VehicleType::Motor;
    cfg.vehicle.drive = DriveType::Chain;
    cfg.vehicle.trans_type = TransmissionType::Quickshifter;
    cfg.vehicle.mass_kg = 185.0;
}

#[test]
fn link_intake_exhaust_and_sohc_dual_vvt_rules() {
    let ctx = egui::Context::default();
    let theme = UiTheme::default_flat_dark();
    theme.apply_to_egui(&ctx);

    let mut cfg = sample_v8_config();
    cfg.valvetrain.architecture = ValvetrainType::Sohc4V;
    cfg.valvetrain.mode = CamMode::VtecVva;
    cfg.valvetrain.link_intake_exhaust = true;
    cfg.valvetrain.intake_duration_deg = 252.0;
    cfg.valvetrain.intake_lift_mm = 9.4;
    cfg.valvetrain.exhaust_duration_deg = 252.0;
    cfg.valvetrain.exhaust_lift_mm = 9.4;

    let mut state = EngineDesignerState::from_config(cfg, None);
    state.active_tab = DesignerTab::KepalaValve;
    state.beginner_mode = false;
    let snap = TelemetrySnapshot::default();
    let cams = sample_cam_profiles();
    let heads = sample_head_flows();

    let raw_input = egui::RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0))),
        ..Default::default()
    };
    let full = ctx.run_ui(raw_input, |ui| {
        let _ = draw_engine_designer_screen(
            ui,
            &mut state,
            &snap,
            &theme,
            &cams,
            &heads,
            &[],
            &[],
            0,
            0,
            (1200.0, 2.5, 40, 15.0, 0.1, 6000.0),
            |_ui, _r, _t, _c| {},
        );
    });
    assert_full_shapes_finite(&full, "sohc_dual_vvt");
    assert!(state.draft_config.valvetrain.link_intake_exhaust);
    full.drop_without_applying_deltas();
}

#[test]
fn turbo_with_zoomies_or_none_triggers_warning_state() {
    let mut cfg = sample_v8_config();
    cfg.induction.induction_type = InductionType::Turbo;
    cfg.exhaust_topology = ExhaustTopology::Zoomies;
    assert!(turbo_exhaust_blocked(&cfg));

    cfg.exhaust_topology = ExhaustTopology::None;
    assert!(turbo_exhaust_blocked(&cfg));

    cfg.exhaust_topology = ExhaustTopology::SingleMerge;
    assert!(!turbo_exhaust_blocked(&cfg));

    cfg.exhaust_topology = ExhaustTopology::Zoomies;
    let ctx = egui::Context::default();
    let theme = UiTheme::default_classic_black();
    theme.apply_to_egui(&ctx);
    let mut state = EngineDesignerState::from_config(cfg, None);
    state.active_tab = DesignerTab::InduksiTurbo;
    let snap = TelemetrySnapshot::default();
    let raw_input = egui::RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0))),
        ..Default::default()
    };
    let full = ctx.run_ui(raw_input, |ui| {
        let _ = draw_engine_designer_screen(
            ui,
            &mut state,
            &snap,
            &theme,
            &[],
            &[],
            &[],
            &[],
            0,
            0,
            (620.0, 1.3, 21, 0.0, 0.0, 4200.0),
            |_ui, _r, _t, _c| {},
        );
    });
    assert_full_shapes_finite(&full, "turbo_zoomies_warning");
    full.drop_without_applying_deltas();
}

#[test]
fn live_json_modal_apply_and_error_handling_plus_non_spam_live_sync() {
    let cfg = sample_v8_config();
    let mut state = EngineDesignerState::from_config(cfg, Some("my_v8"));

    state.json_buffer = "{ invalid json".to_owned();
    assert!(apply_json_buffer_to_state(&mut state).is_none());
    assert!(state.json_error.is_some());
    assert_eq!(state.draft_config.name, "Test V8 Street");

    let mut bad_cfg = sample_v8_config();
    bad_cfg.name = "   ".to_owned();
    state.json_buffer = bad_cfg.to_json_pretty().unwrap();
    assert!(apply_json_buffer_to_state(&mut state).is_none());
    assert!(state.json_error.is_some());

    let mut good_cfg = sample_v8_config();
    good_cfg.name = "Updated Twin-Turbo V8".to_owned();
    good_cfg.induction.induction_type = InductionType::TwinTurbo;
    state.json_buffer = good_cfg.to_json_pretty().unwrap();
    let applied = apply_json_buffer_to_state(&mut state).expect("valid JSON applies");
    assert_eq!(applied.name, "Updated Twin-Turbo V8");
    assert!(state.json_error.is_none());
    assert!(state.dirty);

    state.json_modal_open = true;
    refresh_json_buffer_from_draft(&mut state);
    let ctx = egui::Context::default();
    let theme = UiTheme::default_flat_dark();
    theme.apply_to_egui(&ctx);
    let snap = TelemetrySnapshot::default();

    let raw1 = egui::RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0))),
        ..Default::default()
    };
    let full1 = ctx.run_ui(raw1, |ui| {
        let out = draw_engine_designer_screen(
            ui,
            &mut state,
            &snap,
            &theme,
            &[],
            &[],
            &[],
            &[],
            0,
            0,
            (1400.0, 3.0, 46, 30.0, 0.2, 5000.0),
            |_ui, _r, _t, _c| {},
        );
        assert!(out.apply_live_config.is_some());
    });
    full1.drop_without_applying_deltas();

    let raw2 = egui::RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0))),
        ..Default::default()
    };
    let full2 = ctx.run_ui(raw2, |ui| {
        let out = draw_engine_designer_screen(
            ui,
            &mut state,
            &snap,
            &theme,
            &[],
            &[],
            &[],
            &[],
            0,
            0,
            (1400.0, 3.0, 46, 30.0, 0.2, 5000.0),
            |_ui, _r, _t, _c| {},
        );
        assert!(out.apply_live_config.is_none());
    });
    full2.drop_without_applying_deltas();

    let raw3 = egui::RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0))),
        ..Default::default()
    };
    let full3 = ctx.run_ui(raw3, |ui| {
        let out = draw_engine_designer_screen(
            ui,
            &mut state,
            &snap,
            &theme,
            &[],
            &[],
            &[],
            &[],
            0,
            0,
            (1400.0, 3.0, 46, 30.0, 0.2, 5000.0),
            |_ui, _r, _t, cfg| {
                cfg.exhaust_nodes[1].x += 0.25;
            },
        );
        assert!(out.apply_live_config.is_some());
    });
    full3.drop_without_applying_deltas();
}

#[test]
fn sixty_cylinder_draft_editing_and_firing_order_generation() {
    let mut cfg = sample_v8_config();
    cfg.name = "W60 60-Cylinder".to_owned();
    cfg.banks = [-75.0_f64, -45.0, -15.0, 15.0, 45.0, 75.0]
        .into_iter()
        .enumerate()
        .map(|(i, ang)| BankConfig {
            id: format!("b{i}"),
            angle_deg: ang,
            bore_mm: 86.0,
            cyls: 10,
            rod_journal_offset_deg: None,
        })
        .collect();
    let fo = generate_balanced_firing_order(&cfg);
    assert_eq!(fo.len(), 60);
    let mut seen = [false; 60];
    for &cyl in &fo {
        assert!(cyl < 60);
        assert!(!seen[cyl]);
        seen[cyl] = true;
    }
    cfg.firing_order = Some(fo);
    assert!(cfg.validate().is_ok());

    let derived = cfg.auto_physics();
    assert_eq!(derived.total_cyls, 60);
    assert!(derived.disp_cc > 29_000.0);

    let ctx = egui::Context::default();
    let theme = UiTheme::default_flat_emerald();
    theme.apply_to_egui(&ctx);
    let mut state = EngineDesignerState::from_config(cfg, None);
    state.beginner_mode = false;
    let snap = TelemetrySnapshot::default();
    let raw_input = egui::RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
        ..Default::default()
    };
    let full = ctx.run_ui(raw_input, |ui| {
        let _ = draw_engine_designer_screen(
            ui,
            &mut state,
            &snap,
            &theme,
            &[],
            &[],
            &[],
            &[],
            0,
            0,
            (1600.0, 5.1, 53, 25.0, 0.18, 4800.0),
            |_ui, _r, _t, _c| {},
        );
    });
    assert_full_shapes_finite(&full, "60_cyl_tuner");
    full.drop_without_applying_deltas();
}

#[test]
fn sync_from_active_and_rotary_radial_render_without_spurious_live_apply() {
    let mut rotary_cfg = sample_v8_config();
    rotary_cfg.name = "2-Rotor Wankel".to_owned();
    rotary_cfg.layout = EngineLayout::Rotary;
    rotary_cfg.banks.clear();
    rotary_cfg.crank_plane = CrankPlane::Rotary2to3;
    rotary_cfg.valvetrain.architecture = ValvetrainType::RotaryPort;
    rotary_cfg.rotary = Some(sim_core::schema::RotaryConfig::default());
    rotary_cfg.firing_order = Some(vec![0, 1]);
    assert!(rotary_cfg.validate().is_ok());

    let mut radial_cfg = sample_v8_config();
    radial_cfg.name = "Radial 5-Cyl".to_owned();
    radial_cfg.layout = EngineLayout::Radial;
    radial_cfg.crank_plane = CrankPlane::RadialMaster;
    radial_cfg.banks = vec![BankConfig {
        id: "r0".to_owned(),
        angle_deg: 0.0,
        bore_mm: 96.0,
        cyls: 5,
        rod_journal_offset_deg: None,
    }];
    radial_cfg.radial = Some(sim_core::schema::RadialConfig {
        master_rod_cyl: 0,
        link_pin_radius_mm: 32.0,
    });
    assert!(radial_cfg.validate().is_ok());

    let mut state = EngineDesignerState::from_config(sample_v8_config(), Some("init_v8"));
    state.dirty = true;
    state.selected_bundle_file_idx = 5;
    state.sync_from_active(&rotary_cfg, Some("my_rotary"));
    assert!(!state.dirty);
    assert_eq!(state.save_filename, "my_rotary.json");
    assert_eq!(state.selected_bundle_file_idx, 0);
    assert_eq!(state.draft_config.layout, EngineLayout::Rotary);
    assert_eq!(normalize_save_filename("", "My Custom V12!"), "my_custom_v12.json");
    assert_eq!(derive_bundle_slug("my_rotary.json", "ignored"), "my_rotary");

    let ctx = egui::Context::default();
    let theme = UiTheme::default_flat_amber();
    theme.apply_to_egui(&ctx);
    let snap = TelemetrySnapshot::default();
    for cfg in [rotary_cfg, radial_cfg] {
        state.sync_from_active(&cfg, None);
        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1024.0, 640.0))),
            ..Default::default()
        };
        let full = ctx.run_ui(raw, |ui| {
            let out = draw_engine_designer_screen(
                ui,
                &mut state,
                &snap,
                &theme,
                &[],
                &[],
                &["Preset A".to_owned()],
                &["FLAT AMBER".to_owned()],
                0,
                0,
                (1100.0, 2.2, 37, 20.0, 0.14, 6500.0),
                |_ui, _r, _t, _c| {},
            );
            assert!(out.apply_live_config.is_none());
        });
        assert_full_shapes_finite(&full, "rotary_radial_sync");
        full.drop_without_applying_deltas();
    }
}

#[test]
fn firing_order_validation_and_bank_change_sync() {
    use tabs_engine::{parse_firing_order, sync_firing_order_after_cyl_change};

    assert_eq!(parse_firing_order("   ", 4), Ok(None));
    assert_eq!(
        parse_firing_order("0, 2, 3, 1", 4),
        Ok(Some(vec![0, 2, 3, 1]))
    );
    assert!(parse_firing_order("0, 0, 1, 2", 4).is_err());
    assert!(parse_firing_order("0, 1", 4).is_err());
    assert!(parse_firing_order("0, 1, 2, 4", 4).is_err());
    assert!(parse_firing_order("0, x, 2, 3", 4).is_err());

    let mut cfg = sample_v8_config();
    assert_eq!(cfg.firing_order.as_ref().map(|v| v.len()), Some(8));
    cfg.banks[0].cyls = 6;
    sync_firing_order_after_cyl_change(&mut cfg);
    let synced = cfg.firing_order.as_ref().expect("regenerated");
    assert_eq!(synced.len(), 10);
    let mut seen = [false; 10];
    for &c in synced {
        assert!(c < 10 && !seen[c]);
        seen[c] = true;
    }
}

#[test]
fn narrow_screen_json_error_modal_and_wcag_contrast_primitives() {
    let ctx = egui::Context::default();
    let mut cfg = sample_v8_config();
    cfg.exhaust_topology = ExhaustTopology::OpenDownpipe;
    let mut state = EngineDesignerState::from_config(cfg, Some("narrow_test"));
    state.active_tab = DesignerTab::IntakeKnalpot3D;
    state.json_modal_open = true;
    state.json_error = Some("JSON parse error: unexpected token at line 14 col 9".to_owned());
    state.status_banner = Some("Pratinjau responsif aktif.".to_owned());
    let snap = TelemetrySnapshot::default();
    let presets = vec!["Preset V8".to_owned()];
    let theme_names = vec!["Theme".to_owned()];

    let studio = UiTheme::default_flat_dark();
    assert!(wcag_contrast_ratio(studio.green_color(), STUDIO_MINT_BG) >= 4.5);
    assert!(wcag_contrast_ratio(studio.orange_color(), studio_amber_bg()) >= 4.5);
    assert!(wcag_contrast_ratio(studio.accent_color(), studio_sky_bg()) >= 4.5);

    for theme in UiTheme::builtin_themes() {
        theme.apply_to_egui(&ctx);
        for col in [
            theme.accent_color(),
            theme.orange_color(),
            theme.green_color(),
            theme.red_color(),
            theme.pink_color(),
            theme.dim_on_surface2_color(),
        ] {
            let chip_fill = lerp_color(theme.bg_color(), col, 0.18);
            let txt = contrast_text_on(chip_fill, col, &theme);
            assert!(
                wcag_contrast_ratio(txt, chip_fill) >= 4.5,
                "WCAG contrast failed on {}",
                theme.name
            );
        }

        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(880.0, 520.0))),
            ..Default::default()
        };
        let full = ctx.run_ui(raw, |ui| {
            let _ = draw_engine_designer_screen(
                ui,
                &mut state,
                &snap,
                &theme,
                &[],
                &[],
                &presets,
                &theme_names,
                0,
                0,
                (1320.0, 2.8, 44, 34.0, 0.21, 5100.0),
                |_ui, rect, _vp_tab, _cfg| {
                    assert!(rect.width() > 50.0 && rect.height() > 50.0);
                },
            );
        });
        assert_full_shapes_finite(&full, "narrow_screen");
        full.drop_without_applying_deltas();
    }
}
