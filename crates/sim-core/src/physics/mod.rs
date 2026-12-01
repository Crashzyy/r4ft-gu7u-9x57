pub mod assembly;
pub mod continuity;
pub mod rigid_body;
pub mod rotary;
pub mod solver;

pub use assembly::{CRANK_BODY_IDX, CrankAssembly, CylinderSoA, PhysicsEngineState, PhysicsStepOutput};
pub use continuity::{ContinuityState, FixedTimestep, StateContinuityManager};
pub use rigid_body::{BodyKinematics, RigidBody2D, perp_ccw, rotate_vec2};
pub use rotary::{
    CHAMBER_POLY_MAX, CNC_FLANK_POINTS, HOUSING_ARC_SEGMENTS, RotaryGeometry,
    analytical_epitrochoid_area, analytical_wankel_swept_volume_m3, epitrochoid_point,
    shoelace_area,
};
pub use solver::{
    AnalyticalSliderCrank, ConstraintDesc, GROUND_BODY, JacobianRow, JacobianSolver, MAX_BODIES,
    MAX_CONSTRAINTS, Rk4Integrator, SolverMetrics, analytical_slider_crank,
};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::{
        BankConfig, CrankPlane, EngineConfig, EngineLayout, InductionConfig, PhysicsOverrides,
        RadialConfig, RotaryConfig, ValvetrainConfig, VehicleConfig,
    };
    use crate::types::MAX_CYLS;
    use std::f64::consts::PI;

    fn make_base_piston_config(name: &str, banks: Vec<BankConfig>, plane: CrankPlane) -> EngineConfig {
        EngineConfig {
            name: name.to_string(),
            layout: EngineLayout::Piston,
            stroke_mm: 86.0,
            chamber_cc: 48.0,
            redline_rpm: 8500.0,
            idle_rpm: 900.0,
            banks,
            firing_order: None,
            crank_plane: plane,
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
    fn piston_kinematics_volume_accuracy_across_720_deg() {
        let configs = [
            make_base_piston_config(
                "I4",
                vec![BankConfig {
                    id: "main".into(),
                    angle_deg: 0.0,
                    bore_mm: 86.0,
                    cyls: 4,
                    rod_journal_offset_deg: None,
                }],
                CrankPlane::EvenFire,
            ),
            make_base_piston_config(
                "V8 CrossPlane",
                vec![
                    BankConfig {
                        id: "left".into(),
                        angle_deg: -45.0,
                        bore_mm: 92.0,
                        cyls: 4,
                        rod_journal_offset_deg: None,
                    },
                    BankConfig {
                        id: "right".into(),
                        angle_deg: 45.0,
                        bore_mm: 92.0,
                        cyls: 4,
                        rod_journal_offset_deg: None,
                    },
                ],
                CrankPlane::CrossPlane,
            ),
            make_base_piston_config(
                "Boxer 4",
                vec![
                    BankConfig {
                        id: "left".into(),
                        angle_deg: -90.0,
                        bore_mm: 99.5,
                        cyls: 2,
                        rod_journal_offset_deg: Some(0.0),
                    },
                    BankConfig {
                        id: "right".into(),
                        angle_deg: 90.0,
                        bore_mm: 99.5,
                        cyls: 2,
                        rod_journal_offset_deg: Some(180.0),
                    },
                ],
                CrankPlane::FlatPlane,
            ),
        ];

        for cfg in &configs {
            let derived = cfg.auto_physics();
            let mut state = PhysicsEngineState::new(cfg, &derived);
            // Spin up cleanly via continuity to 3,600 RPM (~377 rad/s) and run through > 720 degrees.
            let omega_init = 3600.0 * (2.0 * PI / 60.0);
            state.project_kinematics_from_crank(0.0, omega_init);

            let dt = 1.0 / 30_000.0;
            let torques = [0.0_f64; MAX_CYLS];
            let mut max_rel_err = 0.0_f64;
            let mut max_constraint_err = 0.0_f64;

            // 720 deg at 3600 RPM takes 1/30 s = 1000 steps at 30 kHz.
            for _ in 0..1050 {
                let out = state.step(dt, &torques, 0.0, false, 250.0, 0.0);
                assert!(out.rpm.is_finite());
                assert_eq!(out.nan_clamped_count, 0);
                max_constraint_err = max_constraint_err.max(out.max_constraint_error);

                let theta = state.crank_angle_rad();
                for c in 0..state.cyl_count() {
                    let v_sim = state.cylinder_volume_m3(c);
                    let v_ana = state.analytical_piston_volume_m3(c, theta);
                    let rel_err = (v_sim - v_ana).abs() / v_ana.max(1e-9);
                    max_rel_err = max_rel_err.max(rel_err);
                }
            }

            assert!(
                max_rel_err < 0.001,
                "{}: max relative volume error {} >= 0.1%",
                cfg.name,
                max_rel_err
            );
            assert!(
                max_constraint_err < 1e-4,
                "{}: constraint drift {} too high",
                cfg.name,
                max_constraint_err
            );
        }

        // Cross-check fill_cylinder_kinematics output on V8.
        let derived = configs[1].auto_physics();
        let state = PhysicsEngineState::new(&configs[1], &derived);
        let mut tel = [crate::types::CylinderTelemetry::default(); MAX_CYLS];
        state.fill_cylinder_kinematics(&mut tel);
        assert_eq!(tel[0].bank_idx, 0);
        assert_eq!(tel[4].bank_idx, 1);
        assert!((tel[0].bank_angle_rad - (-45.0_f32.to_radians())).abs() < 1e-5);
        assert!((tel[4].bank_angle_rad - (45.0_f32.to_radians())).abs() < 1e-5);
    }

    #[test]
    fn radial_master_and_slave_links_stay_constrained() {
        let mut cfg = make_base_piston_config(
            "Radial 5",
            vec![BankConfig {
                id: "radial".into(),
                angle_deg: 0.0,
                bore_mm: 95.0,
                cyls: 5,
                rod_journal_offset_deg: None,
            }],
            CrankPlane::RadialMaster,
        );
        cfg.layout = EngineLayout::Radial;
        cfg.stroke_mm = 100.0;
        cfg.radial = Some(RadialConfig {
            master_rod_cyl: 0,
            link_pin_radius_mm: 34.0,
        });

        let derived = cfg.auto_physics();
        let mut state = PhysicsEngineState::new(&cfg, &derived);
        let omega = 3000.0 * (2.0 * PI / 60.0);
        state.project_kinematics_from_crank(0.0, omega);

        let dt = 1.0 / 24_000.0;
        let torques = [8.0, 8.0, 8.0, 8.0, 8.0];
        let mut max_err = 0.0_f64;
        for _ in 0..1000 {
            let out = state.step(dt, &torques, 5.0, false, 250.0, 0.5);
            assert!(out.rpm.is_finite() && out.rpm > 1000.0);
            assert_eq!(out.nan_clamped_count, 0);
            max_err = max_err.max(out.max_constraint_error);
        }
        assert!(max_err < 1e-4, "radial max constraint error {}", max_err);
    }

    #[test]
    fn rotary_shoelace_three_chamber_volume_conserved_across_1080_deg() {
        let mut cfg = make_base_piston_config("13B Rotary", vec![], CrankPlane::Rotary2to3);
        cfg.layout = EngineLayout::Rotary;
        cfg.chamber_cc = 65.0;
        cfg.redline_rpm = 9500.0;
        cfg.rotary = Some(RotaryConfig {
            rotor_count: 2,
            eccentricity_mm: 15.0,
            generating_radius_mm: 105.0,
            rotor_width_mm: 80.0,
            ..Default::default()
        });

        let derived = cfg.auto_physics();
        let mut state = PhysicsEngineState::new(&cfg, &derived);

        // Run a full 1080-degree (6*PI) eccentric rotation at 6,000 RPM via RK4 + 1:3 Jacobian.
        let omega = 6000.0 * (2.0 * PI / 60.0);
        state.project_kinematics_from_crank(0.0, omega);

        let dt = 1.0 / 30_000.0;
        let torques = [0.0; 2];
        let vols0 = state.rotary_chamber_volumes_m3(0);
        let baseline_sum = vols0[0] + vols0[1] + vols0[2];
        assert!(baseline_sum > 1e-4);

        let mut max_rel_sum_err = 0.0_f64;
        let mut min_ch0 = f64::INFINITY;
        let mut max_ch0 = 0.0_f64;
        let mut max_gear_err = 0.0_f64;

        // 1080 deg = 3 crank revs at 6000 RPM = 0.03 s = 900 steps at 30 kHz.
        for _ in 0..950 {
            let out = state.step(dt, &torques, 0.0, false, 250.0, 0.0);
            assert_eq!(out.nan_clamped_count, 0);
            assert!(out.max_constraint_error < 1e-5);

            let vols = state.rotary_chamber_volumes_m3(0);
            assert!(vols[0] > 0.0 && vols[1] > 0.0 && vols[2] > 0.0);
            let sum = vols[0] + vols[1] + vols[2];
            let rel_err = (sum - baseline_sum).abs() / baseline_sum;
            max_rel_sum_err = max_rel_sum_err.max(rel_err);

            min_ch0 = min_ch0.min(vols[0]);
            max_ch0 = max_ch0.max(vols[0]);

            // Verify 1:3 eccentric-to-rotor angle ratio directly on bodies.
            let expected_rotor = (state.total_crank_angle_rad() / 3.0).rem_euclid(2.0 * PI);
            let actual_rotor = state.rotary_rotor_angle_rad().rem_euclid(2.0 * PI);
            let diff = ((actual_rotor - expected_rotor + PI).rem_euclid(2.0 * PI)) - PI;
            max_gear_err = max_gear_err.max(diff.abs());
        }

        assert!(
            max_rel_sum_err < 0.001,
            "Rotary 3-chamber sum drift {} >= 0.1%",
            max_rel_sum_err
        );
        assert!(max_ch0 > min_ch0 * 3.0, "Swept ratio too small");
        assert!(max_gear_err < 1e-4, "1:3 gear error {}", max_gear_err);
    }

    #[test]
    fn high_rpm_12000_and_60_cylinder_stability() {
        // W60: 4 banks x 15 cylinders = 60 cylinders.
        let mut cfg = make_base_piston_config(
            "W60 Extreme",
            vec![
                BankConfig {
                    id: "b0".into(),
                    angle_deg: -67.5,
                    bore_mm: 72.0,
                    cyls: 15,
                    rod_journal_offset_deg: Some(0.0),
                },
                BankConfig {
                    id: "b1".into(),
                    angle_deg: -22.5,
                    bore_mm: 72.0,
                    cyls: 15,
                    rod_journal_offset_deg: Some(24.0),
                },
                BankConfig {
                    id: "b2".into(),
                    angle_deg: 22.5,
                    bore_mm: 72.0,
                    cyls: 15,
                    rod_journal_offset_deg: Some(48.0),
                },
                BankConfig {
                    id: "b3".into(),
                    angle_deg: 67.5,
                    bore_mm: 72.0,
                    cyls: 15,
                    rod_journal_offset_deg: Some(72.0),
                },
            ],
            CrankPlane::EvenFire,
        );
        cfg.stroke_mm = 68.0;
        cfg.redline_rpm = 13_000.0;
        cfg.overrides = Some(PhysicsOverrides {
            simulation_freq_hz: Some(30_000.0),
            max_sle_solver_steps: Some(128),
            ..Default::default()
        });

        let derived = cfg.auto_physics();
        assert_eq!(derived.total_cyls, 60);
        let mut state = PhysicsEngineState::new(&cfg, &derived);
        let target_rpm = 12_500.0;
        let omega = target_rpm * (2.0 * PI / 60.0);
        state.project_kinematics_from_crank(0.0, omega);

        let dt = 1.0 / derived.sim_freq_hz;
        let mut torques = [0.0_f64; 60];
        for (i, t) in torques.iter_mut().enumerate() {
            *t = if i % 4 == 0 { 12.0 } else { 2.0 };
        }

        let mut max_err = 0.0_f64;
        let mut max_res = 0.0_f64;
        let mut last_out = PhysicsStepOutput::default();
        for _ in 0..1000 {
            last_out = state.step(dt, &torques, 50.0, false, 250.0, derived.valvetrain_friction_coeff);
            assert!(last_out.rpm.is_finite());
            assert!(last_out.crank_angle_rad.is_finite());
            assert_eq!(last_out.nan_clamped_count, 0);
            max_err = max_err.max(last_out.max_constraint_error);
            max_res = max_res.max(last_out.sle_residual);
        }

        assert!(last_out.rpm > 11_000.0 && last_out.rpm < 15_000.0);
        assert!(max_err < 5e-4, "60-cyl constraint err {}", max_err);
        assert!(max_res < 1e-4, "60-cyl SLE residual {}", max_res);
    }

    #[test]
    fn state_continuity_manager_preserves_rpm_across_midrun_rebuild() {
        let cfg_i4 = make_base_piston_config(
            "I4 Base",
            vec![BankConfig {
                id: "main".into(),
                angle_deg: 0.0,
                bore_mm: 86.0,
                cyls: 4,
                rod_journal_offset_deg: None,
            }],
            CrankPlane::EvenFire,
        );
        let d_i4 = cfg_i4.auto_physics();
        let mut state = PhysicsEngineState::new(&cfg_i4, &d_i4);
        let init_omega = 4200.0 * (2.0 * PI / 60.0);
        state.project_kinematics_from_crank(1.23, init_omega);

        let dt = 1.0 / 15_000.0;
        let torques = [10.0; MAX_CYLS];
        for _ in 0..300 {
            state.step(dt, &torques, 5.0, false, 250.0, 0.5);
        }

        let pre_rpm = state.rpm();
        let pre_theta = state.crank_angle_rad();
        assert!(pre_rpm > 3000.0);

        // Hot-reload to a completely different V8 with 2x flywheel inertia & different stroke/rod.
        let mut cfg_v8 = make_base_piston_config(
            "V8 HotReload",
            vec![
                BankConfig {
                    id: "l".into(),
                    angle_deg: -45.0,
                    bore_mm: 94.0,
                    cyls: 4,
                    rod_journal_offset_deg: None,
                },
                BankConfig {
                    id: "r".into(),
                    angle_deg: 45.0,
                    bore_mm: 94.0,
                    cyls: 4,
                    rod_journal_offset_deg: None,
                },
            ],
            CrankPlane::CrossPlane,
        );
        cfg_v8.stroke_mm = 92.0;
        cfg_v8.overrides = Some(PhysicsOverrides {
            flywheel_inertia_kg_m2: Some(d_i4.crank_flywheel_inertia * 2.5),
            rod_length_mm: Some(165.0),
            ..Default::default()
        });
        let d_v8 = cfg_v8.auto_physics();

        state.rebuild_with_continuity(&cfg_v8, &d_v8);

        assert_eq!(state.cyl_count(), 8);
        assert!(
            (state.rpm() - pre_rpm).abs() < 1e-6,
            "RPM reset/jumped on rebuild: {} vs {}",
            state.rpm(),
            pre_rpm
        );
        assert!((state.crank_angle_rad() - pre_theta).abs() < 1e-6);

        // Run through the 50ms continuity parameter ramp.
        for _ in 0..1200 {
            let out = state.step(dt, &torques, 5.0, false, 250.0, 0.5);
            assert!(out.rpm.is_finite() && out.rpm > 2000.0);
            assert_eq!(out.nan_clamped_count, 0);
            assert!(out.max_constraint_error < 1e-4);
        }
        assert!(!state.continuity.active_ramp);
    }

    #[test]
    fn starter_crank_and_nan_guards_behave_safely() {
        let cfg = make_base_piston_config(
            "Single",
            vec![BankConfig {
                id: "main".into(),
                angle_deg: 0.0,
                bore_mm: 80.0,
                cyls: 1,
                rod_journal_offset_deg: None,
            }],
            CrankPlane::EvenFire,
        );
        let d = cfg.auto_physics();
        let mut state = PhysicsEngineState::new(&cfg, &d);

        // Starter engages from 0 RPM toward 250 RPM.
        let dt = 1.0 / 15_000.0;
        for _ in 0..4500 {
            state.step(dt, &[0.0], 0.0, true, 250.0, 0.4);
        }
        assert!(state.rpm() > 180.0 && state.rpm() <= 270.0, "rpm={}", state.rpm());

        // Inject NaN continuity and NaN torque; engine must guard cleanly without NaN output.
        let bad_cont = ContinuityState {
            crank_angle_rad: f64::NAN,
            crank_omega_rad_s: f64::INFINITY,
            rotary_angle_rad: f64::NAN,
            flywheel_inertia_kg_m2: -1.0,
            valid: true,
            ..Default::default()
        };
        state.apply_continuity(&bad_cont);
        let out = state.step(dt, &[f64::NAN], f64::INFINITY, false, 250.0, f64::NAN);
        assert!(out.rpm.is_finite());
        assert!(out.crank_angle_rad.is_finite());
        assert!(out.nan_clamped_count > 0);
    }

    #[test]
    fn boxer4_shared_tdc_four_stroke_phase_separation_with_user_firing_orders() {
        // Check both crank styles:
        // 1) Shared crank journals [0, 180] on b0 (+90) and b1 (-90): pairs (0, 3) & (1, 2) share TDC
        // 2) Opposed Boxer crank journals (b0 +0, b1 +180): pairs (0, 2) & (1, 3) share TDC
        let journal_configs = [
            (None, None),
            (Some(0.0), Some(180.0)),
        ];
        // Include even-fire orders, sequential user edits, adjacent shared-TDC pairs,
        // 1-based user edits, reversed orders, partial edits, and omitted firing_order.
        let user_orders: &[Option<Vec<usize>>] = &[
            None,
            Some(vec![0, 1, 3, 2]),
            Some(vec![0, 1, 2, 3]),
            Some(vec![1, 2, 3, 4]),
            Some(vec![0, 3, 1, 2]),
            Some(vec![1, 4, 2, 3]),
            Some(vec![3, 2, 0, 1]),
            Some(vec![0, 3]),
        ];

        for (j0, j1) in journal_configs {
            for order in user_orders {
                let mut cfg = make_base_piston_config(
                    "Boxer4 Phase Check",
                    vec![
                        BankConfig {
                            id: "b0".into(),
                            angle_deg: 90.0,
                            bore_mm: 99.5,
                            cyls: 2,
                            rod_journal_offset_deg: j0,
                        },
                        BankConfig {
                            id: "b1".into(),
                            angle_deg: -90.0,
                            bore_mm: 99.5,
                            cyls: 2,
                            rod_journal_offset_deg: j1,
                        },
                    ],
                    CrankPlane::EvenFire,
                );
                cfg.firing_order = order.clone();

                let derived = cfg.auto_physics();
                let mut state = PhysicsEngineState::new(&cfg, &derived);
                state.project_kinematics_from_crank(0.0, 0.0);

                // Compute firing TDC crank angle in [0, 720) deg for each cylinder.
                let mut firing_tdc_deg = [0.0_f64; 4];
                for c in 0..4 {
                    let cyc0 = state.cylinder_cycle_angle_rad(c).to_degrees();
                    firing_tdc_deg[c] = (720.0 - cyc0).rem_euclid(720.0);
                    // At its firing TDC, piston c must actually be at minimum volume (TDC).
                    let tdc_rad = firing_tdc_deg[c].to_radians();
                    let v_tdc = state.analytical_piston_volume_m3(c, tdc_rad);
                    let v_min = state.soa.clearance_vol_m3[c];
                    assert!(
                        (v_tdc - v_min).abs() < 1e-8,
                        "order={order:?}, cyl={c} firing angle {} not at mechanical TDC (v={v_tdc} vs {v_min})",
                        firing_tdc_deg[c]
                    );
                }

                // All 4 cylinders must have distinct 4-stroke firing TDCs separated by >= 179 deg
                // (never two cylinders compressing & firing together!).
                for i in 0..4 {
                    for j in (i + 1)..4 {
                        let d = (firing_tdc_deg[i] - firing_tdc_deg[j]).rem_euclid(720.0);
                        let sep = d.min(720.0 - d);
                        assert!(
                            sep >= 179.0,
                            "journals=({j0:?},{j1:?}), order={order:?}: cyls {i} & {j} collide at {:?} deg",
                            firing_tdc_deg
                        );
                    }
                }
            }
        }

        // Specifically assert EJ25 preset firing order produces exact 90 -> 270 -> 450 -> 630 even-fire.
        let mut ej25 = make_base_piston_config(
            "EJ25 Even Fire",
            vec![
                BankConfig {
                    id: "b0".into(),
                    angle_deg: 90.0,
                    bore_mm: 99.5,
                    cyls: 2,
                    rod_journal_offset_deg: Some(0.0),
                },
                BankConfig {
                    id: "b1".into(),
                    angle_deg: -90.0,
                    bore_mm: 99.5,
                    cyls: 2,
                    rod_journal_offset_deg: Some(180.0),
                },
            ],
            CrankPlane::EvenFire,
        );
        ej25.firing_order = Some(vec![0, 1, 2, 3]);
        let ej25_state = PhysicsEngineState::new(&ej25, &ej25.auto_physics());
        let expected = [90.0, 270.0, 450.0, 630.0];
        for (c, exp_deg) in expected.into_iter().enumerate() {
            let cyc0 = ej25_state.cylinder_cycle_angle_rad(c).to_degrees();
            let tdc_deg = (720.0 - cyc0).rem_euclid(720.0);
            assert!(
                (tdc_deg - exp_deg).abs() < 1e-6,
                "EJ25 cyl {c} expected firing TDC {exp_deg} deg, got {tdc_deg} deg"
            );
        }
    }

    #[test]
    fn constraint_error_and_nan_safety_at_10500_hz_v8_and_60cyl() {
        assert_eq!(PhysicsEngineState::substep_count_for_dt(1.0 / 10_000.0), 1);
        assert_eq!(PhysicsEngineState::substep_count_for_dt(1.0 / 10_500.0), 1);
        assert_eq!(PhysicsEngineState::substep_count_for_dt(1.0 / 10_875.0), 1);
        assert_eq!(PhysicsEngineState::substep_count_for_dt(1.0 / 30_000.0), 1);
        assert_eq!(PhysicsEngineState::substep_count_for_dt(1.0 / 9_999.0), 2);
        assert_eq!(PhysicsEngineState::substep_count_for_dt(1.0 / 5_000.0), 2);

        let mut v8 = make_base_piston_config(
            "V8 10.5kHz",
            vec![
                BankConfig {
                    id: "b0".into(),
                    angle_deg: -45.0,
                    bore_mm: 93.0,
                    cyls: 4,
                    rod_journal_offset_deg: None,
                },
                BankConfig {
                    id: "b1".into(),
                    angle_deg: 45.0,
                    bore_mm: 93.0,
                    cyls: 4,
                    rod_journal_offset_deg: None,
                },
            ],
            CrankPlane::CrossPlane,
        );
        v8.stroke_mm = 92.5;
        v8.chamber_cc = 57.1;
        v8.redline_rpm = 7500.0;
        v8.firing_order = Some(vec![0, 4, 3, 7, 5, 2, 6, 1]);

        let w60_angles = [-75.0, -45.0, -15.0, 15.0, 45.0, 75.0];
        let mut w60 = make_base_piston_config(
            "W60 10.5kHz",
            w60_angles
                .into_iter()
                .enumerate()
                .map(|(i, angle_deg)| BankConfig {
                    id: format!("b{i}"),
                    angle_deg,
                    bore_mm: 86.0,
                    cyls: 10,
                    rod_journal_offset_deg: None,
                })
                .collect(),
            CrankPlane::EvenFire,
        );
        w60.stroke_mm = 86.0;
        w60.chamber_cc = 50.0;
        w60.redline_rpm = 6500.0;

        let cases = [(&v8, 7_500.0_f64), (&w60, 6_500.0_f64)];
        let dt = 1.0 / 10_500.0;
        let n_steps = 10_500usize;
        let mut torques = [0.0_f64; MAX_CYLS];
        for (i, t) in torques.iter_mut().enumerate() {
            *t = if i % 2 == 0 { 18.0 } else { 4.0 };
        }

        for (cfg, init_rpm) in cases {
            let derived = cfg.auto_physics();
            let mut state = PhysicsEngineState::new(cfg, &derived);
            state.project_kinematics_from_crank(0.0, init_rpm * (2.0 * PI / 60.0));

            let mut max_err = 0.0_f64;
            let mut max_res = 0.0_f64;
            let mut max_rel_vol_err = 0.0_f64;
            let t0 = std::time::Instant::now();
            for _ in 0..n_steps {
                let out = state.step(
                    dt,
                    &torques[..derived.total_cyls],
                    25.0,
                    false,
                    250.0,
                    derived.valvetrain_friction_coeff,
                );
                assert!(out.rpm.is_finite() && out.rpm > 1000.0, "{}: rpm={}", cfg.name, out.rpm);
                assert!(out.crank_angle_rad.is_finite());
                assert!(out.sle_residual.is_finite());
                assert_eq!(out.nan_clamped_count, 0, "{}: unexpected NaN clamp", cfg.name);
                max_err = max_err.max(out.max_constraint_error);
                max_res = max_res.max(out.sle_residual);

                let theta = state.crank_angle_rad();
                for c in 0..state.cyl_count() {
                    let v_sim = state.cylinder_volume_m3(c);
                    let v_ana = state.analytical_piston_volume_m3(c, theta);
                    max_rel_vol_err = max_rel_vol_err.max((v_sim - v_ana).abs() / v_ana.max(1e-9));
                }
            }
            let elapsed = t0.elapsed();
            let us_per_step = (elapsed.as_secs_f64() * 1e6) / n_steps as f64;
            println!(
                "{}: {} steps (1.0s sim @ 10.5 kHz) in {:.3} ms ({:.2} us/step), max_err={:.3e}, max_res={:.3e}, max_vol_rel_err={:.3e}",
                cfg.name,
                n_steps,
                elapsed.as_secs_f64() * 1e3,
                us_per_step,
                max_err,
                max_res,
                max_rel_vol_err
            );

            assert!(
                max_err < 1e-4,
                "{} at 10.5 kHz: constraint error {} >= 1e-4",
                cfg.name,
                max_err
            );
            assert!(
                max_res < 1e-4,
                "{} at 10.5 kHz: SLE residual {} >= 1e-4",
                cfg.name,
                max_res
            );
            assert!(
                max_rel_vol_err < 0.001,
                "{} at 10.5 kHz: relative volume error {} >= 0.1%",
                cfg.name,
                max_rel_vol_err
            );

            // Also verify coarser external dt > 100 us still sub-steps cleanly.
            let coarse_dt = 1.0 / 5_000.0;
            for _ in 0..200 {
                let out = state.step(
                    coarse_dt,
                    &torques[..derived.total_cyls],
                    25.0,
                    false,
                    250.0,
                    derived.valvetrain_friction_coeff,
                );
                assert!(out.rpm.is_finite());
                assert_eq!(out.nan_clamped_count, 0);
                assert!(
                    out.max_constraint_error < 1e-4,
                    "{} at 5 kHz coarse step: err {}",
                    cfg.name,
                    out.max_constraint_error
                );
            }
        }
    }
}
