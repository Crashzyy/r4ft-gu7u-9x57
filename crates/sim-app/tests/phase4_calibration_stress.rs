use std::path::PathBuf;
use std::time::Instant;

use egui::{Pos2, Rect, Vec2};
use sim_app::app::{palette_from_theme, studio_3d_palette_from_theme};
use sim_app::assets::{
    load_cam_profiles, load_engine_config, load_head_flow_tables, resolve_assets_dir,
};
use sim_app::audio::sfx_sampler::{SfxBank, SfxMixParams, SfxSampler};
use sim_app::audio::{AudioDspProcessor, AudioEngine, EnvIrPreset};
use sim_app::designer::{
    DesignerTab, DesignerViewportTab, EngineDesignerState, draw_engine_designer_screen,
};
use sim_app::renderer_2d::Engine2DRenderer;
use sim_app::studio_3d::{PipeEditTarget, Studio3DState, draw_studio_3d_viewport};
use sim_app::theme::UiTheme;
use sim_app::ui::{Screen1UiState, Screen1ViewMode, draw_classic_simulator_screen};
use sim_core::fluid::PipeMesh3DTo1D;
use sim_core::{
    AcousticSampleFrame, ControlCommand, EngineConfig, ExhaustTopology, MAX_CYLS, PlenumShape,
    SimulationEngine, TelemetrySnapshot,
};

const ALL_8_PRESETS: [&str; 8] = [
    "moto_155_sohc_vva.json",
    "moto_250_single_dohc.json",
    "moto_1000_i4_superbike.json",
    "car_v8_xpipe.json",
    "car_boxer_ej25_turbo.json",
    "car_v8_twinturbo_dct.json",
    "car_rotary_2rotor.json",
    "car_60cyl_stress.json",
];

const ALL_DESIGNER_TABS: [DesignerTab; 6] = [
    DesignerTab::MesinSilinder,
    DesignerTab::KepalaValve,
    DesignerTab::InduksiTurbo,
    DesignerTab::IntakeKnalpot3D,
    DesignerTab::BensinApi,
    DesignerTab::KendaraanTransmisi,
];

const ALL_VIEW_MODES: [Screen1ViewMode; 3] = [
    Screen1ViewMode::ThreeView,
    Screen1ViewMode::EngineOnly,
    Screen1ViewMode::SplitEngineGauge,
];

// -0.5 dBFS in linear amplitude = 10^(-0.5 / 20) = 0.944060876...
const MAX_PEAK_CEILING_LINEAR: f32 = 0.9441;
const AUDIO_SAMPLE_RATE_HZ: u32 = 48_000;
const FRAMES_PER_60HZ_TICK: usize = 800; // 48_000 / 60

#[inline(never)]
fn measure_offline_audio_energy(
    assets_dir: &std::path::Path,
    snap: &TelemetrySnapshot,
    zero_aero_noise: bool,
) -> f32 {
    let (mut audio, mut prod, cons) = AudioEngine::new_offline(assets_dir, AUDIO_SAMPLE_RATE_HZ);
    let mut cons = cons.unwrap();
    let ctrl = audio.control();
    ctrl.set_master_volume(1.0);
    if zero_aero_noise {
        ctrl.set_lf_noise_level(0.0);
        ctrl.set_hf_noise_level(0.0);
    }
    ctrl.update_from_snapshot(snap, 0.0);
    for _ in 0..1024 {
        let _ = prod.push(AcousticSampleFrame::default());
    }
    let mut buf = vec![0.0_f32; 2048];
    audio.render_offline_block(&mut cons, &mut buf);
    buf.iter().map(|x| x * x).sum()
}

fn load_preset(assets_dir: &std::path::Path, file_name: &str) -> EngineConfig {
    let path = assets_dir.join("engines").join(file_name);
    let cfg = load_engine_config(&path)
        .unwrap_or_else(|e| panic!("failed to load preset {file_name}: {e}"));
    cfg.validate()
        .unwrap_or_else(|e| panic!("preset {file_name} failed validation: {e}"));
    cfg
}

fn default_screen_raw_input(width: f32, height: f32) -> egui::RawInput {
    egui::RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(width, height))),
        ..Default::default()
    }
}

fn drain_textures_delta(ctx: &egui::Context, out: &mut egui::FullOutput) {
    out.textures_delta.clear();
    ctx.tex_manager().write().take_delta().clear();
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

fn assert_output_shapes_finite(out: &egui::FullOutput, context_label: &str) {
    assert!(
        !out.shapes.is_empty(),
        "{context_label}: headless egui output must emit paint shapes"
    );
    for clipped in &out.shapes {
        assert!(clipped.clip_rect.min.is_finite() && clipped.clip_rect.max.is_finite());
        assert_shape_finite(&clipped.shape);
    }
}

fn assert_snapshot_strictly_finite(snap: &TelemetrySnapshot, label: &str) {
    assert_eq!(
        snap.warning_nan_clamped, 0,
        "{label}: expected zero warning_nan_clamped, got {}",
        snap.warning_nan_clamped
    );
    assert!(snap.disp_cc.is_finite(), "{label}: disp_cc non-finite");
    assert!(snap.disp_ci.is_finite(), "{label}: disp_ci non-finite");
    assert!(snap.rpm.is_finite(), "{label}: rpm non-finite");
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
    assert!(snap.brake_pct.is_finite());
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

    for (idx, cyl) in snap.cyls[..snap.cyl_count.min(MAX_CYLS)].iter().enumerate() {
        assert!(cyl.bank_angle_rad.is_finite(), "{label} cyl {idx}");
        assert!(cyl.crank_pin_x.is_finite(), "{label} cyl {idx}");
        assert!(cyl.crank_pin_y.is_finite(), "{label} cyl {idx}");
        assert!(cyl.wrist_y.is_finite(), "{label} cyl {idx}");
        assert!(cyl.intake_lift_mm.is_finite(), "{label} cyl {idx}");
        assert!(cyl.exhaust_lift_mm.is_finite(), "{label} cyl {idx}");
        assert!(cyl.cam_angle_rad.is_finite(), "{label} cyl {idx}");
        assert!(cyl.intake_cam_angle_rad.is_finite(), "{label} cyl {idx}");
        assert!(cyl.exhaust_cam_angle_rad.is_finite(), "{label} cyl {idx}");
        assert!(cyl.chamber_pressure_bar.is_finite(), "{label} cyl {idx}");
        assert!(cyl.chamber_temp_k.is_finite(), "{label} cyl {idx}");
        assert!(cyl.combustion_glow.is_finite(), "{label} cyl {idx}");
        assert!(cyl.afr.is_finite(), "{label} cyl {idx}");
        assert!(cyl.exhaust_pulse_pa.is_finite(), "{label} cyl {idx}");
    }

    for &v in &snap.main_waveform {
        assert!(v.is_finite(), "{label}: main_waveform non-finite");
    }
    for ch in &snap.sub_waveforms {
        for &v in ch {
            assert!(v.is_finite(), "{label}: sub_waveforms non-finite");
        }
    }
}

fn compute_pipe_metrics_bar(
    cfg: &EngineConfig,
    editing_exhaust: bool,
) -> (f64, f64, usize, f64, f64, f64) {
    let metrics = if editing_exhaust {
        let parallel = if matches!(
            cfg.exhaust_topology,
            ExhaustTopology::TrueDual | ExhaustTopology::HPipe | ExhaustTopology::XPipe
        ) {
            2
        } else {
            1
        };
        PipeMesh3DTo1D::analyze(&cfg.exhaust_nodes, 400.0, parallel)
    } else {
        let parallel = if cfg.induction.plenum_shape == PlenumShape::DualPlane {
            2
        } else {
            1
        };
        PipeMesh3DTo1D::analyze(&cfg.intake_nodes, 360.0, parallel)
    };
    (
        metrics.total_length_mm,
        metrics.internal_volume_liters,
        metrics.cell_count_1d,
        metrics.max_bend_angle_deg,
        metrics.bend_loss_k,
        metrics.helmholtz_ram_rpm,
    )
}

#[derive(Debug, Default)]
struct AudioStatsAccumulator {
    max_abs: f32,
    sum_sq: f64,
    samples: usize,
}

impl AudioStatsAccumulator {
    fn observe_stereo(&mut self, buf: &[f32], context: &str) {
        for &s in buf {
            assert!(
                s.is_finite() && !s.is_nan(),
                "{context}: non-finite stereo sample {s}"
            );
            let a = s.abs();
            if a > self.max_abs {
                self.max_abs = a;
            }
            assert!(
                a <= MAX_PEAK_CEILING_LINEAR,
                "{context}: sample {s} exceeded -0.5 dBFS ceiling ({MAX_PEAK_CEILING_LINEAR})"
            );
            self.sum_sq += (s as f64) * (s as f64);
            self.samples += 1;
        }
    }

    fn peak_dbfs(&self) -> f32 {
        if self.max_abs > 1e-6 {
            20.0 * self.max_abs.log10()
        } else {
            -120.0
        }
    }

    fn rms(&self) -> f32 {
        if self.samples == 0 {
            0.0
        } else {
            (self.sum_sq / self.samples as f64).sqrt() as f32
        }
    }
}

struct OfflineAudioRig {
    audio: AudioEngine,
    producer: rtrb::Producer<AcousticSampleFrame>,
    consumer: rtrb::Consumer<AcousticSampleFrame>,
    stereo_buf: Vec<f32>,
    acc: AudioStatsAccumulator,
}

impl OfflineAudioRig {
    fn new(assets_dir: &std::path::Path, volume: f32) -> Self {
        let (audio, producer, maybe_cons) =
            AudioEngine::new_offline(assets_dir, AUDIO_SAMPLE_RATE_HZ);
        let consumer = maybe_cons.expect("offline audio engine must return consumer");
        let ctrl = audio.control();
        ctrl.set_env_ir(EnvIrPreset::DynoRoom);
        ctrl.set_master_volume(volume);
        ctrl.set_muted(false);
        Self {
            audio,
            producer,
            consumer,
            stereo_buf: vec![0.0_f32; FRAMES_PER_60HZ_TICK * 2],
            acc: AudioStatsAccumulator::default(),
        }
    }

    fn prefill_crank(&mut self, sim: &mut SimulationEngine, snap: &mut TelemetrySnapshot) {
        for _ in 0..3 {
            sim.step_frame(1.0 / 60.0, |frame, _| {
                let _ = self.producer.push(frame);
            });
        }
        sim.build_snapshot(snap);
        self.audio
            .control()
            .update_from_snapshot(snap, sim.drivetrain.transmission.gear_whine_level);
    }

    fn step_and_render(
        &mut self,
        sim: &mut SimulationEngine,
        snap: &mut TelemetrySnapshot,
        ticks_60hz: usize,
        context: &str,
    ) {
        let ctrl = self.audio.control();
        for _ in 0..ticks_60hz {
            sim.step_frame(1.0 / 60.0, |frame, _| {
                let _ = self.producer.push(frame);
            });
            sim.build_snapshot(snap);
            ctrl.update_from_snapshot(snap, sim.drivetrain.transmission.gear_whine_level);
            self.audio
                .render_offline_block(&mut self.consumer, &mut self.stereo_buf);
            self.acc.observe_stereo(&self.stereo_buf, context);
        }
    }
}

fn step_substep_duration(sim: &mut SimulationEngine, seconds: f64, dt: f64) -> TelemetrySnapshot {
    let steps = (seconds / dt).round() as usize;
    for _ in 0..steps {
        let sample = sim.step_substep(dt);
        assert!(sample.exhaust_sample.is_finite());
        assert!(sample.intake_sample.is_finite());
        assert!(sample.mechanical_sample.is_finite());
        assert!(sample.mixed_sample.is_finite());
    }
    let mut snap = TelemetrySnapshot::default();
    sim.build_snapshot(&mut snap);
    assert_eq!(snap.warning_nan_clamped, 0);
    snap
}

#[test]
fn release_all_8_presets_audio_peak_zero_underrun_and_ui_modes() {
    let assets_dir: PathBuf = resolve_assets_dir();
    assert!(
        AudioDspProcessor::try_new(&assets_dir, AUDIO_SAMPLE_RATE_HZ).is_ok(),
        "real audio manifest, IR WAVs, and SFX WAVs must load from assets/"
    );

    let cam_profiles = load_cam_profiles(&assets_dir);
    let head_flows = load_head_flow_tables(&assets_dir);
    let theme = UiTheme::default_classic_black();
    let palette_2d = palette_from_theme(&theme);
    let studio_palette = studio_3d_palette_from_theme(&theme);
    let preset_names: Vec<String> = ALL_8_PRESETS.iter().map(|s| (*s).to_owned()).collect();
    let theme_names = vec![theme.name.clone()];

    for (preset_idx, preset_file) in ALL_8_PRESETS.iter().enumerate() {
        let cfg = load_preset(&assets_dir, preset_file);
        let mut sim = Box::new(SimulationEngine::new(cfg.clone()));
        let mut rig = OfflineAudioRig::new(&assets_dir, 1.0);
        let mut snap = TelemetrySnapshot::default();

        // Pre-fill 50 ms (3 ticks at 60 Hz) of cranking acoustic frames so the cubic
        // resampler primes cleanly at the exact sim_freq_hz with zero buffer underruns.
        sim.apply_command(ControlCommand::SetIgnition(true));
        sim.apply_command(ControlCommand::SetStarter(true));
        rig.prefill_crank(&mut sim, &mut snap);

        // Phase 1: Crank (~0.35s)
        rig.step_and_render(&mut sim, &mut snap, 21, preset_file);
        assert!(
            snap.rpm > 100.0,
            "{preset_file}: failed to crank on starter (rpm={})",
            snap.rpm
        );

        // Phase 2: Idle (~0.35s)
        sim.apply_command(ControlCommand::SetStarter(false));
        sim.apply_command(ControlCommand::SetThrottle(0.0));
        rig.step_and_render(&mut sim, &mut snap, 21, preset_file);

        // Phase 3: WOT 90% (~0.55s)
        sim.apply_command(ControlCommand::SetThrottle(90.0));
        rig.step_and_render(&mut sim, &mut snap, 33, preset_file);

        assert_snapshot_strictly_finite(&snap, preset_file);
        assert!(
            snap.rpm > 350.0,
            "{preset_file}: expected running RPM under WOT, got {}",
            snap.rpm
        );

        let rms = rig.acc.rms();
        let peak_dbfs = rig.acc.peak_dbfs();
        let diag = rig.audio.diagnostics();
        assert!(
            rms > 1e-5,
            "{preset_file}: stereo acoustic RMS too low ({rms})"
        );
        assert!(
            rig.acc.max_abs <= MAX_PEAK_CEILING_LINEAR && peak_dbfs < -0.5,
            "{preset_file}: stereo peak exceeded -0.5 dBFS (max_abs={}, peak_dbfs={peak_dbfs:.3})",
            rig.acc.max_abs
        );
        assert!(
            diag.peak_dbfs < -0.5,
            "{preset_file}: diagnostics peak_dbfs exceeded -0.5 dBFS ({:.3})",
            diag.peak_dbfs
        );
        assert_eq!(
            diag.underruns, 0,
            "{preset_file}: expected 0 audio underruns, got {}",
            diag.underruns
        );

        println!(
            "[PRESET {preset_file}] cyls={} rpm={:.1} peak_dbfs={:.3} max_abs={:.5} rms={:.5} underruns={} nan_clamped={}",
            snap.cyl_count,
            snap.rpm,
            peak_dbfs,
            rig.acc.max_abs,
            rms,
            diag.underruns,
            snap.warning_nan_clamped
        );

        // Headless UI Rendering: Screen 1 (all 3 view modes + Engine2DRenderer) & Screen 2 (all 5 tabs + 3D Studio + 2D cutaway)
        let ctx = egui::Context::default();
        theme.apply_to_egui(&ctx);
        let mut renderer_2d = Engine2DRenderer::new(assets_dir.clone());
        renderer_2d.ensure_textures(&ctx);

        let mut ui_state = Screen1UiState {
            selected_preset_idx: preset_idx,
            ..Default::default()
        };
        let audio_stats = (diag.underruns, diag.peak_dbfs, diag.is_live_device);

        for mode in ALL_VIEW_MODES {
            ui_state.view_mode = mode;
            let mut out = ctx.run_ui(default_screen_raw_input(1440.0, 900.0), |ui| {
                draw_classic_simulator_screen(
                    ui,
                    &mut ui_state,
                    &snap,
                    Some(&cfg),
                    &theme,
                    &preset_names,
                    &theme_names,
                    audio_stats,
                    |canvas_ui, rect, zoom| {
                        renderer_2d.render(canvas_ui, rect, &snap, Some(&cfg), &palette_2d, zoom);
                    },
                );
            });
            assert_output_shapes_finite(&out, &format!("{preset_file} Screen1::{mode:?}"));
            drain_textures_delta(&ctx, &mut out);
        }

        let mut designer_state = EngineDesignerState::from_config(cfg.clone(), Some(preset_file));
        let mut studio_state = Studio3DState::default();
        let ex_metrics = PipeMesh3DTo1D::analyze(&cfg.exhaust_nodes, 400.0, 1);
        let in_metrics = PipeMesh3DTo1D::analyze(&cfg.intake_nodes, 360.0, 1);
        assert!(ex_metrics.total_length_mm.is_finite() && ex_metrics.internal_volume_liters.is_finite());
        assert!(in_metrics.total_length_mm.is_finite() && in_metrics.helmholtz_ram_rpm.is_finite());

        for (tab_idx, tab) in ALL_DESIGNER_TABS.iter().enumerate() {
            designer_state.active_tab = *tab;
            designer_state.viewport_tab = if tab_idx % 2 == 0 {
                DesignerViewportTab::PipeStudio3D
            } else {
                DesignerViewportTab::PistonCutaway2D
            };
            let metrics_bar =
                compute_pipe_metrics_bar(&designer_state.draft_config, designer_state.editing_exhaust_target);
            let mut out = ctx.run_ui(default_screen_raw_input(1440.0, 900.0), |ui| {
                draw_engine_designer_screen(
                    ui,
                    &mut designer_state,
                    &snap,
                    &theme,
                    &cam_profiles,
                    &head_flows,
                    &preset_names,
                    &theme_names,
                    preset_idx,
                    0,
                    metrics_bar,
                    |vp_ui, rect, vp_tab, draft_cfg| match vp_tab {
                        DesignerViewportTab::PipeStudio3D => {
                            let s_out = draw_studio_3d_viewport(
                                vp_ui,
                                rect,
                                &mut studio_state,
                                draft_cfg,
                                &studio_palette,
                            );
                            assert!(!s_out.modified);
                        }
                        DesignerViewportTab::PistonCutaway2D => {
                            renderer_2d.render(
                                vp_ui,
                                rect,
                                &snap,
                                Some(draft_cfg),
                                &palette_2d,
                                1.0,
                            );
                        }
                    },
                );
            });
            assert_output_shapes_finite(&out, &format!("{preset_file} Screen2::{tab:?}"));
            drain_textures_delta(&ctx, &mut out);
        }
    }
}

#[test]
fn calibration_turbo_coupling_sohc_vva_dohc_and_live_continuity() {
    let assets_dir = resolve_assets_dir();
    let dt = 1.0 / 15_000.0;

    // 1. Turbo physical coupling + AudioControlState turbo spool gating
    let cfg_ej25 = load_preset(&assets_dir, "car_boxer_ej25_turbo.json");
    let mut eng_spool = Box::new(SimulationEngine::new(cfg_ej25.clone()));
    eng_spool.apply_command(ControlCommand::SetIgnition(true));
    eng_spool.apply_command(ControlCommand::SetStarter(true));
    step_substep_duration(&mut eng_spool, 0.45, dt);
    eng_spool.apply_command(ControlCommand::SetStarter(false));
    eng_spool.apply_command(ControlCommand::SetThrottle(100.0));
    let snap_spool = step_substep_duration(&mut eng_spool, 1.25, dt);
    assert!(snap_spool.has_turbo);
    assert!(snap_spool.turbo_can_spool);
    assert!(
        snap_spool.boost_psi > 1.0,
        "EJ25 SingleMerge expected boost_psi > 1.0, got {:.3}",
        snap_spool.boost_psi
    );
    assert!(
        snap_spool.turbo_rpm > 10_000.0,
        "EJ25 SingleMerge expected turbo spool > 10k RPM, got {:.1}",
        snap_spool.turbo_rpm
    );

    // ExhaustTopology::None & Zoomies bypass turbine -> boost_psi == 0.0 and turbo_can_spool == false
    let sfx_bank = std::sync::Arc::new(SfxBank::try_load(&assets_dir).expect("SFX bank loads"));
    for open_topo in [ExhaustTopology::None, ExhaustTopology::Zoomies] {
        let mut cfg_open = cfg_ej25.clone();
        cfg_open.exhaust_topology = open_topo;
        let mut eng_open = Box::new(SimulationEngine::new(cfg_open));
        eng_open.apply_command(ControlCommand::SetIgnition(true));
        eng_open.apply_command(ControlCommand::SetStarter(true));
        step_substep_duration(&mut eng_open, 0.45, dt);
        eng_open.apply_command(ControlCommand::SetStarter(false));
        eng_open.apply_command(ControlCommand::SetThrottle(100.0));
        let snap_open = step_substep_duration(&mut eng_open, 0.85, dt);
        assert!(snap_open.has_turbo);
        assert!(
            !snap_open.turbo_can_spool,
            "turbo_can_spool must be false for {open_topo:?}"
        );
        assert_eq!(
            snap_open.boost_psi, 0.0,
            "boost_psi must be 0.0 for {open_topo:?}"
        );

        // Verify SfxSampler strictly silences turbo SFX when snap_open gates turbo_can_spool == false
        let mut sfx_open = SfxSampler::new(std::sync::Arc::clone(&sfx_bank), AUDIO_SAMPLE_RATE_HZ);
        let mut l = vec![0.0_f32; 1024];
        let mut r = vec![0.0_f32; 1024];
        let params_open = SfxMixParams {
            rpm: snap_open.rpm as f32,
            starter_on: false,
            gear_whine_level: 0.0,
            has_turbo: snap_open.has_turbo,
            turbo_can_spool: snap_open.turbo_can_spool,
            turbo_rpm: 140_000.0, // even if nonzero, turbo_can_spool=false must gate it silent
            max_turbo_rpm: snap_open.max_turbo_rpm,
            bov_flutter_seq: 3,
            ..Default::default()
        };
        sfx_open.process_block(&params_open, &mut l, &mut r);
        let open_turbo_energy: f32 = l.iter().chain(r.iter()).map(|x| x.abs()).sum();
        assert_eq!(
            open_turbo_energy, 0.0,
            "SfxSampler must emit 0.0 turbo audio when turbo_can_spool=false ({open_topo:?})"
        );
    }

    // Verify AudioControlState turbo spool gating directly through AudioEngine::new_offline
    // Feed identical zero-energy AcousticSampleFrames and identical rpm/throttle, differing ONLY
    // in turbo_can_spool + boost_psi gating via AudioControlState::update_from_snapshot.
    let mut snap_gated = snap_spool.clone();
    snap_gated.turbo_can_spool = false;
    snap_gated.boost_psi = 0.0;
    snap_gated.sfx.bov_flutter_seq = 0;

    let energy_s = measure_offline_audio_energy(&assets_dir, &snap_spool, false);
    let energy_g = measure_offline_audio_energy(&assets_dir, &snap_gated, false);
    assert!(
        energy_s > energy_g + 1.0,
        "AudioControlState turbo spool gating mismatch at WOT RPM: spool_energy={energy_s}, gated_energy={energy_g}"
    );

    // Pure isolation check: at rpm=0 (even with turbo_can_spool=true) AudioEngine emits 0.0,
    // while at rpm >= 300.0 && turbo_rpm >= 8000.0 && boost_psi >= 0.3 turbo_can_spool strictly
    // gates turbo spool SFX (> 0.05 when true, 0.0 when false).
    let mut snap_iso_zero = snap_spool.clone();
    snap_iso_zero.rpm = 0.0;
    snap_iso_zero.starter_on = false;
    snap_iso_zero.throttle_pct = 0.0;
    snap_iso_zero.engine_load_norm = 0.0;
    snap_iso_zero.sfx = Default::default();
    snap_iso_zero.sfx.bov_flutter_seq = 1;

    let mut snap_iso_on = snap_iso_zero.clone();
    snap_iso_on.rpm = snap_spool.rpm.max(300.0);
    snap_iso_on.turbo_can_spool = true;
    snap_iso_on.turbo_rpm = snap_spool.turbo_rpm.max(8_000.0);
    snap_iso_on.boost_psi = snap_spool.boost_psi.max(0.3);
    assert!(
        snap_iso_on.rpm >= 300.0
            && snap_iso_on.turbo_rpm >= 8_000.0
            && snap_iso_on.boost_psi >= 0.3
    );

    let mut snap_iso_off = snap_iso_on.clone();
    snap_iso_off.turbo_can_spool = false;
    snap_iso_off.boost_psi = 0.0;

    let iso_energy_zero = measure_offline_audio_energy(&assets_dir, &snap_iso_zero, true);
    let iso_energy_on = measure_offline_audio_energy(&assets_dir, &snap_iso_on, true);
    let iso_energy_off = measure_offline_audio_energy(&assets_dir, &snap_iso_off, true);
    assert!(
        iso_energy_zero == 0.0 && iso_energy_on > 0.05 && iso_energy_off == 0.0,
        "isolated AudioControlState turbo gate failed: zero={iso_energy_zero}, on={iso_energy_on}, off={iso_energy_off}"
    );

    // 2. SOHC 4V VVA (>7400 RPM) vs DOHC 4V higher RPM ceiling
    let cfg_sohc = load_preset(&assets_dir, "moto_155_sohc_vva.json");
    let cfg_dohc = load_preset(&assets_dir, "moto_250_single_dohc.json");
    assert!(
        cfg_dohc.redline_rpm > cfg_sohc.redline_rpm,
        "DOHC 250 redline ({}) must exceed SOHC 155 VVA redline ({})",
        cfg_dohc.redline_rpm,
        cfg_sohc.redline_rpm
    );
    assert!(
        cfg_dohc.auto_physics().valve_float_rpm > cfg_sohc.auto_physics().valve_float_rpm,
        "DOHC 250 valve_float_rpm ({}) must exceed SOHC 155 ({})",
        cfg_dohc.auto_physics().valve_float_rpm,
        cfg_sohc.auto_physics().valve_float_rpm
    );

    let mut eng_sohc = Box::new(SimulationEngine::new(cfg_sohc));
    assert!(
        eng_dohc_float_rpm(&cfg_dohc) > eng_sohc.valvetrain.controller.valve_float_rpm,
        "DOHC controller valve_float_rpm must exceed SOHC controller valve_float_rpm"
    );

    // Below 7400 RPM -> VVA disengaged
    eng_sohc.apply_command(ControlCommand::SetIgnition(true));
    eng_sohc.apply_command(ControlCommand::SetStarter(true));
    step_substep_duration(&mut eng_sohc, 0.35, dt);
    eng_sohc.apply_command(ControlCommand::SetStarter(false));
    let snap_idle_vva = step_substep_duration(&mut eng_sohc, 0.25, dt);
    assert!(snap_idle_vva.rpm < 7400.0);
    assert!(
        !snap_idle_vva.vtec_engaged,
        "VVA must remain disengaged below 7400 RPM (rpm={})",
        snap_idle_vva.rpm
    );

    // Natural WOT rev past 7400 RPM -> VVA engages cleanly
    eng_sohc.apply_command(ControlCommand::SetThrottle(100.0));
    let mut snap_vva_high = TelemetrySnapshot::default();
    for _ in 0..30 {
        snap_vva_high = step_substep_duration(&mut eng_sohc, 0.08, dt);
        if snap_vva_high.rpm >= 7600.0 && snap_vva_high.vtec_engaged {
            break;
        }
    }
    assert!(
        snap_vva_high.rpm > 7400.0 && snap_vva_high.vtec_engaged,
        "moto_155_sohc_vva VVA failed to engage above 7400 RPM (rpm={}, vtec_engaged={})",
        snap_vva_high.rpm,
        snap_vva_high.vtec_engaged
    );

    // 3. Designer live hot-reload (ControlCommand::HotReloadConfig) + 3D node movement + RPM continuity + 2-5 ms crossfade
    let cfg_v8 = load_preset(&assets_dir, "car_v8_xpipe.json");
    let mut sim_live = Box::new(SimulationEngine::new(cfg_v8.clone()));
    let mut rig_live = OfflineAudioRig::new(&assets_dir, 0.95);

    // Verify crossfade length strictly within 2..=5 ms at 48 kHz (96..=240 samples)
    let dsp_probe = AudioDspProcessor::try_new(&assets_dir, AUDIO_SAMPLE_RATE_HZ)
        .expect("AudioDspProcessor loads");
    let fade_samples = dsp_probe.limiter_fade_samples();
    let fade_ms = (fade_samples as f64) * 1000.0 / (AUDIO_SAMPLE_RATE_HZ as f64);
    assert!(
        (2.0..=5.0).contains(&fade_ms),
        "crossfade length must be 2..=5 ms, got {fade_ms:.2} ms ({fade_samples} samples)"
    );

    let mut snap_live = TelemetrySnapshot::default();

    // Pre-fill + crank + rev well past 1000 RPM
    sim_live.apply_command(ControlCommand::SetIgnition(true));
    sim_live.apply_command(ControlCommand::SetStarter(true));
    rig_live.prefill_crank(&mut sim_live, &mut snap_live);

    rig_live.step_and_render(&mut sim_live, &mut snap_live, 24, "hot_reload_crank");
    sim_live.apply_command(ControlCommand::SetStarter(false));
    sim_live.apply_command(ControlCommand::SetThrottle(75.0));
    rig_live.step_and_render(&mut sim_live, &mut snap_live, 40, "hot_reload_rev");
    assert!(
        snap_live.rpm > 1500.0,
        "expected running engine > 1500 RPM before live edit, got {}",
        snap_live.rpm
    );
    let last_pre_sample_l = rig_live.stereo_buf[rig_live.stereo_buf.len() - 2];
    let last_pre_sample_r = rig_live.stereo_buf[rig_live.stereo_buf.len() - 1];

    // Perform 3D node edit through Designer + Studio 3D viewport
    let ctx = egui::Context::default();
    let theme = UiTheme::default_classic_black();
    theme.apply_to_egui(&ctx);
    let cam_profiles = load_cam_profiles(&assets_dir);
    let head_flows = load_head_flow_tables(&assets_dir);
    let studio_pal = studio_3d_palette_from_theme(&theme);
    let mut renderer_2d = Engine2DRenderer::new(assets_dir.clone());
    let palette_2d = palette_from_theme(&theme);
    let mut designer_state = EngineDesignerState::from_config(cfg_v8.clone(), Some("car_v8_xpipe.json"));
    designer_state.active_tab = DesignerTab::IntakeKnalpot3D;
    designer_state.viewport_tab = DesignerViewportTab::PipeStudio3D;
    let mut studio_state = Studio3DState {
        target: PipeEditTarget::Exhaust,
        selected_node_idx: Some(1),
        ..Default::default()
    };

    let metrics_before = PipeMesh3DTo1D::analyze(&designer_state.draft_config.exhaust_nodes, 400.0, 2);

    // Warm one baseline Designer frame so transient cache records baseline JSON
    let p_names = vec![cfg_v8.name.clone()];
    let t_names = vec![theme.name.clone()];
    let bar_before = compute_pipe_metrics_bar(&designer_state.draft_config, true);
    let mut out0 = ctx.run_ui(default_screen_raw_input(1440.0, 900.0), |ui| {
        draw_engine_designer_screen(
            ui,
            &mut designer_state,
            &snap_live,
            &theme,
            &cam_profiles,
            &head_flows,
            &p_names,
            &t_names,
            0,
            0,
            bar_before,
            |vp_ui, rect, _vp_tab, draft_cfg| {
                draw_studio_3d_viewport(vp_ui, rect, &mut studio_state, draft_cfg, &studio_pal);
            },
        );
    });
    drain_textures_delta(&ctx, &mut out0);

    // Move 3D exhaust node in Designer draft and render Designer -> must emit apply_live_config
    designer_state.draft_config.exhaust_nodes[1].x += 0.45;
    designer_state.draft_config.exhaust_nodes[1].y += 0.28;
    designer_state.draft_config.exhaust_nodes[1].z -= 0.36;
    designer_state.dirty = true;

    let bar_after = compute_pipe_metrics_bar(&designer_state.draft_config, true);
    let mut emitted_cfg: Option<EngineConfig> = None;
    let mut out1 = ctx.run_ui(default_screen_raw_input(1440.0, 900.0), |ui| {
        let d_out = draw_engine_designer_screen(
            ui,
            &mut designer_state,
            &snap_live,
            &theme,
            &cam_profiles,
            &head_flows,
            &p_names,
            &t_names,
            0,
            0,
            bar_after,
            |vp_ui, rect, vp_tab, draft_cfg| match vp_tab {
                DesignerViewportTab::PipeStudio3D => {
                    draw_studio_3d_viewport(vp_ui, rect, &mut studio_state, draft_cfg, &studio_pal);
                }
                DesignerViewportTab::PistonCutaway2D => {
                    renderer_2d.render(vp_ui, rect, &snap_live, Some(draft_cfg), &palette_2d, 1.0);
                }
            },
        );
        emitted_cfg = d_out.apply_live_config;
    });
    assert_output_shapes_finite(&out1, "Designer 3D node movement");
    drain_textures_delta(&ctx, &mut out1);

    let live_cfg = emitted_cfg.expect("Designer must emit apply_live_config after 3D node move");
    let metrics_after = PipeMesh3DTo1D::analyze(&live_cfg.exhaust_nodes, 400.0, 2);
    assert!(
        (metrics_after.total_length_mm - metrics_before.total_length_mm).abs() > 40.0,
        "3D node movement must change 1D length: before={}, after={}",
        metrics_before.total_length_mm,
        metrics_after.total_length_mm
    );
    assert!(
        (metrics_after.internal_volume_liters - metrics_before.internal_volume_liters).abs() > 0.1,
        "3D node movement must change 1D volume"
    );
    assert!(
        (metrics_after.bend_loss_k - metrics_before.bend_loss_k).abs() > 0.01,
        "3D node movement must change bend_loss_k"
    );
    assert_ne!(metrics_after.cell_count_1d, metrics_before.cell_count_1d);

    // Apply live hot-reload + trigger 3.5 ms audio crossfade
    let ctrl_live = rig_live.audio.control();
    let prev_xfade = ctrl_live.crossfade_seq();
    sim_live.apply_command(ControlCommand::HotReloadConfig(Box::new(live_cfg)));
    ctrl_live.trigger_crossfade();
    assert!(ctrl_live.crossfade_seq() > prev_xfade);

    // Step simulation and render audio directly across the hot-reload seam
    sim_live.build_snapshot(&mut snap_live);
    assert!(
        snap_live.rpm > 1000.0,
        "RPM dropped immediately on HotReloadConfig: {}",
        snap_live.rpm
    );
    rig_live.step_and_render(&mut sim_live, &mut snap_live, 1, "hot_reload_seam");
    let seam_jump_l = (rig_live.stereo_buf[0] - last_pre_sample_l).abs();
    let seam_jump_r = (rig_live.stereo_buf[1] - last_pre_sample_r).abs();
    assert!(
        seam_jump_l < 0.20 && seam_jump_r < 0.20,
        "unexpected audio click across HotReloadConfig crossfade seam: L={seam_jump_l}, R={seam_jump_r}"
    );

    rig_live.step_and_render(&mut sim_live, &mut snap_live, 10, "hot_reload_post");
    assert!(
        snap_live.rpm > 1000.0,
        "RPM must remain > 1000 RPM across live hot-reload, got {}",
        snap_live.rpm
    );
    assert_snapshot_strictly_finite(&snap_live, "hot_reload_post");
    let diag_live = rig_live.audio.diagnostics();
    assert_eq!(diag_live.underruns, 0);
    assert!(diag_live.peak_dbfs < -0.5);

    println!(
        "[CALIBRATION] ej25_boost={:.2}psi ej25_turbo_rpm={:.0} sohc_vva_rpm={:.0}(vtec={}) v8_hot_reload_rpm={:.1} len_mm={:.1}->{:.1} fade_ms={:.2}ms seam_jump=({:.4},{:.4})",
        snap_spool.boost_psi,
        snap_spool.turbo_rpm,
        snap_vva_high.rpm,
        snap_vva_high.vtec_engaged,
        snap_live.rpm,
        metrics_before.total_length_mm,
        metrics_after.total_length_mm,
        fade_ms,
        seam_jump_l,
        seam_jump_r
    );
}

fn eng_dohc_float_rpm(cfg_dohc: &EngineConfig) -> f64 {
    let eng = SimulationEngine::new(cfg_dohc.clone());
    eng.valvetrain.controller.valve_float_rpm
}

#[test]
fn stress_test_60_cylinders_ui_60fps_budget_and_stability() {
    let assets_dir = resolve_assets_dir();
    let mut cfg = load_preset(&assets_dir, "car_60cyl_stress.json");
    assert_eq!(cfg.total_cylinders(), 60);

    let mut sim = Box::new(SimulationEngine::new(cfg.clone()));
    let mut rig = OfflineAudioRig::new(&assets_dir, 1.0);
    let mut snap = TelemetrySnapshot::default();

    // Crank + run 60-cylinder engine while collecting audio offline DSP throughput
    sim.apply_command(ControlCommand::SetIgnition(true));
    sim.apply_command(ControlCommand::SetStarter(true));
    rig.prefill_crank(&mut sim, &mut snap);

    let dsp_bench_start = Instant::now();
    rig.step_and_render(&mut sim, &mut snap, 24, "60cyl_crank");
    sim.apply_command(ControlCommand::SetStarter(false));
    sim.apply_command(ControlCommand::SetThrottle(70.0));
    rig.step_and_render(&mut sim, &mut snap, 36, "60cyl_run");
    let sim_plus_dsp_elapsed = dsp_bench_start.elapsed();

    assert_eq!(snap.cyl_count, 60);
    assert!(
        snap.rpm > 350.0,
        "60-cylinder stress engine must sustain > 350 RPM, got {}",
        snap.rpm
    );
    assert_snapshot_strictly_finite(&snap, "60cyl_stress");
    let diag = rig.audio.diagnostics();
    let peak_dbfs = rig.acc.peak_dbfs();
    assert_eq!(diag.underruns, 0);
    assert!(
        peak_dbfs < -0.5 && diag.peak_dbfs < -0.5,
        "60-cyl peak exceeded -0.5 dBFS: {peak_dbfs:.3} / {:.3}",
        diag.peak_dbfs
    );
    assert!(rig.acc.rms() > 1e-5);

    // Measure pure offline DSP throughput across 60 stereo blocks (1.0 second of 48 kHz audio)
    let (mut audio_tp, mut prod_tp, cons_tp) =
        AudioEngine::new_offline(&assets_dir, AUDIO_SAMPLE_RATE_HZ);
    let mut cons_tp = cons_tp.unwrap();
    audio_tp.control().update_from_snapshot(&snap, 0.25);
    let tp_blocks = 60usize;
    let sim_samples_per_block = (snap.sim_freq_hz as usize / 60).max(200);
    let mut tp_buf = vec![0.0_f32; FRAMES_PER_60HZ_TICK * 2];
    for _ in 0..sim_samples_per_block * 3 {
        let _ = prod_tp.push(AcousticSampleFrame {
            exhaust_sample: 0.25,
            intake_sample: -0.12,
            mechanical_sample: 0.05,
            mixed_sample: 0.20,
        });
    }
    let pure_dsp_start = Instant::now();
    for blk in 0..tp_blocks {
        for j in 0..sim_samples_per_block {
            let v = ((blk * sim_samples_per_block + j) as f32 * 0.04).sin() * 0.35;
            let _ = prod_tp.push(AcousticSampleFrame {
                exhaust_sample: v,
                intake_sample: -0.4 * v,
                mechanical_sample: 0.05,
                mixed_sample: v,
            });
        }
        audio_tp.render_offline_block(&mut cons_tp, &mut tp_buf);
        for &s in &tp_buf {
            assert!(s.is_finite() && s.abs() <= MAX_PEAK_CEILING_LINEAR);
        }
    }
    let pure_dsp_elapsed = pure_dsp_start.elapsed();
    let dsp_realtime_x = 1.0 / pure_dsp_elapsed.as_secs_f64().max(1e-9);

    // Headless 30-frame UI + 2D Renderer + Studio 3D + Telemetry HUD benchmark
    let ctx = egui::Context::default();
    let theme = UiTheme::default_classic_black();
    theme.apply_to_egui(&ctx);
    let palette_2d = palette_from_theme(&theme);
    let studio_palette = studio_3d_palette_from_theme(&theme);
    let mut renderer_2d = Engine2DRenderer::new(assets_dir.clone());
    renderer_2d.ensure_textures(&ctx);
    let mut ui_state = Screen1UiState::default();
    let mut studio_state = Studio3DState::default();
    let preset_names = vec![cfg.name.clone()];
    let theme_names = vec![theme.name.clone()];
    let audio_stats = (diag.underruns, diag.peak_dbfs, diag.is_live_device);

    // Warm up egui font atlas & texture cache (2 frames)
    for _ in 0..2 {
        let mut out_s1 = ctx.run_ui(default_screen_raw_input(1440.0, 900.0), |ui| {
            draw_classic_simulator_screen(
                ui,
                &mut ui_state,
                &snap,
                Some(&cfg),
                &theme,
                &preset_names,
                &theme_names,
                audio_stats,
                |canvas_ui, rect, zoom| {
                    renderer_2d.render(canvas_ui, rect, &snap, Some(&cfg), &palette_2d, zoom);
                },
            );
        });
        drain_textures_delta(&ctx, &mut out_s1);

        let mut out_3d = ctx.run_ui(default_screen_raw_input(800.0, 600.0), |ui| {
            let rect = ui.available_rect_before_wrap();
            draw_studio_3d_viewport(ui, rect, &mut studio_state, &mut cfg, &studio_palette);
        });
        drain_textures_delta(&ctx, &mut out_3d);
    }

    const BENCH_FRAMES: usize = 30;
    let bench_start = Instant::now();
    for frame_idx in 0..BENCH_FRAMES {
        // Vary crank/glow angle subtly so UI draws active 60-cyl telemetry & motion every frame
        snap.crank_angle_rad = (snap.crank_angle_rad + 0.15) % (4.0 * std::f64::consts::PI);
        snap.cyls[frame_idx % 60].firing_active = true;
        snap.cyls[frame_idx % 60].combustion_glow = 0.85;

        let mut out_s1 = ctx.run_ui(default_screen_raw_input(1440.0, 900.0), |ui| {
            draw_classic_simulator_screen(
                ui,
                &mut ui_state,
                &snap,
                Some(&cfg),
                &theme,
                &preset_names,
                &theme_names,
                audio_stats,
                |canvas_ui, rect, zoom| {
                    renderer_2d.render(canvas_ui, rect, &snap, Some(&cfg), &palette_2d, zoom);
                },
            );
        });
        assert_output_shapes_finite(&out_s1, "60cyl Screen1+2D");
        drain_textures_delta(&ctx, &mut out_s1);

        let mut out_3d = ctx.run_ui(default_screen_raw_input(800.0, 600.0), |ui| {
            let rect = ui.available_rect_before_wrap();
            draw_studio_3d_viewport(ui, rect, &mut studio_state, &mut cfg, &studio_palette);
        });
        assert_output_shapes_finite(&out_3d, "60cyl Studio3D");
        drain_textures_delta(&ctx, &mut out_3d);
    }
    let bench_elapsed = bench_start.elapsed();
    let avg_ui_frame_ms = bench_elapsed.as_secs_f64() * 1000.0 / BENCH_FRAMES as f64;
    let ui_fps_equiv = 1000.0 / avg_ui_frame_ms.max(1e-6);

    println!(
        "[60-CYL STRESS] cyls={} rpm={:.1} avg_ui_frame_ms={:.3}ms fps_equiv={:.1} sim_plus_dsp_1s={:.1}ms pure_dsp_1s={:.2}ms ({:.1}x realtime) peak_dbfs={:.3} underruns={}",
        snap.cyl_count,
        snap.rpm,
        avg_ui_frame_ms,
        ui_fps_equiv,
        sim_plus_dsp_elapsed.as_secs_f64() * 1000.0,
        pure_dsp_elapsed.as_secs_f64() * 1000.0,
        dsp_realtime_x,
        peak_dbfs,
        diag.underruns
    );

    assert!(
        avg_ui_frame_ms < 16.6,
        "60-cylinder UI+2D+3D average frame time {avg_ui_frame_ms:.3} ms exceeded 16.6 ms (60 FPS budget)"
    );
}
