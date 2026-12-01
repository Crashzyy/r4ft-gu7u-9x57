use std::path::PathBuf;
use std::sync::Arc;

use egui::{Key, Modifiers};
use sim_core::fluid::PipeMesh3DTo1D;
use sim_core::schema::{
    BankConfig, CrankPlane, EngineConfig, EngineLayout, ExhaustMaterial, ExhaustTopology,
    HeaderStyle, InductionConfig, PipeMeshMetrics, PipeNode3D, PipeNodeType, ValvetrainConfig,
    Vec3Pos, VehicleConfig,
};
use sim_core::{CamProfileEntry, ControlCommand, HeadFlowCurve, TelemetrySnapshot};

use crate::assets::{self, PresetEntry};
use crate::audio::{AudioControlState, AudioEngine, EnvIrPreset};
use crate::designer::{
    DesignerScreenOutput, DesignerViewportTab, EngineDesignerState, draw_engine_designer_screen,
};
use crate::renderer_2d::{Engine2DRenderer, RendererPalette};
use crate::sim_thread::{SimHandle, SimSharedConfigSnapshot};
use crate::studio_3d::{
    CameraPreset, PipeEditTarget, Studio3DPalette, Studio3DState, draw_studio_3d_viewport,
};
use crate::theme::UiTheme;
use crate::ui::{
    Screen1UiState, Screen1ViewMode, SimulatorScreenOutput, draw_classic_simulator_screen,
};

const CLUTCH_WHEEL_STEP_PCT: f32 = 5.0;
const CLUTCH_KEY_RAMP_PCT_PER_S: f32 = 20.0;
const CLUTCH_SHIFT_SMOOTH_PCT_PER_S: f32 = 50.0;
const TIME_WARP_WHEEL_STEP: f32 = 0.05;
const TRACKED_TARGET_HOLD_FRAMES: u8 = 10;
const MAX_INFO_LOG_MESSAGES: usize = 64;

/// Active top-level application screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppScreen {
    Simulator,
    Designer,
}

/// Converts an active [`UiTheme`] into a flat solid [`RendererPalette`] for the 2D engine canvas.
pub fn palette_from_theme(theme: &UiTheme) -> RendererPalette {
    RendererPalette {
        bg: theme.bg_color(),
        surface: theme.surface_color(),
        border: theme.border_color(),
        border_soft: theme.border_soft_color(),
        fg: theme.fg_color(),
        fg_dim: theme.fg_dim_color(),
        accent: theme.accent_color(),
        orange: theme.orange_color(),
        green: theme.green_color(),
        red: theme.red_color(),
        pink: theme.pink_color(),
    }
}

/// Converts an active [`UiTheme`] into a flat solid [`Studio3DPalette`] for the 3D pipe CAD viewport.
pub fn studio_3d_palette_from_theme(theme: &UiTheme) -> Studio3DPalette {
    Studio3DPalette {
        bg: theme.bg_color(),
        surface: theme.surface_color(),
        border: theme.border_color(),
        border_soft: theme.border_soft_color(),
        fg: theme.fg_color(),
        fg_dim: theme.fg_dim_color(),
        accent: theme.accent_color(),
        orange: theme.orange_color(),
        green: theme.green_color(),
        red: theme.red_color(),
        pink: theme.pink_color(),
    }
}

/// Validated baseline fallback configuration used if no presets exist on disk.
pub fn fallback_engine_config() -> EngineConfig {
    EngineConfig {
        name: "Default Inline 4".to_owned(),
        layout: EngineLayout::Piston,
        stroke_mm: 86.0,
        chamber_cc: 48.0,
        redline_rpm: 7000.0,
        idle_rpm: 900.0,
        banks: vec![BankConfig {
            id: "inline".to_owned(),
            angle_deg: 0.0,
            bore_mm: 86.0,
            cyls: 4,
            rod_journal_offset_deg: None,
        }],
        firing_order: Some(vec![0, 2, 3, 1]),
        crank_plane: CrankPlane::EvenFire,
        rotary: None,
        radial: None,
        valvetrain: ValvetrainConfig::default(),
        induction: InductionConfig::default(),
        turbo_pos: Vec3Pos {
            x: 0.96,
            y: -0.06,
            z: -0.48,
        },
        intake_nodes: Vec::new(),
        exhaust_topology: ExhaustTopology::SingleMerge,
        header_style: HeaderStyle::Equal,
        header_arch: Vec3Pos {
            x: 0.55,
            y: -0.46,
            z: 0.35,
        },
        exhaust_material: ExhaustMaterial::Stainless,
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

/// Root desktop application coordinating the simulation thread, real-time audio engine,
/// 2D CAD cross-section renderer, 3D pipe CAD studio, and Flat Modern UI screens.
pub struct EngineSimApp {
    assets_dir: PathBuf,
    screen: AppScreen,
    presets: Vec<PresetEntry>,
    preset_names: Vec<String>,
    themes: Vec<UiTheme>,
    theme_names: Vec<String>,
    cam_profiles: Vec<CamProfileEntry>,
    head_flows: Vec<HeadFlowCurve>,
    ui_state: Screen1UiState,
    designer_state: EngineDesignerState,
    studio_3d_state: Studio3DState,
    audio: AudioEngine,
    audio_ctrl: Arc<AudioControlState>,
    sim: SimHandle,
    renderer_2d: Engine2DRenderer,
    user_muted: bool,
    fullscreen: bool,
    exit_requested: bool,
    starter_key_held: bool,
    brake_key_held: bool,
    manual_throttle_active: bool,
    latched_throttle_pct: f32,
    shift_clutch_held: bool,
    shift_wheel_used: bool,
    clutch_smooth_reengage: bool,
    brake_target_pct: f32,
    brake_hold_frames: u8,
    clutch_target_pct: f32,
    clutch_hold_frames: u8,
    time_warp_target: f32,
    time_warp_hold_frames: u8,
    sim_freq_target_hz: f32,
    sim_freq_hold_frames: u8,
    dyno_hold_rpm_target: f32,
    dyno_hold_rpm_hold_frames: u8,
    peak_power_hp: f64,
    peak_torque_nm: f64,
    peak_torque_lbft: f64,
    #[cfg(test)]
    _offline_audio_consumer: Option<rtrb::Consumer<sim_core::AcousticSampleFrame>>,
}

impl EngineSimApp {
    /// Initializes the live desktop application from `eframe::CreationContext`.
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        Self::new_with_context(&cc.egui_ctx, false)
    }

    /// Initializes the application against an arbitrary `egui::Context`.
    /// When `offline_audio` is `true`, creates a deterministic offline audio backend suitable
    /// for headless tests without opening OS audio hardware.
    pub fn new_with_context(ctx: &egui::Context, offline_audio: bool) -> Self {
        let assets_dir = assets::resolve_assets_dir();
        let presets = assets::list_engine_presets(&assets_dir);
        let preset_names: Vec<String> = presets.iter().map(|p| p.display_name.clone()).collect();
        let cam_profiles = assets::load_cam_profiles(&assets_dir);
        let head_flows = assets::load_head_flow_tables(&assets_dir);

        let (initial_preset_idx, initial_cfg, initial_path) = select_initial_preset(&presets);
        let initial_hint = initial_path
            .as_deref()
            .and_then(|p| p.file_name())
            .and_then(|n| n.to_str());
        let designer_state = EngineDesignerState::from_config(initial_cfg.clone(), initial_hint);
        let studio_target = if designer_state.editing_exhaust_target {
            PipeEditTarget::Exhaust
        } else {
            PipeEditTarget::Intake
        };
        let init_node_len = if designer_state.editing_exhaust_target {
            designer_state.draft_config.exhaust_nodes.len()
        } else {
            designer_state.draft_config.intake_nodes.len()
        };
        let studio_3d_state = Studio3DState {
            target: studio_target,
            selected_node_idx: if init_node_len > 0 {
                Some(designer_state.selected_node_idx.min(init_node_len - 1))
            } else {
                None
            },
            ..Default::default()
        };

        let mut themes = UiTheme::load_all_from_dir(&assets_dir.join("themes"));
        if themes.is_empty() {
            themes.push(UiTheme::default());
        }
        let theme_names: Vec<String> = themes.iter().map(|t| t.name.clone()).collect();
        let initial_theme_idx = select_initial_theme(&themes);
        themes[initial_theme_idx].apply_to_egui(ctx);

        let (audio, producer, offline_consumer) = if offline_audio {
            AudioEngine::new_offline(&assets_dir, 48_000)
        } else {
            let (eng, prod) = AudioEngine::start(&assets_dir);
            (eng, prod, None)
        };
        let audio_ctrl = audio.control();

        let initial_sim_freq = (initial_cfg.auto_physics().sim_freq_hz as f32).clamp(400.0, 400_000.0);

        let ui_state = Screen1UiState {
            selected_preset_idx: initial_preset_idx,
            selected_theme_idx: initial_theme_idx,
            ..Default::default()
        };

        audio_ctrl.set_master_volume(ui_state.master_volume);
        audio_ctrl.set_muted(ui_state.muted);
        audio_ctrl.set_env_ir(EnvIrPreset::from_u8(ui_state.env_ir_idx));
        audio_ctrl.set_convolution_mix(ui_state.convolution_mix);
        audio_ctrl.set_hf_boost_gain(ui_state.hf_boost_gain);
        audio_ctrl.set_lf_noise_level(ui_state.lf_noise_level);
        audio_ctrl.set_hf_noise_level(ui_state.hf_noise_level);
        audio_ctrl.set_leveler_enabled(ui_state.leveler_enabled);

        let sim = SimHandle::spawn(initial_cfg, initial_path, producer, Arc::clone(&audio_ctrl));

        let mut renderer_2d = Engine2DRenderer::new(assets_dir.clone());
        renderer_2d.ensure_textures(ctx);

        #[cfg(test)]
        {
            Self {
                assets_dir,
                screen: AppScreen::Simulator,
                presets,
                preset_names,
                themes,
                theme_names,
                cam_profiles,
                head_flows,
                ui_state,
                designer_state,
                studio_3d_state,
                audio,
                audio_ctrl,
                sim,
                renderer_2d,
                user_muted: false,
                fullscreen: false,
                exit_requested: false,
                starter_key_held: false,
                brake_key_held: false,
                manual_throttle_active: false,
                latched_throttle_pct: 0.0,
                shift_clutch_held: false,
                shift_wheel_used: false,
                clutch_smooth_reengage: false,
                brake_target_pct: 0.0,
                brake_hold_frames: 0,
                clutch_target_pct: 100.0,
                clutch_hold_frames: 0,
                time_warp_target: 1.0,
                time_warp_hold_frames: 0,
                sim_freq_target_hz: initial_sim_freq,
                sim_freq_hold_frames: 0,
                dyno_hold_rpm_target: 2000.0,
                dyno_hold_rpm_hold_frames: 0,
                peak_power_hp: 0.0,
                peak_torque_nm: 0.0,
                peak_torque_lbft: 0.0,
                _offline_audio_consumer: offline_consumer,
            }
        }
        #[cfg(not(test))]
        {
            let _ = offline_consumer;
            Self {
                assets_dir,
                screen: AppScreen::Simulator,
                presets,
                preset_names,
                themes,
                theme_names,
                cam_profiles,
                head_flows,
                ui_state,
                designer_state,
                studio_3d_state,
                audio,
                audio_ctrl,
                sim,
                renderer_2d,
                user_muted: false,
                fullscreen: false,
                exit_requested: false,
                starter_key_held: false,
                brake_key_held: false,
                manual_throttle_active: false,
                latched_throttle_pct: 0.0,
                shift_clutch_held: false,
                shift_wheel_used: false,
                clutch_smooth_reengage: false,
                brake_target_pct: 0.0,
                brake_hold_frames: 0,
                clutch_target_pct: 100.0,
                clutch_hold_frames: 0,
                time_warp_target: 1.0,
                time_warp_hold_frames: 0,
                sim_freq_target_hz: initial_sim_freq,
                sim_freq_hold_frames: 0,
                dyno_hold_rpm_target: 2000.0,
                dyno_hold_rpm_hold_frames: 0,
                peak_power_hp: 0.0,
                peak_torque_nm: 0.0,
                peak_torque_lbft: 0.0,
            }
        }
    }

    #[inline]
    pub fn screen(&self) -> AppScreen {
        self.screen
    }

    #[inline]
    pub fn view_mode(&self) -> Screen1ViewMode {
        self.ui_state.view_mode
    }

    #[inline]
    pub fn ui_state(&self) -> &Screen1UiState {
        &self.ui_state
    }

    #[inline]
    pub fn active_theme(&self) -> &UiTheme {
        self.themes
            .get(self.ui_state.selected_theme_idx)
            .or_else(|| self.themes.first())
            .expect("themes list always non-empty")
    }

    #[inline]
    pub fn presets(&self) -> &[PresetEntry] {
        &self.presets
    }

    #[inline]
    pub fn themes(&self) -> &[UiTheme] {
        &self.themes
    }

    #[inline]
    pub fn is_paused(&self) -> bool {
        self.sim.is_paused()
    }

    #[inline]
    pub fn exit_requested(&self) -> bool {
        self.exit_requested
    }

    #[inline]
    pub fn assets_dir(&self) -> &std::path::Path {
        &self.assets_dir
    }

    /// Executes one full UI + input + telemetry synchronization pass inside `ui`.
    pub fn render_frame(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        let snap = self.sim.read_snapshot().clone();

        self.sync_tracked_targets_from_snapshot(&snap);
        let (m_pressed, comma_pressed) = self.process_global_and_modifier_inputs(&ctx, &snap);

        match self.screen {
            AppScreen::Simulator => {
                let cfg_snap = self.sim.current_config_snapshot();
                let wheel_consumed = self.render_simulator_screen(ui, &snap, &cfg_snap);
                self.log_render_layer_hotkey_if_needed(&cfg_snap.config, m_pressed, comma_pressed);
                self.process_wheel_shortcut_inputs(&ctx, &snap, wheel_consumed);
            }
            AppScreen::Designer => {
                self.render_designer_screen(ui, &snap);
            }
        }

        ctx.request_repaint();
    }

    fn push_info_log(&mut self, msg: impl Into<String>) {
        let text = msg.into();
        if text.trim().is_empty() {
            return;
        }
        if self.ui_state.info_messages.len() >= MAX_INFO_LOG_MESSAGES {
            let excess = self.ui_state.info_messages.len() + 1 - MAX_INFO_LOG_MESSAGES;
            self.ui_state.info_messages.drain(..excess);
        }
        self.ui_state.info_messages.push(text);
    }

    fn clear_dyno_peaks(&mut self) {
        self.peak_power_hp = 0.0;
        self.peak_torque_nm = 0.0;
        self.peak_torque_lbft = 0.0;
    }

    fn sync_tracked_targets_from_snapshot(&mut self, snap: &TelemetrySnapshot) {
        if snap.dyno_on {
            if snap.power_hp.is_finite() {
                self.peak_power_hp = self.peak_power_hp.max(snap.power_hp);
            }
            if snap.torque_nm.is_finite() {
                self.peak_torque_nm = self.peak_torque_nm.max(snap.torque_nm);
            }
            if snap.torque_lbft.is_finite() {
                self.peak_torque_lbft = self.peak_torque_lbft.max(snap.torque_lbft);
            }
        } else {
            self.clear_dyno_peaks();
        }

        if !snap.shift_in_progress {
            if self.clutch_hold_frames > 0 {
                if (snap.clutch_pct - self.clutch_target_pct).abs() < 0.05 {
                    self.clutch_hold_frames = 0;
                } else {
                    self.clutch_hold_frames -= 1;
                }
            }
            if self.clutch_hold_frames == 0 {
                self.clutch_target_pct = snap.clutch_pct.clamp(0.0, 100.0);
            }
        }

        if self.brake_hold_frames > 0 {
            if (snap.brake_pct - self.brake_target_pct).abs() < 0.5 {
                self.brake_hold_frames = 0;
            } else {
                self.brake_hold_frames -= 1;
            }
        }
        if self.brake_hold_frames == 0 && !self.brake_key_held {
            let clean_brake = snap.brake_pct.clamp(0.0, 100.0);
            self.brake_target_pct = clean_brake;
            self.ui_state.brake_pct = clean_brake;
        }

        if self.time_warp_hold_frames > 0 {
            if (snap.time_warp - self.time_warp_target).abs() < 0.002 {
                self.time_warp_hold_frames = 0;
            } else {
                self.time_warp_hold_frames -= 1;
            }
        }
        if self.time_warp_hold_frames == 0 {
            self.time_warp_target = snap.time_warp.clamp(0.05, 1.0);
        }

        if self.sim_freq_hold_frames > 0 {
            if (snap.sim_freq_hz - self.sim_freq_target_hz).abs() < 1.0 {
                self.sim_freq_hold_frames = 0;
            } else {
                self.sim_freq_hold_frames -= 1;
            }
        }
        if self.sim_freq_hold_frames == 0 {
            self.sim_freq_target_hz = snap.sim_freq_hz.clamp(400.0, 400_000.0);
        }

        if self.dyno_hold_rpm_hold_frames > 0 {
            if (snap.dyno_hold_rpm - self.dyno_hold_rpm_target).abs() < 1.0 {
                self.dyno_hold_rpm_hold_frames = 0;
            } else {
                self.dyno_hold_rpm_hold_frames -= 1;
            }
        }
        if self.dyno_hold_rpm_hold_frames == 0 {
            let rpm = snap.dyno_hold_rpm.clamp(400.0, 22_000.0);
            self.dyno_hold_rpm_target = rpm;
            self.ui_state.dyno_hold_rpm = rpm;
        }
    }

    fn send_throttle_pct(&self, pct: f32) {
        self.sim
            .send_command(ControlCommand::SetThrottle(pct.clamp(0.0, 100.0)));
    }

    fn apply_clutch_target(&mut self, pct: f32) {
        let clamped = pct.clamp(0.0, 100.0);
        self.clutch_target_pct = clamped;
        self.clutch_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
        self.sim.send_command(ControlCommand::SetClutch(clamped));
    }

    fn release_brake_hold(&mut self) {
        self.brake_key_held = false;
        self.brake_target_pct = 0.0;
        self.brake_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
        self.ui_state.brake_pct = 0.0;
        self.sim.send_command(ControlCommand::SetBrake(0.0));
    }

    fn process_global_and_modifier_inputs(
        &mut self,
        ctx: &egui::Context,
        snap: &TelemetrySnapshot,
    ) -> (bool, bool) {
        let window_lost_focus = ctx.input(|i| {
            !i.focused
                || i.events
                    .iter()
                    .any(|ev| matches!(ev, egui::Event::WindowFocused(false)))
        });

        if window_lost_focus {
            if self.starter_key_held || snap.starter_on {
                self.starter_key_held = false;
                self.sim.send_command(ControlCommand::SetStarter(false));
            }
            if self.brake_key_held {
                self.release_brake_hold();
            }
            if self.manual_throttle_active {
                self.manual_throttle_active = false;
                self.latched_throttle_pct = 0.0;
                self.send_throttle_pct(0.0);
            }
            self.shift_clutch_held = false;
            self.shift_wheel_used = false;
            self.clutch_smooth_reengage = false;
            return (false, false);
        }

        if ctx.egui_wants_keyboard_input() {
            return (false, false);
        }

        if self.screen == AppScreen::Designer {
            if ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape)) {
                if self.designer_state.json_modal_open {
                    self.designer_state.json_modal_open = false;
                } else {
                    self.screen = AppScreen::Simulator;
                }
            }
            return (false, false);
        }

        // Keep Tab / Arrow keys from stealing widget focus inside Simulator view so
        // Tab cycles views cleanly and Space never re-activates a focused toolbar button.
        let clear_focus_nav = ctx.input(|i| {
            i.key_pressed(Key::Tab)
                || i.key_pressed(Key::ArrowUp)
                || i.key_pressed(Key::ArrowDown)
                || i.key_pressed(Key::ArrowLeft)
                || i.key_pressed(Key::ArrowRight)
        });
        if clear_focus_nav {
            ctx.memory_mut(|m| m.move_focus(egui::FocusDirection::None));
        }

        let (
            dt,
            no_ca,
            shift_down,
            space_down,
            s_pressed,
            s_released,
            s_down,
            dot_pressed,
            dot_released,
            dot_down,
            q_down,
            w_down,
            e_down,
            r_down,
            q_pressed,
            w_pressed,
            e_pressed,
            r_pressed,
            t_down,
            u_down,
            y_down,
            m_pressed,
            comma_pressed,
            has_shift_wheel,
        ) = ctx.input(|i| {
            let no_ca = !i.modifiers.ctrl && !i.modifiers.command && !i.modifiers.alt;
            let (_, clutch_wheel, _) = extract_wheel_notches(i);
            (
                i.stable_dt.clamp(1.0 / 240.0, 0.1),
                no_ca,
                i.modifiers.shift && no_ca,
                i.key_down(Key::Space) && no_ca,
                no_ca && i.key_pressed(Key::S),
                i.key_released(Key::S),
                no_ca && i.key_down(Key::S),
                no_ca && i.key_pressed(Key::Period),
                i.key_released(Key::Period),
                no_ca && i.key_down(Key::Period),
                no_ca && i.key_down(Key::Q),
                no_ca && i.key_down(Key::W),
                no_ca && i.key_down(Key::E),
                no_ca
                    && i.key_down(Key::R)
                    && !i.events.iter().any(|ev| {
                        matches!(
                            ev,
                            egui::Event::Key {
                                key: Key::R,
                                pressed: true,
                                modifiers,
                                ..
                            } if modifiers.ctrl || modifiers.command || modifiers.alt
                        )
                    }),
                no_ca && i.key_pressed(Key::Q),
                no_ca && i.key_pressed(Key::W),
                no_ca && i.key_pressed(Key::E),
                no_ca
                    && i.key_pressed(Key::R)
                    && !i.events.iter().any(|ev| {
                        matches!(
                            ev,
                            egui::Event::Key {
                                key: Key::R,
                                pressed: true,
                                modifiers,
                                ..
                            } if modifiers.ctrl || modifiers.command || modifiers.alt
                        )
                    }),
                no_ca && i.key_down(Key::T),
                no_ca && i.key_down(Key::U),
                no_ca && i.key_down(Key::Y),
                no_ca && i.key_pressed(Key::M),
                no_ca && i.key_pressed(Key::Comma),
                clutch_wheel.abs() > 1e-4,
            )
        });
        let _ = no_ca;

        // [S]: Momentary starter hold
        if s_pressed || (s_down && !self.starter_key_held) {
            self.starter_key_held = true;
            if !snap.starter_on {
                self.sim.send_command(ControlCommand::SetStarter(true));
                self.push_info_log("STARTER ENABLED");
            }
        }
        if s_released || (self.starter_key_held && !s_down) {
            let was_active = self.starter_key_held || snap.starter_on;
            self.starter_key_held = false;
            self.sim.send_command(ControlCommand::SetStarter(false));
            if was_active && snap.starter_on {
                self.push_info_log("STARTER DISABLED");
            }
        }

        // [.]: Momentary handbrake hold
        if dot_pressed || (dot_down && !self.brake_key_held) {
            self.brake_key_held = true;
            self.brake_target_pct = 100.0;
            self.brake_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
            self.ui_state.brake_pct = 100.0;
            self.sim.send_command(ControlCommand::SetBrake(1.0));
            self.push_info_log("BRAKES ENGAGED");
        }
        if dot_released || (self.brake_key_held && !dot_down) {
            self.release_brake_hold();
        }

        // [Q / W / E / R]: Hold-to-Rev (1.2% / 12.0% / 50.0% / 100.0%), return to 0% unless [Space] held
        let active_down_target = highest_throttle_target(q_down, w_down, e_down, r_down);
        let active_tap_target = highest_throttle_target(q_pressed, w_pressed, e_pressed, r_pressed);
        if let Some(target) = active_down_target {
            self.manual_throttle_active = true;
            if (self.latched_throttle_pct - target).abs() > 1e-4
                || (snap.throttle_pct - target).abs() > 1e-4
            {
                self.latched_throttle_pct = target;
                self.send_throttle_pct(target);
            }
        } else if let Some(tap_target) = active_tap_target {
            self.manual_throttle_active = false;
            if space_down {
                self.latched_throttle_pct = tap_target;
                self.send_throttle_pct(tap_target);
            } else {
                self.latched_throttle_pct = 0.0;
                self.send_throttle_pct(0.0);
            }
        } else if self.manual_throttle_active {
            self.manual_throttle_active = false;
            if !space_down {
                self.latched_throttle_pct = 0.0;
                self.send_throttle_pct(0.0);
            }
        }

        // Clutch controls: [Y] hold, [Shift] depress/release ([Space] smooth ramp), [T/U] +/- 20%/s
        if has_shift_wheel {
            self.shift_wheel_used = true;
        }
        if y_down {
            self.clutch_smooth_reengage = false;
        } else {
            if shift_down && !has_shift_wheel && !self.shift_wheel_used {
                if !self.shift_clutch_held {
                    self.shift_clutch_held = true;
                    self.clutch_smooth_reengage = false;
                    self.push_info_log("CLUTCH DEPRESSED");
                }
                if space_down {
                    let next =
                        (self.clutch_target_pct - CLUTCH_SHIFT_SMOOTH_PCT_PER_S * dt).max(0.0);
                    if (next - self.clutch_target_pct).abs() > 1e-3 {
                        self.apply_clutch_target(next);
                    }
                } else if self.clutch_target_pct > 0.01 {
                    self.apply_clutch_target(0.0);
                }
            } else if !shift_down && self.shift_clutch_held {
                self.shift_clutch_held = false;
                if !self.shift_wheel_used && !t_down && !u_down {
                    if space_down {
                        self.clutch_smooth_reengage = true;
                    } else {
                        self.clutch_smooth_reengage = false;
                        self.apply_clutch_target(100.0);
                    }
                }
            }
            if !shift_down {
                self.shift_wheel_used = false;
            }

            if self.clutch_smooth_reengage {
                if t_down || u_down || shift_down {
                    self.clutch_smooth_reengage = false;
                } else if space_down {
                    let next =
                        (self.clutch_target_pct + CLUTCH_SHIFT_SMOOTH_PCT_PER_S * dt).min(100.0);
                    self.apply_clutch_target(next);
                    if next >= 99.99 {
                        self.clutch_smooth_reengage = false;
                    }
                } else {
                    self.clutch_smooth_reengage = false;
                    self.apply_clutch_target(100.0);
                }
            }

            if !shift_down {
                if t_down && !u_down {
                    let next =
                        (self.clutch_target_pct + CLUTCH_KEY_RAMP_PCT_PER_S * dt).min(100.0);
                    self.apply_clutch_target(next);
                } else if u_down && !t_down {
                    let next = (self.clutch_target_pct - CLUTCH_KEY_RAMP_PCT_PER_S * dt).max(0.0);
                    self.apply_clutch_target(next);
                }
            }
        }

        // [P] or [Ctrl+Space]: Pause/Unpause + Audio mute
        if ctx.input_mut(|i| {
            i.consume_key(Modifiers::NONE, Key::P)
                || i.consume_key(Modifiers::CTRL, Key::Space)
                || i.consume_key(Modifiers::COMMAND, Key::Space)
        }) {
            let paused = self.toggle_pause_with_audio();
            self.push_info_log(if paused {
                "SIMULATION PAUSED"
            } else {
                "SIMULATION RESUMED"
            });
        }

        // [ArrowLeft] / [ArrowRight]: Frame stepping (-1 / +1)
        if ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::ArrowRight)) {
            if !self.is_paused() {
                self.set_paused_with_audio(true);
            }
            self.sim.step_single_frame(1.0 / 60.0);
            self.push_info_log("STEP +1 FRAME");
        }
        if ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::ArrowLeft)) {
            if !self.is_paused() {
                self.set_paused_with_audio(true);
            }
            self.push_info_log("STEP -1 // PAUSED (FORWARD-ONLY SOLVER)");
        }

        // [F]: Fullscreen toggle
        if ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::F)) {
            let next_fs = !ctx.input(|i| i.viewport().fullscreen.unwrap_or(self.fullscreen));
            self.fullscreen = next_fs;
            #[cfg(not(test))]
            ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(next_fs));
            self.push_info_log(if next_fs {
                "Entered fullscreen mode"
            } else {
                "Exited fullscreen mode"
            });
        }

        // [Insert]: Compact debug/perf HUD overlay
        if ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Insert)) {
            self.ui_state.perf_overlay_open = !self.ui_state.perf_overlay_open;
        }

        // [I]: Log peak HP & peak Torque tracked in current run (0 / DYNO OFF when dyno is disabled)
        if ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::I)) {
            let log_line = if !snap.dyno_on {
                if self.active_theme().use_metric {
                    "PEAK: 0.0 kW (0 HP) @ 0.0 Nm [DYNO OFF]".to_owned()
                } else {
                    "PEAK: 0 HP // 0 LB-FT (0.0 Nm) [DYNO OFF]".to_owned()
                }
            } else if self.active_theme().use_metric {
                format!(
                    "PEAK: {:.1} kW ({:.0} HP) @ {:.1} Nm",
                    self.peak_power_hp * 0.7457,
                    self.peak_power_hp,
                    self.peak_torque_nm
                )
            } else {
                format!(
                    "PEAK: {:.0} HP // {:.0} LB-FT ({:.1} Nm)",
                    self.peak_power_hp, self.peak_torque_lbft, self.peak_torque_nm
                )
            };
            self.push_info_log(log_line);
        }

        // [Enter]: Reload active preset
        if ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Enter)) {
            self.reload_active_preset();
        }

        // [1..5]: Time Warp presets
        for (key, warp) in [
            (Key::Num1, 1.0_f32),
            (Key::Num2, 0.5),
            (Key::Num3, 0.25),
            (Key::Num4, 0.1),
            (Key::Num5, 0.05),
        ] {
            if ctx.input_mut(|i| i.consume_key(Modifiers::NONE, key)) {
                self.time_warp_target = warp;
                self.time_warp_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
                self.sim.send_command(ControlCommand::SetTimeWarp(warp));
                self.push_info_log(format!("Time warp: {warp:.2}x"));
            }
        }

        (m_pressed, comma_pressed)
    }

    fn process_wheel_shortcut_inputs(
        &mut self,
        ctx: &egui::Context,
        snap: &TelemetrySnapshot,
        wheel_consumed_by_ui: bool,
    ) {
        let (
            plain_notches,
            clutch_notches,
            warp_notches,
            space_down,
            z_down,
            x_down,
            c_down,
            v_down,
            b_down,
            n_down,
            g_down,
        ) = ctx.input(|i| {
            let (plain, clutch, warp) = extract_wheel_notches(i);
            let no_ca = !i.modifiers.ctrl && !i.modifiers.command && !i.modifiers.alt;
            (
                plain,
                clutch,
                warp,
                no_ca && i.key_down(Key::Space),
                no_ca && i.key_down(Key::Z),
                no_ca && i.key_down(Key::X),
                no_ca && i.key_down(Key::C),
                no_ca && i.key_down(Key::V),
                no_ca && i.key_down(Key::B),
                no_ca && i.key_down(Key::N),
                no_ca && i.key_down(Key::G),
            )
        });

        if clutch_notches.abs() > 1e-4 {
            let next_clutch =
                (self.clutch_target_pct + clutch_notches * CLUTCH_WHEEL_STEP_PCT).clamp(0.0, 100.0);
            self.apply_clutch_target(next_clutch);
        }
        if warp_notches.abs() > 1e-4 {
            let step = if space_down {
                TIME_WARP_WHEEL_STEP * 0.1
            } else {
                TIME_WARP_WHEEL_STEP
            };
            let next_warp = (self.time_warp_target + warp_notches * step).clamp(0.05, 1.0);
            self.time_warp_target = next_warp;
            self.time_warp_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
            self.sim
                .send_command(ControlCommand::SetTimeWarp(next_warp));
        }

        if plain_notches.abs() <= 1e-4 {
            return;
        }

        let fine_mult = if space_down { 0.1 } else { 1.0 };
        if z_down {
            let step = 0.05 * fine_mult;
            let next = (self.ui_state.master_volume + plain_notches * step).clamp(0.0, 1.5);
            self.ui_state.master_volume = next;
            self.audio_ctrl.set_master_volume(next);
            if self.ui_state.muted {
                self.user_muted = false;
                self.ui_state.muted = false;
                self.audio_ctrl.set_muted(self.sim.is_paused());
            }
        } else if x_down {
            let step = 0.05 * fine_mult;
            let next = (self.ui_state.convolution_mix + plain_notches * step).clamp(0.0, 1.0);
            self.ui_state.convolution_mix = next;
            self.audio_ctrl.set_convolution_mix(next);
        } else if c_down {
            let step = 0.05 * fine_mult;
            let next = (self.ui_state.hf_boost_gain + plain_notches * step).clamp(0.0, 2.0);
            self.ui_state.hf_boost_gain = next;
            self.audio_ctrl.set_hf_boost_gain(next);
        } else if v_down {
            let step = 0.02 * fine_mult;
            let next = (self.ui_state.lf_noise_level + plain_notches * step).clamp(0.0, 1.0);
            self.ui_state.lf_noise_level = next;
            self.audio_ctrl.set_lf_noise_level(next);
        } else if b_down {
            let step = 0.02 * fine_mult;
            let next = (self.ui_state.hf_noise_level + plain_notches * step).clamp(0.0, 1.0);
            self.ui_state.hf_noise_level = next;
            self.audio_ctrl.set_hf_noise_level(next);
        } else if n_down {
            let step = if space_down { 10.0 } else { 500.0 };
            let next = (self.sim_freq_target_hz + plain_notches * step).clamp(400.0, 400_000.0);
            self.sim_freq_target_hz = next;
            self.sim_freq_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
            self.sim.send_command(ControlCommand::SetSimFrequency(next));
        } else if g_down {
            let step = if space_down { 10.0 } else { 100.0 };
            let max_dyno_rpm = (snap.max_gauge_rpm as f32).clamp(8500.0, 22_000.0);
            let ceiling = (snap.redline_rpm as f32).max(1500.0).min(max_dyno_rpm);
            let next = (self.dyno_hold_rpm_target + plain_notches * step).clamp(400.0, ceiling);
            self.dyno_hold_rpm_target = next;
            self.dyno_hold_rpm_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
            self.ui_state.dyno_hold_rpm = next;
            self.sim.send_command(ControlCommand::SetDynoHoldRpm(next));
            self.push_info_log(format!("[G] - Set dyno speed to {next:.0}"));
        } else if space_down && !wheel_consumed_by_ui {
            let next = (self.latched_throttle_pct + plain_notches * 0.01).clamp(0.0, 100.0);
            self.latched_throttle_pct = next;
            self.send_throttle_pct(next);
        }
    }

    fn log_render_layer_hotkey_if_needed(
        &mut self,
        cfg: &EngineConfig,
        m_pressed: bool,
        comma_pressed: bool,
    ) {
        if !m_pressed && !comma_pressed {
            return;
        }
        let max_layers = cfg.total_cylinders().max(1);
        let active_layers = self
            .renderer_2d
            .render_layer_limit
            .map(|l| l.min(max_layers))
            .unwrap_or(max_layers);
        if m_pressed {
            self.push_info_log(format!("[M] - Set render layer to {active_layers}"));
        }
        if comma_pressed {
            self.push_info_log(format!("[,] - Set render layer to {active_layers}"));
        }
    }

    fn toggle_pause_with_audio(&mut self) -> bool {
        let paused = self.sim.toggle_pause();
        self.audio_ctrl.trigger_crossfade();
        self.audio_ctrl.set_muted(paused || self.user_muted);
        paused
    }

    fn set_paused_with_audio(&mut self, paused: bool) {
        self.sim.set_paused(paused);
        self.audio_ctrl.trigger_crossfade();
        self.audio_ctrl.set_muted(paused || self.user_muted);
    }

    fn render_simulator_screen(
        &mut self,
        ui: &mut egui::Ui,
        snap: &TelemetrySnapshot,
        cfg_snap: &SimSharedConfigSnapshot,
    ) -> bool {
        let active_theme = self.active_theme().clone();
        let palette = palette_from_theme(&active_theme);
        let diag = self.audio.diagnostics();
        self.ui_state.audio_buffer_fill = diag.input_buffer_fill;
        self.ui_state.audio_latency_ms = diag.latency_ms;
        let audio_stats = (diag.underruns, diag.peak_dbfs, diag.is_live_device);
        let ctx = ui.ctx().clone();

        let out = draw_classic_simulator_screen(
            ui,
            &mut self.ui_state,
            snap,
            Some(&cfg_snap.config),
            &active_theme,
            &self.preset_names,
            &self.theme_names,
            audio_stats,
            |canvas_ui, rect, zoom| {
                self.renderer_2d.render(
                    canvas_ui,
                    rect,
                    snap,
                    Some(&cfg_snap.config),
                    &palette,
                    zoom,
                );
            },
        );

        let wheel_consumed = out.wheel_consumed;
        self.route_simulator_output(&ctx, out, snap);
        wheel_consumed
    }

    fn route_simulator_output(
        &mut self,
        ctx: &egui::Context,
        out: SimulatorScreenOutput,
        snap: &TelemetrySnapshot,
    ) {
        for cmd in out.commands {
            match &cmd {
                ControlCommand::ToggleIgnition => {
                    self.push_info_log(if !snap.ignition_on {
                        "IGNITION ENABLED"
                    } else {
                        "IGNITION DISABLED"
                    });
                }
                ControlCommand::ToggleDyno => {
                    if snap.dyno_on {
                        self.clear_dyno_peaks();
                    }
                    self.push_info_log(if !snap.dyno_on {
                        "DYNOMOMETER ENABLED"
                    } else {
                        "DYNOMOMETER DISABLED"
                    });
                }
                ControlCommand::SetDyno(enabled) => {
                    if !*enabled {
                        self.clear_dyno_peaks();
                    }
                }
                ControlCommand::ToggleDynoHold => {
                    let msg = if !snap.dyno_hold_on {
                        if snap.dyno_on {
                            "HOLD ENABLED"
                        } else {
                            "HOLD ON STANDBY [ENABLE DYNO. FOR HOLD]"
                        }
                    } else {
                        "HOLD DISABLED"
                    };
                    self.push_info_log(msg);
                }
                ControlCommand::ShiftUp => {
                    let max_forward_gear = self
                        .sim
                        .current_config_snapshot()
                        .config
                        .vehicle
                        .gears
                        .len()
                        .max(1) as i8;
                    let next = (snap.gear_index + 1).min(max_forward_gear);
                    if next != snap.gear_index {
                        let msg = match next {
                            0 => "SHIFTED TO NEUTRAL".to_owned(),
                            g if g > 0 => format!("SHIFTED TO {g}"),
                            _ => "SHIFTED TO R".to_owned(),
                        };
                        self.push_info_log(msg);
                    }
                }
                ControlCommand::ShiftDown => {
                    let next = (snap.gear_index - 1).max(-1);
                    if next != snap.gear_index {
                        let msg = match next {
                            0 => "SHIFTED TO NEUTRAL".to_owned(),
                            g if g > 0 => format!("DOWNSHIFTED TO {g}"),
                            _ => "DOWNSHIFTED TO R".to_owned(),
                        };
                        self.push_info_log(msg);
                    }
                }
                ControlCommand::SetThrottle(pct) => {
                    if !self.manual_throttle_active {
                        self.latched_throttle_pct = pct.clamp(0.0, 100.0);
                    }
                }
                ControlCommand::SetBrake(b) => {
                    let pct = (b * 100.0).clamp(0.0, 100.0);
                    self.brake_target_pct = pct;
                    self.brake_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
                    self.ui_state.brake_pct = pct;
                }
                ControlCommand::SetClutch(pct) => {
                    self.clutch_target_pct = pct.clamp(0.0, 100.0);
                    self.clutch_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
                }
                ControlCommand::SetTimeWarp(w) => {
                    self.time_warp_target = w.clamp(0.05, 1.0);
                    self.time_warp_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
                }
                ControlCommand::SetSimFrequency(f) => {
                    let fc = f.clamp(400.0, 400_000.0);
                    self.sim_freq_target_hz = fc;
                    self.sim_freq_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
                }
                ControlCommand::SetDynoHoldRpm(r) => {
                    let rc = r.clamp(400.0, 22_000.0);
                    self.dyno_hold_rpm_target = rc;
                    self.dyno_hold_rpm_hold_frames = TRACKED_TARGET_HOLD_FRAMES;
                    self.ui_state.dyno_hold_rpm = rc;
                }
                ControlCommand::ResetSimulation => {
                    self.starter_key_held = false;
                    self.brake_key_held = false;
                    self.manual_throttle_active = false;
                    self.latched_throttle_pct = 0.0;
                    self.shift_clutch_held = false;
                    self.shift_wheel_used = false;
                    self.clutch_smooth_reengage = false;
                    self.brake_target_pct = 0.0;
                    self.brake_hold_frames = 0;
                    self.ui_state.brake_pct = 0.0;
                    self.clutch_hold_frames = 0;
                    self.time_warp_hold_frames = 0;
                    self.sim_freq_hold_frames = 0;
                    self.dyno_hold_rpm_hold_frames = 0;
                    self.clear_dyno_peaks();
                }
                _ => {}
            }
            self.sim.send_command(cmd);
        }

        if out.switch_to_designer {
            if self.starter_key_held || snap.starter_on {
                self.starter_key_held = false;
                self.sim.send_command(ControlCommand::SetStarter(false));
            }
            if self.brake_key_held {
                self.release_brake_hold();
            }
            if self.manual_throttle_active {
                self.manual_throttle_active = false;
                self.latched_throttle_pct = 0.0;
                self.send_throttle_pct(0.0);
            }
            self.shift_clutch_held = false;
            self.shift_wheel_used = false;
            self.clutch_smooth_reengage = false;
            let cfg_snap = self.sim.current_config_snapshot();
            let filename_hint = cfg_snap
                .source_path
                .as_deref()
                .and_then(|p| p.file_name())
                .and_then(|n| n.to_str());
            self.designer_state
                .sync_from_active(&cfg_snap.config, filename_hint);
            self.sync_studio_selection_from_designer();
            self.screen = AppScreen::Designer;
        }

        if let Some(preset_idx) = out.select_preset_idx {
            self.switch_active_preset(preset_idx);
        }

        if let Some(theme_idx) = out.select_theme_idx {
            self.apply_theme_idx(ctx, theme_idx);
        }

        if let Some(vol) = out.master_volume_changed {
            let clamped = vol.clamp(0.0, 1.5);
            self.ui_state.master_volume = clamped;
            self.audio_ctrl.set_master_volume(clamped);
        }

        if let Some(muted) = out.muted_changed {
            self.user_muted = muted;
            self.ui_state.muted = muted;
            self.audio_ctrl.trigger_crossfade();
            self.audio_ctrl.set_muted(muted || self.sim.is_paused());
        }

        if let Some(ir_idx) = out.env_ir_changed {
            self.ui_state.env_ir_idx = ir_idx;
            self.audio_ctrl.set_env_ir(EnvIrPreset::from_u8(ir_idx));
        }

        if let Some(mix) = out.convolution_mix_changed {
            let clamped = mix.clamp(0.0, 1.0);
            self.ui_state.convolution_mix = clamped;
            self.audio_ctrl.set_convolution_mix(clamped);
        }

        if let Some(gain) = out.hf_boost_changed {
            let clamped = gain.clamp(0.0, 2.0);
            self.ui_state.hf_boost_gain = clamped;
            self.audio_ctrl.set_hf_boost_gain(clamped);
        }

        if let Some(lvl) = out.lf_noise_changed {
            let clamped = lvl.clamp(0.0, 1.0);
            self.ui_state.lf_noise_level = clamped;
            self.audio_ctrl.set_lf_noise_level(clamped);
        }

        if let Some(lvl) = out.hf_noise_changed {
            let clamped = lvl.clamp(0.0, 1.0);
            self.ui_state.hf_noise_level = clamped;
            self.audio_ctrl.set_hf_noise_level(clamped);
        }

        if let Some(enabled) = out.leveler_changed {
            self.ui_state.leveler_enabled = enabled;
            self.audio_ctrl.set_leveler_enabled(enabled);
        }

        if out.reload_requested {
            self.reload_active_preset();
        }

        if out.exit_requested {
            self.request_exit(ctx);
        }
    }

    fn reload_active_preset(&mut self) {
        if self.presets.get(self.ui_state.selected_preset_idx).is_some() {
            self.switch_active_preset(self.ui_state.selected_preset_idx);
        } else {
            self.audio_ctrl.trigger_crossfade();
            self.sim.send_command(ControlCommand::ResetSimulation);
        }
        self.push_info_log("Preset reloaded");
    }

    fn request_exit(&mut self, ctx: &egui::Context) {
        self.exit_requested = true;
        self.push_info_log("Exiting...");
        #[cfg(not(test))]
        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        #[cfg(test)]
        let _ = ctx;
    }

    fn render_designer_screen(&mut self, ui: &mut egui::Ui, snap: &TelemetrySnapshot) {
        let ctx = ui.ctx().clone();
        let active_theme = self.active_theme().clone();
        let palette_2d = palette_from_theme(&active_theme);
        let studio_palette = studio_3d_palette_from_theme(&active_theme);
        let pipe_metrics_bar = compute_designer_pipe_metrics(
            &self.designer_state.draft_config,
            self.designer_state.editing_exhaust_target,
        );

        let mut studio_selected_changed: Option<(PipeEditTarget, usize)> = None;
        let mut studio_modified = false;

        let out = draw_engine_designer_screen(
            ui,
            &mut self.designer_state,
            snap,
            &active_theme,
            &self.cam_profiles,
            &self.head_flows,
            &self.preset_names,
            &self.theme_names,
            self.ui_state.selected_preset_idx,
            self.ui_state.selected_theme_idx,
            pipe_metrics_bar,
            |vp_ui, rect, vp_tab, draft_cfg| match vp_tab {
                DesignerViewportTab::PipeStudio3D => {
                    let studio_out = draw_studio_3d_viewport(
                        vp_ui,
                        rect,
                        &mut self.studio_3d_state,
                        draft_cfg,
                        &studio_palette,
                    );
                    if studio_out.selected_changed.is_some() {
                        studio_selected_changed = studio_out.selected_changed;
                    }
                    if studio_out.modified {
                        studio_modified = true;
                    }
                }
                DesignerViewportTab::PistonCutaway2D => {
                    self.renderer_2d
                        .render(vp_ui, rect, snap, Some(draft_cfg), &palette_2d, 1.0);
                }
            },
        );

        self.route_designer_output(&ctx, out, studio_selected_changed, studio_modified);
    }

    fn route_designer_output(
        &mut self,
        ctx: &egui::Context,
        out: DesignerScreenOutput,
        studio_selected_changed: Option<(PipeEditTarget, usize)>,
        studio_modified: bool,
    ) {
        if let Some((target, idx)) = studio_selected_changed {
            self.designer_state.editing_exhaust_target = target == PipeEditTarget::Exhaust;
            let len = match target {
                PipeEditTarget::Intake => self.designer_state.draft_config.intake_nodes.len(),
                PipeEditTarget::Exhaust => self.designer_state.draft_config.exhaust_nodes.len(),
            };
            self.designer_state.selected_node_idx = if len == 0 { 0 } else { idx.min(len - 1) };
        }

        if studio_modified {
            self.designer_state.dirty = true;
        }

        if let Some(preset_idx) = out.camera_preset {
            let preset = match preset_idx {
                1 => CameraPreset::Front,
                2 => CameraPreset::Side,
                3 => CameraPreset::Top,
                _ => CameraPreset::Iso,
            };
            self.studio_3d_state.apply_preset(preset);
        }

        if out.camera_reset {
            self.studio_3d_state.reset();
        }

        if let Some(is_exhaust) = out.pipe_target_changed {
            self.studio_3d_state.target = if is_exhaust {
                PipeEditTarget::Exhaust
            } else {
                PipeEditTarget::Intake
            };
            self.sync_studio_selection_from_designer();
        }

        if let Some((is_exhaust, idx)) = out.selected_node_changed {
            let target = if is_exhaust {
                PipeEditTarget::Exhaust
            } else {
                PipeEditTarget::Intake
            };
            let len = match target {
                PipeEditTarget::Intake => self.designer_state.draft_config.intake_nodes.len(),
                PipeEditTarget::Exhaust => self.designer_state.draft_config.exhaust_nodes.len(),
            };
            self.studio_3d_state.target = target;
            self.studio_3d_state.selected_node_idx = if idx < len { Some(idx) } else { None };
        } else if studio_selected_changed.is_none() {
            self.sync_studio_selection_from_designer();
        }

        if let Some(cfg) = out.apply_live_config {
            self.sim.apply_live_config(cfg);
            self.audio.control().trigger_crossfade();
        } else if studio_modified && self.designer_state.draft_config.validate().is_ok() {
            self.sim
                .apply_live_config(self.designer_state.draft_config.clone());
            self.audio.control().trigger_crossfade();
        }

        if let Some((rel_name, cfg)) = out.save_preset_to {
            self.save_designer_preset(&rel_name, cfg);
        }

        if let Some((raw_slug, cfg)) = out.save_bundle_to {
            self.save_designer_bundle(&raw_slug, cfg);
        }

        if let Some(preset_idx) = out.select_preset_idx {
            self.switch_active_preset(preset_idx);
        }

        if let Some(theme_idx) = out.select_theme_idx {
            self.apply_theme_idx(ctx, theme_idx);
        }

        if out.switch_to_simulator {
            self.screen = AppScreen::Simulator;
        }
    }

    fn sync_studio_selection_from_designer(&mut self) {
        let target = if self.designer_state.editing_exhaust_target {
            PipeEditTarget::Exhaust
        } else {
            PipeEditTarget::Intake
        };
        let len = match target {
            PipeEditTarget::Intake => self.designer_state.draft_config.intake_nodes.len(),
            PipeEditTarget::Exhaust => self.designer_state.draft_config.exhaust_nodes.len(),
        };
        self.studio_3d_state.target = target;
        self.studio_3d_state.selected_node_idx = if len > 0 {
            Some(self.designer_state.selected_node_idx.min(len - 1))
        } else {
            None
        };
    }

    fn switch_active_preset(&mut self, preset_idx: usize) {
        let Some((entry_path, entry_file_name)) = self
            .presets
            .get(preset_idx)
            .map(|e| (e.path.clone(), e.file_name.clone()))
        else {
            return;
        };
        if let Ok(cfg) = assets::load_engine_config(&entry_path) {
            self.audio_ctrl.trigger_crossfade();
            self.sim.load_preset(cfg.clone(), Some(entry_path));
            self.ui_state.selected_preset_idx = preset_idx;
            self.starter_key_held = false;
            self.brake_key_held = false;
            self.manual_throttle_active = false;
            self.latched_throttle_pct = 0.0;
            self.shift_clutch_held = false;
            self.shift_wheel_used = false;
            self.clutch_smooth_reengage = false;
            self.brake_target_pct = 0.0;
            self.brake_hold_frames = 0;
            self.ui_state.brake_pct = 0.0;
            self.clutch_target_pct = 100.0;
            self.clutch_hold_frames = 0;
            self.time_warp_target = 1.0;
            self.time_warp_hold_frames = 0;
            self.sim_freq_target_hz = (cfg.auto_physics().sim_freq_hz as f32).clamp(400.0, 400_000.0);
            self.sim_freq_hold_frames = 0;
            self.dyno_hold_rpm_target = 2000.0;
            self.dyno_hold_rpm_hold_frames = 0;
            self.ui_state.dyno_hold_rpm = 2000.0;
            self.clear_dyno_peaks();
            self.designer_state
                .sync_from_active(&cfg, Some(&entry_file_name));
            self.sync_studio_selection_from_designer();
        }
    }

    fn apply_theme_idx(&mut self, ctx: &egui::Context, theme_idx: usize) {
        if let Some(theme) = self.themes.get(theme_idx) {
            self.ui_state.selected_theme_idx = theme_idx;
            theme.apply_to_egui(ctx);
        }
    }

    fn refresh_presets_and_select(&mut self, file_name: &str, is_bundle: bool) {
        self.presets = assets::list_engine_presets(&self.assets_dir);
        self.preset_names = self
            .presets
            .iter()
            .map(|p| p.display_name.clone())
            .collect();
        if let Some(idx) = self
            .presets
            .iter()
            .position(|p| p.is_bundle == is_bundle && p.file_name == file_name)
        {
            self.ui_state.selected_preset_idx = idx;
        }
    }

    fn save_designer_preset(&mut self, rel_name: &str, cfg: EngineConfig) {
        let safe_name = sanitize_preset_filename(rel_name);
        match assets::save_preset_in_engines_dir(&self.assets_dir, &safe_name, &cfg) {
            Ok(save_path) => {
                self.refresh_presets_and_select(&safe_name, false);
                self.designer_state.save_filename = safe_name.clone();
                self.designer_state.dirty = false;
                self.designer_state.validation_error = None;
                self.designer_state.status_banner =
                    Some(format!("Tersimpan ke 'assets/engines/{safe_name}'."));
                self.sim.apply_live_config(cfg);
                self.sim.set_watch_path(Some(save_path));
                self.audio.control().trigger_crossfade();
            }
            Err(err) => {
                self.designer_state.validation_error = Some(err);
            }
        }
    }

    fn save_designer_bundle(&mut self, raw_slug: &str, cfg: EngineConfig) {
        let slug_src = if raw_slug.trim().is_empty() {
            cfg.name.as_str()
        } else {
            raw_slug
        };
        let slug = assets::slugify_bundle_name(slug_src);
        match assets::save_bundle_in_engines_dir(&self.assets_dir, &slug, &cfg) {
            Ok(bundle_dir) => {
                self.refresh_presets_and_select(&slug, true);
                self.sim.apply_live_config(cfg.clone());
                self.sim.set_watch_path(Some(bundle_dir));
                self.audio.control().trigger_crossfade();
                self.designer_state.sync_from_active(&cfg, Some(&slug));
                self.designer_state.status_banner = Some(format!(
                    "Bundle modular tersimpan ke 'assets/engines/{slug}/'."
                ));
            }
            Err(err) => {
                self.designer_state.validation_error = Some(err);
            }
        }
    }
}

impl eframe::App for EngineSimApp {
    fn clear_color(&self, _visuals: &egui::Visuals) -> [f32; 4] {
        self.active_theme().bg_color().to_normalized_gamma_f32()
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.render_frame(ui);
    }
}

fn select_initial_preset(presets: &[PresetEntry]) -> (usize, EngineConfig, Option<PathBuf>) {
    if presets.is_empty() {
        return (0, fallback_engine_config(), None);
    }

    let preferred_idx = presets
        .iter()
        .position(|p| p.file_name.eq_ignore_ascii_case("car_v8_xpipe.json"))
        .unwrap_or(0);

    if let Some(entry) = presets.get(preferred_idx)
        && let Ok(cfg) = assets::load_engine_config(&entry.path)
    {
        return (preferred_idx, cfg, Some(entry.path.clone()));
    }

    for (idx, entry) in presets.iter().enumerate() {
        if let Ok(cfg) = assets::load_engine_config(&entry.path) {
            return (idx, cfg, Some(entry.path.clone()));
        }
    }

    (0, fallback_engine_config(), None)
}

fn select_initial_theme(themes: &[UiTheme]) -> usize {
    themes
        .iter()
        .position(|t| t.name.eq_ignore_ascii_case("CLASSIC BLACK"))
        .or_else(|| {
            themes
                .iter()
                .position(|t| t.name.to_ascii_uppercase().contains("FLAT DARK"))
        })
        .unwrap_or(0)
}

#[inline]
fn highest_throttle_target(q: bool, w: bool, e: bool, r: bool) -> Option<f32> {
    if r {
        Some(100.0)
    } else if e {
        Some(50.0)
    } else if w {
        Some(12.0)
    } else if q {
        Some(1.2)
    } else {
        None
    }
}

fn extract_wheel_notches(input: &egui::InputState) -> (f32, f32, f32) {
    let mut plain_notches = 0.0_f32;
    let mut clutch_notches = 0.0_f32;
    let mut warp_notches = 0.0_f32;

    for event in &input.events {
        if let egui::Event::MouseWheel {
            unit,
            delta,
            phase: egui::TouchPhase::Move,
            modifiers,
            ..
        } = event
        {
            let mods = *modifiers | input.modifiers;
            let raw = if delta.y.abs() >= delta.x.abs() {
                delta.y
            } else {
                delta.x
            };
            let notches = match unit {
                egui::MouseWheelUnit::Line => raw,
                egui::MouseWheelUnit::Point => raw / 24.0,
                egui::MouseWheelUnit::Page => raw * 4.0,
            };
            if (mods.ctrl || mods.command) && !mods.shift && !mods.alt {
                warp_notches += notches;
            } else if mods.shift && !mods.ctrl && !mods.command && !mods.alt {
                clutch_notches += notches;
            } else if !mods.ctrl && !mods.command && !mods.shift && !mods.alt {
                plain_notches += notches;
            }
        }
    }

    (plain_notches, clutch_notches, warp_notches)
}

pub(crate) fn compute_designer_pipe_metrics(
    draft: &EngineConfig,
    editing_exhaust: bool,
) -> (f64, f64, usize, f64, f64, f64) {
    let metrics = if editing_exhaust {
        let parallel_pipes = if matches!(
            draft.exhaust_topology,
            ExhaustTopology::TrueDual | ExhaustTopology::HPipe | ExhaustTopology::XPipe
        ) {
            2
        } else {
            1
        };
        if draft.exhaust_nodes.len() >= 2 {
            PipeMesh3DTo1D::analyze(&draft.exhaust_nodes, 400.0, parallel_pipes)
        } else {
            fallback_exhaust_pipe_metrics(draft, parallel_pipes)
        }
    } else {
        PipeMesh3DTo1D::analyze(&draft.intake_nodes, 360.0, 1)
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

fn fallback_exhaust_pipe_metrics(draft: &EngineConfig, parallel_pipes: usize) -> PipeMeshMetrics {
    if draft.exhaust_topology == ExhaustTopology::None {
        return PipeMeshMetrics::default();
    }

    let total_cyls = draft.total_cylinders().max(1);
    let avg_bore_mm = if draft.banks.is_empty() {
        86.0
    } else {
        let sum: f64 = draft
            .banks
            .iter()
            .map(|b| b.bore_mm.max(20.0) * b.cyls.max(1) as f64)
            .sum();
        sum / total_cyls as f64
    };
    let primary_dia_mm = (avg_bore_mm * 0.48).clamp(24.0, 65.0);

    let (len_mm, dia_mm, pipes) = match draft.exhaust_topology {
        ExhaustTopology::None => return PipeMeshMetrics::default(),
        ExhaustTopology::Zoomies => (620.0, primary_dia_mm, total_cyls),
        ExhaustTopology::OpenDownpipe => (580.0, (primary_dia_mm * 1.45).clamp(48.0, 95.0), 1),
        ExhaustTopology::SingleMerge
        | ExhaustTopology::TrueDual
        | ExhaustTopology::HPipe
        | ExhaustTopology::XPipe => (
            1680.0,
            (primary_dia_mm * 1.38).clamp(42.0, 90.0),
            parallel_pipes.max(1),
        ),
    };

    let fallback_nodes = [
        PipeNode3D {
            id: "fb_start".to_owned(),
            node_type: PipeNodeType::Collector,
            label: "Start".to_owned(),
            x: 0.0,
            y: 0.0,
            z: 0.0,
            diameter_mm: dia_mm,
            muffler_style: None,
            damping_db: None,
        },
        PipeNode3D {
            id: "fb_end".to_owned(),
            node_type: PipeNodeType::Tip,
            label: "End".to_owned(),
            x: len_mm / 400.0,
            y: 0.0,
            z: 0.0,
            diameter_mm: dia_mm,
            muffler_style: None,
            damping_db: None,
        },
    ];
    PipeMesh3DTo1D::analyze(&fallback_nodes, 400.0, pipes)
}

/// Sanitizes an arbitrary preset filename or path-like user input into a safe single
/// non-hidden ASCII `.json` leaf filename suitable for `assets/engines/`.
pub fn sanitize_preset_filename(raw: &str) -> String {
    const MAX_STEM_LEN: usize = 120;
    let stripped_ctrl: String = raw.trim().chars().filter(|c| !c.is_control()).collect();
    let normalized_slashes = stripped_ctrl.replace('\\', "/");
    let leaf = normalized_slashes
        .rsplit('/')
        .find(|seg| !seg.is_empty() && *seg != "." && *seg != "..")
        .unwrap_or("");
    let stem_raw = if leaf.len() >= 5 && leaf.as_bytes()[leaf.len() - 5..].eq_ignore_ascii_case(b".json") {
        &leaf[..leaf.len() - 5]
    } else {
        leaf
    };
    let mut clean = String::with_capacity(stem_raw.len().min(MAX_STEM_LEN));
    let mut prev_dot = false;
    for ch in stem_raw.chars() {
        if clean.len() >= MAX_STEM_LEN {
            break;
        }
        if ch.is_ascii_alphanumeric() || ch == '_' || ch == '-' {
            clean.push(ch);
            prev_dot = false;
        } else if ch == '.' {
            if !clean.is_empty() && !prev_dot {
                clean.push('.');
                prev_dot = true;
            }
        } else if !clean.is_empty() && !clean.ends_with('_') {
            clean.push('_');
            prev_dot = false;
        }
    }
    let stem = clean.trim_matches(|c| c == '_' || c == '.' || c == '-');
    let final_stem = if stem.is_empty() {
        "custom_engine"
    } else {
        stem
    };
    format!("{final_stem}.json")
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::{Pos2, Rect, Vec2};
    use std::fs;
    use std::thread;
    use std::time::{Duration, SystemTime, UNIX_EPOCH};

    fn run_frame_with_input(
        app: &mut EngineSimApp,
        ctx: &egui::Context,
        raw_input: egui::RawInput,
    ) -> egui::FullOutput {
        let mut full = ctx.run_ui(raw_input, |ui| {
            app.render_frame(ui);
        });
        full.textures_delta.clear();
        ctx.tex_manager().write().take_delta().clear();
        full
    }

    fn key_event(key: Key, pressed: bool) -> egui::Event {
        egui::Event::Key {
            key,
            physical_key: None,
            pressed,
            repeat: false,
            modifiers: Modifiers::NONE,
        }
    }

    fn default_raw_input() -> egui::RawInput {
        egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
            ..Default::default()
        }
    }

    #[test]
    fn fallback_config_and_palette_conversion_are_valid() {
        let fallback = fallback_engine_config();
        assert!(fallback.validate().is_ok());

        for theme in UiTheme::builtin_themes() {
            let pal = palette_from_theme(&theme);
            let studio_pal = studio_3d_palette_from_theme(&theme);
            assert_eq!(pal.bg, theme.bg_color());
            assert_eq!(pal.surface, theme.surface_color());
            assert_eq!(pal.border, theme.border_color());
            assert_eq!(pal.border_soft, theme.border_soft_color());
            assert_eq!(pal.fg, theme.fg_color());
            assert_eq!(pal.fg_dim, theme.fg_dim_color());
            assert_eq!(pal.accent, theme.accent_color());
            assert_eq!(pal.orange, theme.orange_color());
            assert_eq!(pal.green, theme.green_color());
            assert_eq!(pal.red, theme.red_color());
            assert_eq!(pal.pink, theme.pink_color());

            assert_eq!(studio_pal.bg, theme.bg_color());
            assert_eq!(studio_pal.surface, theme.surface_color());
            assert_eq!(studio_pal.border, theme.border_color());
            assert_eq!(studio_pal.border_soft, theme.border_soft_color());
            assert_eq!(studio_pal.fg, theme.fg_color());
            assert_eq!(studio_pal.fg_dim, theme.fg_dim_color());
            assert_eq!(studio_pal.accent, theme.accent_color());
            assert_eq!(studio_pal.orange, theme.orange_color());
            assert_eq!(studio_pal.green, theme.green_color());
            assert_eq!(studio_pal.red, theme.red_color());
            assert_eq!(studio_pal.pink, theme.pink_color());
        }
    }

    #[test]
    fn pipe_metrics_and_preset_filename_sanitization_are_safe() {
        assert_eq!(sanitize_preset_filename("custom_v8.json"), "custom_v8.json");
        assert_eq!(sanitize_preset_filename("custom_v8"), "custom_v8.json");
        assert_eq!(
            sanitize_preset_filename("../../etc/passwd"),
            "passwd.json"
        );
        assert_eq!(
            sanitize_preset_filename("..\\..\\custom\\my..v8.json"),
            "my.v8.json"
        );
        assert_eq!(sanitize_preset_filename(".."), "custom_engine.json");
        assert_eq!(sanitize_preset_filename(""), "custom_engine.json");

        let mut cfg = fallback_engine_config();
        assert!(cfg.exhaust_nodes.is_empty());
        cfg.exhaust_topology = ExhaustTopology::None;
        assert_eq!(compute_designer_pipe_metrics(&cfg, true).2, 0);

        cfg.exhaust_topology = ExhaustTopology::Zoomies;
        let (len_z, vol_z, cells_z, _, _, ram_z) = compute_designer_pipe_metrics(&cfg, true);
        assert!((len_z - 620.0).abs() < 1e-6);
        assert!(vol_z > 0.0 && cells_z > 0 && ram_z >= 1000.0);

        cfg.exhaust_topology = ExhaustTopology::XPipe;
        let (len_x, vol_x, cells_x, _, _, _) = compute_designer_pipe_metrics(&cfg, true);
        assert!((len_x - 1680.0).abs() < 1e-6);
        assert!(vol_x > 0.0 && cells_x > 0);
    }

    #[test]
    fn headless_initialization_keybinds_modifiers_and_screens_work() {
        let ctx = egui::Context::default();
        let mut app = EngineSimApp::new_with_context(&ctx, true);

        assert_eq!(app.screen(), AppScreen::Simulator);
        assert_eq!(app.view_mode(), Screen1ViewMode::ThreeView);
        assert!(!app.presets().is_empty());
        assert_eq!(
            app.presets()[app.ui_state().selected_preset_idx].file_name,
            "car_v8_xpipe.json"
        );
        assert!(app.themes().len() >= 4);

        // First render pass
        let out = run_frame_with_input(&mut app, &ctx, default_raw_input());
        assert!(!out.shapes.is_empty());
        assert!(ctx.has_requested_repaint());

        // Headless snapshot sanity check + initial mixer sync check
        let snap0 = app.sim.read_snapshot().clone();
        assert_eq!(snap0.cyl_count, 8);
        assert!(!snap0.ignition_on);
        assert!(!snap0.starter_on);
        assert!(snap0.rpm.is_finite());
        assert_eq!(app.ui_state().env_ir_idx, EnvIrPreset::DynoRoom as u8);
        assert_eq!(app.audio_ctrl.env_ir(), EnvIrPreset::DynoRoom);
        assert!((app.audio_ctrl.master_volume() - app.ui_state().master_volume).abs() < 1e-6);
        assert!((app.audio_ctrl.convolution_mix() - app.ui_state().convolution_mix).abs() < 1e-6);
        assert!((app.audio_ctrl.hf_boost_gain() - app.ui_state().hf_boost_gain).abs() < 1e-6);
        assert!((app.audio_ctrl.lf_noise_level() - app.ui_state().lf_noise_level).abs() < 1e-6);
        assert!((app.audio_ctrl.hf_noise_level() - app.ui_state().hf_noise_level).abs() < 1e-6);
        assert_eq!(app.audio_ctrl.is_leveler_enabled(), app.ui_state().leveler_enabled);

        // [A] Ignition toggle + [S] Starter hold + [E] Hold-to-Rev (50.0%)
        let mut inp = default_raw_input();
        inp.events.push(key_event(Key::A, true));
        inp.events.push(key_event(Key::S, true));
        inp.events.push(key_event(Key::E, true));
        run_frame_with_input(&mut app, &ctx, inp);

        let mut cranking = false;
        for _ in 0..200 {
            thread::sleep(Duration::from_millis(10));
            let s = app.sim.read_snapshot();
            if s.ignition_on && s.starter_on && (s.throttle_pct - 50.0).abs() < 0.05 {
                cranking = true;
                break;
            }
        }
        assert!(cranking, "ignition, starter, and E=50% throttle should update in worker");

        // Window focus lost must release momentary starter [S] and unlatched throttle
        let mut lost_focus = default_raw_input();
        lost_focus.focused = false;
        lost_focus.events.push(egui::Event::WindowFocused(false));
        run_frame_with_input(&mut app, &ctx, lost_focus);

        let mut starter_released = false;
        for _ in 0..200 {
            thread::sleep(Duration::from_millis(10));
            let s = app.sim.read_snapshot();
            if !s.starter_on && s.throttle_pct < 0.01 {
                starter_released = true;
                break;
            }
        }
        assert!(starter_released, "window focus loss must release starter and unlatched throttle");

        // [Q / W / E / R] Hold-to-Rev targets (1.2%, 12.0%, 50.0%, 100.0%) + release->0% + Space latch + Space+Scroll
        for (key, expected_pct) in [
            (Key::Q, 1.2_f32),
            (Key::W, 12.0),
            (Key::E, 50.0),
            (Key::R, 100.0),
        ] {
            let mut k_down = default_raw_input();
            k_down.events.push(key_event(key, true));
            run_frame_with_input(&mut app, &ctx, k_down);
            let mut hit = false;
            for _ in 0..100 {
                thread::sleep(Duration::from_millis(5));
                if (app.sim.read_snapshot().throttle_pct - expected_pct).abs() < 0.02 {
                    hit = true;
                    break;
                }
            }
            assert!(hit, "{key:?} should set throttle to {expected_pct}%");

            let mut k_up = default_raw_input();
            k_up.events.push(key_event(key, false));
            run_frame_with_input(&mut app, &ctx, k_up);
            let mut zeroed = false;
            for _ in 0..100 {
                thread::sleep(Duration::from_millis(5));
                if app.sim.read_snapshot().throttle_pct < 0.01 {
                    zeroed = true;
                    break;
                }
            }
            assert!(zeroed, "releasing {key:?} without Space must return throttle to 0%");
        }

        // Hold [E] (50.0%) + [Space], release [E] -> latched at 50.0%, then Space+Scroll (+5 notches = +0.05% -> 50.05%)
        let mut hold_e_space = default_raw_input();
        hold_e_space.events.push(key_event(Key::E, true));
        hold_e_space.events.push(key_event(Key::Space, true));
        run_frame_with_input(&mut app, &ctx, hold_e_space);
        let mut rel_e_keep_space = default_raw_input();
        rel_e_keep_space.events.push(key_event(Key::E, false));
        run_frame_with_input(&mut app, &ctx, rel_e_keep_space);
        let mut latched_50 = false;
        for _ in 0..100 {
            thread::sleep(Duration::from_millis(5));
            if (app.sim.read_snapshot().throttle_pct - 50.0).abs() < 0.02 {
                latched_50 = true;
                break;
            }
        }
        assert!(latched_50, "releasing E while Space is held must keep throttle latched at 50.0%");

        let mut fine_wheel = default_raw_input();
        fine_wheel.events.push(egui::Event::MouseWheel {
            unit: egui::MouseWheelUnit::Line,
            delta: Vec2::new(0.0, 5.0),
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            modifiers: Modifiers::NONE,
        });
        run_frame_with_input(&mut app, &ctx, fine_wheel);
        let mut fine_applied = false;
        for _ in 0..100 {
            thread::sleep(Duration::from_millis(5));
            if (app.sim.read_snapshot().throttle_pct - 50.05).abs() < 0.005 {
                fine_applied = true;
                break;
            }
        }
        assert!(fine_applied, "Space+MouseWheel outside dials must adjust fine throttle by 0.01%/notch");
        let mut rel_space = default_raw_input();
        rel_space.events.push(key_event(Key::Space, false));
        run_frame_with_input(&mut app, &ctx, rel_space);

        // Space+MouseWheel WHILE hovering Mixer Vol. dial adjusts Vol. (+0.005) and NOT throttle!
        let left_w = (1440.0_f32 * 0.3333).round();
        let row4_top = 900.0_f32 * (0.125 + 0.048 + 0.048);
        let row4_h = 900.0_f32 * 0.122;
        let vol_center = Pos2::new((left_w / 6.0) * 0.5, row4_top + row4_h * 0.5);
        let vol_before_hover = app.audio_ctrl.master_volume();
        let mut hover_vol_space = default_raw_input();
        hover_vol_space.events.push(key_event(Key::Space, true));
        hover_vol_space.events.push(egui::Event::PointerMoved(vol_center));
        hover_vol_space.events.push(egui::Event::MouseWheel {
            unit: egui::MouseWheelUnit::Line,
            delta: Vec2::new(0.0, 1.0),
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            modifiers: Modifiers::NONE,
        });
        run_frame_with_input(&mut app, &ctx, hover_vol_space);
        assert!(
            (app.audio_ctrl.master_volume() - (vol_before_hover + 0.005)).abs() < 1e-4,
            "Space+Wheel over Vol. dial must adjust Vol. finely by 0.005"
        );
        thread::sleep(Duration::from_millis(30));
        assert!(
            (app.sim.read_snapshot().throttle_pct - 50.05).abs() < 0.005,
            "Space+Wheel over Vol. dial must NOT adjust fine throttle"
        );
        let mut rel_space_hover = default_raw_input();
        rel_space_hover.events.push(key_event(Key::Space, false));
        run_frame_with_input(&mut app, &ctx, rel_space_hover);

        // [.] Hold engages brakes (snap.brake_pct == 100.0 & ui_state.brake_pct == 100.0), release clears
        let mut dot_down = default_raw_input();
        dot_down.events.push(key_event(Key::Period, true));
        run_frame_with_input(&mut app, &ctx, dot_down);
        let mut braked = false;
        for _ in 0..100 {
            thread::sleep(Duration::from_millis(5));
            let s = app.sim.read_snapshot();
            if s.brake_pct > 99.0 {
                braked = true;
                break;
            }
        }
        assert!(braked, "[.] hold must engage brakes");
        assert!(app.ui_state().brake_pct > 99.0);
        assert!(app.ui_state().info_messages.iter().any(|m| m == "BRAKES ENGAGED"));

        let mut dot_up = default_raw_input();
        dot_up.events.push(key_event(Key::Period, false));
        run_frame_with_input(&mut app, &ctx, dot_up);
        let mut unbraked = false;
        for _ in 0..100 {
            thread::sleep(Duration::from_millis(5));
            if app.sim.read_snapshot().brake_pct < 0.1 {
                unbraked = true;
                break;
            }
        }
        assert!(unbraked, "[.] release must disengage brakes");
        run_frame_with_input(&mut app, &ctx, default_raw_input());
        assert!(app.ui_state().brake_pct < 0.1);

        // [ArrowUp] / [ArrowDown] shifting & [D] / [H] dyno toggles (0.300s manual shift)
        let mut inp_drive = default_raw_input();
        inp_drive.events.push(key_event(Key::ArrowUp, true));
        inp_drive.events.push(key_event(Key::D, true));
        inp_drive.events.push(key_event(Key::H, true));
        run_frame_with_input(&mut app, &ctx, inp_drive);

        let mut drove = false;
        for _ in 0..400 {
            thread::sleep(Duration::from_millis(10));
            let s = app.sim.read_snapshot();
            if s.gear_index == 1 && !s.shift_in_progress && s.dyno_on && s.dyno_hold_on {
                drove = true;
                break;
            }
        }
        assert!(drove, "ArrowUp, D, and H should update gear and dyno flags");

        let mut inp_down = default_raw_input();
        inp_down.events.push(key_event(Key::ArrowDown, true));
        run_frame_with_input(&mut app, &ctx, inp_down);
        let mut shifted_neutral = false;
        for _ in 0..400 {
            thread::sleep(Duration::from_millis(10));
            let s = app.sim.read_snapshot();
            if s.gear_index == 0 && !s.shift_in_progress {
                shifted_neutral = true;
                break;
            }
        }
        assert!(shifted_neutral, "ArrowDown should shift back to Neutral");
        // Render one frame post-shift so tracked clutch target resyncs cleanly
        run_frame_with_input(&mut app, &ctx, default_raw_input());

        // [Shift + MouseWheel] adjusts Clutch & [Ctrl + MouseWheel] adjusts Time Warp
        let mut inp_mods = default_raw_input();
        inp_mods.events.push(egui::Event::MouseWheel {
            unit: egui::MouseWheelUnit::Line,
            delta: Vec2::new(0.0, -4.0),
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            modifiers: Modifiers::SHIFT,
        });
        inp_mods.events.push(egui::Event::MouseWheel {
            unit: egui::MouseWheelUnit::Line,
            delta: Vec2::new(0.0, -5.0),
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            modifiers: Modifiers::CTRL,
        });
        run_frame_with_input(&mut app, &ctx, inp_mods);

        let mut mods_applied = false;
        for _ in 0..200 {
            thread::sleep(Duration::from_millis(10));
            let s = app.sim.read_snapshot();
            if (s.clutch_pct - 80.0).abs() < 0.5 && (s.time_warp - 0.75).abs() < 0.02 {
                mods_applied = true;
                break;
            }
        }
        assert!(mods_applied, "Shift+Wheel clutch and Ctrl+Wheel time_warp must apply");

        // [Shift] depresses clutch to 0% and release restores 100%; [U] / [T] ramp clutch
        let mut shift_hold = default_raw_input();
        shift_hold
            .events
            .push(egui::Event::ModifiersChanged(Modifiers::SHIFT));
        run_frame_with_input(&mut app, &ctx, shift_hold);
        let mut depressed = false;
        for _ in 0..100 {
            thread::sleep(Duration::from_millis(5));
            if app.sim.read_snapshot().clutch_pct < 0.5 {
                depressed = true;
                break;
            }
        }
        assert!(depressed, "holding Shift must depress clutch to 0%");
        let mut shift_release = default_raw_input();
        shift_release
            .events
            .push(egui::Event::ModifiersChanged(Modifiers::NONE));
        run_frame_with_input(&mut app, &ctx, shift_release);
        let mut reengaged = false;
        for _ in 0..100 {
            thread::sleep(Duration::from_millis(5));
            if app.sim.read_snapshot().clutch_pct > 99.5 {
                reengaged = true;
                break;
            }
        }
        assert!(reengaged, "releasing Shift must re-engage clutch to 100%");

        // [U] ramps clutch down smoothly, [Y] freezes position, [T] ramps clutch back up
        let mut u_hold = default_raw_input();
        u_hold.events.push(key_event(Key::U, true));
        for _ in 0..8 {
            run_frame_with_input(&mut app, &ctx, u_hold.clone());
            u_hold.events.clear();
        }
        let target_after_u = app.clutch_target_pct;
        for _ in 0..100 {
            thread::sleep(Duration::from_millis(5));
            if (app.sim.read_snapshot().clutch_pct - target_after_u).abs() < 0.05 {
                break;
            }
        }
        let clutch_after_u = app.sim.read_snapshot().clutch_pct;
        assert!(clutch_after_u < 99.0, "[U] must ramp clutch down (got {clutch_after_u})");

        let mut y_hold = default_raw_input();
        y_hold.events.push(key_event(Key::U, false));
        y_hold.events.push(key_event(Key::Y, true));
        y_hold.events.push(key_event(Key::T, true));
        for _ in 0..4 {
            run_frame_with_input(&mut app, &ctx, y_hold.clone());
            y_hold.events.clear();
        }
        thread::sleep(Duration::from_millis(30));
        assert!(
            (app.sim.read_snapshot().clutch_pct - clutch_after_u).abs() < 1.0,
            "[Y] hold must freeze clutch position"
        );

        let mut t_hold = default_raw_input();
        t_hold.events.push(key_event(Key::Y, false));
        for _ in 0..10 {
            run_frame_with_input(&mut app, &ctx, t_hold.clone());
            t_hold.events.clear();
        }
        let mut t_ramped = false;
        for _ in 0..100 {
            thread::sleep(Duration::from_millis(5));
            if app.sim.read_snapshot().clutch_pct > clutch_after_u {
                t_ramped = true;
                break;
            }
        }
        assert!(t_ramped, "[T] hold must ramp clutch up toward 100%");
        let mut rel_t = default_raw_input();
        rel_t.events.push(key_event(Key::T, false));
        run_frame_with_input(&mut app, &ctx, rel_t);
        app.apply_clutch_target(100.0);
        thread::sleep(Duration::from_millis(20));
        run_frame_with_input(&mut app, &ctx, default_raw_input());

        // [Z / X / C / V / B / N / G + MouseWheel] mixer, sim freq, and dyno hold speed
        let wheel_line = |dy: f32| egui::Event::MouseWheel {
            unit: egui::MouseWheelUnit::Line,
            delta: Vec2::new(0.0, dy),
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            modifiers: Modifiers::NONE,
        };
        let scroll_param_key = |app: &mut EngineSimApp, key: Key, dy: f32| {
            let mut down = default_raw_input();
            down.events.push(key_event(key, true));
            down.events.push(wheel_line(dy));
            run_frame_with_input(app, &ctx, down);
            let mut up = default_raw_input();
            up.events.push(key_event(key, false));
            run_frame_with_input(app, &ctx, up);
        };
        let v0 = app.audio_ctrl.master_volume();
        scroll_param_key(&mut app, Key::Z, 1.0);
        assert!((app.audio_ctrl.master_volume() - (v0 + 0.05)).abs() < 1e-4);

        let c0 = app.audio_ctrl.convolution_mix();
        scroll_param_key(&mut app, Key::X, 2.0);
        assert!((app.audio_ctrl.convolution_mix() - (c0 + 0.10)).abs() < 1e-4);

        let hf0 = app.audio_ctrl.hf_boost_gain();
        scroll_param_key(&mut app, Key::C, 2.0);
        assert!((app.audio_ctrl.hf_boost_gain() - (hf0 + 0.10)).abs() < 1e-4);

        let lf0 = app.audio_ctrl.lf_noise_level();
        scroll_param_key(&mut app, Key::V, 2.0);
        assert!((app.audio_ctrl.lf_noise_level() - (lf0 + 0.04)).abs() < 1e-4);

        let hfn0 = app.audio_ctrl.hf_noise_level();
        scroll_param_key(&mut app, Key::B, 2.0);
        assert!((app.audio_ctrl.hf_noise_level() - (hfn0 + 0.04)).abs() < 1e-4);

        let sf0 = app.audio_ctrl.sim_freq_hz();
        scroll_param_key(&mut app, Key::N, 2.0);
        let mut n_applied = false;
        for _ in 0..200 {
            thread::sleep(Duration::from_millis(5));
            let snap_hz = app.sim.read_snapshot().sim_freq_hz;
            let audio_hz = app.audio_ctrl.sim_freq_hz();
            if (snap_hz - (sf0 + 1000.0)).abs() < 2.0 && (audio_hz - (sf0 + 1000.0)).abs() < 2.0 {
                n_applied = true;
                break;
            }
        }
        assert!(n_applied, "[N]+Scroll must update both snapshot sim_freq_hz and audio_ctrl");

        // Fine 0.1x rate with Space + N (+10 Hz per notch)
        let mut fine_n = default_raw_input();
        fine_n.events.push(key_event(Key::Space, true));
        fine_n.events.push(key_event(Key::N, true));
        fine_n.events.push(wheel_line(1.0));
        run_frame_with_input(&mut app, &ctx, fine_n);
        let mut rel_n = default_raw_input();
        rel_n.events.push(key_event(Key::N, false));
        rel_n.events.push(key_event(Key::Space, false));
        run_frame_with_input(&mut app, &ctx, rel_n);
        let mut fine_n_applied = false;
        for _ in 0..200 {
            thread::sleep(Duration::from_millis(5));
            let snap_hz = app.sim.read_snapshot().sim_freq_hz;
            let audio_hz = app.audio_ctrl.sim_freq_hz();
            if (snap_hz - (sf0 + 1010.0)).abs() < 2.0 && (audio_hz - (sf0 + 1010.0)).abs() < 2.0 {
                fine_n_applied = true;
                break;
            }
        }
        assert!(fine_n_applied, "[Space+N]+Scroll must fine-step both snapshot sim_freq_hz and audio_ctrl");

        let dr0 = app.ui_state().dyno_hold_rpm;
        scroll_param_key(&mut app, Key::G, 2.0);
        assert!((app.ui_state().dyno_hold_rpm - (dr0 + 200.0)).abs() < 1.0);
        assert!(app.ui_state().info_messages.iter().any(|m| m.starts_with("[G] - Set dyno speed to")));

        // [Tab] cycles 3 view modes without stealing widget focus & [F5] toggles console
        let mut inp_tab1 = default_raw_input();
        inp_tab1.events.push(key_event(Key::Tab, true));
        inp_tab1.events.push(key_event(Key::F5, true));
        run_frame_with_input(&mut app, &ctx, inp_tab1);
        assert_eq!(app.view_mode(), Screen1ViewMode::EngineOnly);
        assert!(app.ui_state().console_open);
        assert!(ctx.memory(|m| m.focused().is_none()));

        let mut inp_tab2 = default_raw_input();
        inp_tab2.events.push(key_event(Key::Tab, true));
        run_frame_with_input(&mut app, &ctx, inp_tab2);
        assert_eq!(app.view_mode(), Screen1ViewMode::SplitEngineGauge);
        assert!(ctx.memory(|m| m.focused().is_none()));

        let mut inp_tab3 = default_raw_input();
        inp_tab3.events.push(key_event(Key::Tab, true));
        run_frame_with_input(&mut app, &ctx, inp_tab3);
        assert_eq!(app.view_mode(), Screen1ViewMode::ThreeView);
        assert!(ctx.memory(|m| m.focused().is_none()));

        // Close console before testing P / ArrowRight / Insert / F / I / Num3 / Enter / Escape
        let mut close_con = default_raw_input();
        close_con.events.push(key_event(Key::F5, true));
        run_frame_with_input(&mut app, &ctx, close_con);
        assert!(!app.ui_state().console_open);

        // [P] pauses sim & mutes audio; [ArrowRight] steps 1 frame while paused; second [P] unpauses
        app.sim.send_command(ControlCommand::SetStarter(true));
        for _ in 0..40 {
            thread::sleep(Duration::from_millis(5));
            if app.sim.read_snapshot().rpm > 120.0 {
                break;
            }
        }
        let mut inp_pause1 = default_raw_input();
        inp_pause1.events.push(key_event(Key::P, true));
        run_frame_with_input(&mut app, &ctx, inp_pause1);
        assert!(app.is_paused());
        assert!(app.audio_ctrl.is_muted());
        thread::sleep(Duration::from_millis(30));

        // [ArrowRight] steps single frame while staying paused
        let angle_before_step = app.sim.read_snapshot().crank_angle_rad;
        let mut inp_step = default_raw_input();
        inp_step.events.push(key_event(Key::ArrowRight, true));
        run_frame_with_input(&mut app, &ctx, inp_step);
        let mut stepped_ok = false;
        for _ in 0..40 {
            thread::sleep(Duration::from_millis(10));
            if (app.sim.read_snapshot().crank_angle_rad - angle_before_step).abs() > 1e-4 {
                stepped_ok = true;
                break;
            }
        }
        assert!(stepped_ok, "[ArrowRight] must advance crank_angle_rad while paused");
        assert!(app.is_paused());
        assert!(app.ui_state().info_messages.iter().any(|m| m == "STEP +1 FRAME"));

        // [Comma] / [M] render layer logs
        let mut inp_layers = default_raw_input();
        inp_layers.events.push(key_event(Key::Comma, true));
        run_frame_with_input(&mut app, &ctx, inp_layers);
        assert!(app.ui_state().info_messages.iter().any(|m| m.starts_with("[,] - Set render layer to")));
        let mut inp_layers_m = default_raw_input();
        inp_layers_m.events.push(key_event(Key::M, true));
        run_frame_with_input(&mut app, &ctx, inp_layers_m);
        assert!(app.ui_state().info_messages.iter().any(|m| m.starts_with("[M] - Set render layer to")));

        app.sim.send_command(ControlCommand::SetStarter(false));
        let mut inp_pause2 = default_raw_input();
        inp_pause2.events.push(key_event(Key::P, true));
        run_frame_with_input(&mut app, &ctx, inp_pause2);
        assert!(!app.is_paused());
        assert!(!app.audio_ctrl.is_muted());

        // Respect explicit user mute across pause/unpause cycle via [P]
        app.route_simulator_output(
            &ctx,
            SimulatorScreenOutput {
                muted_changed: Some(true),
                ..Default::default()
            },
            &snap0,
        );
        assert!(app.audio_ctrl.is_muted());
        let mut inp_pause3 = default_raw_input();
        inp_pause3.events.push(key_event(Key::P, true));
        run_frame_with_input(&mut app, &ctx, inp_pause3);
        assert!(app.is_paused());
        assert!(app.audio_ctrl.is_muted());
        let mut inp_pause4 = default_raw_input();
        inp_pause4.events.push(key_event(Key::P, true));
        run_frame_with_input(&mut app, &ctx, inp_pause4);
        assert!(!app.is_paused());
        assert!(app.audio_ctrl.is_muted());

        // [Insert] toggles perf overlay, [F] logs fullscreen, [I] logs peak, [3] sets 0.25x warp, [Enter] reloads
        let mut inp_misc = default_raw_input();
        inp_misc.events.push(key_event(Key::Insert, true));
        inp_misc.events.push(key_event(Key::F, true));
        inp_misc.events.push(key_event(Key::I, true));
        inp_misc.events.push(key_event(Key::Num3, true));
        run_frame_with_input(&mut app, &ctx, inp_misc);
        assert!(app.ui_state().perf_overlay_open);
        assert!(app.ui_state().info_messages.iter().any(|m| m == "Entered fullscreen mode"));
        assert!(app.ui_state().info_messages.iter().any(|m| m.starts_with("PEAK:")));
        assert!(app.ui_state().info_messages.iter().any(|m| m == "Time warp: 0.25x"));
        let mut warp_hit = false;
        for _ in 0..100 {
            thread::sleep(Duration::from_millis(5));
            if (app.sim.read_snapshot().time_warp - 0.25).abs() < 0.01 {
                warp_hit = true;
                break;
            }
        }
        assert!(warp_hit, "[3] must set time_warp to 0.25");

        let prev_xfade_reload = app.audio_ctrl.crossfade_seq();
        let mut inp_enter = default_raw_input();
        inp_enter.events.push(key_event(Key::Enter, true));
        run_frame_with_input(&mut app, &ctx, inp_enter);
        assert!(app.audio_ctrl.crossfade_seq() > prev_xfade_reload);
        assert!(app.ui_state().info_messages.iter().any(|m| m == "Preset reloaded"));

        // Switch to full Designer screen, render it, verify [Esc] closes JSON modal first, then returns
        app.route_simulator_output(
            &ctx,
            SimulatorScreenOutput {
                switch_to_designer: true,
                ..Default::default()
            },
            &snap0,
        );
        assert_eq!(app.screen(), AppScreen::Designer);
        let designer_out = run_frame_with_input(&mut app, &ctx, default_raw_input());
        assert!(!designer_out.shapes.is_empty());

        app.designer_state.json_modal_open = true;
        run_frame_with_input(&mut app, &ctx, default_raw_input());
        let mut inp_esc_modal = default_raw_input();
        inp_esc_modal.events.push(key_event(Key::Escape, true));
        run_frame_with_input(&mut app, &ctx, inp_esc_modal);
        assert_eq!(app.screen(), AppScreen::Designer);
        assert!(!app.designer_state.json_modal_open);

        let mut inp_esc = default_raw_input();
        inp_esc.events.push(key_event(Key::Escape, true));
        run_frame_with_input(&mut app, &ctx, inp_esc);
        assert_eq!(app.screen(), AppScreen::Simulator);
        assert!(!app.exit_requested());

        // [Escape] in Simulator with no modal/console open sets exit_requested
        let mut inp_esc_sim = default_raw_input();
        inp_esc_sim.events.push(key_event(Key::Escape, true));
        run_frame_with_input(&mut app, &ctx, inp_esc_sim);
        assert!(app.exit_requested());

        // Route preset switch, theme switch, and all 6 MixerCluster + EnvIR outputs
        let prev_xfade = app.audio_ctrl.crossfade_seq();
        if let Some(rotary_idx) = app
            .presets()
            .iter()
            .position(|p| p.file_name == "car_rotary_2rotor.json")
        {
            app.route_simulator_output(
                &ctx,
                SimulatorScreenOutput {
                    select_preset_idx: Some(rotary_idx),
                    ..Default::default()
                },
                &snap0,
            );
            assert!(app.audio_ctrl.crossfade_seq() > prev_xfade);
            let mut switched_rotary = false;
            for _ in 0..200 {
                thread::sleep(Duration::from_millis(10));
                if app.sim.read_snapshot().cyl_count == 2 {
                    switched_rotary = true;
                    break;
                }
            }
            assert!(switched_rotary, "preset switch must reload simulation worker");
        }

        if app.themes().len() > 1 {
            app.route_simulator_output(
                &ctx,
                SimulatorScreenOutput {
                    select_theme_idx: Some(1),
                    master_volume_changed: Some(0.5),
                    env_ir_changed: Some(1),
                    convolution_mix_changed: Some(0.72),
                    hf_boost_changed: Some(1.15),
                    lf_noise_changed: Some(0.31),
                    hf_noise_changed: Some(0.22),
                    leveler_changed: Some(false),
                    ..Default::default()
                },
                &snap0,
            );
            assert_eq!(app.ui_state().selected_theme_idx, 1);
            assert!((app.audio_ctrl.master_volume() - 0.5).abs() < 1e-4);
            assert_eq!(app.audio_ctrl.env_ir(), EnvIrPreset::OpenAir);
            assert!((app.audio_ctrl.convolution_mix() - 0.72).abs() < 1e-4);
            assert!((app.audio_ctrl.hf_boost_gain() - 1.15).abs() < 1e-4);
            assert!((app.audio_ctrl.lf_noise_level() - 0.31).abs() < 1e-4);
            assert!((app.audio_ctrl.hf_noise_level() - 0.22).abs() < 1e-4);
            assert!(!app.audio_ctrl.is_leveler_enabled());
        }

        // Rapid [S] press & immediate release must not leave starter stuck ON
        let mut s_press = default_raw_input();
        s_press.events.push(key_event(Key::S, true));
        run_frame_with_input(&mut app, &ctx, s_press);
        let mut s_rel = default_raw_input();
        s_rel.events.push(key_event(Key::S, false));
        run_frame_with_input(&mut app, &ctx, s_rel);
        thread::sleep(Duration::from_millis(50));
        assert!(!app.sim.read_snapshot().starter_on);
    }

    #[test]
    fn simulator_to_designer_live_edit_and_back_preserves_continuous_state() {
        let ctx = egui::Context::default();
        let mut app = EngineSimApp::new_with_context(&ctx, true);
        assert!(!app.cam_profiles.is_empty());
        assert!(!app.head_flows.is_empty());

        // Start engine (ignition ON + starter + throttle) until combustion catches past starter cutoff
        run_frame_with_input(&mut app, &ctx, default_raw_input());
        app.sim.send_command(ControlCommand::SetIgnition(true));
        app.sim.send_command(ControlCommand::SetStarter(true));
        app.sim.send_command(ControlCommand::SetThrottle(35.0));

        let mut running = false;
        for _ in 0..400 {
            thread::sleep(Duration::from_millis(10));
            let s = app.sim.read_snapshot();
            if s.ignition_on && s.rpm > 500.0 {
                running = true;
                break;
            }
        }
        assert!(running, "engine should fire and spin past starter cutoff before entering Designer");

        // Release starter cleanly and lower throttle to idle
        app.sim.send_command(ControlCommand::SetStarter(false));
        app.sim.send_command(ControlCommand::SetThrottle(15.0));
        let snap_before = app.sim.read_snapshot().clone();

        // Switch Simulator -> Designer and verify draft & Studio 3D target synced
        app.route_simulator_output(
            &ctx,
            SimulatorScreenOutput {
                switch_to_designer: true,
                ..Default::default()
            },
            &snap_before,
        );
        assert_eq!(app.screen(), AppScreen::Designer);
        assert!(!app.designer_state.dirty);
        assert_eq!(app.studio_3d_state.target, PipeEditTarget::Exhaust);

        // Render both 3D Pipe Studio and 2D Cutaway viewports inside Designer
        app.designer_state.viewport_tab = DesignerViewportTab::PipeStudio3D;
        let out_3d = run_frame_with_input(&mut app, &ctx, default_raw_input());
        assert!(!out_3d.shapes.is_empty());

        app.designer_state.viewport_tab = DesignerViewportTab::PistonCutaway2D;
        let out_2d = run_frame_with_input(&mut app, &ctx, default_raw_input());
        assert!(!out_2d.shapes.is_empty());

        // Apply live config edit in Designer (redline + exhaust topology + node tweak)
        let prev_xfade = app.audio_ctrl.crossfade_seq();
        app.designer_state.draft_config.redline_rpm = 8900.0;
        app.designer_state.draft_config.exhaust_topology = ExhaustTopology::TrueDual;
        if let Some(node) = app.designer_state.draft_config.exhaust_nodes.get_mut(1) {
            node.x += 0.25;
        }
        app.designer_state.dirty = true;
        app.designer_state.viewport_tab = DesignerViewportTab::PipeStudio3D;
        run_frame_with_input(&mut app, &ctx, default_raw_input());

        assert!(app.audio_ctrl.crossfade_seq() > prev_xfade);
        let mut live_synced = false;
        for _ in 0..200 {
            thread::sleep(Duration::from_millis(10));
            let shared = app.sim.current_config_snapshot();
            let snap = app.sim.read_snapshot();
            if (shared.config.redline_rpm - 8900.0).abs() < 1e-6
                && shared.config.exhaust_topology == ExhaustTopology::TrueDual
                && (snap.redline_rpm - 8900.0).abs() < 1.0
            {
                live_synced = true;
                break;
            }
        }
        assert!(live_synced, "Designer live edit must apply seamlessly to worker");

        // Save preset into isolated temp directory & confirm continuity preserves RPM
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let temp_assets = std::env::temp_dir().join(format!("engine_sim_app_save_{nanos}"));
        fs::create_dir_all(temp_assets.join("engines")).expect("create temp engines dir");
        app.assets_dir = temp_assets.clone();
        let saved_cfg = app.designer_state.draft_config.clone();
        app.route_designer_output(
            &ctx,
            DesignerScreenOutput {
                save_preset_to: Some(("../../custom_live_v8".to_owned(), saved_cfg)),
                switch_to_simulator: true,
                ..Default::default()
            },
            None,
            false,
        );
        assert_eq!(app.screen(), AppScreen::Simulator);
        assert!(temp_assets.join("engines/custom_live_v8.json").is_file());
        assert_eq!(
            app.presets()[app.ui_state().selected_preset_idx].file_name,
            "custom_live_v8.json"
        );

        let mut watch_updated = false;
        for _ in 0..200 {
            thread::sleep(Duration::from_millis(10));
            if app.sim.current_config_snapshot().source_path
                == Some(temp_assets.join("engines/custom_live_v8.json"))
            {
                watch_updated = true;
                break;
            }
        }
        assert!(watch_updated, "save_preset_to must update worker watch path");

        // Verify continuous simulation state preserved after returning to Simulator
        let sim_out = run_frame_with_input(&mut app, &ctx, default_raw_input());
        assert!(!sim_out.shapes.is_empty());
        let snap_after = app.sim.read_snapshot().clone();
        assert!(snap_after.ignition_on, "ignition state must be preserved");
        assert!(
            snap_after.rpm > 300.0,
            "RPM must remain continuous across Designer edit/save/return (got {})",
            snap_after.rpm
        );
        assert!((snap_after.redline_rpm - 8900.0).abs() < 1.0);

        let _ = fs::remove_dir_all(&temp_assets);
    }

    #[test]
    fn designer_save_bundle_writes_8_files_watches_dir_and_switches_to_simulator() {
        let ctx = egui::Context::default();
        let mut app = EngineSimApp::new_with_context(&ctx, true);

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let temp_assets = std::env::temp_dir().join(format!(
            "engine_sim_app_bundle_{}_{nanos}",
            std::process::id()
        ));
        fs::create_dir_all(temp_assets.join("engines")).expect("create temp engines dir");
        app.assets_dir = temp_assets.clone();
        app.screen = AppScreen::Designer;

        let mut bundle_cfg = app.designer_state.draft_config.clone();
        bundle_cfg.redline_rpm = 9300.0;

        app.route_designer_output(
            &ctx,
            DesignerScreenOutput {
                save_bundle_to: Some(("../../Custom Bundle V8!".to_owned(), bundle_cfg)),
                switch_to_simulator: true,
                ..Default::default()
            },
            None,
            false,
        );

        assert_eq!(app.screen(), AppScreen::Simulator);
        let expected_dir = temp_assets.join("engines/custom-bundle-v8");
        for rel in [
            "engine.json",
            "ignition.json",
            "vehicle.json",
            "parts/head.json",
            "parts/camshaft.json",
            "parts/intake.json",
            "parts/exhaust.json",
            "parts/fuel.json",
        ] {
            assert!(expected_dir.join(rel).is_file(), "missing bundle file {rel}");
        }

        let active_entry = &app.presets()[app.ui_state().selected_preset_idx];
        assert!(active_entry.is_bundle);
        assert_eq!(active_entry.file_name, "custom-bundle-v8");
        assert!(active_entry.display_name.ends_with("[Bundle]"));
        assert!(!app.designer_state.dirty);
        assert!(
            app.designer_state
                .status_banner
                .as_deref()
                .is_some_and(|s| s.contains("custom-bundle-v8"))
        );

        let mut watch_updated = false;
        for _ in 0..200 {
            thread::sleep(Duration::from_millis(10));
            let shared = app.sim.current_config_snapshot();
            if shared.source_path == Some(expected_dir.clone())
                && (shared.config.redline_rpm - 9300.0).abs() < 1e-6
            {
                watch_updated = true;
                break;
            }
        }
        assert!(watch_updated, "save_bundle_to must set worker watch path to bundle dir");

        let _ = fs::remove_dir_all(&temp_assets);
    }

    #[test]
    fn dyno_off_isolates_and_clears_peak_torque_and_power() {
        let ctx = egui::Context::default();
        let mut app = EngineSimApp::new_with_context(&ctx, true);

        // 1. Even if snapshot carries non-zero values while dyno_on=false, peaks stay 0.0.
        let mut snap_off = TelemetrySnapshot {
            dyno_on: false,
            power_hp: 310.0,
            torque_nm: 420.0,
            torque_lbft: 309.8,
            ..Default::default()
        };
        app.sync_tracked_targets_from_snapshot(&snap_off);
        assert_eq!(app.peak_power_hp, 0.0);
        assert_eq!(app.peak_torque_nm, 0.0);
        assert_eq!(app.peak_torque_lbft, 0.0);

        // 2. When dyno_on=true, peaks accumulate cleanly.
        let snap_on = TelemetrySnapshot {
            dyno_on: true,
            power_hp: 240.0,
            torque_nm: 330.0,
            torque_lbft: 243.4,
            ..Default::default()
        };
        app.sync_tracked_targets_from_snapshot(&snap_on);
        assert_eq!(app.peak_power_hp, 240.0);
        assert_eq!(app.peak_torque_nm, 330.0);
        assert_eq!(app.peak_torque_lbft, 243.4);

        // 3. Turning dyno OFF via ToggleDyno clears peaks immediately.
        app.route_simulator_output(
            &ctx,
            SimulatorScreenOutput {
                commands: vec![ControlCommand::ToggleDyno],
                ..Default::default()
            },
            &snap_on,
        );
        assert_eq!(app.peak_power_hp, 0.0);
        assert_eq!(app.peak_torque_nm, 0.0);
        assert_eq!(app.peak_torque_lbft, 0.0);

        // 4. Re-accumulate and verify SetDyno(false) + sync with dyno_on=false keeps peaks cleared.
        app.sync_tracked_targets_from_snapshot(&snap_on);
        assert_eq!(app.peak_power_hp, 240.0);
        app.route_simulator_output(
            &ctx,
            SimulatorScreenOutput {
                commands: vec![ControlCommand::SetDyno(false)],
                ..Default::default()
            },
            &snap_on,
        );
        assert_eq!(app.peak_power_hp, 0.0);

        app.sync_tracked_targets_from_snapshot(&snap_on);
        assert_eq!(app.peak_power_hp, 240.0);
        snap_off.power_hp = 500.0;
        app.sync_tracked_targets_from_snapshot(&snap_off);
        assert_eq!(app.peak_power_hp, 0.0);
        assert_eq!(app.peak_torque_nm, 0.0);
        assert_eq!(app.peak_torque_lbft, 0.0);
    }
}
