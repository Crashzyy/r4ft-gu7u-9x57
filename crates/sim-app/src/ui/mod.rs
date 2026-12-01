pub mod dials;
pub mod ignition_rings;
pub mod oscilloscope;

use egui::epaint::{PathShape, PathStroke};
use egui::{
    Align, Align2, Color32, CornerRadius, Id, Key, Layout, Modifiers, Pos2, Rect, Response,
    ScrollArea, Sense, Shape, Stroke, StrokeKind, Ui, UiBuilder, Vec2, Window,
};
use sim_core::schema::{EngineConfig, EngineLayout, ValvetrainType};
use sim_core::{ControlCommand, TelemetrySnapshot};

use crate::theme::UiTheme;
use dials::{DialArcZone, DialSpec, draw_analog_dial, draw_compact_kpi_card, draw_fuel_kpi_tile, draw_throttle_butterfly};
use ignition_rings::draw_ignition_rings;
use oscilloscope::{ScopeFocusChannel, draw_waveform_panel_with_channel};

const TIME_WARP_STEPS: [f32; 5] = [1.0, 0.5, 0.25, 0.1, 0.05];
const SIM_FREQ_STEPS: [f32; 4] = [24_000.0, 36_000.0, 48_000.0, 96_000.0];
const DYNO_RPM_STEPS: [f32; 6] = [1000.0, 2000.0, 3500.0, 5000.0, 7000.0, 8500.0];
const PSI_TO_BAR: f32 = 0.068_947_57;

/// Snaps non-finite values and near-zero magnitudes (`|v| < 0.5 * 10^(-decimals)`)
/// to exact positive `+0.0` so `-0` or `-0.0` never renders in UI telemetry.
#[inline]
pub fn sanitize_zero_f32(v: f32, decimals: u8) -> f32 {
    if !v.is_finite() {
        return 0.0;
    }
    let threshold = 0.5 * 10.0_f32.powi(-(decimals as i32));
    if v.abs() < threshold { 0.0 } else { v }
}

/// Double-precision counterpart of [`sanitize_zero_f32`].
#[inline]
pub fn sanitize_zero_f64(v: f64, decimals: u8) -> f64 {
    if !v.is_finite() {
        return 0.0;
    }
    let threshold = 0.5 * 10.0_f64.powi(-(decimals as i32));
    if v.abs() < threshold { 0.0 } else { v }
}

#[inline]
pub(crate) fn fmt_f32(v: f32, decimals: usize) -> String {
    let clean = sanitize_zero_f32(v, decimals.min(9) as u8);
    let mut s = format!("{clean:.decimals$}");
    if s.starts_with("-0") && s[2..].bytes().all(|b| b == b'0' || b == b'.') {
        s.remove(0);
    }
    s
}

#[inline]
pub(crate) fn fmt_signed_f32(v: f32, decimals: usize) -> String {
    let clean = sanitize_zero_f32(v, decimals.min(9) as u8);
    let mut s = format!("{clean:+.decimals$}");
    if s.starts_with("-0") && s[2..].bytes().all(|b| b == b'0' || b == b'.') {
        s.replace_range(0..1, "+");
    }
    s
}

#[inline]
pub(crate) fn fmt_f64(v: f64, decimals: usize) -> String {
    let clean = sanitize_zero_f64(v, decimals.min(9) as u8);
    let mut s = format!("{clean:.decimals$}");
    if s.starts_with("-0") && s[2..].bytes().all(|b| b == b'0' || b == b'.') {
        s.remove(0);
    }
    s
}

/// Extracts single-frame mouse wheel notches (`Line` / `Point` / `Page`) and `[Space]` fine-scroll modifier.
pub(crate) fn dial_scroll_notches(ui: &Ui) -> (f32, bool) {
    ui.input(|i| {
        let fine = i.key_down(Key::Space);
        let hold_param_key = i.key_down(Key::Z)
            || i.key_down(Key::X)
            || i.key_down(Key::C)
            || i.key_down(Key::V)
            || i.key_down(Key::B)
            || i.key_down(Key::N)
            || i.key_down(Key::G);
        if hold_param_key {
            return (0.0, fine);
        }
        let mut notches = 0.0_f32;
        for ev in &i.events {
            if let egui::Event::MouseWheel {
                unit,
                delta,
                phase: egui::TouchPhase::Move,
                modifiers,
                ..
            } = ev
            {
                let mods = *modifiers | i.modifiers;
                if mods.ctrl || mods.command || mods.shift || mods.alt {
                    continue;
                }
                let raw = if delta.y.abs() >= delta.x.abs() {
                    delta.y
                } else {
                    delta.x
                };
                notches += match unit {
                    egui::MouseWheelUnit::Line => raw,
                    egui::MouseWheelUnit::Point => raw / 24.0,
                    egui::MouseWheelUnit::Page => raw * 4.0,
                };
            }
        }
        (notches, fine)
    })
}

/// Three view layouts toggled via `[Tab]` or HUD switcher.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Screen1ViewMode {
    ThreeView,
    EngineOnly,
    SplitEngineGauge,
}

impl Screen1ViewMode {
    pub fn next(self) -> Self {
        match self {
            Self::ThreeView => Self::EngineOnly,
            Self::EngineOnly => Self::SplitEngineGauge,
            Self::SplitEngineGauge => Self::ThreeView,
        }
    }

    pub fn label_id(self) -> &'static str {
        match self {
            Self::ThreeView => "3-PANEL",
            Self::EngineOnly => "MESIN PENUH",
            Self::SplitEngineGauge => "BELAH 55/45",
        }
    }
}

/// Persistent UI state for the Classic 3-View Simulator Screen.
#[derive(Debug, Clone)]
pub struct Screen1UiState {
    pub view_mode: Screen1ViewMode,
    pub console_open: bool,
    pub selected_preset_idx: usize,
    pub selected_theme_idx: usize,
    pub master_volume: f32,
    pub muted: bool,
    pub env_ir_idx: u8,
    pub dyno_hold_rpm: f32,
    pub canvas_zoom: f32,
    pub convolution_mix: f32,
    pub hf_boost_gain: f32,
    pub lf_noise_level: f32,
    pub hf_noise_level: f32,
    pub leveler_enabled: bool,
    pub info_messages: Vec<String>,
    pub brake_pct: f32,
    pub scope_channel: ScopeFocusChannel,
    pub audio_buffer_fill: f32,
    pub audio_latency_ms: f32,
    pub perf_overlay_open: bool,
}

impl Default for Screen1UiState {
    fn default() -> Self {
        Self {
            view_mode: Screen1ViewMode::ThreeView,
            console_open: false,
            selected_preset_idx: 0,
            selected_theme_idx: 0,
            master_volume: 0.85,
            muted: false,
            env_ir_idx: 0,
            dyno_hold_rpm: 2000.0,
            canvas_zoom: 1.0,
            convolution_mix: 0.45,
            hf_boost_gain: 0.40,
            lf_noise_level: 0.08,
            hf_noise_level: 0.05,
            leveler_enabled: true,
            info_messages: Vec::new(),
            brake_pct: 0.0,
            scope_channel: ScopeFocusChannel::All,
            audio_buffer_fill: 0.0,
            audio_latency_ms: 0.0,
            perf_overlay_open: false,
        }
    }
}

/// Actions and commands emitted by the Classic Simulator Screen each frame.
#[derive(Debug, Default)]
pub struct SimulatorScreenOutput {
    pub commands: Vec<ControlCommand>,
    pub switch_to_designer: bool,
    pub select_preset_idx: Option<usize>,
    pub select_theme_idx: Option<usize>,
    pub master_volume_changed: Option<f32>,
    pub muted_changed: Option<bool>,
    pub env_ir_changed: Option<u8>,
    pub reload_requested: bool,
    pub exit_requested: bool,
    pub convolution_mix_changed: Option<f32>,
    pub hf_boost_changed: Option<f32>,
    pub lf_noise_changed: Option<f32>,
    pub hf_noise_changed: Option<f32>,
    pub leveler_changed: Option<bool>,
    pub wheel_consumed: bool,
}

#[derive(Debug, Clone, Default)]
struct TransientModalState {
    preset_modal_open: bool,
    theme_modal_open: bool,
    fps_ema: f32,
}

/// Renders Screen 1 (`Classic 3-View Telemetry HUD` / `Engine Only` / `Split 55/45`).
#[allow(clippy::too_many_arguments)]
pub fn draw_classic_simulator_screen(
    ui: &mut Ui,
    state: &mut Screen1UiState,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    theme: &UiTheme,
    preset_names: &[String],
    theme_names: &[String],
    audio_stats: (u64, f32, bool),
    draw_engine_canvas: impl FnOnce(&mut Ui, Rect, f32),
) -> SimulatorScreenOutput {
    let mut out = SimulatorScreenOutput::default();
    let total_rect = ui.available_rect_before_wrap();
    ui.allocate_rect(total_rect, Sense::hover());

    if total_rect.width() < 64.0 || total_rect.height() < 64.0 {
        return out;
    }

    let modal_id = Id::unique("screen1_transient_modal_state");
    let mut modal = ui.ctx().data(|d| d.get_temp::<TransientModalState>(modal_id).unwrap_or_default());

    let raw_dt = ui.input(|i| i.stable_dt).max(0.001);
    let inst_fps = (1.0 / raw_dt).clamp(1.0, 240.0);
    modal.fps_ema = if modal.fps_ema <= 1.0 {
        inst_fps
    } else {
        modal.fps_ema * 0.90 + inst_fps * 0.10
    };

    handle_keyboard_shortcuts(ui, state, &mut modal, snap, &mut out);

    // Master outer border and solid background
    let root_painter = ui.painter_at(total_rect);
    root_painter.rect_filled(total_rect, CornerRadius::ZERO, theme.bg_color());

    match state.view_mode {
        Screen1ViewMode::ThreeView => draw_three_view(
            ui,
            total_rect,
            state,
            &mut modal,
            snap,
            cfg,
            theme,
            preset_names,
            theme_names,
            audio_stats,
            &mut out,
            draw_engine_canvas,
        ),
        Screen1ViewMode::EngineOnly => draw_engine_only_view(
            ui,
            total_rect,
            state,
            snap,
            cfg,
            theme,
            audio_stats,
            &mut out,
            draw_engine_canvas,
        ),
        Screen1ViewMode::SplitEngineGauge => draw_split_view(
            ui,
            total_rect,
            state,
            &mut modal,
            snap,
            cfg,
            theme,
            preset_names,
            theme_names,
            audio_stats,
            &mut out,
            draw_engine_canvas,
        ),
    }

    // Outer 1px crisp border on desktop 3-view / split modes
    if state.view_mode != Screen1ViewMode::EngineOnly {
        root_painter.rect_stroke(
            total_rect,
            CornerRadius::ZERO,
            Stroke::new(1.0, theme.border_color()),
            StrokeKind::Inside,
        );
    }

    if state.perf_overlay_open && ui.input(|i| i.focused) {
        draw_perf_hud_overlay(ui, total_rect, state, modal.fps_ema, snap, audio_stats, theme);
    }

    if modal.preset_modal_open {
        draw_preset_picker_modal(ui, total_rect, state, &mut modal, preset_names, theme, &mut out);
    }
    if modal.theme_modal_open {
        draw_theme_picker_modal(ui, total_rect, state, &mut modal, theme_names, theme, &mut out);
    }

    ui.ctx().data_mut(|d| d.insert_temp(modal_id, modal));
    out
}

fn handle_keyboard_shortcuts(
    ui: &mut Ui,
    state: &mut Screen1UiState,
    modal: &mut TransientModalState,
    _snap: &TelemetrySnapshot,
    out: &mut SimulatorScreenOutput,
) {
    if ui.ctx().egui_wants_keyboard_input() {
        return;
    }

    if ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape)) {
        if modal.preset_modal_open || modal.theme_modal_open {
            modal.preset_modal_open = false;
            modal.theme_modal_open = false;
        } else if state.console_open {
            state.console_open = false;
        } else {
            out.exit_requested = true;
        }
    }

    let tab_pressed = ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Tab));
    if tab_pressed {
        state.view_mode = state.view_mode.next();
    }

    let f4_pressed = ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::F4));
    if f4_pressed {
        out.switch_to_designer = true;
    }

    let f5_pressed = ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::F5));
    if f5_pressed {
        state.console_open = !state.console_open;
    }

    let arrow_up_pressed = ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::ArrowUp));
    if arrow_up_pressed {
        out.commands.push(ControlCommand::ShiftUp);
    }
    let arrow_down_pressed = ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::ArrowDown));
    if arrow_down_pressed {
        out.commands.push(ControlCommand::ShiftDown);
    }
    if tab_pressed || arrow_up_pressed || arrow_down_pressed {
        ui.ctx()
            .memory_mut(|m| m.move_focus(egui::FocusDirection::None));
    }

    ui.input(|i| {
        let no_ca = !i.modifiers.ctrl && !i.modifiers.command && !i.modifiers.alt;
        let has_ca_on_event = |target_key: Key| {
            i.events.iter().any(|ev| {
                matches!(
                    ev,
                    egui::Event::Key {
                        key,
                        pressed: true,
                        modifiers,
                        ..
                    } if *key == target_key && (modifiers.ctrl || modifiers.command || modifiers.alt)
                )
            })
        };
        if no_ca && i.key_pressed(Key::A) && !has_ca_on_event(Key::A) {
            out.commands.push(ControlCommand::ToggleIgnition);
        }
        let ctrl_r_event = i.events.iter().any(|ev| {
            matches!(
                ev,
                egui::Event::Key {
                    key: Key::R,
                    pressed: true,
                    modifiers,
                    ..
                } if modifiers.ctrl || modifiers.command
            )
        });
        if ctrl_r_event || (i.key_pressed(Key::R) && (i.modifiers.ctrl || i.modifiers.command)) {
            out.commands.push(ControlCommand::ResetSimulation);
        }
        if no_ca && i.key_pressed(Key::D) && !has_ca_on_event(Key::D) {
            out.commands.push(ControlCommand::ToggleDyno);
        }
        if no_ca && i.key_pressed(Key::H) && !has_ca_on_event(Key::H) {
            out.commands.push(ControlCommand::ToggleDynoHold);
        }
    });
}

#[allow(clippy::too_many_arguments)]
fn draw_three_view(
    ui: &mut Ui,
    total_rect: Rect,
    state: &mut Screen1UiState,
    modal: &mut TransientModalState,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    theme: &UiTheme,
    preset_names: &[String],
    theme_names: &[String],
    audio_stats: (u64, f32, bool),
    out: &mut SimulatorScreenOutput,
    draw_engine_canvas: impl FnOnce(&mut Ui, Rect, f32),
) {
    let w = total_rect.width();
    let left_w = (w * 0.3333).round();
    let center_w = (w * 0.3334).round();
    let right_w = (w - left_w - center_w).max(1.0);

    let left_rect = Rect::from_min_size(total_rect.min, Vec2::new(left_w, total_rect.height()));
    let center_rect = Rect::from_min_size(
        Pos2::new(left_rect.right(), total_rect.top()),
        Vec2::new(center_w, total_rect.height()),
    );
    let right_rect = Rect::from_min_size(
        Pos2::new(center_rect.right(), total_rect.top()),
        Vec2::new(right_w, total_rect.height()),
    );

    draw_left_telemetry_column(
        ui,
        left_rect,
        state,
        modal,
        snap,
        cfg,
        theme,
        preset_names,
        theme_names,
        audio_stats,
        out,
    );
    draw_center_visualization_column(
        ui,
        center_rect,
        state,
        snap,
        cfg,
        theme,
        audio_stats,
        out,
        draw_engine_canvas,
    );
    draw_right_telemetry_column(ui, right_rect, snap, cfg, theme, out);

    // Column divider lines
    let painter = ui.painter_at(total_rect);
    let border = Stroke::new(1.0, theme.border_color());
    painter.line_segment(
        [Pos2::new(left_rect.right(), total_rect.top()), Pos2::new(left_rect.right(), total_rect.bottom())],
        border,
    );
    painter.line_segment(
        [Pos2::new(center_rect.right(), total_rect.top()), Pos2::new(center_rect.right(), total_rect.bottom())],
        border,
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_left_telemetry_column(
    ui: &mut Ui,
    rect: Rect,
    state: &mut Screen1UiState,
    modal: &mut TransientModalState,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    theme: &UiTheme,
    preset_names: &[String],
    theme_names: &[String],
    audio_stats: (u64, f32, bool),
    out: &mut SimulatorScreenOutput,
) {
    let h = rect.height();
    // Row proportions matching Classic 3-View reference:
    // Brand/Actions (12%), Banner1 (5%), Banner2 (5%), 6 Mini Dials (12%),
    // Tri-Row 1 (16%), Tri-Row 2 (16%), Switch/Clutch/Gear (16.5%), Big Dyno Dials (17.5%)
    let weights = [0.125_f32, 0.048, 0.048, 0.122, 0.160, 0.160, 0.162, 0.175];
    let rows = split_rows_weighted(rect, &weights);
    let border = theme.border_color();
    let painter = ui.painter_at(rect);

    // 1. Brand + Classic Action Bar
    draw_brand_and_actions_row(ui, rows[0], state, modal, snap, theme, preset_names, theme_names, out);

    // 2. Engine Name + Displacement + Valvetrain Banner
    let arch_tag = valvetrain_badge(snap.valvetrain_type, snap.vtec_engaged);
    let eng_banner = format!(
        "{}  |  {} CC ({} CI)  |  {}",
        snap.engine_name_str(),
        fmt_f64(snap.disp_cc.max(0.0), 0),
        fmt_f64(snap.disp_ci.max(0.0), 1),
        arch_tag
    );
    draw_banner_row(ui, rows[1], &eng_banner, theme.fg_color(), theme);

    // 3. InfoCluster Operational Log / Status Banner
    let (status_txt, status_col) = build_info_cluster_banner(state, snap, theme);
    draw_banner_row(ui, rows[2], &status_txt, status_col, theme);

    // 4. Row 4: MixerCluster (6 interactive mini dials: Vol., Conv., +HF, ~LF, ~HF, LVL.)
    let mini_cells = split_cols_equal(rows[3], 6);
    {
        let vol_pct = if state.muted {
            0.0
        } else {
            state.master_volume.clamp(0.0, 1.5) * 100.0
        };
        let mut s_vol = DialSpec::new("mini_vol", "Vol.", vol_pct, 0.0, 150.0);
        s_vol.readout = if state.muted {
            "MUTE".to_owned()
        } else {
            format!("{}%", fmt_f32(vol_pct, 0))
        };
        s_vol.muted = state.muted;
        s_vol.active_track_color = Some(if state.muted {
            theme.red_color()
        } else {
            theme.accent_color()
        });
        s_vol.tooltip = Some("Vol. (0–150%)\nKlik: Mute/Unmute | Scroll: ±5% (tahan [Space]: ±0.5%)");
        s_vol.interactive = true;
        let r_vol = draw_analog_dial(ui, mini_cells[0], &s_vol, theme);
        if r_vol.clicked() {
            state.muted = !state.muted;
            out.muted_changed = Some(state.muted);
        } else if r_vol.hovered() {
            out.wheel_consumed = true;
            let (notches, fine) = dial_scroll_notches(ui);
            if notches.abs() > 0.01 {
                let step = if fine { 0.005 } else { 0.05 };
                let next = (state.master_volume + notches * step).clamp(0.0, 1.5);
                state.master_volume = next;
                if state.muted {
                    state.muted = false;
                    out.muted_changed = Some(false);
                }
                out.master_volume_changed = Some(next);
            }
        }

        let conv_pct = state.convolution_mix.clamp(0.0, 1.0) * 100.0;
        let (_, ir_short, ir_full) = env_ir_labels(state.env_ir_idx);
        let conv_tip = format!(
            "Conv. Room IR Mix (0–100%)\nAktif: {ir_full}\nKlik: siklus Dyno Room / Open Air / Dry | Scroll atau [X]+Scroll: ±5% ([Space]: ±0.5%)"
        );
        let mut s_conv = DialSpec::new("mini_conv", "Conv.", conv_pct, 0.0, 100.0);
        s_conv.readout = format!("{}%", fmt_f32(conv_pct, 0));
        s_conv.sub_readout = Some(ir_short.to_owned());
        s_conv.active_track_color = Some(match state.env_ir_idx {
            0 => theme.green_color(),
            1 => theme.accent_color(),
            _ => theme.fg_dim_color(),
        });
        s_conv.tooltip = Some(&conv_tip);
        s_conv.interactive = true;
        let r_conv = draw_analog_dial(ui, mini_cells[1], &s_conv, theme);
        if r_conv.clicked() {
            state.env_ir_idx = (state.env_ir_idx + 1) % 3;
            out.env_ir_changed = Some(state.env_ir_idx);
        } else if r_conv.hovered() {
            out.wheel_consumed = true;
            let (notches, fine) = dial_scroll_notches(ui);
            if notches.abs() > 0.01 {
                let step = if fine { 0.005 } else { 0.05 };
                let next = (state.convolution_mix + notches * step).clamp(0.0, 1.0);
                state.convolution_mix = next;
                out.convolution_mix_changed = Some(next);
            }
        }

        let hf_pct = state.hf_boost_gain.clamp(0.0, 2.0) * 100.0;
        let mut s_hf = DialSpec::new("mini_hf_boost", "+HF", hf_pct, 0.0, 200.0);
        s_hf.readout = format!("{}%", fmt_f32(hf_pct, 0));
        s_hf.active_track_color = Some(theme.orange_color());
        s_hf.tooltip = Some("+HF High-Frequency Boost (0–200%)\nScroll atau [C]+Scroll: ±5% (tahan [Space]: ±0.5%) | Klik ganda: 40%");
        s_hf.interactive = true;
        let r_hf = draw_analog_dial(ui, mini_cells[2], &s_hf, theme);
        if r_hf.double_clicked() {
            state.hf_boost_gain = 0.40;
            out.hf_boost_changed = Some(0.40);
        } else if r_hf.hovered() {
            out.wheel_consumed = true;
            let (notches, fine) = dial_scroll_notches(ui);
            if notches.abs() > 0.01 {
                let step = if fine { 0.005 } else { 0.05 };
                let next = (state.hf_boost_gain + notches * step).clamp(0.0, 2.0);
                state.hf_boost_gain = next;
                out.hf_boost_changed = Some(next);
            }
        }

        let lf_pct = state.lf_noise_level.clamp(0.0, 1.0) * 100.0;
        let mut s_lf = DialSpec::new("mini_lf_noise", "~LF", lf_pct, 0.0, 100.0);
        s_lf.readout = format!("{}%", fmt_f32(lf_pct, 0));
        s_lf.active_track_color = Some(theme.accent_color());
        s_lf.tooltip = Some("~LF Low-Freq Turbulence Noise (0–100%)\nScroll atau [V]+Scroll: ±2% (tahan [Space]: ±0.2%) | Klik ganda: 8%");
        s_lf.interactive = true;
        let r_lf = draw_analog_dial(ui, mini_cells[3], &s_lf, theme);
        if r_lf.double_clicked() {
            state.lf_noise_level = 0.08;
            out.lf_noise_changed = Some(0.08);
        } else if r_lf.hovered() {
            out.wheel_consumed = true;
            let (notches, fine) = dial_scroll_notches(ui);
            if notches.abs() > 0.01 {
                let step = if fine { 0.002 } else { 0.02 };
                let next = (state.lf_noise_level + notches * step).clamp(0.0, 1.0);
                state.lf_noise_level = next;
                out.lf_noise_changed = Some(next);
            }
        }

        let hfn_pct = state.hf_noise_level.clamp(0.0, 1.0) * 100.0;
        let mut s_hfn = DialSpec::new("mini_hf_noise", "~HF", hfn_pct, 0.0, 100.0);
        s_hfn.readout = format!("{}%", fmt_f32(hfn_pct, 0));
        s_hfn.active_track_color = Some(theme.pink_color());
        s_hfn.tooltip = Some("~HF High-Freq Turbulence Hiss (0–100%)\nScroll atau [B]+Scroll: ±2% (tahan [Space]: ±0.2%) | Klik ganda: 5%");
        s_hfn.interactive = true;
        let r_hfn = draw_analog_dial(ui, mini_cells[4], &s_hfn, theme);
        if r_hfn.double_clicked() {
            state.hf_noise_level = 0.05;
            out.hf_noise_changed = Some(0.05);
        } else if r_hfn.hovered() {
            out.wheel_consumed = true;
            let (notches, fine) = dial_scroll_notches(ui);
            if notches.abs() > 0.01 {
                let step = if fine { 0.002 } else { 0.02 };
                let next = (state.hf_noise_level + notches * step).clamp(0.0, 1.0);
                state.hf_noise_level = next;
                out.hf_noise_changed = Some(next);
            }
        }

        let peak_db = audio_stats.1.clamp(-72.0, 0.0);
        let db_str = if audio_stats.1 <= -80.0 {
            "-INF".to_owned()
        } else {
            format!("{}dB", fmt_f32(peak_db, 0))
        };
        let lvl_state = if state.leveler_enabled { "ON" } else { "OFF" };
        let lvl_tip = format!("LVL. Auto-Leveler ({lvl_state})\nPeak: {db_str}\nKlik: Toggle ON / OFF");
        let mut s_lvl = DialSpec::new("mini_lvl", "LVL.", peak_db, -72.0, 0.0);
        s_lvl.readout = if mini_cells[5].height() < 86.0 {
            format!("{db_str} {lvl_state}")
        } else {
            db_str.clone()
        };
        s_lvl.sub_readout = Some(lvl_state.to_owned());
        s_lvl.muted = !state.leveler_enabled;
        s_lvl.active_track_color = Some(if !state.leveler_enabled {
            theme.fg_dim_color()
        } else if peak_db > -1.0 {
            theme.red_color()
        } else {
            theme.green_color()
        });
        s_lvl.tooltip = Some(&lvl_tip);
        s_lvl.interactive = true;
        let r_lvl = draw_analog_dial(ui, mini_cells[5], &s_lvl, theme);
        if r_lvl.hovered() {
            out.wheel_consumed = true;
        }
        if r_lvl.clicked() {
            state.leveler_enabled = !state.leveler_enabled;
            out.leveler_changed = Some(state.leveler_enabled);
        }
    }

    // 5. PerformanceCluster Row 5: FPS | RT / DT | 1 / SPEED (WARP)
    let tri1 = split_cols_equal(rows[4], 3);
    {
        let fps_zones = [
            DialArcZone { from_ratio: 0.0, to_ratio: 0.25, color: theme.red_color() },
            DialArcZone { from_ratio: 0.25, to_ratio: 0.45, color: theme.orange_color() },
            DialArcZone { from_ratio: 0.45, to_ratio: 1.0, color: theme.accent_color() },
        ];
        let mut s_fps = DialSpec::new("dial_fps", "FPS", modal.fps_ema, 0.0, 144.0);
        s_fps.readout = fmt_f32(modal.fps_ema, 1);
        s_fps.unit = "FPS";
        s_fps.zones = &fps_zones;
        s_fps.major_ticks = 6;
        draw_analog_dial(ui, tri1[0], &s_fps, theme);

        let rtdt_zones = [
            DialArcZone { from_ratio: 0.0, to_ratio: 0.38, color: theme.red_color() },
            DialArcZone { from_ratio: 0.38, to_ratio: 0.60, color: theme.orange_color() },
            DialArcZone { from_ratio: 0.60, to_ratio: 1.0, color: theme.green_color() },
        ];
        let mut s_rtdt = DialSpec::new("dial_rtdt", "RT / DT RATIO", snap.rt_dt_ratio, 0.0, 1.5);
        s_rtdt.readout = fmt_f32(snap.rt_dt_ratio, 2);
        s_rtdt.unit = "x";
        s_rtdt.sub_readout = Some(if snap.rt_dt_ratio >= 0.95 {
            "REAL-TIME".to_owned()
        } else {
            "LAMBAT".to_owned()
        });
        s_rtdt.zones = &rtdt_zones;
        draw_analog_dial(ui, tri1[1], &s_rtdt, theme);

        let warp_val = snap.time_warp.clamp(0.05, 1.0);
        let mut s_spd = DialSpec::new("dial_timewarp", "1 / SPEED", warp_val, 0.05, 1.0);
        s_spd.readout = fmt_f32(warp_val, 2);
        s_spd.unit = "x";
        s_spd.sub_readout = Some("WARP · SCROLL".to_owned());
        s_spd.active_track_color = Some(theme.accent_color());
        s_spd.interactive = true;
        s_spd.tooltip = Some("1 / SPEED (WARP 0.05–1.0x)\nScroll: ±0.05x (tahan [Space]: ±0.005x) | Klik: siklus");
        let r_spd = draw_analog_dial(ui, tri1[2], &s_spd, theme);
        if r_spd.clicked() {
            let next_w = cycle_next_f32(&TIME_WARP_STEPS, warp_val).clamp(0.05, 1.0);
            out.commands.push(ControlCommand::SetTimeWarp(next_w));
        } else if r_spd.hovered() {
            let (notches, fine) = dial_scroll_notches(ui);
            if notches.abs() > 0.01 {
                let step = if fine { 0.005 } else { 0.05 };
                let next_w = (warp_val + notches * step).clamp(0.05, 1.0);
                out.commands.push(ControlCommand::SetTimeWarp(next_w));
                out.wheel_consumed = true;
            }
        }
    }

    // 6. PerformanceCluster Row 6: AUDIO BUF | SIM FREQ | FUEL ECON (MPG or L/100KM)
    let tri2 = split_cols_equal(rows[5], 3);
    {
        let ur_zones = [
            DialArcZone { from_ratio: 0.0, to_ratio: 0.15, color: theme.green_color() },
            DialArcZone { from_ratio: 0.15, to_ratio: 0.55, color: theme.orange_color() },
            DialArcZone { from_ratio: 0.55, to_ratio: 1.0, color: theme.red_color() },
        ];
        let ur = (audio_stats.0 as f32).min(50.0);
        let buf_pct = (state.audio_buffer_fill * 100.0).clamp(0.0, 100.0);
        let lat_ms = state.audio_latency_ms.max(0.0);
        let ur_tip = format!(
            "AUDIO BUF & LATENCY\nUnderruns: {}\nIn. Buffer: {}% | Latency: {} ms",
            audio_stats.0,
            fmt_f32(buf_pct, 0),
            fmt_f32(lat_ms, 1)
        );
        let mut s_ur = DialSpec::new("dial_underrun", "AUDIO BUF", ur, 0.0, 50.0);
        s_ur.readout = format!("{}", audio_stats.0);
        s_ur.unit = "UR";
        s_ur.sub_readout = Some(if state.audio_buffer_fill > 0.0 || state.audio_latency_ms > 0.0 {
            format!("{}% · {}ms", fmt_f32(buf_pct, 0), fmt_f32(lat_ms, 0))
        } else {
            audio_status_label(audio_stats, state.muted).to_owned()
        });
        s_ur.tooltip = Some(&ur_tip);
        s_ur.zones = &ur_zones;
        draw_analog_dial(ui, tri2[0], &s_ur, theme);

        let freq_val = snap.sim_freq_hz.clamp(400.0, 400_000.0);
        let mut s_freq = DialSpec::new("dial_sim_freq", "SIM FREQ", freq_val, 400.0, 400_000.0);
        s_freq.readout = fmt_f32(freq_val, 0);
        s_freq.unit = "HZ";
        s_freq.sub_readout = Some("SCROLL / KLIK".to_owned());
        s_freq.active_track_color = Some(theme.accent_color());
        s_freq.interactive = true;
        s_freq.tooltip = Some("SIM FREQ (400–400,000 Hz)\nScroll dial: ±1,000 Hz ([Space]: ±100 Hz) | [N]+Scroll: ±500 Hz ([Space]: ±10 Hz) | Klik: 24k/36k/48k/96k");
        let r_freq = draw_analog_dial(ui, tri2[1], &s_freq, theme);
        if r_freq.clicked() {
            let next_f = cycle_next_f32(&SIM_FREQ_STEPS, freq_val).clamp(400.0, 400_000.0);
            out.commands.push(ControlCommand::SetSimFrequency(next_f));
        } else if r_freq.hovered() {
            let (notches, fine) = dial_scroll_notches(ui);
            if notches.abs() > 0.01 {
                let step = if fine { 100.0 } else { 1_000.0 };
                let next_f = (freq_val + notches * step).clamp(400.0, 400_000.0);
                out.commands.push(ControlCommand::SetSimFrequency(next_f));
                out.wheel_consumed = true;
            }
        }

        if theme.use_metric {
            let mut s_econ = DialSpec::new("dial_l100", "L / 100KM", snap.fuel_l_per_100km.max(0.0), 0.0, 45.0);
            s_econ.readout = fmt_f32(snap.fuel_l_per_100km.max(0.0), 1);
            s_econ.unit = "L/100KM";
            s_econ.sub_readout = Some(format!("{} MPG", fmt_f32(snap.fuel_mpg.max(0.0), 1)));
            s_econ.active_track_color = Some(theme.green_color());
            draw_analog_dial(ui, tri2[2], &s_econ, theme);
        } else {
            let mut s_econ = DialSpec::new("dial_l100", "FUEL ECON.", snap.fuel_mpg.max(0.0), 0.0, 80.0);
            s_econ.readout = fmt_f32(snap.fuel_mpg.max(0.0), 1);
            s_econ.unit = "MPG";
            s_econ.sub_readout = Some(format!("{} L/100KM", fmt_f32(snap.fuel_l_per_100km.max(0.0), 1)));
            s_econ.active_track_color = Some(theme.green_color());
            draw_analog_dial(ui, tri2[2], &s_econ, theme);
        }
    }

    // 7. LoadSimulationCluster Row 7: Switch Stack (+ BRAKES ENGAGED) | CLUTCH | GEAR
    let tri3 = split_cols_equal(rows[6], 3);
    {
        draw_switch_stack_cell(ui, tri3[0], state, snap, theme, out);

        let mut s_clutch = DialSpec::new("dial_clutch", "CLUTCH", snap.clutch_pct, 0.0, 100.0);
        s_clutch.readout = format!("{}%", fmt_f32(snap.clutch_pct, 0));
        s_clutch.sub_readout = Some(if snap.clutch_pct > 50.0 { "TERHUBUNG" } else { "DIINJAK" }.to_owned());
        s_clutch.active_track_color = Some(theme.accent_color());
        s_clutch.interactive = true;
        s_clutch.tooltip = Some("CLUTCH (0–100%)\nKlik: toggle 0% <-> 100% | Scroll: ±5% (tahan [Space]: ±0.5%)");
        let cr = draw_analog_dial(ui, tri3[1], &s_clutch, theme);
        if cr.clicked() {
            let target = if snap.clutch_pct > 50.0 { 0.0 } else { 100.0 };
            out.commands.push(ControlCommand::SetClutch(target));
        } else if cr.hovered() {
            let (notches, fine) = dial_scroll_notches(ui);
            if notches.abs() > 0.01 {
                let step = if fine { 0.5 } else { 5.0 };
                let target = (snap.clutch_pct + notches * step).clamp(0.0, 100.0);
                out.commands.push(ControlCommand::SetClutch(target));
                out.wheel_consumed = true;
            }
        }

        draw_gear_cell(ui, tri3[2], snap, theme, out);
    }

    // 8. Row 8: DYNO SPEED | TORQUE | DYNO POWER
    let tri4 = split_cols_equal(rows[7], 3);
    {
        let max_dyno_rpm = (snap.max_gauge_rpm as f32).max(8500.0);
        let mut s_dspd = DialSpec::new("dial_dyno_spd", "DYNO SPEED", snap.dyno_hold_rpm, 500.0, max_dyno_rpm);
        s_dspd.readout = fmt_f32(snap.dyno_hold_rpm, 0);
        s_dspd.unit = "RPM";
        s_dspd.sub_readout = Some(if snap.dyno_hold_on { "HOLD AKTIF" } else { "SCROLL / KLIK" }.to_owned());
        s_dspd.active_track_color = if snap.dyno_hold_on { Some(theme.green_color()) } else { None };
        s_dspd.interactive = true;
        s_dspd.tooltip = Some("DYNO SPEED\nKlik: siklus preset RPM | Scroll atau [G]+Scroll: ±250 RPM (tahan [Space]: ±25 RPM)");
        let r_dspd = draw_analog_dial(ui, tri4[0], &s_dspd, theme);
        if r_dspd.clicked() {
            let next_rpm = cycle_next_f32(&DYNO_RPM_STEPS, snap.dyno_hold_rpm)
                .min((snap.redline_rpm as f32).max(1500.0));
            state.dyno_hold_rpm = next_rpm;
            out.commands.push(ControlCommand::SetDynoHoldRpm(next_rpm));
        } else if r_dspd.hovered() {
            let (notches, fine) = dial_scroll_notches(ui);
            if notches.abs() > 0.01 {
                let step = if fine { 25.0 } else { 250.0 };
                let ceiling = (snap.redline_rpm as f32).max(1500.0).min(max_dyno_rpm);
                let next_rpm = (snap.dyno_hold_rpm + notches * step).clamp(500.0, ceiling);
                state.dyno_hold_rpm = next_rpm;
                out.commands.push(ControlCommand::SetDynoHoldRpm(next_rpm));
                out.wheel_consumed = true;
            }
        }

        draw_torque_dial(ui, tri4[1], snap, cfg, theme, "dial_torque");
        draw_power_dial(ui, tri4[2], snap, cfg, theme, "dial_power");
    }

    // Crisp horizontal & internal vertical borders
    for (idx, row) in rows.iter().enumerate() {
        if idx + 1 < rows.len() {
            painter.line_segment(
                [Pos2::new(row.left(), row.bottom()), Pos2::new(row.right(), row.bottom())],
                Stroke::new(1.0, border),
            );
        }
    }
    for col_group in [&mini_cells[..], &tri1[..], &tri2[..], &tri3[..], &tri4[..]] {
        for cell in col_group.iter().take(col_group.len().saturating_sub(1)) {
            painter.line_segment(
                [Pos2::new(cell.right(), cell.top()), Pos2::new(cell.right(), cell.bottom())],
                Stroke::new(1.0, border),
            );
        }
    }
    let _ = h;
}

#[allow(clippy::too_many_arguments)]
fn draw_brand_and_actions_row(
    ui: &mut Ui,
    rect: Rect,
    state: &mut Screen1UiState,
    modal: &mut TransientModalState,
    snap: &TelemetrySnapshot,
    theme: &UiTheme,
    preset_names: &[String],
    theme_names: &[String],
    out: &mut SimulatorScreenOutput,
) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.surface_color());

    let logo_w = 50.0_f32.min(rect.width() * 0.16);
    let logo_rect = Rect::from_min_size(rect.min, Vec2::new(logo_w, rect.height()));
    let meta_rect = Rect::from_min_max(Pos2::new(logo_rect.right(), rect.top()), rect.max);

    // Vector "A" brand mark from assets/branding/logo.svg
    draw_brand_logo(&painter, logo_rect.shrink(6.0), theme);
    painter.line_segment(
        [Pos2::new(logo_rect.right(), logo_rect.top()), Pos2::new(logo_rect.right(), logo_rect.bottom())],
        Stroke::new(1.0, theme.border_color()),
    );

    let top_h = (meta_rect.height() * 0.54).max(24.0);
    let top_rect = Rect::from_min_size(meta_rect.min, Vec2::new(meta_rect.width(), top_h));
    let bar_rect = Rect::from_min_max(Pos2::new(meta_rect.left(), top_rect.bottom()), meta_rect.max);

    painter.line_segment(
        [Pos2::new(meta_rect.left(), top_rect.bottom()), Pos2::new(meta_rect.right(), top_rect.bottom())],
        Stroke::new(1.0, theme.border_color()),
    );

    let compact_hdr = meta_rect.width() < 400.0;

    // Brand title + running LED (NO top audio sliders/buttons — audio controls live in MixerCluster)
    ui.scope_builder(UiBuilder::new().max_rect(top_rect.shrink2(Vec2::new(6.0, 2.0))).id_salt("brand_top"), |sub_ui| {
        sub_ui.set_clip_rect(top_rect);
        sub_ui.horizontal_centered(|ui| {
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    let dot_col = if snap.rpm > 120.0 && snap.ignition_on {
                        theme.green_color()
                    } else if snap.starter_on {
                        theme.orange_color()
                    } else {
                        theme.fg_dim_color()
                    };
                    let (dot_r, _) = ui.allocate_exact_size(Vec2::splat(7.0), Sense::hover());
                    ui.painter().circle_filled(dot_r.center(), 3.2, dot_col);
                    ui.add(
                        egui::Label::new(
                            egui::RichText::new("ENGINE SIMULATOR")
                                .font(UiTheme::font_display(if compact_hdr { 10.0 } else { 12.0 }))
                                .color(theme.fg_color()),
                        )
                        .truncate(),
                    );
                });
                if top_rect.height() >= 38.0 {
                    let sub = if compact_hdr {
                        "1D-FVM // TELEMETRI"
                    } else {
                        "RUST 1D-FVM // TELEMETRI KLASIK"
                    };
                    ui.add(
                        egui::Label::new(
                            egui::RichText::new(sub)
                                .font(UiTheme::font_mono(if compact_hdr { 7.5 } else { 8.0 }))
                                .color(theme.fg_dim_color()),
                        )
                        .truncate(),
                    );
                }
            });
        });
    });

    // Classic Action bar: LOAD ENGINE | RELOAD | LOAD THEME | EXIT | DESIGNER (F4)
    ui.scope_builder(UiBuilder::new().max_rect(bar_rect.shrink2(Vec2::new(4.0, 2.0))).id_salt("brand_actions"), |sub_ui| {
        sub_ui.set_clip_rect(bar_rect);
        sub_ui.horizontal_centered(|ui| {
            ui.spacing_mut().item_spacing.x = if compact_hdr { 2.5 } else { 4.0 };

            let preset_tip = preset_names
                .get(state.selected_preset_idx)
                .map(|s| format!("Mesin aktif: {s}\nKlik untuk pilih preset mesin"))
                .unwrap_or_else(|| "Pilih preset mesin JSON".to_owned());
            if flat_btn_sized(ui, "LOAD ENGINE", modal.preset_modal_open, theme.accent_color(), theme, compact_hdr)
                .on_hover_text(preset_tip)
                .clicked()
            {
                modal.preset_modal_open = !modal.preset_modal_open;
                modal.theme_modal_open = false;
            }

            if flat_btn_sized(ui, "RELOAD", false, theme.accent_color(), theme, compact_hdr)
                .on_hover_text("Muat ulang preset mesin aktif")
                .clicked()
            {
                out.reload_requested = true;
            }

            let theme_tip = theme_names
                .get(state.selected_theme_idx)
                .map(|s| format!("Tema aktif: {s}\nKlik: pilih tema | Klik kanan: siklus"))
                .unwrap_or_else(|| "Pilih tema tampilan".to_owned());
            let theme_resp = flat_btn_sized(ui, "LOAD THEME", modal.theme_modal_open, theme.accent_color(), theme, compact_hdr)
                .on_hover_text(theme_tip);
            if theme_resp.clicked() {
                modal.theme_modal_open = !modal.theme_modal_open;
                modal.preset_modal_open = false;
            } else if theme_resp.secondary_clicked() && !theme_names.is_empty() {
                let next = (state.selected_theme_idx + 1) % theme_names.len();
                state.selected_theme_idx = next;
                out.select_theme_idx = Some(next);
            }

            if flat_btn_sized(ui, "EXIT", false, theme.red_color(), theme, compact_hdr)
                .on_hover_text("Keluar dari aplikasi")
                .clicked()
            {
                out.exit_requested = true;
            }

            if flat_btn_sized(ui, "DESIGNER", false, theme.orange_color(), theme, compact_hdr)
                .on_hover_text("Buka Studio Desainer Mesin 3D [F4]")
                .clicked()
            {
                out.switch_to_designer = true;
            }
        });
    });
}

fn draw_banner_row(ui: &mut Ui, rect: Rect, text: &str, color: Color32, theme: &UiTheme) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.bg_color());
    let font_sz = (rect.height() * 0.43).clamp(8.5, 11.2);
    ui.scope_builder(
        UiBuilder::new()
            .max_rect(rect.shrink2(Vec2::new(8.0, 1.0)))
            .id_salt(("banner_row", rect.top().round() as i32)),
        |sub_ui| {
            sub_ui.set_clip_rect(rect);
            sub_ui.horizontal_centered(|ui| {
                ui.add(
                    egui::Label::new(
                        egui::RichText::new(text)
                            .font(UiTheme::font_mono_bold(font_sz))
                            .color(color),
                    )
                    .truncate(),
                )
                .on_hover_text(text);
            });
        },
    );
}

fn draw_switch_stack_cell(
    ui: &mut Ui,
    rect: Rect,
    state: &mut Screen1UiState,
    snap: &TelemetrySnapshot,
    theme: &UiTheme,
    out: &mut SimulatorScreenOutput,
) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.bg_color());

    let effective_brake_pct = if snap.brake_pct > 0.01 {
        snap.brake_pct
    } else {
        state.brake_pct
    };
    let brakes_on = effective_brake_pct > 1.0;
    let brake_lbl = if brakes_on { "BRAKES ENGAGED" } else { "BRAKES [.]" };
    let items = [
        ("IGNITION [A]", snap.ignition_on, theme.red_color(), "Toggle pengapian mesin [A]"),
        ("STARTER [S]", snap.starter_on, theme.orange_color(), "Putar motor starter (klik atau tahan [S])"),
        ("DYNO [D]", snap.dyno_on, theme.green_color(), "Aktifkan / matikan beban virtual Dyno [D]"),
        ("HOLD [H]", snap.dyno_hold_on, theme.green_color(), "Kunci target putaran Dyno Hold [H]"),
        (brake_lbl, brakes_on, theme.red_color(), "Rem tangan / kaki [.] (klik toggle atau scroll 0–100%)"),
    ];

    let row_h = rect.height() / items.len() as f32;
    let pad_x = 6.0;
    for (idx, (label, is_on, on_col, tip)) in items.iter().enumerate() {
        let r = Rect::from_min_size(
            Pos2::new(rect.left(), rect.top() + idx as f32 * row_h),
            Vec2::new(rect.width(), row_h),
        );
        let resp = ui
            .interact(r, ui.scope_id().with(("sw_stack", idx)), Sense::click())
            .on_hover_text(*tip);
        let bg = if idx == 4 && brakes_on {
            theme.surface2_color()
        } else if resp.hovered() {
            theme.surface_hover_color()
        } else {
            theme.bg_color()
        };
        painter.rect_filled(r, CornerRadius::ZERO, bg);
        let led_w = (r.width() * 0.14).clamp(10.0, 20.0);
        let max_lbl_w = (r.width() - pad_x * 2.0 - led_w - 6.0).max(20.0);
        let mut font_sz = (row_h * 0.42).min(r.width() * 0.080).clamp(7.0, 10.2);
        let txt_col = if idx == 4 && brakes_on {
            theme.red_color()
        } else if resp.hovered() {
            theme.accent_color()
        } else {
            theme.fg_color()
        };
        let g = painter.layout_no_wrap((*label).to_owned(), UiTheme::font_display(font_sz), txt_col);
        if g.size().x > max_lbl_w && g.size().x > 1.0 {
            font_sz = (font_sz * (max_lbl_w / g.size().x)).clamp(6.4, font_sz);
        }
        painter.text(
            Pos2::new(r.left() + pad_x, r.center().y),
            Align2::LEFT_CENTER,
            *label,
            UiTheme::font_display(font_sz),
            txt_col,
        );

        let led_rect = Rect::from_center_size(
            Pos2::new(r.right() - pad_x - led_w * 0.5, r.center().y),
            Vec2::new(led_w, 6.0),
        );
        let led_fill = if *is_on { *on_col } else { theme.surface2_color() };
        let led_stroke = if *is_on { *on_col } else { theme.border_soft_color() };
        painter.rect(led_rect, CornerRadius::ZERO, led_fill, Stroke::new(1.0, led_stroke), StrokeKind::Inside);

        if resp.clicked() {
            match idx {
                0 => out.commands.push(ControlCommand::ToggleIgnition),
                1 => out.commands.push(ControlCommand::SetStarter(!snap.starter_on)),
                2 => out.commands.push(ControlCommand::ToggleDyno),
                3 => out.commands.push(ControlCommand::ToggleDynoHold),
                4 => {
                    let next_pct = if effective_brake_pct > 1.0 { 0.0 } else { 100.0 };
                    state.brake_pct = next_pct;
                    out.commands.push(ControlCommand::SetBrake(next_pct / 100.0));
                }
                _ => {}
            }
        } else if idx == 4 && resp.hovered() {
            let (notches, fine) = dial_scroll_notches(ui);
            if notches.abs() > 0.01 {
                let step = if fine { 1.0 } else { 10.0 };
                let next_pct = (effective_brake_pct + notches * step).clamp(0.0, 100.0);
                state.brake_pct = next_pct;
                out.commands.push(ControlCommand::SetBrake(next_pct / 100.0));
                out.wheel_consumed = true;
            }
        }
    }
}

fn draw_gear_cell(
    ui: &mut Ui,
    rect: Rect,
    snap: &TelemetrySnapshot,
    theme: &UiTheme,
    out: &mut SimulatorScreenOutput,
) {
    let resp = ui
        .interact(rect, ui.scope_id().with("gear_scroll_cell"), Sense::click())
        .on_hover_text("GEAR: Scroll atas/bawah untuk ganti gigi, atau tekan [Up]/[Down]");

    if resp.hovered() {
        let (notches, _) = dial_scroll_notches(ui);
        if notches > 0.05 {
            out.commands.push(ControlCommand::ShiftUp);
            out.wheel_consumed = true;
        } else if notches < -0.05 {
            out.commands.push(ControlCommand::ShiftDown);
            out.wheel_consumed = true;
        }
    }

    let painter = ui.painter_at(rect);
    let bg = if resp.hovered() {
        theme.surface_hover_color()
    } else {
        theme.bg_color()
    };
    painter.rect_filled(rect, CornerRadius::ZERO, bg);
    if resp.hovered() {
        let hover_hl = crate::theme::lerp_color(theme.border_soft_color(), theme.accent_color(), 0.75);
        painter.rect_stroke(rect.shrink(0.5), CornerRadius::ZERO, Stroke::new(1.0, hover_hl), StrokeKind::Inside);
    }

    painter.text(
        Pos2::new(rect.center().x, rect.top() + 8.0),
        Align2::CENTER_CENTER,
        "GEAR",
        UiTheme::font_display(10.0),
        theme.fg_color(),
    );

    let gear_col = if snap.shift_in_progress {
        theme.orange_color()
    } else if snap.gear_index == -1 {
        theme.red_color()
    } else if snap.gear_index > 0 {
        theme.accent_color()
    } else {
        theme.fg_color()
    };

    let mid_h = (rect.height() - 28.0).max(20.0);
    let gear_y = rect.top() + 14.0 + mid_h * 0.48;
    painter.text(
        Pos2::new(rect.center().x, gear_y),
        Align2::CENTER_CENTER,
        snap.gear_label(),
        UiTheme::font_mono_bold((mid_h * 0.62).clamp(20.0, 44.0)),
        gear_col,
    );

    painter.text(
        Pos2::new(rect.center().x, rect.bottom() - 8.0),
        Align2::CENTER_CENTER,
        "SCROLL · [↑/↓]",
        UiTheme::font_mono(7.5),
        theme.fg_dim_color(),
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_center_visualization_column(
    ui: &mut Ui,
    rect: Rect,
    state: &mut Screen1UiState,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    theme: &UiTheme,
    audio_stats: (u64, f32, bool),
    out: &mut SimulatorScreenOutput,
    draw_engine_canvas: impl FnOnce(&mut Ui, Rect, f32),
) {
    let viz_h = (rect.height() * 0.50).round();
    let viz_rect = Rect::from_min_size(rect.min, Vec2::new(rect.width(), viz_h));
    let wave_rect = Rect::from_min_max(Pos2::new(rect.left(), viz_rect.bottom()), rect.max);

    let header_h = 30.0;
    let header_rect = Rect::from_min_size(viz_rect.min, Vec2::new(viz_rect.width(), header_h));
    let canvas_rect = Rect::from_min_max(Pos2::new(viz_rect.left(), header_rect.bottom()), viz_rect.max);

    let painter = ui.painter_at(viz_rect);
    painter.rect_filled(header_rect, CornerRadius::ZERO, theme.surface_color());
    painter.line_segment(
        [Pos2::new(header_rect.left(), header_rect.bottom()), Pos2::new(header_rect.right(), header_rect.bottom())],
        Stroke::new(1.0, theme.border_color()),
    );
    painter.line_segment(
        [Pos2::new(viz_rect.left(), viz_rect.bottom()), Pos2::new(viz_rect.right(), viz_rect.bottom())],
        Stroke::new(1.0, theme.border_color()),
    );

    let compact_hdr = header_rect.width() < 370.0;
    ui.scope_builder(UiBuilder::new().max_rect(header_rect.shrink2(Vec2::new(8.0, 2.0))).id_salt("center_hdr"), |sub_ui| {
        sub_ui.set_clip_rect(header_rect);
        sub_ui.horizontal_centered(|ui| {
            ui.add(
                egui::Label::new(
                    egui::RichText::new("ENGINE VISUALIZATION")
                        .font(UiTheme::font_display(if compact_hdr { 10.5 } else { 11.5 }))
                        .color(theme.fg_color()),
                )
                .truncate(),
            );
        });
    });

    draw_engine_canvas_stage(ui, canvas_rect, state, theme, out, draw_engine_canvas);

    if state.console_open {
        draw_console_drawer(ui, canvas_rect.shrink(8.0), state, snap, cfg, theme, audio_stats, out);
    }

    draw_waveform_panel_with_channel(ui, wave_rect, snap, theme, &mut state.scope_channel);
}

fn draw_right_telemetry_column(
    ui: &mut Ui,
    rect: Rect,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    theme: &UiTheme,
    out: &mut SimulatorScreenOutput,
) {
    let sub_a_w = (rect.width() * 0.50).round();
    let sub_a = Rect::from_min_size(rect.min, Vec2::new(sub_a_w, rect.height()));
    let sub_b = Rect::from_min_max(Pos2::new(sub_a.right(), rect.top()), rect.max);

    let painter = ui.painter_at(rect);
    let border = theme.border_color();
    painter.line_segment(
        [Pos2::new(sub_a.right(), rect.top()), Pos2::new(sub_a.right(), rect.bottom())],
        Stroke::new(1.0, border),
    );

    // Sub-Column A: 4 rows (ENG. SPEED, VEH. SPEED, THROTTLE, IN.AFR/EX.O2 + FUEL)
    let a_rows = split_rows_weighted(sub_a, &[0.25, 0.25, 0.25, 0.25]);
    {
        draw_rpm_dial(ui, a_rows[0], snap, theme, "dial_eng_rpm");
        draw_vehicle_speed_dial(ui, a_rows[1], snap, theme, "dial_veh_spd");

        if let Some(new_th) = draw_throttle_butterfly(ui, a_rows[2], snap.throttle_pct, theme) {
            out.commands.push(ControlCommand::SetThrottle(new_th));
            out.wheel_consumed = true;
        }

        // Bottom-left cell: IN. AFR / EX. O2 stacked left (48%) + FUEL right (52%)
        let af_w = (a_rows[3].width() * 0.48).round();
        let af_rect = Rect::from_min_size(a_rows[3].min, Vec2::new(af_w, a_rows[3].height()));
        let fuel_rect = Rect::from_min_max(Pos2::new(af_rect.right(), a_rows[3].top()), a_rows[3].max);
        let af_rows = split_rows_weighted(af_rect, &[0.5, 0.5]);

        let afr_zones = [
            DialArcZone { from_ratio: 0.25, to_ratio: 0.62, color: theme.green_color() },
            DialArcZone { from_ratio: 0.62, to_ratio: 1.0, color: theme.orange_color() },
        ];
        let mut s_afr = DialSpec::new("dial_afr", "IN. AFR", snap.in_afr, 9.0, 20.0);
        s_afr.readout = fmt_f32(snap.in_afr, 1);
        s_afr.zones = &afr_zones;
        draw_analog_dial(ui, af_rows[0], &s_afr, theme);

        let mut s_o2 = DialSpec::new("dial_o2", "EX. O2", snap.ex_o2_pct, 0.0, 10.0);
        s_o2.readout = format!("{}%", fmt_f32(snap.ex_o2_pct, 1));
        s_o2.active_track_color = Some(theme.orange_color());
        draw_analog_dial(ui, af_rows[1], &s_o2, theme);

        draw_fuel_kpi_tile(ui, fuel_rect, snap, theme);

        painter.line_segment(
            [Pos2::new(af_rect.right(), a_rows[3].top()), Pos2::new(af_rect.right(), a_rows[3].bottom())],
            Stroke::new(1.0, border),
        );
        painter.line_segment(
            [Pos2::new(af_rows[0].left(), af_rows[0].bottom()), Pos2::new(af_rows[0].right(), af_rows[0].bottom())],
            Stroke::new(1.0, border),
        );
    }

    // Sub-Column B: IGNITION + MANIFOLD PRESS. + [conditional BOOST] + AIR SCFM + VOL. EFF.
    let forced = snap.has_turbo || snap.has_supercharger;
    let b_rows = if forced {
        split_rows_weighted(sub_b, &[0.44, 0.14, 0.14, 0.14, 0.14])
    } else {
        split_rows_weighted(sub_b, &[0.49, 0.17, 0.17, 0.17])
    };
    {
        draw_ignition_rings(ui, b_rows[0], snap, cfg, theme);

        let map_zones = [
            DialArcZone { from_ratio: 0.0, to_ratio: 0.55, color: theme.accent_color() },
            DialArcZone { from_ratio: 0.55, to_ratio: 0.80, color: theme.orange_color() },
            DialArcZone { from_ratio: 0.80, to_ratio: 1.0, color: theme.red_color() },
        ];
        let map_kpa = (101.325 + snap.manifold_pressure_inhg * 3.386_39).max(0.0);
        if theme.use_metric {
            let mut s_map = DialSpec::new("dial_map", "MANIFOLD PRESS.", map_kpa, 0.0, 220.0);
            s_map.readout = fmt_f32(map_kpa, 0);
            s_map.unit = "kPa";
            s_map.sub_readout = Some(format!("{} INHG", fmt_f32(snap.manifold_pressure_inhg, 0)));
            s_map.zones = &map_zones;
            draw_analog_dial(ui, b_rows[1], &s_map, theme);
        } else {
            let mut s_map = DialSpec::new("dial_map", "MANIFOLD PRESS.", snap.manifold_pressure_inhg, -30.0, 35.0);
            s_map.readout = fmt_f32(snap.manifold_pressure_inhg, 0);
            s_map.unit = "INHG";
            s_map.sub_readout = Some(format!("{} kPa", fmt_f32(map_kpa, 0)));
            s_map.zones = &map_zones;
            draw_analog_dial(ui, b_rows[1], &s_map, theme);
        }

        let (scfm_row, ve_row) = if forced {
            draw_conditional_boost_dial(ui, b_rows[2], snap, cfg, theme, "dial_boost_3v");
            (b_rows[3], b_rows[4])
        } else {
            (b_rows[2], b_rows[3])
        };

        let max_scfm = (snap.disp_cc as f32 * 0.25).max(250.0);
        let mut s_scfm = DialSpec::new("dial_scfm", "AIR SCFM", snap.air_scfm, 0.0, max_scfm);
        s_scfm.readout = fmt_f32(snap.air_scfm, 1);
        s_scfm.unit = "SCFM";
        s_scfm.active_track_color = Some(theme.accent_color());
        draw_analog_dial(ui, scfm_row, &s_scfm, theme);

        let ve_zones = [
            DialArcZone { from_ratio: 0.0, to_ratio: 0.40, color: theme.accent_color() },
            DialArcZone { from_ratio: 0.40, to_ratio: 0.82, color: theme.green_color() },
            DialArcZone { from_ratio: 0.82, to_ratio: 1.0, color: theme.orange_color() },
        ];
        let mut s_ve = DialSpec::new("dial_ve", "VOL. EFF.", snap.volumetric_eff_pct, 0.0, 130.0);
        s_ve.readout = fmt_f32(snap.volumetric_eff_pct, 1);
        s_ve.unit = "%";
        s_ve.zones = &ve_zones;
        s_ve.active_track_color = Some(theme.green_color());
        draw_analog_dial(ui, ve_row, &s_ve, theme);
    }

    for group in [&a_rows[..], &b_rows[..]] {
        for r in group.iter().take(group.len().saturating_sub(1)) {
            painter.line_segment(
                [Pos2::new(r.left(), r.bottom()), Pos2::new(r.right(), r.bottom())],
                Stroke::new(1.0, border),
            );
        }
    }
}

fn draw_rpm_dial(ui: &mut Ui, rect: Rect, snap: &TelemetrySnapshot, theme: &UiTheme, salt: &str) {
    let mut max_rpm = (snap.max_gauge_rpm as f32).max(4000.0);
    let k = (max_rpm / 1000.0).round() as usize;
    if k > 10 && !k.is_multiple_of(2) {
        max_rpm = ((k + 1) * 1000) as f32;
    }
    let red_ratio = (snap.redline_rpm as f32 / max_rpm).clamp(0.5, 0.96);
    let warn_ratio = (red_ratio - 0.14).max(0.35);
    let rpm_zones = [
        DialArcZone { from_ratio: warn_ratio, to_ratio: red_ratio, color: theme.orange_color() },
        DialArcZone { from_ratio: red_ratio, to_ratio: 1.0, color: theme.red_color() },
    ];
    let at_redline = snap.redline_rpm > 100.0 && snap.rpm >= snap.redline_rpm;
    let mut s_rpm = DialSpec::new(salt, "ENG. SPEED", snap.rpm as f32, 0.0, max_rpm);
    s_rpm.readout = fmt_f64(snap.rpm, 0);
    s_rpm.unit = "RPM";
    s_rpm.major_ticks = rpm_major_ticks(max_rpm);
    s_rpm.minor_per_major = 2;
    s_rpm.tick_label_scale = Some(0.001);
    s_rpm.zones = &rpm_zones;
    s_rpm.active_track_color = Some(if at_redline {
        theme.red_color()
    } else {
        theme.accent_color()
    });
    if at_redline {
        s_rpm.badge_text = Some(("REDLINE", theme.red_color()));
        s_rpm.highlight_border = Some(theme.red_color());
    }
    draw_analog_dial(ui, rect, &s_rpm, theme);
}

fn draw_vehicle_speed_dial(
    ui: &mut Ui,
    rect: Rect,
    snap: &TelemetrySnapshot,
    theme: &UiTheme,
    salt: &str,
) {
    let mph = snap.vehicle_speed_mph.abs();
    let kmh = snap.vehicle_speed_kmh.abs();
    let mut s_spd = if theme.use_metric {
        let mut s = DialSpec::new(salt, "VEH. SPEED", kmh as f32, 0.0, 300.0);
        s.readout = fmt_f64(kmh, 0);
        s.unit = "KM/H";
        s.sub_readout = Some(format!("{} MPH", fmt_f64(mph, 0)));
        s
    } else {
        let mut s = DialSpec::new(salt, "VEH. SPEED", mph as f32, 0.0, 180.0);
        s.readout = fmt_f64(mph, 0);
        s.unit = "MPH";
        s.sub_readout = Some(format!("{} KM/H", fmt_f64(kmh, 0)));
        s
    };
    s_spd.major_ticks = 6;
    s_spd.minor_per_major = 2;
    s_spd.tick_label_scale = Some(1.0);
    s_spd.active_track_color = Some(theme.accent_color());
    draw_analog_dial(ui, rect, &s_spd, theme);
}

fn draw_torque_dial(
    ui: &mut Ui,
    rect: Rect,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    theme: &UiTheme,
    salt: &str,
) {
    let max_tq_lbft = estimate_max_torque_lbft(snap, cfg);
    let (tq_nm, tq_lbft) = if snap.dyno_on {
        (snap.torque_nm, snap.torque_lbft)
    } else {
        (0.0, 0.0)
    };
    let mut s_tq = if theme.use_metric {
        let max_nm = ((max_tq_lbft * 1.355_818) / 25.0).ceil() * 25.0;
        let mut s = DialSpec::new(salt, "TORQUE", tq_nm as f32, 0.0, max_nm.max(50.0));
        s.readout = if snap.dyno_on {
            fmt_f64(tq_nm, 0)
        } else {
            "0".to_owned()
        };
        s.unit = "Nm";
        s.sub_readout = Some(if snap.dyno_on {
            format!("{} LB-FT", fmt_f64(tq_lbft, 0))
        } else {
            "DYNO OFF".to_owned()
        });
        s
    } else {
        let mut s = DialSpec::new(salt, "TORQUE", tq_lbft as f32, 0.0, max_tq_lbft);
        s.readout = if snap.dyno_on {
            fmt_f64(tq_lbft, 0)
        } else {
            "0".to_owned()
        };
        s.unit = "LB-FT";
        s.sub_readout = Some(if snap.dyno_on {
            format!("{} Nm", fmt_f64(tq_nm, 0))
        } else {
            "DYNO OFF".to_owned()
        });
        s
    };
    s_tq.major_ticks = 5;
    s_tq.tick_label_scale = Some(1.0);
    s_tq.muted = !snap.dyno_on;
    s_tq.active_track_color = snap.dyno_on.then_some(theme.orange_color());
    draw_analog_dial(ui, rect, &s_tq, theme);
}

fn draw_power_dial(
    ui: &mut Ui,
    rect: Rect,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    theme: &UiTheme,
    salt: &str,
) {
    let max_tq_lbft = estimate_max_torque_lbft(snap, cfg);
    let max_hp = estimate_max_power_hp(snap, max_tq_lbft);
    let (pwr_kw, pwr_hp) = if snap.dyno_on {
        (snap.power_kw, snap.power_hp)
    } else {
        (0.0, 0.0)
    };
    let mut s_hp = if theme.use_metric {
        let max_kw = ((max_hp * 0.7457) / 25.0).ceil() * 25.0;
        let mut s = DialSpec::new(salt, "DYNO POWER", pwr_kw as f32, 0.0, max_kw.max(25.0));
        s.readout = if snap.dyno_on {
            fmt_f64(pwr_kw, 1)
        } else {
            "0".to_owned()
        };
        s.unit = "kW";
        s.sub_readout = Some(if snap.dyno_on {
            format!("{} HP", fmt_f64(pwr_hp, 0))
        } else {
            "DYNO OFF".to_owned()
        });
        s
    } else {
        let mut s = DialSpec::new(salt, "DYNO POWER", pwr_hp as f32, 0.0, max_hp);
        s.readout = if snap.dyno_on {
            fmt_f64(pwr_hp, 0)
        } else {
            "0".to_owned()
        };
        s.unit = "HP";
        s.sub_readout = Some(if snap.dyno_on {
            format!("{} kW", fmt_f64(pwr_kw, 1))
        } else {
            "DYNO OFF".to_owned()
        });
        s
    };
    s_hp.major_ticks = 5;
    s_hp.tick_label_scale = Some(1.0);
    s_hp.muted = !snap.dyno_on;
    s_hp.active_track_color = snap.dyno_on.then_some(theme.green_color());
    draw_analog_dial(ui, rect, &s_hp, theme);
}

fn draw_conditional_boost_dial(
    ui: &mut Ui,
    rect: Rect,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    theme: &UiTheme,
    salt: &str,
) {
    if !snap.has_turbo && !snap.has_supercharger {
        return;
    }
    let target_max_psi = cfg
        .map(|c| c.induction.turbo_boost_psi.max(c.induction.sc_boost_psi) as f32)
        .unwrap_or(20.0)
        .max(15.0)
        * 1.25;

    let boost_zones = [
        DialArcZone { from_ratio: 0.0, to_ratio: 0.65, color: theme.accent_color() },
        DialArcZone { from_ratio: 0.65, to_ratio: 0.88, color: theme.orange_color() },
        DialArcZone { from_ratio: 0.88, to_ratio: 1.0, color: theme.red_color() },
    ];

    let mut s_boost = if theme.use_metric {
        let boost_bar = snap.boost_psi * PSI_TO_BAR;
        let max_bar = (target_max_psi * PSI_TO_BAR).max(1.0);
        let mut s = DialSpec::new(salt, "BOOST", boost_bar, 0.0, max_bar);
        s.readout = fmt_signed_f32(boost_bar, 2);
        s.unit = "bar";
        s
    } else {
        let mut s = DialSpec::new(salt, "BOOST", snap.boost_psi, 0.0, target_max_psi);
        s.readout = fmt_signed_f32(snap.boost_psi, 1);
        s.unit = "PSI";
        s
    };
    s_boost.zones = &boost_zones;
    s_boost.highlight_border = Some(if snap.has_turbo && !snap.turbo_can_spool {
        theme.orange_color()
    } else if snap.boost_psi > 1.0 {
        theme.accent_color()
    } else {
        theme.border_color()
    });
    s_boost.active_track_color = Some(if snap.boost_psi > target_max_psi * 0.75 {
        theme.orange_color()
    } else {
        theme.accent_color()
    });

    if snap.has_turbo && !snap.turbo_can_spool {
        s_boost.badge_text = Some(("NO SPOOL!", theme.orange_color()));
        s_boost.sub_readout = Some("KNALPOT TERBUKA".to_owned());
        s_boost.tooltip = Some("Peringatan: Turbo tidak dapat spool pada topologi knalpot terbuka (Zoomies/None)!");
    } else if snap.has_turbo {
        s_boost.sub_readout = Some(format!("TURBO {}K RPM", fmt_f32(snap.turbo_rpm / 1000.0, 0)));
    } else if theme.use_metric {
        s_boost.sub_readout = Some(format!("SC {} bar", fmt_f32(snap.sc_boost_psi * PSI_TO_BAR, 2)));
    } else {
        s_boost.sub_readout = Some(format!("SC {} PSI", fmt_f32(snap.sc_boost_psi, 1)));
    }
    draw_analog_dial(ui, rect, &s_boost, theme);
}

#[allow(clippy::too_many_arguments)]
fn draw_engine_only_view(
    ui: &mut Ui,
    total_rect: Rect,
    state: &mut Screen1UiState,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    theme: &UiTheme,
    audio_stats: (u64, f32, bool),
    out: &mut SimulatorScreenOutput,
    draw_engine_canvas: impl FnOnce(&mut Ui, Rect, f32),
) {
    draw_engine_canvas_stage(ui, total_rect, state, theme, out, draw_engine_canvas);

    // Unobtrusive minimal floating HUD strip at top-right
    let strip_w = (total_rect.width() - 24.0).min(610.0);
    let strip_rect = Rect::from_min_size(
        Pos2::new(total_rect.right() - strip_w - 12.0, total_rect.top() + 10.0),
        Vec2::new(strip_w, 32.0),
    );
    let painter = ui.painter_at(total_rect);
    painter.rect(
        strip_rect,
        theme.rounding(),
        theme.surface_color(),
        Stroke::new(1.0, theme.border_color()),
        StrokeKind::Inside,
    );

    let compact_strip = strip_w < 540.0;
    ui.scope_builder(UiBuilder::new().max_rect(strip_rect.shrink2(Vec2::new(8.0, 3.0))).id_salt("engine_only_hud"), |sub_ui| {
        sub_ui.set_clip_rect(strip_rect);
        sub_ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            if flat_btn_sized(ui, "DESIGNER", false, theme.orange_color(), theme, compact_strip)
                .on_hover_text("Buka Studio Desainer Mesin 3D [F4]")
                .clicked()
            {
                out.switch_to_designer = true;
            }
            if flat_btn_sized(ui, "STARTER [S]", snap.starter_on, theme.orange_color(), theme, compact_strip)
                .on_hover_text("Putar motor starter [S]")
                .clicked()
            {
                out.commands.push(ControlCommand::SetStarter(!snap.starter_on));
            }
            if flat_btn_sized(ui, "KONTAK [A]", snap.ignition_on, theme.red_color(), theme, compact_strip)
                .on_hover_text("Toggle pengapian mesin [A]")
                .clicked()
            {
                out.commands.push(ControlCommand::ToggleIgnition);
            }

            let rem = ui.available_size();
            ui.allocate_ui_with_layout(rem, Layout::left_to_right(Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 8.0;
                let rpm_col = if snap.redline_rpm > 100.0 && snap.rpm >= snap.redline_rpm {
                    theme.red_color()
                } else {
                    theme.fg_color()
                };
                ui.label(
                    egui::RichText::new(format!("{:>5} RPM", fmt_f64(snap.rpm, 0)))
                        .font(UiTheme::font_mono_bold(11.5))
                        .color(rpm_col),
                );
                ui.label(
                    egui::RichText::new(format!("GEAR {}", snap.gear_label()))
                        .font(UiTheme::font_mono_bold(10.5))
                        .color(theme.accent_color()),
                );
            });
        });
    });

    if state.console_open {
        let drawer_rect = Rect::from_min_size(
            Pos2::new(total_rect.left() + 14.0, total_rect.top() + 50.0),
            Vec2::new((total_rect.width() * 0.46).clamp(320.0, 560.0), (total_rect.height() - 70.0).min(340.0)),
        );
        draw_console_drawer(ui, drawer_rect, state, snap, cfg, theme, audio_stats, out);
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_split_view(
    ui: &mut Ui,
    total_rect: Rect,
    state: &mut Screen1UiState,
    modal: &mut TransientModalState,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    theme: &UiTheme,
    preset_names: &[String],
    theme_names: &[String],
    audio_stats: (u64, f32, bool),
    out: &mut SimulatorScreenOutput,
    draw_engine_canvas: impl FnOnce(&mut Ui, Rect, f32),
) {
    let left_w = (total_rect.width() * 0.55).round();
    let left_rect = Rect::from_min_size(total_rect.min, Vec2::new(left_w, total_rect.height()));
    let right_rect = Rect::from_min_max(Pos2::new(left_rect.right(), total_rect.top()), total_rect.max);

    let painter = ui.painter_at(total_rect);
    let border = theme.border_color();
    painter.line_segment(
        [Pos2::new(left_rect.right(), total_rect.top()), Pos2::new(left_rect.right(), total_rect.bottom())],
        Stroke::new(1.0, border),
    );

    // Left 55%: Header + Engine Canvas + Bottom Quick Control Dock
    let hdr_h = 30.0;
    let dock_h = 44.0;
    let hdr_rect = Rect::from_min_size(left_rect.min, Vec2::new(left_rect.width(), hdr_h));
    let dock_rect = Rect::from_min_max(Pos2::new(left_rect.left(), left_rect.bottom() - dock_h), left_rect.max);
    let canvas_rect = Rect::from_min_max(Pos2::new(left_rect.left(), hdr_rect.bottom()), Pos2::new(left_rect.right(), dock_rect.top()));

    painter.rect_filled(hdr_rect, CornerRadius::ZERO, theme.surface_color());
    painter.rect_filled(dock_rect, CornerRadius::ZERO, theme.surface_color());
    painter.line_segment(
        [Pos2::new(hdr_rect.left(), hdr_rect.bottom()), Pos2::new(hdr_rect.right(), hdr_rect.bottom())],
        Stroke::new(1.0, border),
    );
    painter.line_segment(
        [Pos2::new(dock_rect.left(), dock_rect.top()), Pos2::new(dock_rect.right(), dock_rect.top())],
        Stroke::new(1.0, border),
    );

    let compact_left = left_rect.width() < 640.0;
    ui.scope_builder(UiBuilder::new().max_rect(hdr_rect.shrink2(Vec2::new(8.0, 2.0))).id_salt("split_hdr"), |sub_ui| {
        sub_ui.set_clip_rect(hdr_rect);
        sub_ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            if flat_btn_sized(ui, "DESIGNER", false, theme.orange_color(), theme, compact_left)
                .on_hover_text("Buka Studio Desainer Mesin 3D [F4]")
                .clicked()
            {
                out.switch_to_designer = true;
            }
            let theme_resp = flat_btn_sized(ui, "LOAD THEME", modal.theme_modal_open, theme.accent_color(), theme, compact_left)
                .on_hover_text("Klik: pilih tema | Klik kanan: siklus");
            if theme_resp.clicked() {
                modal.theme_modal_open = !modal.theme_modal_open;
                modal.preset_modal_open = false;
            } else if theme_resp.secondary_clicked() && !theme_names.is_empty() {
                let next = (state.selected_theme_idx + 1) % theme_names.len();
                state.selected_theme_idx = next;
                out.select_theme_idx = Some(next);
            }
            if flat_btn_sized(ui, "LOAD ENGINE", modal.preset_modal_open, theme.accent_color(), theme, compact_left)
                .on_hover_text("Pilih preset mesin JSON")
                .clicked()
            {
                modal.preset_modal_open = !modal.preset_modal_open;
                modal.theme_modal_open = false;
            }

            let rem = ui.available_size();
            ui.allocate_ui_with_layout(rem, Layout::left_to_right(Align::Center), |ui| {
                let hdr_title = format!("ENGINE VISUALIZATION // {}", snap.engine_name_str());
                ui.add(
                    egui::Label::new(
                        egui::RichText::new(&hdr_title)
                            .font(UiTheme::font_display(if compact_left { 10.0 } else { 11.0 }))
                            .color(theme.fg_color()),
                    )
                    .truncate(),
                )
                .on_hover_text(hdr_title);
            });
        });
    });

    draw_engine_canvas_stage(ui, canvas_rect, state, theme, out, draw_engine_canvas);

    if state.console_open {
        draw_console_drawer(ui, canvas_rect.shrink(10.0), state, snap, cfg, theme, audio_stats, out);
    }

    // Bottom quick controls dock (zero sliders: hover -> click -> scroll)
    ui.scope_builder(UiBuilder::new().max_rect(dock_rect.shrink2(Vec2::new(8.0, 4.0))).id_salt("split_dock"), |sub_ui| {
        sub_ui.set_clip_rect(dock_rect);
        sub_ui.horizontal_centered(|ui| {
            ui.spacing_mut().item_spacing.x = if compact_left { 4.0 } else { 6.0 };
            if flat_btn_sized(ui, "IGNITION [A]", snap.ignition_on, theme.red_color(), theme, compact_left).clicked() {
                out.commands.push(ControlCommand::ToggleIgnition);
            }
            if flat_btn_sized(ui, "STARTER [S]", snap.starter_on, theme.orange_color(), theme, compact_left).clicked() {
                out.commands.push(ControlCommand::SetStarter(!snap.starter_on));
            }
            let th_lbl = format!("TPS {}%", fmt_f32(snap.throttle_pct, 0));
            let th_resp = flat_btn_sized(ui, &th_lbl, snap.throttle_pct > 1.0, theme.accent_color(), theme, compact_left)
                .on_hover_text("Scroll atur throttle (±4%, tahan [Space]: ±0.4%) | Klik siklus / klik ganda 0%");
            if th_resp.double_clicked() {
                out.commands.push(ControlCommand::SetThrottle(0.0));
            } else if th_resp.clicked() {
                let next_th = cycle_next_f32(&[0.0, 15.0, 35.0, 65.0, 100.0], snap.throttle_pct);
                out.commands.push(ControlCommand::SetThrottle(next_th));
            } else if th_resp.hovered() {
                let (notches, fine) = dial_scroll_notches(ui);
                if notches.abs() > 0.01 {
                    let step = if fine { 0.4 } else { 4.0 };
                    out.commands.push(ControlCommand::SetThrottle(
                        (snap.throttle_pct + notches * step).clamp(0.0, 100.0),
                    ));
                    out.wheel_consumed = true;
                }
            }

            let gear_lbl = format!("GEAR {}", snap.gear_label());
            let gear_resp = flat_btn_sized(ui, &gear_lbl, snap.gear_index != 0, theme.accent_color(), theme, compact_left)
                .on_hover_text("Scroll atas/bawah ganti gigi atau [Up]/[Down]");
            if gear_resp.hovered() {
                let (notches, _) = dial_scroll_notches(ui);
                if notches > 0.05 {
                    out.commands.push(ControlCommand::ShiftUp);
                    out.wheel_consumed = true;
                } else if notches < -0.05 {
                    out.commands.push(ControlCommand::ShiftDown);
                    out.wheel_consumed = true;
                }
            }

            if flat_btn_sized(ui, "DYNO [D]", snap.dyno_on, theme.green_color(), theme, compact_left).clicked() {
                out.commands.push(ControlCommand::ToggleDyno);
            }
            if flat_btn_sized(ui, "HOLD [H]", snap.dyno_hold_on, theme.green_color(), theme, compact_left).clicked() {
                out.commands.push(ControlCommand::ToggleDynoHold);
            }
        });
    });

    // Right 45%: Enlarged Ignition Ring + ENG. SPEED / VEH. SPEED + [Boost]/Torque/HP + KPI summary bar
    let r_rows = split_rows_weighted(right_rect, &[0.32, 0.30, 0.28, 0.10]);
    draw_ignition_rings(ui, r_rows[0], snap, cfg, theme);

    let r_mid = split_cols_equal(r_rows[1], 2);
    {
        draw_rpm_dial(ui, r_mid[0], snap, theme, "split_rpm");
        draw_vehicle_speed_dial(ui, r_mid[1], snap, theme, "split_mph");
    }

    let forced = snap.has_turbo || snap.has_supercharger;
    let r_bot = if forced {
        let cols = split_cols_equal(r_rows[2], 3);
        draw_conditional_boost_dial(ui, cols[0], snap, cfg, theme, "split_boost");
        draw_torque_dial(ui, cols[1], snap, cfg, theme, "split_tq");
        draw_power_dial(ui, cols[2], snap, cfg, theme, "split_hp");
        cols
    } else {
        let cols = split_cols_equal(r_rows[2], 2);
        draw_torque_dial(ui, cols[0], snap, cfg, theme, "split_tq");
        draw_power_dial(ui, cols[1], snap, cfg, theme, "split_hp");
        cols
    };

    // Bottom KPI summary cards
    let r_kpis = split_cols_equal(r_rows[3], 4);
    draw_compact_kpi_card(
        ui,
        r_kpis[0],
        "IN. AFR",
        &fmt_f32(snap.in_afr, 1),
        Some(&format!("O2 {}%", fmt_f32(snap.ex_o2_pct, 1))),
        theme.accent_color(),
        theme,
    );
    draw_compact_kpi_card(
        ui,
        r_kpis[1],
        "VOL. EFF.",
        &format!("{}%", fmt_f32(snap.volumetric_eff_pct, 0)),
        Some(&format!("{} SCFM", fmt_f32(snap.air_scfm, 0))),
        theme.green_color(),
        theme,
    );
    let (fuel_pri, fuel_sec) = if theme.use_metric {
        (
            format!("{} L", fmt_f64(snap.fuel_liters.max(0.0), 2)),
            format!("{} L/100", fmt_f32(snap.fuel_l_per_100km.max(0.0), 1)),
        )
    } else {
        (
            format!("{} GAL", fmt_f64(snap.fuel_liters.max(0.0) * 0.264_172, 2)),
            format!("{} MPG", fmt_f32(snap.fuel_mpg.max(0.0), 1)),
        )
    };
    draw_compact_kpi_card(
        ui,
        r_kpis[2],
        "FUEL",
        &fuel_pri,
        Some(&fuel_sec),
        theme.orange_color(),
        theme,
    );
    draw_compact_kpi_card(
        ui,
        r_kpis[3],
        "RT / DT",
        &format!("{}x", fmt_f32(snap.rt_dt_ratio, 2)),
        Some(&format!("{} KHZ", fmt_f32(snap.sim_freq_hz / 1000.0, 0))),
        if snap.rt_dt_ratio >= 0.95 { theme.green_color() } else { theme.orange_color() },
        theme,
    );

    for r in r_rows.iter().take(r_rows.len().saturating_sub(1)) {
        painter.line_segment(
            [Pos2::new(r.left(), r.bottom()), Pos2::new(r.right(), r.bottom())],
            Stroke::new(1.0, border),
        );
    }
    for group in [&r_mid[..], &r_bot[..], &r_kpis[..]] {
        for cell in group.iter().take(group.len().saturating_sub(1)) {
            painter.line_segment(
                [Pos2::new(cell.right(), cell.top()), Pos2::new(cell.right(), cell.bottom())],
                Stroke::new(1.0, border),
            );
        }
    }

    let _ = (preset_names, theme_names);
}

fn draw_engine_canvas_stage(
    ui: &mut Ui,
    canvas_rect: Rect,
    state: &mut Screen1UiState,
    theme: &UiTheme,
    out: &mut SimulatorScreenOutput,
    draw_engine_canvas: impl FnOnce(&mut Ui, Rect, f32),
) {
    let painter = ui.painter_at(canvas_rect);
    painter.rect_filled(canvas_rect, CornerRadius::ZERO, theme.bg_color());

    let hover_resp = ui.interact(canvas_rect, ui.scope_id().with("engine_canvas_zoom_zone"), Sense::hover());
    if hover_resp.hovered() {
        let (notches, fine) = dial_scroll_notches(ui);
        if !fine && notches.abs() > 0.01 {
            state.canvas_zoom = (state.canvas_zoom + notches * 0.08).clamp(0.5, 2.5);
            out.wheel_consumed = true;
        }
    }

    ui.scope_builder(UiBuilder::new().max_rect(canvas_rect).id_salt("engine_canvas_child"), |canvas_ui| {
        canvas_ui.set_clip_rect(canvas_rect);
        draw_engine_canvas(canvas_ui, canvas_rect, state.canvas_zoom);
    });
}

#[allow(clippy::too_many_arguments)]
fn draw_console_drawer(
    ui: &mut Ui,
    rect: Rect,
    state: &mut Screen1UiState,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    theme: &UiTheme,
    audio_stats: (u64, f32, bool),
    out: &mut SimulatorScreenOutput,
) {
    if rect.width() < 120.0 || rect.height() < 90.0 {
        return;
    }

    let painter = ui.painter_at(rect);
    painter.rect(
        rect,
        theme.rounding(),
        theme.surface_color(),
        Stroke::new(1.0, theme.border_color()),
        StrokeKind::Inside,
    );

    let compact = rect.width() < 340.0;
    ui.scope_builder(UiBuilder::new().max_rect(rect.shrink(8.0)).id_salt("console_drawer_ui"), |ui| {
        ui.set_clip_rect(rect);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if flat_btn_sized(ui, "TUTUP [X]", false, theme.red_color(), theme, compact).clicked() {
                state.console_open = false;
            }
            let rem = ui.available_size();
            ui.allocate_ui_with_layout(rem, Layout::left_to_right(Align::Center), |ui| {
                let title = if compact {
                    "DIAGNOSTIK [F5]"
                } else {
                    "KONSOL DIAGNOSTIK SIMULATOR [F5]"
                };
                ui.add(
                    egui::Label::new(
                        egui::RichText::new(title)
                            .font(UiTheme::font_display(if compact { 10.0 } else { 11.0 }))
                            .color(theme.accent_color()),
                    )
                    .truncate(),
                );
            });
        });
        ui.separator();

        let scroll_max_h = (ui.available_height() - 52.0).max(56.0);
        ScrollArea::vertical()
            .id_salt("console_scroll")
            .max_height(scroll_max_h)
            .show(ui, |ui| {
                let rt_col = if snap.rt_dt_ratio >= 0.95 {
                    theme.green_color()
                } else if snap.rt_dt_ratio >= 0.70 {
                    theme.orange_color()
                } else {
                    theme.red_color()
                };
                console_kv(
                    ui,
                    "RT / DT RATIO",
                    &format!("{}x | WARP {}x", fmt_f32(snap.rt_dt_ratio, 3), fmt_f32(snap.time_warp, 2)),
                    rt_col,
                    theme,
                    compact,
                );
                console_kv(
                    ui,
                    "FREKUENSI SIM",
                    &format!("{} Hz | OUT {} RPM", fmt_f32(snap.sim_freq_hz, 0), fmt_f32(snap.output_shaft_rpm, 0)),
                    theme.fg_color(),
                    theme,
                    compact,
                );
                console_kv(
                    ui,
                    "VALVETRAIN",
                    &format!(
                        "{} | {}",
                        valvetrain_badge(snap.valvetrain_type, snap.vtec_engaged),
                        layout_badge(snap.engine_layout)
                    ),
                    theme.accent_color(),
                    theme,
                    compact,
                );
                console_kv(
                    ui,
                    "VTEC / VVA",
                    if snap.vtec_engaged { "AKTIF (PROFIL CAM TINGGI)" } else { "NONAKTIF (PROFIL RENDAH)" },
                    if snap.vtec_engaged { theme.orange_color() } else { theme.fg_dim_color() },
                    theme,
                    compact,
                );

                let spool_txt = if !snap.has_turbo && !snap.has_supercharger {
                    "ATMOSFERIK (NA)".to_owned()
                } else if snap.has_turbo && !snap.turbo_can_spool {
                    "PERINGATAN: TURBO NO SPOOL (KNALPOT TERBUKA)".to_owned()
                } else if snap.has_turbo {
                    format!(
                        "TURBO SIAP ({} RPM | {} PSI)",
                        fmt_f32(snap.turbo_rpm, 0),
                        fmt_f32(snap.boost_psi, 1)
                    )
                } else {
                    format!("SUPERCHARGER AKTIF ({} PSI)", fmt_f32(snap.sc_boost_psi, 1))
                };
                let spool_col = if snap.has_turbo && !snap.turbo_can_spool {
                    theme.orange_color()
                } else {
                    theme.green_color()
                };
                console_kv(ui, "INDUKSI", &spool_txt, spool_col, theme, compact);

                let nan_col = if snap.warning_nan_clamped > 0 {
                    theme.red_color()
                } else {
                    theme.green_color()
                };
                console_kv(
                    ui,
                    "NAN CLAMPED",
                    &format!("{} kejadian", snap.warning_nan_clamped),
                    nan_col,
                    theme,
                    compact,
                );

                let peak_str = if audio_stats.1 <= -85.0 {
                    "-INF dBFS".to_owned()
                } else {
                    format!("{} dBFS", fmt_f32(audio_stats.1, 1))
                };
                let (_, _, ir_full_name) = env_ir_labels(state.env_ir_idx);
                console_kv(
                    ui,
                    "AUDIO DSP",
                    &format!(
                        "UR: {} | Peak: {} | {} | Env: {} ({}%)",
                        audio_stats.0,
                        peak_str,
                        audio_status_label(audio_stats, state.muted),
                        ir_full_name,
                        fmt_f32(state.convolution_mix * 100.0, 0)
                    ),
                    theme.fg_color(),
                    theme,
                    compact,
                );
                console_kv(
                    ui,
                    "IN. BUFFER / LAT",
                    &format!(
                        "{}% | {} ms",
                        fmt_f32((state.audio_buffer_fill * 100.0).clamp(0.0, 100.0), 0),
                        fmt_f32(state.audio_latency_ms.max(0.0), 1)
                    ),
                    theme.fg_color(),
                    theme,
                    compact,
                );

                if let Some(c) = cfg {
                    console_kv(
                        ui,
                        "KONFIGURASI",
                        &format!(
                            "{} sil/rotor | Redline {} | Idle {} RPM",
                            c.total_cylinders(),
                            fmt_f64(c.redline_rpm, 0),
                            fmt_f64(c.idle_rpm, 0)
                        ),
                        theme.fg_dim_color(),
                        theme,
                        compact,
                    );
                }

                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = Vec2::new(4.0, 4.0);
                    if flat_btn_sized(ui, "RESET SIM", false, theme.red_color(), theme, compact).clicked() {
                        out.commands.push(ControlCommand::ResetSimulation);
                    }
                    for (hz, lbl) in [
                        (24_000.0_f32, "24 KHZ"),
                        (36_000.0, "36 KHZ"),
                        (48_000.0, "48 KHZ"),
                        (96_000.0, "96 KHZ"),
                    ] {
                        if flat_btn_sized(ui, lbl, (snap.sim_freq_hz - hz).abs() < 500.0, theme.accent_color(), theme, compact).clicked() {
                            out.commands.push(ControlCommand::SetSimFrequency(hz));
                        }
                    }
                    if flat_btn_sized(ui, "WARP 1.0x", (snap.time_warp - 1.0).abs() < 0.05, theme.green_color(), theme, compact).clicked() {
                        out.commands.push(ControlCommand::SetTimeWarp(1.0));
                    }
                    if flat_btn_sized(ui, "WARP 0.25x", (snap.time_warp - 0.25).abs() < 0.05, theme.orange_color(), theme, compact).clicked() {
                        out.commands.push(ControlCommand::SetTimeWarp(0.25));
                    }
                    if flat_btn_sized(ui, "BUKA DESIGNER", false, theme.orange_color(), theme, compact).clicked() {
                        out.switch_to_designer = true;
                    }
                });
            });

        ui.separator();
        ui.add(
            egui::Label::new(
                egui::RichText::new(
                    "PINTASAN: [TAB] Layout | [F4] Designer | [A] Kontak | [S] Starter | [.] Rem | [Q 1.2% / W 12% / E 50% / R 100%] Gas | [↑/↓] Gigi | [←/→] Step | [P] Pause | [Space] Halus/Latch | [Z/X/C/V/B/N/G]+Scroll | [D] Dyno | [H] Hold | [I] Peak | [Insert] HUD | [Enter] Reload | [1-5] Warp | [F5] Konsol",
                )
                .font(UiTheme::font_mono(8.0))
                .color(theme.fg_dim_color()),
            )
            .wrap(),
        );
    });
}

fn draw_perf_hud_overlay(
    ui: &mut Ui,
    total_rect: Rect,
    state: &Screen1UiState,
    fps_ema: f32,
    snap: &TelemetrySnapshot,
    audio_stats: (u64, f32, bool),
    theme: &UiTheme,
) {
    let hud_w = 248.0_f32.min((total_rect.width() - 24.0).max(160.0));
    let hud_h = 112.0;
    let hud_rect = Rect::from_min_size(
        Pos2::new(total_rect.right() - hud_w - 14.0, total_rect.bottom() - hud_h - 14.0),
        Vec2::new(hud_w, hud_h),
    );
    let painter = ui.painter_at(hud_rect);
    painter.rect(
        hud_rect,
        CornerRadius::ZERO,
        theme.surface_color(),
        Stroke::new(1.0, theme.accent_color()),
        StrokeKind::Inside,
    );
    ui.scope_builder(
        UiBuilder::new()
            .max_rect(hud_rect.shrink(8.0))
            .id_salt("perf_hud_overlay"),
        |sub_ui| {
            sub_ui.set_clip_rect(hud_rect);
            sub_ui.label(
                egui::RichText::new("PERF HUD [INSERT]")
                    .font(UiTheme::font_display(9.5))
                    .color(theme.accent_color()),
            );
            let buf_pct = (state.audio_buffer_fill * 100.0).clamp(0.0, 100.0);
            let lines = [
                format!("FPS: {} | RT/dT: {}x", fmt_f32(fps_ema, 1), fmt_f32(snap.rt_dt_ratio, 2)),
                format!("RPM: {} | TPS: {}%", fmt_f64(snap.rpm, 0), fmt_f32(snap.throttle_pct, 2)),
                format!("SIM: {} Hz | WARP: {}x", fmt_f32(snap.sim_freq_hz, 0), fmt_f32(snap.time_warp, 2)),
                format!("BUF: {}% | LAT: {} ms | UR: {}", fmt_f32(buf_pct, 0), fmt_f32(state.audio_latency_ms, 1), audio_stats.0),
                format!("NAN CLAMP: {} | CLUTCH: {}%", snap.warning_nan_clamped, fmt_f32(snap.clutch_pct, 0)),
            ];
            for line in lines {
                sub_ui.label(
                    egui::RichText::new(line)
                        .font(UiTheme::font_mono(8.5))
                        .color(theme.fg_color()),
                );
            }
        },
    );
}

fn console_kv(ui: &mut Ui, key: &str, val: &str, val_color: Color32, theme: &UiTheme, compact: bool) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 5.0;
        let k_str = if compact {
            format!("{key:<13}:")
        } else {
            format!("{key:<15}:")
        };
        ui.label(
            egui::RichText::new(k_str)
                .font(UiTheme::font_mono(9.0))
                .color(theme.fg_dim_color()),
        );
        ui.add(
            egui::Label::new(
                egui::RichText::new(val)
                    .font(UiTheme::font_mono_bold(9.0))
                    .color(val_color),
            )
            .wrap(),
        );
    });
}

fn draw_preset_picker_modal(
    ui: &mut Ui,
    screen: Rect,
    state: &mut Screen1UiState,
    modal: &mut TransientModalState,
    preset_names: &[String],
    theme: &UiTheme,
    out: &mut SimulatorScreenOutput,
) {
    let win_w = (screen.width() - 48.0).clamp(240.0, 440.0);
    let win_h = (screen.height() - 64.0).clamp(200.0, 340.0);
    let mut open = modal.preset_modal_open;
    Window::new("PILIH PRESET MESIN")
        .open(&mut open)
        .title_bar(false)
        .collapsible(false)
        .resizable(false)
        .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
        .fixed_size(Vec2::new(win_w, win_h))
        .frame(
            egui::Frame::NONE
                .fill(theme.surface_color())
                .stroke(Stroke::new(1.0, theme.border_color()))
                .corner_radius(theme.rounding())
                .inner_margin(egui::Margin::same(12)),
        )
        .show(ui.ctx(), |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new("PILIH PRESET MESIN (JSON)")
                        .font(UiTheme::font_display(13.0))
                        .color(theme.fg_color()),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if flat_btn(ui, "X", false, theme.red_color(), theme).clicked() {
                        modal.preset_modal_open = false;
                    }
                });
            });
            ui.separator();

            if preset_names.is_empty() {
                ui.label(
                    egui::RichText::new("Tidak ada preset mesin ditemukan di folder assets/engines.")
                        .font(UiTheme::font_body(12.0))
                        .color(theme.fg_dim_color()),
                );
            } else {
                ScrollArea::vertical().max_height((win_h - 68.0).max(100.0)).show(ui, |ui| {
                    ui.spacing_mut().item_spacing.y = 4.0;
                    for (idx, name) in preset_names.iter().enumerate() {
                        let active = idx == state.selected_preset_idx;
                        let lbl = if active {
                            format!("{name}  [AKTIF]")
                        } else {
                            name.clone()
                        };
                        let resp = ui.add_sized(
                            Vec2::new(ui.available_width(), 28.0),
                            egui::Button::new(
                                egui::RichText::new(lbl)
                                    .font(UiTheme::font_mono(10.5))
                                    .color(if active { theme.accent_color() } else { theme.fg_color() }),
                            )
                            .fill(if active { theme.surface_hover_color() } else { theme.surface2_color() })
                            .stroke(Stroke::new(
                                1.0,
                                if active { theme.accent_color() } else { theme.border_soft_color() },
                            ))
                            .corner_radius(theme.rounding()),
                        );
                        if resp.clicked() {
                            state.selected_preset_idx = idx;
                            out.select_preset_idx = Some(idx);
                            modal.preset_modal_open = false;
                        }
                    }
                });
            }
        });
    modal.preset_modal_open &= open;
}

fn draw_theme_picker_modal(
    ui: &mut Ui,
    screen: Rect,
    state: &mut Screen1UiState,
    modal: &mut TransientModalState,
    theme_names: &[String],
    theme: &UiTheme,
    out: &mut SimulatorScreenOutput,
) {
    let win_w = (screen.width() - 48.0).clamp(240.0, 360.0);
    let win_h = (screen.height() - 64.0).clamp(180.0, 240.0);
    let mut open = modal.theme_modal_open;
    Window::new("PILIH TEMA TAMPILAN")
        .open(&mut open)
        .title_bar(false)
        .collapsible(false)
        .resizable(false)
        .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
        .fixed_size(Vec2::new(win_w, win_h))
        .frame(
            egui::Frame::NONE
                .fill(theme.surface_color())
                .stroke(Stroke::new(1.0, theme.border_color()))
                .corner_radius(theme.rounding())
                .inner_margin(egui::Margin::same(12)),
        )
        .show(ui.ctx(), |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new("PILIH TEMA FLAT")
                        .font(UiTheme::font_display(13.0))
                        .color(theme.fg_color()),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if flat_btn(ui, "X", false, theme.red_color(), theme).clicked() {
                        modal.theme_modal_open = false;
                    }
                });
            });
            ui.separator();

            if theme_names.is_empty() {
                ui.label(
                    egui::RichText::new("Hanya tema bawaan yang tersedia.")
                        .font(UiTheme::font_body(12.0))
                        .color(theme.fg_dim_color()),
                );
            } else {
                ScrollArea::vertical().max_height((win_h - 68.0).max(90.0)).show(ui, |ui| {
                    ui.spacing_mut().item_spacing.y = 4.0;
                    for (idx, name) in theme_names.iter().enumerate() {
                        let active = idx == state.selected_theme_idx;
                        let lbl = if active {
                            format!("{name}  [AKTIF]")
                        } else {
                            name.clone()
                        };
                        let resp = ui.add_sized(
                            Vec2::new(ui.available_width(), 28.0),
                            egui::Button::new(
                                egui::RichText::new(lbl)
                                    .font(UiTheme::font_display(11.0))
                                    .color(if active { theme.accent_color() } else { theme.fg_color() }),
                            )
                            .fill(if active { theme.surface_hover_color() } else { theme.surface2_color() })
                            .stroke(Stroke::new(
                                1.0,
                                if active { theme.accent_color() } else { theme.border_soft_color() },
                            ))
                            .corner_radius(theme.rounding()),
                        );
                        if resp.clicked() {
                            state.selected_theme_idx = idx;
                            out.select_theme_idx = Some(idx);
                            modal.theme_modal_open = false;
                        }
                    }
                });
            }
        });
    modal.theme_modal_open &= open;
}

fn draw_brand_logo(painter: &egui::Painter, rect: Rect, theme: &UiTheme) {
    // Geometry faithful to assets/branding/logo.svg (viewBox 46 x 58)
    let sx = rect.width() / 42.0;
    let sy = rect.height() / 54.0;
    let sc = sx.min(sy);
    let ox = rect.center().x - 20.5 * sc;
    let oy = rect.center().y - 29.0 * sc;
    let pt = |x: f32, y: f32| Pos2::new(ox + x * sc, oy + y * sc);

    // Outer legs and apex of the iconic Engine Simulator "A"
    let left_leg = vec![pt(22.0, 4.0), pt(27.0, 4.0), pt(16.0, 41.0), pt(11.0, 54.0), pt(1.0, 54.0)];
    let right_leg = vec![pt(22.0, 4.0), pt(34.0, 4.0), pt(40.0, 54.0), pt(29.0, 54.0), pt(24.0, 14.0)];
    let cross_bar = vec![pt(15.0, 32.0), pt(31.0, 32.0), pt(32.0, 41.0), pt(13.0, 41.0)];
    let fg = theme.fg_color();

    for poly in [left_leg, right_leg, cross_bar] {
        painter.add(Shape::Path(PathShape::convex_polygon(poly, fg, PathStroke::NONE)));
    }
}

fn flat_btn(ui: &mut Ui, label: &str, active: bool, active_col: Color32, theme: &UiTheme) -> Response {
    flat_btn_sized(ui, label, active, active_col, theme, false)
}

fn flat_btn_sized(
    ui: &mut Ui,
    label: &str,
    active: bool,
    active_col: Color32,
    theme: &UiTheme,
    compact: bool,
) -> Response {
    let fill = if active { active_col } else { theme.surface2_color() };
    let text_col = if active { theme.bg_color() } else { theme.fg_color() };
    let stroke_col = if active { active_col } else { theme.border_color() };
    let font_sz = if compact { 7.8 } else { 9.5 };
    ui.scope(|ui| {
        if compact {
            ui.spacing_mut().button_padding = Vec2::new(3.5, 2.0);
        } else {
            ui.spacing_mut().button_padding = Vec2::new(6.0, 2.5);
        }
        ui.add(
            egui::Button::new(
                egui::RichText::new(label)
                    .font(UiTheme::font_display(font_sz))
                    .color(text_col),
            )
            .fill(fill)
            .stroke(Stroke::new(1.0, stroke_col))
            .corner_radius(theme.rounding()),
        )
    })
    .inner
}

fn env_ir_labels(idx: u8) -> (&'static str, &'static str, &'static str) {
    match idx {
        0 => ("IR:DYNO", "DYNO", "Dyno Room (Ruang Dyno)"),
        1 => ("IR:AIR", "AIR", "Open Air (Luar Ruang)"),
        _ => ("IR:DRY", "DRY", "Dry Bypass (Kering)"),
    }
}

fn rpm_major_ticks(max_rpm: f32) -> usize {
    let k = (max_rpm / 1000.0).round().max(4.0) as usize;
    if k <= 10 {
        k
    } else if k.is_multiple_of(2) {
        (k / 2).clamp(5, 10)
    } else if k.is_multiple_of(3) {
        (k / 3).clamp(4, 9)
    } else {
        k.div_ceil(2).clamp(5, 10)
    }
}

fn valvetrain_badge(vt: ValvetrainType, vtec_engaged: bool) -> String {
    let base = match vt {
        ValvetrainType::Sohc2V => "SOHC 2V",
        ValvetrainType::Sohc4V => "SOHC 4V",
        ValvetrainType::Dohc4V => "DOHC 4V",
        ValvetrainType::RotaryPort => "ROTARY PORT",
    };
    if vtec_engaged {
        format!("{base} [VTEC AKTIF]")
    } else {
        base.to_owned()
    }
}

fn layout_badge(layout: EngineLayout) -> &'static str {
    match layout {
        EngineLayout::Piston => "PISTON",
        EngineLayout::Radial => "RADIAL",
        EngineLayout::Rotary => "ROTARY",
    }
}

fn build_info_cluster_banner(
    state: &Screen1UiState,
    snap: &TelemetrySnapshot,
    theme: &UiTheme,
) -> (String, Color32) {
    if snap.warning_nan_clamped > 0 {
        return (
            format!("PERINGATAN NUMERIK: {} KLAMPING TERDETEKSI", snap.warning_nan_clamped),
            theme.red_color(),
        );
    }
    if snap.has_turbo && !snap.turbo_can_spool {
        return (
            "NO SPOOL // KNALPOT TERBUKA (TURBO OFF)".to_owned(),
            theme.orange_color(),
        );
    }
    let brake_pct = if snap.brake_pct > 0.01 {
        snap.brake_pct
    } else {
        state.brake_pct
    };
    if brake_pct > 1.0 {
        return (
            format!("BRAKES ENGAGED // {}%", fmt_f32(brake_pct, 0)),
            theme.red_color(),
        );
    }
    if snap.rpm >= snap.redline_rpm && snap.redline_rpm > 100.0 {
        return (
            format!(
                "REV LIMITER // {} / {} RPM",
                fmt_f64(snap.rpm, 0),
                fmt_f64(snap.redline_rpm, 0)
            ),
            theme.red_color(),
        );
    }
    if let Some(latest) = state.info_messages.last().filter(|m| !m.trim().is_empty()) {
        return (latest.clone(), theme.accent_color());
    }
    if snap.rpm > 120.0 && snap.ignition_on {
        return (
            format!(
                "Started // {} RPM // GEAR {} // TPS {}%",
                fmt_f64(snap.rpm, 0),
                snap.gear_label(),
                fmt_f32(snap.throttle_pct, 0)
            ),
            theme.green_color(),
        );
    }
    if snap.starter_on {
        return ("STARTER AKTIF // MEMUTAR ENGKOL...".to_owned(), theme.orange_color());
    }
    (
        "Started // [A] KONTAK + [S] STARTER // [Q/W/E/R] GAS".to_owned(),
        theme.fg_dim_color(),
    )
}

fn audio_status_label(audio_stats: (u64, f32, bool), muted: bool) -> &'static str {
    if muted {
        "MUTE"
    } else if audio_stats.2 && audio_stats.1 > -0.5 {
        "CLIP!"
    } else if audio_stats.2 || audio_stats.1 > -80.0 {
        "AKTIF"
    } else {
        "STANDBY"
    }
}

fn estimate_max_torque_lbft(snap: &TelemetrySnapshot, cfg: Option<&EngineConfig>) -> f32 {
    let disp_l = (snap.disp_cc as f32 / 1000.0).max(0.15);
    let boost_mult = if snap.has_turbo || snap.has_supercharger {
        let tgt = cfg
            .map(|c| c.induction.turbo_boost_psi.max(c.induction.sc_boost_psi) as f32)
            .unwrap_or(14.0);
        1.0 + (tgt / 14.7).clamp(0.0, 2.0)
    } else {
        1.0
    };
    let est = disp_l * 76.0 * boost_mult;
    let rounded = (est / 25.0).ceil() * 25.0;
    let live = if snap.dyno_on { snap.torque_lbft as f32 * 1.15 } else { 0.0 };
    rounded.max(live).max(25.0)
}

fn estimate_max_power_hp(snap: &TelemetrySnapshot, max_tq_lbft: f32) -> f32 {
    let redline = (snap.redline_rpm as f32).max(3000.0);
    let est = (max_tq_lbft * redline * 0.85) / 5252.0;
    let rounded = (est / 25.0).ceil() * 25.0;
    let live = if snap.dyno_on { snap.power_hp as f32 * 1.15 } else { 0.0 };
    rounded.max(live).max(25.0)
}

fn cycle_next_f32(steps: &[f32], current: f32) -> f32 {
    let mut best_idx = 0usize;
    let mut best_diff = f32::MAX;
    for (i, &val) in steps.iter().enumerate() {
        let diff = (val - current).abs();
        if diff < best_diff {
            best_diff = diff;
            best_idx = i;
        }
    }
    steps[(best_idx + 1) % steps.len()]
}

fn split_rows_weighted(rect: Rect, weights: &[f32]) -> Vec<Rect> {
    let total_w: f32 = weights.iter().sum::<f32>().max(1e-5);
    let mut out = Vec::with_capacity(weights.len());
    let mut y = rect.top();
    for (idx, &w) in weights.iter().enumerate() {
        let h = if idx + 1 == weights.len() {
            (rect.bottom() - y).max(1.0)
        } else {
            (rect.height() * (w / total_w)).round().max(1.0)
        };
        out.push(Rect::from_min_size(Pos2::new(rect.left(), y), Vec2::new(rect.width(), h)));
        y += h;
    }
    out
}

fn split_cols_equal(rect: Rect, cols: usize) -> Vec<Rect> {
    let n = cols.max(1);
    let mut out = Vec::with_capacity(n);
    let mut x = rect.left();
    let step = rect.width() / n as f32;
    for idx in 0..n {
        let w = if idx + 1 == n {
            (rect.right() - x).max(1.0)
        } else {
            step.round().max(1.0)
        };
        out.push(Rect::from_min_size(Pos2::new(x, rect.top()), Vec2::new(w, rect.height())));
        x += w;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    #[test]
    fn renders_all_three_views_and_cylinder_tiers_headless() {
        let ctx = egui::Context::default();
        let themes_dir = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/themes"));
        let all_themes = UiTheme::load_all_from_dir(themes_dir);
        assert!(all_themes.len() >= 4);

        let mut state = Screen1UiState::default();
        let presets = vec![
            "1-Cyl".to_owned(),
            "4-Cyl".to_owned(),
            "V8".to_owned(),
            "Rotary 2R".to_owned(),
            "W60".to_owned(),
        ];
        let theme_names: Vec<String> = all_themes.iter().map(|t| t.name.clone()).collect();

        for (t_idx, theme) in all_themes.iter().enumerate() {
            theme.apply_to_egui(&ctx);
            state.selected_theme_idx = t_idx;
            state.env_ir_idx = (t_idx as u8) % 3;

            for (size_w, size_h) in [(1024.0_f32, 640.0_f32), (1440.0, 900.0)] {
                for (cyls, layout) in [
                    (1usize, EngineLayout::Piston),
                    (4, EngineLayout::Piston),
                    (8, EngineLayout::Piston),
                    (2, EngineLayout::Rotary),
                    (60, EngineLayout::Piston),
                ] {
                    let mut snap = TelemetrySnapshot::default();
                    snap.set_engine_name("Test Mobil V8 4.0L Flat-Plane Twin-Turbo DCT");
                    snap.disp_cc = cyls as f64 * 500.0;
                    snap.disp_ci = snap.disp_cc * 0.061;
                    snap.cyl_count = cyls;
                    snap.engine_layout = layout;
                    snap.rpm = if cyls == 4 { 7500.0 } else { 4200.0 };
                    snap.redline_rpm = 7200.0;
                    snap.max_gauge_rpm = 9000.0;
                    snap.has_turbo = cyls == 8;
                    snap.turbo_can_spool = false;
                    snap.cyls[0].firing_active = true;
                    snap.cyls[0].combustion_glow = 0.9;
                    snap.cyls[0].chamber_pressure_bar = 48.0;

                    for mode in [
                        Screen1ViewMode::ThreeView,
                        Screen1ViewMode::EngineOnly,
                        Screen1ViewMode::SplitEngineGauge,
                    ] {
                        state.view_mode = mode;
                        state.console_open = mode == Screen1ViewMode::ThreeView && cyls == 60;

                        let raw_input = egui::RawInput {
                            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(size_w, size_h))),
                            ..Default::default()
                        };
                        let mut canvas_called = false;
                        let full = ctx.run_ui(raw_input, |ui| {
                            let out = draw_classic_simulator_screen(
                                ui,
                                &mut state,
                                &snap,
                                None,
                                theme,
                                &presets,
                                &theme_names,
                                (0, -14.5, true),
                                |_ui, rect, _zoom| {
                                    canvas_called = rect.width() > 10.0 && rect.height() > 10.0;
                                },
                            );
                            assert!(!out.switch_to_designer);
                        });
                        assert!(
                            canvas_called,
                            "canvas callback must fire for {mode:?} ({cyls} cyls, {layout:?}) at {size_w}x{size_h}"
                        );
                        assert!(!full.shapes.is_empty(), "shapes must be emitted for {mode:?}");
                        full.drop_without_applying_deltas();
                    }
                }
            }
        }
    }

    #[test]
    fn env_ir_labels_cover_all_three_presets() {
        assert_eq!(env_ir_labels(0).0, "IR:DYNO");
        assert_eq!(env_ir_labels(1).0, "IR:AIR");
        assert_eq!(env_ir_labels(2).0, "IR:DRY");
        assert_eq!(rpm_major_ticks(18_000.0), 9);
        assert_eq!(rpm_major_ticks(9_000.0), 9);
    }

    #[test]
    fn keybinds_emit_commands_without_focus_capture() {
        let ctx = egui::Context::default();
        let theme = UiTheme::default_classic_black();
        theme.apply_to_egui(&ctx);
        let mut state = Screen1UiState::default();
        let snap = TelemetrySnapshot::default();
        let presets = vec!["V8".to_owned()];
        let theme_names = vec!["CLASSIC BLACK".to_owned()];

        let key_ev = |key: Key, pressed: bool| egui::Event::Key {
            key,
            physical_key: None,
            pressed,
            repeat: false,
            modifiers: Modifiers::NONE,
        };
        let raw_in = |events: Vec<egui::Event>, focused: bool| egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
            focused,
            events,
            ..Default::default()
        };
        let run_step = |state: &mut Screen1UiState, raw: egui::RawInput| -> SimulatorScreenOutput {
            let mut captured = SimulatorScreenOutput::default();
            let full = ctx.run_ui(raw, |ui| {
                captured = draw_classic_simulator_screen(
                    ui,
                    state,
                    &snap,
                    None,
                    &theme,
                    &presets,
                    &theme_names,
                    (0, -60.0, false),
                    |_, _, _| {},
                );
            });
            full.drop_without_applying_deltas();
            captured
        };

        let _ = run_step(&mut state, raw_in(Vec::new(), true));

        let out_crank = run_step(
            &mut state,
            raw_in(vec![key_ev(Key::A, true), key_ev(Key::D, true), key_ev(Key::H, true)], true),
        );
        assert!(out_crank.commands.iter().any(|c| matches!(c, ControlCommand::ToggleIgnition)));
        assert!(out_crank.commands.iter().any(|c| matches!(c, ControlCommand::ToggleDyno)));
        assert!(out_crank.commands.iter().any(|c| matches!(c, ControlCommand::ToggleDynoHold)));
        assert!(ctx.memory(|m| m.focused().is_none()));

        let _ = run_step(&mut state, raw_in(vec![egui::Event::WindowFocused(false)], false));
        assert!(ctx.memory(|m| m.focused().is_none()));

        let out_drive = run_step(
            &mut state,
            raw_in(vec![key_ev(Key::ArrowUp, true)], true),
        );
        assert!(out_drive.commands.iter().any(|c| matches!(c, ControlCommand::ShiftUp)));
        assert!(ctx.memory(|m| m.focused().is_none()));

        let out_down = run_step(&mut state, raw_in(vec![key_ev(Key::ArrowDown, true)], true));
        assert!(out_down.commands.iter().any(|c| matches!(c, ControlCommand::ShiftDown)));

        let _ = run_step(&mut state, raw_in(vec![key_ev(Key::Tab, true), key_ev(Key::F5, true)], true));
        assert_eq!(state.view_mode, Screen1ViewMode::EngineOnly);
        assert!(state.console_open);
        assert!(ctx.memory(|m| m.focused().is_none()));

        let out_f4 = run_step(&mut state, raw_in(vec![key_ev(Key::F4, true)], true));
        assert!(out_f4.switch_to_designer);

        // [B] no longer binds to brake (belongs to Mixer ~HF + scroll in app.rs)
        let out_b = run_step(&mut state, raw_in(vec![key_ev(Key::B, true)], true));
        assert!(!out_b.commands.iter().any(|c| matches!(c, ControlCommand::SetBrake(_))));

        // [Ctrl+R] emits ResetSimulation
        let out_reset = run_step(
            &mut state,
            raw_in(
                vec![egui::Event::Key {
                    key: Key::R,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: Modifiers::CTRL,
                }],
                true,
            ),
        );
        assert!(out_reset.commands.iter().any(|c| matches!(c, ControlCommand::ResetSimulation)));

        // [Escape] closes console first, then requests exit when no modal/console is open
        let out_esc_console = run_step(&mut state, raw_in(vec![key_event_none(Key::Escape)], true));
        assert!(!state.console_open);
        assert!(!out_esc_console.exit_requested);
        let out_esc_exit = run_step(&mut state, raw_in(vec![key_event_none(Key::Escape)], true));
        assert!(out_esc_exit.exit_requested);
    }

    fn key_event_none(key: Key) -> egui::Event {
        egui::Event::Key {
            key,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: Modifiers::NONE,
        }
    }

    #[test]
    fn sanitize_zero_eliminates_negative_zero_across_ui_formats() {
        assert_eq!(sanitize_zero_f32(-0.0, 0).to_bits(), 0.0_f32.to_bits());
        assert_eq!(sanitize_zero_f32(-0.49, 0).to_bits(), 0.0_f32.to_bits());
        assert_eq!(sanitize_zero_f32(-0.049, 1).to_bits(), 0.0_f32.to_bits());
        assert_eq!(sanitize_zero_f32(f32::NAN, 1).to_bits(), 0.0_f32.to_bits());
        assert_eq!(sanitize_zero_f64(-0.0, 0).to_bits(), 0.0_f64.to_bits());
        assert_eq!(sanitize_zero_f64(-0.004, 2).to_bits(), 0.0_f64.to_bits());
        assert_eq!(sanitize_zero_f64(f64::NEG_INFINITY, 2).to_bits(), 0.0_f64.to_bits());

        assert_eq!(fmt_f32(-0.0, 0), "0");
        assert_eq!(fmt_f32(-0.49, 0), "0");
        assert_eq!(fmt_f32(-0.5, 0), "0");
        assert_eq!(fmt_f32(-0.04, 1), "0.0");
        assert_eq!(fmt_signed_f32(-0.04, 1), "+0.0");
        assert_eq!(fmt_f64(-0.0001, 2), "0.00");

        let ctx = egui::Context::default();
        let theme = UiTheme::default_classic_black();
        theme.apply_to_egui(&ctx);
        let mut state = Screen1UiState::default();
        let snap = TelemetrySnapshot {
            rpm: -0.0,
            torque_lbft: -0.04,
            torque_nm: -0.4,
            power_hp: -0.001,
            power_kw: -0.04,
            vehicle_speed_mph: -0.1,
            vehicle_speed_kmh: -0.1,
            manifold_pressure_inhg: -0.2,
            boost_psi: -0.01,
            has_turbo: true,
            ..Default::default()
        };
        let presets = vec!["NA".to_owned()];
        let theme_names = vec!["CLASSIC BLACK".to_owned()];

        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
            ..Default::default()
        };
        let full = ctx.run_ui(raw, |ui| {
            draw_classic_simulator_screen(
                ui,
                &mut state,
                &snap,
                None,
                &theme,
                &presets,
                &theme_names,
                (0, -0.2, true),
                |_, _, _| {},
            );
        });
        let mut texts = Vec::new();
        for clipped in &full.shapes {
            if let egui::epaint::Shape::Text(t) = &clipped.shape {
                texts.push(t.galley.text().to_owned());
            }
        }
        full.drop_without_applying_deltas();
        for txt in &texts {
            assert!(!txt.contains("-0 ") && txt != "-0" && !txt.contains("-0.0"), "unexpected negative zero in UI text: {txt}");
        }
    }

    #[test]
    fn screen1_ui_simplification_hover_scroll_metric_and_scope() {
        let ctx = egui::Context::default();
        let metric_theme = UiTheme::default_classic_metric();
        let imperial_theme = UiTheme::default_classic_black();
        metric_theme.apply_to_egui(&ctx);

        let mut state = Screen1UiState {
            info_messages: vec!["Started // Custom Log".to_owned()],
            ..Default::default()
        };
        let mut snap = TelemetrySnapshot {
            has_turbo: false,
            has_supercharger: false,
            rpm: 0.0,
            sim_freq_hz: 24_000.0,
            time_warp: 1.0,
            ..Default::default()
        };
        snap.set_engine_name("NA Inline-4");

        let presets = vec!["I4".to_owned()];
        let theme_names = vec!["CLASSIC BLACK".to_owned(), "CLASSIC METRIC".to_owned()];

        let collect_texts = |ctx: &egui::Context, state: &mut Screen1UiState, snap: &TelemetrySnapshot, theme: &UiTheme| -> Vec<String> {
            let mut texts = Vec::new();
            let raw = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
                ..Default::default()
            };
            let full = ctx.run_ui(raw, |ui| {
                draw_classic_simulator_screen(
                    ui,
                    state,
                    snap,
                    None,
                    theme,
                    &presets,
                    &theme_names,
                    (0, -18.0, true),
                    |_, _, _| {},
                );
            });
            for clipped in &full.shapes {
                if let egui::epaint::Shape::Text(t) = &clipped.shape {
                    texts.push(t.galley.text().to_owned());
                }
            }
            full.drop_without_applying_deltas();
            texts
        };

        // Metric + NA: no BOOST dial, metric units present, excess buttons removed, custom InfoCluster log visible
        let metric_texts = collect_texts(&ctx, &mut state, &snap, &metric_theme);
        assert!(!metric_texts.iter().any(|t| t == "BOOST" || t == "N/A"), "NA engine must hide BOOST");
        assert!(!metric_texts.iter().any(|t| t == "CONSOLE [F5]" || t == "[TAB] 3-PANEL" || t == "AUDIO" || t == "IR:DYNO" || t == "- GIGI" || t == "+ GIGI"));
        assert!(metric_texts.iter().any(|t| t == "RELOAD"));
        assert!(metric_texts.iter().any(|t| t == "EXIT"));
        assert!(metric_texts.iter().any(|t| t.contains("KM/H")));
        assert!(metric_texts.iter().any(|t| t.contains("Nm")));
        assert!(metric_texts.iter().any(|t| t.contains("kW")));
        assert!(metric_texts.iter().any(|t| t.contains("kPa")));
        assert!(metric_texts.iter().any(|t| t.contains("L/100KM")));
        assert!(metric_texts.iter().any(|t| t == "Started // Custom Log"));
        assert!(metric_texts.iter().any(|t| t == "WAVEFORM [ALL]"));

        // Imperial + Turbo: BOOST dial appears, imperial units present, BRAKES ENGAGED shows when brake_pct > 1
        snap.has_turbo = true;
        snap.boost_psi = 12.5;
        state.brake_pct = 100.0;
        let imp_texts = collect_texts(&ctx, &mut state, &snap, &imperial_theme);
        assert!(imp_texts.iter().any(|t| t == "BOOST"));
        assert!(imp_texts.iter().any(|t| t.contains("MPH")));
        assert!(imp_texts.iter().any(|t| t.contains("LB-FT")));
        assert!(imp_texts.iter().any(|t| t.contains("HP")));
        assert!(imp_texts.iter().any(|t| t.contains("INHG")));
        assert!(imp_texts.iter().any(|t| t.contains("PSI")));
        assert!(imp_texts.iter().any(|t| t.contains("GAL")));
        assert!(imp_texts.iter().any(|t| t.contains("BRAKES ENGAGED")));

        // Hover + Scroll on Vol. (with and without Space fine control) and GEAR cell
        let left_w = (1440.0_f32 * 0.3333).round();
        let row4_top = 900.0_f32 * (0.125 + 0.048 + 0.048);
        let row4_h = 900.0_f32 * 0.122;
        let vol_center = Pos2::new((left_w / 6.0) * 0.5, row4_top + row4_h * 0.5);
        let scroll_ev = |dy: f32| egui::Event::MouseWheel {
            unit: egui::MouseWheelUnit::Line,
            delta: Vec2::new(0.0, dy),
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            modifiers: Modifiers::NONE,
        };
        let mut raw_scroll_vol = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
            events: vec![egui::Event::PointerMoved(vol_center), scroll_ev(1.0)],
            ..Default::default()
        };
        let mut out_vol = SimulatorScreenOutput::default();
        let full1 = ctx.run_ui(raw_scroll_vol.clone(), |ui| {
            out_vol = draw_classic_simulator_screen(
                ui, &mut state, &snap, None, &imperial_theme, &presets, &theme_names, (0, -18.0, true), |_, _, _| {},
            );
        });
        full1.drop_without_applying_deltas();
        assert!((state.master_volume - 0.90).abs() < 1e-4);
        assert!((out_vol.master_volume_changed.unwrap_or(0.0) - 0.90).abs() < 1e-4);

        // With Space held: 0.1x fine scroll (+0.5% = 0.005)
        raw_scroll_vol.events = vec![
            egui::Event::Key {
                key: Key::Space,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: Modifiers::NONE,
            },
            egui::Event::PointerMoved(vol_center),
            scroll_ev(1.0),
        ];
        let full2 = ctx.run_ui(raw_scroll_vol, |ui| {
            let _ = draw_classic_simulator_screen(
                ui, &mut state, &snap, None, &imperial_theme, &presets, &theme_names, (0, -18.0, true), |_, _, _| {},
            );
        });
        full2.drop_without_applying_deltas();
        assert!((state.master_volume - 0.905).abs() < 1e-4);

        // Release Space key before subsequent normal-step scroll assertions
        let full_rel_space = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
                events: vec![egui::Event::Key {
                    key: Key::Space,
                    physical_key: None,
                    pressed: false,
                    repeat: false,
                    modifiers: Modifiers::NONE,
                }],
                ..Default::default()
            },
            |ui| {
                let _ = draw_classic_simulator_screen(
                    ui, &mut state, &snap, None, &imperial_theme, &presets, &theme_names, (0, -18.0, true), |_, _, _| {},
                );
            },
        );
        full_rel_space.drop_without_applying_deltas();

        // Hover + Scroll on GEAR cell shifts up/down
        let row7_top = 900.0_f32 * (0.125 + 0.048 + 0.048 + 0.122 + 0.160 + 0.160);
        let row7_h = 900.0_f32 * 0.162;
        let gear_center = Pos2::new((left_w / 3.0) * 2.5, row7_top + row7_h * 0.5);
        let raw_gear = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
            events: vec![egui::Event::PointerMoved(gear_center), scroll_ev(1.0)],
            ..Default::default()
        };
        let mut out_gear = SimulatorScreenOutput::default();
        let full3 = ctx.run_ui(raw_gear, |ui| {
            out_gear = draw_classic_simulator_screen(
                ui, &mut state, &snap, None, &imperial_theme, &presets, &theme_names, (0, -18.0, true), |_, _, _| {},
            );
        });
        full3.drop_without_applying_deltas();
        assert!(out_gear.commands.iter().any(|c| matches!(c, ControlCommand::ShiftUp)));

        // Oscilloscope header click cycles focus channel ALL -> MAIN -> EXHAUST -> INTAKE -> PRESS -> ALL
        let scope_hdr = Pos2::new(left_w + 100.0, 900.0_f32 * 0.50 + 12.0);
        let click_ev = |pressed: bool| egui::Event::PointerButton {
            pos: scope_hdr,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        assert_eq!(state.scope_channel, ScopeFocusChannel::All);
        for expected in [
            ScopeFocusChannel::Main,
            ScopeFocusChannel::Exhaust,
            ScopeFocusChannel::Intake,
            ScopeFocusChannel::Press,
            ScopeFocusChannel::All,
        ] {
            let raw_click = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
                events: vec![egui::Event::PointerMoved(scope_hdr), click_ev(true), click_ev(false)],
                ..Default::default()
            };
            let full_c = ctx.run_ui(raw_click, |ui| {
                let _ = draw_classic_simulator_screen(
                    ui, &mut state, &snap, None, &imperial_theme, &presets, &theme_names, (0, -18.0, true), |_, _, _| {},
                );
            });
            full_c.drop_without_applying_deltas();
            assert_eq!(state.scope_channel, expected);
        }

        // SIM FREQ scroll ±1,000 Hz and fine ±100 Hz with Space
        let row6_top = 900.0_f32 * (0.125 + 0.048 + 0.048 + 0.122 + 0.160);
        let row6_h = 900.0_f32 * 0.160;
        let sim_freq_center = Pos2::new((left_w / 3.0) * 1.5, row6_top + row6_h * 0.5);
        let mut out_freq = SimulatorScreenOutput::default();
        let full_f1 = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
                events: vec![egui::Event::PointerMoved(sim_freq_center), scroll_ev(1.0)],
                ..Default::default()
            },
            |ui| {
                out_freq = draw_classic_simulator_screen(
                    ui, &mut state, &snap, None, &imperial_theme, &presets, &theme_names, (0, -18.0, true), |_, _, _| {},
                );
            },
        );
        full_f1.drop_without_applying_deltas();
        assert!(out_freq.commands.iter().any(|c| matches!(c, ControlCommand::SetSimFrequency(f) if (*f - 25_000.0).abs() < 1.0)));

        let mut out_freq_fine = SimulatorScreenOutput::default();
        let full_f2 = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
                events: vec![
                    egui::Event::Key {
                        key: Key::Space,
                        physical_key: None,
                        pressed: true,
                        repeat: false,
                        modifiers: Modifiers::NONE,
                    },
                    egui::Event::PointerMoved(sim_freq_center),
                    scroll_ev(1.0),
                ],
                ..Default::default()
            },
            |ui| {
                out_freq_fine = draw_classic_simulator_screen(
                    ui, &mut state, &snap, None, &imperial_theme, &presets, &theme_names, (0, -18.0, true), |_, _, _| {},
                );
            },
        );
        full_f2.drop_without_applying_deltas();
        assert!(out_freq_fine.commands.iter().any(|c| matches!(c, ControlCommand::SetSimFrequency(f) if (*f - 24_100.0).abs() < 1.0)));

        // Conv. click cycles environment IR & LVL. click toggles leveler
        let conv_center = Pos2::new((left_w / 6.0) * 1.5, row4_top + row4_h * 0.5);
        let conv_click = |pressed: bool| egui::Event::PointerButton {
            pos: conv_center,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let mut out_conv = SimulatorScreenOutput::default();
        let full_cv = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
                events: vec![egui::Event::PointerMoved(conv_center), conv_click(true), conv_click(false)],
                ..Default::default()
            },
            |ui| {
                out_conv = draw_classic_simulator_screen(
                    ui, &mut state, &snap, None, &imperial_theme, &presets, &theme_names, (0, -18.0, true), |_, _, _| {},
                );
            },
        );
        full_cv.drop_without_applying_deltas();
        assert_eq!(out_conv.env_ir_changed, Some(1));
        assert_eq!(state.env_ir_idx, 1);

        let lvl_center = Pos2::new((left_w / 6.0) * 5.5, row4_top + row4_h * 0.5);
        let lvl_click = |pressed: bool| egui::Event::PointerButton {
            pos: lvl_center,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let mut out_lvl = SimulatorScreenOutput::default();
        let full_lv = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
                events: vec![egui::Event::PointerMoved(lvl_center), lvl_click(true), lvl_click(false)],
                ..Default::default()
            },
            |ui| {
                out_lvl = draw_classic_simulator_screen(
                    ui, &mut state, &snap, None, &imperial_theme, &presets, &theme_names, (0, -18.0, true), |_, _, _| {},
                );
            },
        );
        full_lv.drop_without_applying_deltas();
        assert_eq!(out_lvl.leveler_changed, Some(false));
        assert!(!state.leveler_enabled);

        // Oscilloscope draws razor-flat 0.0 center line when samples are <= 1e-6
        let flat_samples = [-1e-8_f32; sim_core::WAVEFORM_LEN];
        let scope_rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(400.0, 140.0));
        let full_scope = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(scope_rect),
                ..Default::default()
            },
            |ui| {
                oscilloscope::draw_main_oscilloscope(ui, scope_rect, &flat_samples, &imperial_theme);
            },
        );
        let has_flat_accent_line = full_scope.shapes.iter().any(|c| match &c.shape {
            egui::epaint::Shape::LineSegment { points, stroke } => {
                (points[0].y - points[1].y).abs() < 1e-4
                    && (points[1].x - points[0].x - 400.0).abs() < 1.0
                    && stroke.color == imperial_theme.accent_color()
            }
            _ => false,
        });
        full_scope.drop_without_applying_deltas();
        assert!(has_flat_accent_line, "0 RPM oscilloscope must emit flat center line");
    }

    #[test]
    fn dyno_off_isolates_torque_and_power_dials_from_stale_or_negative_zero_values() {
        let ctx = egui::Context::default();
        let metric_theme = UiTheme::default_classic_metric();
        let imperial_theme = UiTheme::default_classic_black();
        let mut state = Screen1UiState::default();
        let presets = vec!["V8".to_owned()];
        let theme_names = vec!["CLASSIC BLACK".to_owned(), "CLASSIC METRIC".to_owned()];

        let mut snap = TelemetrySnapshot {
            dyno_on: false,
            rpm: 4200.0,
            redline_rpm: 7200.0,
            max_gauge_rpm: 9000.0,
            disp_cc: 4000.0,
            torque_nm: 345.0,
            torque_lbft: -0.3,
            power_hp: 268.0,
            power_kw: -0.04,
            ..Default::default()
        };

        let render_texts = |theme: &UiTheme, s: &TelemetrySnapshot, st: &mut Screen1UiState| -> Vec<String> {
            theme.apply_to_egui(&ctx);
            let raw = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1440.0, 900.0))),
                ..Default::default()
            };
            let mut texts = Vec::new();
            let full = ctx.run_ui(raw, |ui| {
                let _ = draw_classic_simulator_screen(
                    ui, st, s, None, theme, &presets, &theme_names, (0, -24.0, true), |_, _, _| {},
                );
            });
            for clipped in &full.shapes {
                if let egui::epaint::Shape::Text(t) = &clipped.shape {
                    texts.push(t.galley.text().to_owned());
                }
            }
            full.drop_without_applying_deltas();
            texts
        };

        for mode in [Screen1ViewMode::ThreeView, Screen1ViewMode::SplitEngineGauge] {
            state.view_mode = mode;

            let metric_texts = render_texts(&metric_theme, &snap, &mut state);
            assert!(metric_texts.iter().any(|t| t == "0 Nm"), "{mode:?}: expected 0 Nm");
            assert!(metric_texts.iter().any(|t| t == "0 kW"), "{mode:?}: expected 0 kW");
            assert!(metric_texts.iter().any(|t| t == "DYNO OFF"), "{mode:?}: expected DYNO OFF");
            assert!(!metric_texts.iter().any(|t| t.contains("345") || t.contains("268") || t.contains("-0")));

            let imp_texts = render_texts(&imperial_theme, &snap, &mut state);
            assert!(imp_texts.iter().any(|t| t == "0 LB-FT"), "{mode:?}: expected 0 LB-FT");
            assert!(imp_texts.iter().any(|t| t == "0 HP"), "{mode:?}: expected 0 HP");
            assert!(imp_texts.iter().any(|t| t == "DYNO OFF"), "{mode:?}: expected DYNO OFF");
            assert!(!imp_texts.iter().any(|t| t.contains("345") || t.contains("268") || t.contains("-0")));
        }

        // Turning dyno_on = true shows live values cleanly
        snap.dyno_on = true;
        snap.torque_nm = 345.0;
        snap.torque_lbft = 254.0;
        snap.power_hp = 268.0;
        snap.power_kw = 199.8;
        state.view_mode = Screen1ViewMode::ThreeView;
        let on_texts = render_texts(&imperial_theme, &snap, &mut state);
        assert!(on_texts.iter().any(|t| t == "254 LB-FT"));
        assert!(on_texts.iter().any(|t| t == "268 HP"));
        assert!(!on_texts.iter().any(|t| t == "DYNO OFF"));
    }
}
