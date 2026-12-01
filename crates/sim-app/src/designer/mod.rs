pub mod json_modal;
pub mod tab_fuel_api;
pub mod tabs_engine;
pub mod tabs_fluid_vehicle;

#[cfg(test)]
mod tests;

use std::ops::RangeInclusive;

use egui::{
    Align, Align2, Color32, CornerRadius, CursorIcon, Id, Layout, Pos2, Rect, Response, RichText,
    ScrollArea, Sense, Shadow, Slider, SliderClamping, Stroke, StrokeKind, Ui, UiBuilder, Vec2,
};
use sim_core::schema::{
    EngineConfig, EngineLayout, ExhaustTopology, HeaderStyle, InductionType, MufflerStyle,
    PipeNode3D, PipeNodeType, ValvetrainType, VehicleType,
};
use sim_core::TelemetrySnapshot;

use crate::theme::{UiTheme, lerp_color, wcag_contrast_ratio};
use json_modal::{draw_live_json_modal, refresh_json_buffer_from_draft};
use tab_fuel_api::draw_tab_bensin_api;
use tabs_engine::{draw_tab_induksi_turbo, draw_tab_kepala_valve, draw_tab_mesin_silinder};
use tabs_fluid_vehicle::{draw_tab_intake_knalpot_3d, draw_tab_kendaraan_transmisi};

pub(crate) const STUDIO_SKY_BG_RGB: Color32 = Color32::from_rgb(0x1F, 0x31, 0x40);
pub(crate) const STUDIO_AMBER_BG_RGB: Color32 = Color32::from_rgb(0x36, 0x2A, 0x1D);
pub(crate) const STUDIO_MINT_BG: Color32 = Color32::from_rgb(0x1D, 0x34, 0x2A);
pub(crate) const STUDIO_CORAL_BG: Color32 = Color32::from_rgb(0x38, 0x22, 0x24);
pub(crate) const STUDIO_INPUT_BG: Color32 = Color32::from_rgb(0x17, 0x1B, 0x22);
pub(crate) const STUDIO_SUB_TEXT: Color32 = Color32::from_rgb(0x9A, 0xA3, 0xB4);

#[inline]
pub(crate) fn studio_sky_bg() -> Color32 {
    STUDIO_SKY_BG_RGB
}

#[inline]
pub(crate) fn studio_amber_bg() -> Color32 {
    STUDIO_AMBER_BG_RGB
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DesignerTab {
    MesinSilinder,
    KepalaValve,
    InduksiTurbo,
    IntakeKnalpot3D,
    BensinApi,
    KendaraanTransmisi,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DesignerViewportTab {
    PipeStudio3D,
    PistonCutaway2D,
}

#[derive(Debug, Clone)]
pub struct EngineDesignerState {
    pub active_tab: DesignerTab,
    pub viewport_tab: DesignerViewportTab,
    pub draft_config: sim_core::EngineConfig,
    pub editing_exhaust_target: bool,
    pub selected_node_idx: usize,
    pub json_modal_open: bool,
    pub json_buffer: String,
    pub json_error: Option<String>,
    pub validation_error: Option<String>,
    pub save_filename: String,
    pub status_banner: Option<String>,
    pub dirty: bool,
    pub beginner_mode: bool,
    pub selected_bundle_file_idx: usize,
    pub studio_anim_paused: bool,
    pub studio_show_labels: bool,
    pub studio_anim_speed: f32,
    pub(crate) baseline_config: sim_core::EngineConfig,
}

#[derive(Debug, Default)]
pub struct DesignerScreenOutput {
    pub switch_to_simulator: bool,
    pub apply_live_config: Option<sim_core::EngineConfig>,
    pub save_preset_to: Option<(String, sim_core::EngineConfig)>, // file stem/name e.g. "custom_v8.json"
    pub save_bundle_to: Option<(String, sim_core::EngineConfig)>, // folder slug e.g. "custom-v8"
    pub select_preset_idx: Option<usize>,
    pub select_theme_idx: Option<usize>,
    pub camera_preset: Option<u8>, // 0=Iso, 1=Front, 2=Side, 3=Top
    pub camera_reset: bool,
    pub pipe_target_changed: Option<bool>, // false=Intake, true=Exhaust
    pub selected_node_changed: Option<(bool, usize)>,
}

#[derive(Debug, Clone, Default)]
struct DesignerTransientUi {
    last_live_applied_json: Option<String>,
    active_camera_preset: u8,
}

impl EngineDesignerState {
    /// Builds a new designer state from the given `EngineConfig` and optional filename hint.
    pub fn from_config(cfg: sim_core::EngineConfig, filename_hint: Option<&str>) -> Self {
        let json_buffer = cfg.to_json_pretty().unwrap_or_default();
        let validation_error = cfg.validate().err();
        let save_filename = derive_save_filename(&cfg, filename_hint);
        let mut state = Self {
            active_tab: DesignerTab::MesinSilinder,
            viewport_tab: DesignerViewportTab::PipeStudio3D,
            baseline_config: cfg.clone(),
            draft_config: cfg,
            editing_exhaust_target: true,
            selected_node_idx: 0,
            json_modal_open: false,
            json_buffer,
            json_error: None,
            validation_error,
            save_filename,
            status_banner: None,
            dirty: false,
            beginner_mode: true,
            selected_bundle_file_idx: 0,
            studio_anim_paused: false,
            studio_show_labels: true,
            studio_anim_speed: 1.0,
        };
        clamp_selected_node_idx(&mut state);
        state
    }

    /// Synchronizes the designer draft from an externally loaded/activated `EngineConfig`.
    pub fn sync_from_active(&mut self, cfg: &sim_core::EngineConfig, filename_hint: Option<&str>) {
        self.draft_config = cfg.clone();
        self.baseline_config = cfg.clone();
        self.json_buffer = cfg.to_json_pretty().unwrap_or_default();
        self.json_error = None;
        self.validation_error = cfg.validate().err();
        if filename_hint.is_some() {
            self.save_filename = derive_save_filename(cfg, filename_hint);
        }
        self.dirty = false;
        self.selected_bundle_file_idx = 0;
        if !self.studio_anim_speed.is_finite() || self.studio_anim_speed <= 0.0 {
            self.studio_anim_speed = 1.0;
        }
        self.status_banner = Some(format!("Preset '{}' dimuat ke editor.", cfg.name));
        clamp_selected_node_idx(self);
    }
}

/// Renders Screen 2 (`Engine Designer 3D Studio`) matching `docs/ui_references/engine_designer_3d_studio.html`.
#[allow(clippy::too_many_arguments)]
pub fn draw_engine_designer_screen(
    ui: &mut egui::Ui,
    state: &mut EngineDesignerState,
    snap: &sim_core::TelemetrySnapshot,
    theme: &crate::theme::UiTheme,
    cam_profiles: &[sim_core::CamProfileEntry],
    head_flows: &[sim_core::HeadFlowCurve],
    preset_names: &[String],
    _theme_names: &[String],
    selected_preset_idx: usize,
    _selected_theme_idx: usize,
    pipe_metrics_bar: (f64, f64, usize, f64, f64, f64), // (len_mm, vol_l, cells, max_bend_deg, k_bend, ram_rpm)
    draw_center_viewport: impl FnOnce(&mut egui::Ui, egui::Rect, DesignerViewportTab, &mut sim_core::EngineConfig),
) -> DesignerScreenOutput {
    let mut out = DesignerScreenOutput::default();
    let total_rect = ui.available_rect_before_wrap();
    ui.allocate_rect(total_rect, Sense::hover());

    if total_rect.width() < 64.0 || total_rect.height() < 64.0 {
        draw_center_viewport(
            ui,
            Rect::from_min_size(total_rect.min, Vec2::splat(64.0)),
            state.viewport_tab,
            &mut state.draft_config,
        );
        return out;
    }

    let mut studio_theme = UiTheme::default_flat_dark();
    studio_theme.use_metric = theme.use_metric;

    let before_json = canonical_config_json(&state.draft_config);
    let transient_id = Id::unique("engine_designer_transient_ui_v1");
    let mut transient = ui
        .ctx()
        .data(|d| d.get_temp::<DesignerTransientUi>(transient_id).unwrap_or_default());

    if transient.last_live_applied_json.is_none() && !state.dirty {
        transient.last_live_applied_json = Some(before_json.clone());
    }

    let mut mutated_in_tabs = false;
    let mut draw_vp_opt = Some(draw_center_viewport);

    ui.scope(|studio_ui| {
        apply_studio_widget_style(studio_ui, &studio_theme);

        // Flat dark slate studio root background (#161920)
        let painter = studio_ui.painter_at(total_rect);
        painter.rect_filled(total_rect, CornerRadius::ZERO, studio_theme.bg_color());

        let top_h = 48.0;
        let top_rect = Rect::from_min_size(total_rect.min, Vec2::new(total_rect.width(), top_h));
        draw_top_bar(
            studio_ui,
            top_rect,
            state,
            snap,
            &studio_theme,
            preset_names,
            selected_preset_idx,
            &mut out,
        );

        let work_rect = Rect::from_min_max(
            Pos2::new(total_rect.left(), top_rect.bottom()),
            total_rect.max,
        );

        // 3-column Studio CAD proportions: Left Sidebar (214px), Center Viewport (1fr), Right Inspector (~336px)
        let w = work_rect.width().max(320.0);
        let left_w = (if w < 1040.0 { 192.0_f32 } else { 214.0_f32 }).min(w * 0.28);
        let right_w = if w < 1040.0 {
            (w * 0.34).clamp(270.0, 324.0)
        } else {
            (w * 0.25).clamp(320.0, 344.0)
        }
        .min((w - left_w) * 0.52);
        let center_w = (w - left_w - right_w).max(120.0);

        let left_rect = Rect::from_min_size(work_rect.min, Vec2::new(left_w, work_rect.height()));
        let center_rect = Rect::from_min_size(
            Pos2::new(left_rect.right(), work_rect.top()),
            Vec2::new(center_w, work_rect.height()),
        );
        let right_rect = Rect::from_min_max(
            Pos2::new(center_rect.right(), work_rect.top()),
            work_rect.max,
        );

        draw_left_sidebar(studio_ui, left_rect, state, &studio_theme);

        if let Some(cb) = draw_vp_opt.take() {
            draw_center_panel(
                studio_ui,
                center_rect,
                state,
                &mut transient,
                &studio_theme,
                pipe_metrics_bar,
                &mut out,
                cb,
            );
        }

        mutated_in_tabs = draw_right_inspector(
            studio_ui,
            right_rect,
            state,
            &studio_theme,
            cam_profiles,
            head_flows,
            &mut out,
        );

        // Crisp 1px column dividers and outer frame
        let div_painter = studio_ui.painter_at(total_rect);
        let border = Stroke::new(1.0, studio_theme.border_soft_color());
        div_painter.line_segment(
            [
                Pos2::new(left_rect.right(), work_rect.top()),
                Pos2::new(left_rect.right(), work_rect.bottom()),
            ],
            border,
        );
        div_painter.line_segment(
            [
                Pos2::new(center_rect.right(), work_rect.top()),
                Pos2::new(center_rect.right(), work_rect.bottom()),
            ],
            border,
        );
        div_painter.rect_stroke(
            total_rect,
            CornerRadius::ZERO,
            Stroke::new(1.0, studio_theme.border_color()),
            StrokeKind::Inside,
        );

        // Save Bundle (8-file) + Raw Single JSON Modal
        draw_live_json_modal(studio_ui, total_rect, state, &studio_theme, &mut out);
    });

    if out.apply_live_config.is_some() {
        mutated_in_tabs = true;
    }

    // Validate & emit live config cleanly on any valid parameter change (deduplicated)
    let after_json = canonical_config_json(&state.draft_config);
    let changed_this_frame = mutated_in_tabs || (after_json != before_json);
    if changed_this_frame {
        state.dirty = true;
    }

    match state.draft_config.validate() {
        Ok(()) => {
            state.validation_error = None;
            let already_synced =
                transient.last_live_applied_json.as_deref() == Some(after_json.as_str());
            if !already_synced && (changed_this_frame || state.dirty) {
                if out.apply_live_config.is_none() {
                    out.apply_live_config = Some(state.draft_config.clone());
                }
                transient.last_live_applied_json = Some(after_json);
            } else if !state.dirty {
                transient.last_live_applied_json = Some(after_json);
            }
        }
        Err(err) => {
            state.validation_error = Some(err);
        }
    }

    ui.ctx().data_mut(|d| d.insert_temp(transient_id, transient));
    out
}

pub(crate) fn apply_studio_widget_style(ui: &mut Ui, theme: &UiTheme) {
    let r = CornerRadius::same(4);
    let bg = theme.bg_color();
    let surface = theme.surface_color();
    let surface_2 = theme.surface2_color();
    let surface_hover = theme.surface_hover_color();
    let border = theme.border_color();
    let border_soft = theme.border_soft_color();
    let fg = theme.fg_color();
    let fg_dim = theme.fg_dim_color();
    let accent = theme.accent_color();
    let orange = theme.orange_color();
    let red = theme.red_color();

    let style = ui.style_mut();
    style.spacing.item_spacing = Vec2::new(6.0, 5.0);
    style.spacing.button_padding = Vec2::new(8.0, 4.0);
    style.spacing.slider_rail_height = 5.0;

    let v = &mut style.visuals;
    v.dark_mode = true;
    v.override_text_color = Some(fg);
    v.weak_text_color = Some(fg_dim);
    v.panel_fill = bg;
    v.window_fill = surface;
    v.extreme_bg_color = STUDIO_INPUT_BG;
    v.faint_bg_color = surface_2;
    v.code_bg_color = Color32::from_rgb(0x12, 0x15, 0x1C);
    v.warn_fg_color = orange;
    v.error_fg_color = red;
    v.hyperlink_color = accent;
    v.window_corner_radius = r;
    v.menu_corner_radius = r;
    v.window_stroke = Stroke::new(1.0, border);
    v.window_shadow = Shadow::NONE;
    v.popup_shadow = Shadow::NONE;
    v.slider_trailing_fill = true;
    v.selection.bg_fill = studio_sky_bg();
    v.selection.stroke = Stroke::new(1.0, accent);

    let w = &mut v.widgets;
    w.noninteractive.bg_fill = surface;
    w.noninteractive.weak_bg_fill = surface;
    w.noninteractive.bg_stroke = Stroke::new(1.0, border_soft);
    w.noninteractive.fg_stroke = Stroke::new(1.0, fg);
    w.noninteractive.corner_radius = r;

    w.inactive.bg_fill = STUDIO_INPUT_BG;
    w.inactive.weak_bg_fill = surface_2;
    w.inactive.bg_stroke = Stroke::new(1.0, border);
    w.inactive.fg_stroke = Stroke::new(1.0, fg);
    w.inactive.corner_radius = r;

    w.hovered.bg_fill = surface_hover;
    w.hovered.weak_bg_fill = surface_hover;
    w.hovered.bg_stroke = Stroke::new(1.0, accent);
    w.hovered.fg_stroke = Stroke::new(1.0, fg);
    w.hovered.corner_radius = r;

    w.active.bg_fill = surface_hover;
    w.active.weak_bg_fill = surface_hover;
    w.active.bg_stroke = Stroke::new(1.0, accent);
    w.active.fg_stroke = Stroke::new(1.5, fg);
    w.active.corner_radius = r;

    w.open.bg_fill = surface_2;
    w.open.weak_bg_fill = surface_2;
    w.open.bg_stroke = Stroke::new(1.0, accent);
    w.open.fg_stroke = Stroke::new(1.0, fg);
    w.open.corner_radius = r;
}

#[allow(clippy::too_many_arguments)]
fn draw_top_bar(
    ui: &mut Ui,
    rect: Rect,
    state: &mut EngineDesignerState,
    snap: &TelemetrySnapshot,
    theme: &UiTheme,
    preset_names: &[String],
    selected_preset_idx: usize,
    out: &mut DesignerScreenOutput,
) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.surface_color());
    painter.line_segment(
        [
            Pos2::new(rect.left(), rect.bottom()),
            Pos2::new(rect.right(), rect.bottom()),
        ],
        Stroke::new(1.0, theme.border_soft_color()),
    );

    let derived = state.draft_config.auto_physics();

    ui.scope_builder(
        UiBuilder::new()
            .max_rect(rect.shrink2(Vec2::new(12.0, 5.0)))
            .id_salt("designer_top_bar"),
        |sub_ui| {
            sub_ui.set_clip_rect(rect);
            let avail = sub_ui.available_rect_before_wrap();
            let show_stats = avail.width() >= 1110.0;
            let compact = avail.width() < 1020.0;
            let right_w = (if compact { 338.0_f32 } else { 378.0_f32 }).min(avail.width() * 0.56);

            let left_rect = Rect::from_min_size(
                avail.min,
                Vec2::new((avail.width() - right_w - 8.0).max(120.0), avail.height()),
            );
            let right_rect = Rect::from_min_max(
                Pos2::new((avail.right() - right_w).max(left_rect.right() + 6.0), avail.top()),
                avail.max,
            );

            sub_ui.scope_builder(
                UiBuilder::new().max_rect(left_rect).id_salt("designer_top_left"),
                |left_ui| {
                    left_ui.set_clip_rect(left_rect);
                    left_ui.horizontal_centered(|ui| {
                        ui.spacing_mut().item_spacing.x = 8.0;

                        // Studio logo square "E"
                        let (logo_rect, _) = ui.allocate_exact_size(Vec2::splat(26.0), Sense::hover());
                        ui.painter().rect(
                            logo_rect,
                            CornerRadius::same(4),
                            studio_sky_bg(),
                            Stroke::new(1.0, theme.accent_color()),
                            StrokeKind::Inside,
                        );
                        ui.painter().text(
                            logo_rect.center(),
                            Align2::CENTER_CENTER,
                            "E",
                            UiTheme::font_display(13.0),
                            theme.accent_color(),
                        );

                        ui.label(
                            RichText::new("Engine Designer")
                                .font(UiTheme::font_display(13.5))
                                .color(theme.fg_color()),
                        );

                        // 3D STUDIO badge
                        egui::Frame::NONE
                            .fill(studio_sky_bg())
                            .stroke(Stroke::new(1.0, theme.accent_color()))
                            .corner_radius(theme.rounding())
                            .inner_margin(egui::Margin::symmetric(6, 2))
                            .show(ui, |ui| {
                                ui.label(
                                    RichText::new("3D STUDIO")
                                        .font(UiTheme::font_mono_bold(9.5))
                                        .color(theme.accent_color()),
                                );
                            });

                        // Preset selector ComboBox
                        if !preset_names.is_empty() {
                            let cur_preset = preset_names
                                .get(selected_preset_idx)
                                .map(|s| truncate_str(s, if compact { 14 } else { 22 }))
                                .unwrap_or_else(|| "Pilih Preset".to_owned());
                            egui::ComboBox::from_id_salt("designer_preset_combo")
                                .width(if compact { 120.0 } else { 185.0 })
                                .selected_text(
                                    RichText::new(cur_preset).font(UiTheme::font_body(11.5)),
                                )
                                .show_ui(ui, |ui| {
                                    for (idx, name) in preset_names.iter().enumerate() {
                                        if ui.selectable_label(idx == selected_preset_idx, name).clicked()
                                        {
                                            out.select_preset_idx = Some(idx);
                                        }
                                    }
                                });
                        }

                        // 3 live stat pills from auto_physics()
                        if show_stats {
                            top_stat_pill(
                                ui,
                                "Kapasitas",
                                &format!("{:.0} cc", derived.disp_cc),
                                theme.accent_color(),
                                theme,
                            );
                            top_stat_pill(
                                ui,
                                "Estimasi HP",
                                &format!("{:.0} HP", derived.estimated_hp),
                                theme.green_color(),
                                theme,
                            );
                            top_stat_pill(
                                ui,
                                "HP/Ton",
                                &format!("{:.0} HP/t", derived.power_to_weight_hp_per_ton),
                                theme.orange_color(),
                                theme,
                            );
                        }
                    });
                },
            );

            sub_ui.scope_builder(
                UiBuilder::new().max_rect(right_rect).id_salt("designer_top_right"),
                |right_ui| {
                    right_ui.set_clip_rect(right_rect);
                    right_ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;

                        // Primary CTA: Simpan & Tes
                        let cta_btn = egui::Button::new(
                            RichText::new("Simpan & Tes")
                                .font(UiTheme::font_display(11.0))
                                .color(Color32::from_rgb(0x0F, 0x1C, 0x16)),
                        )
                        .fill(theme.green_color())
                        .stroke(Stroke::new(1.0, theme.green_color()))
                        .corner_radius(theme.rounding())
                        .min_size(Vec2::new(if compact { 92.0 } else { 104.0 }, 28.0));

                        if ui
                            .add(cta_btn)
                            .on_hover_text("Simpan bundle 8 file, terapkan ke mesin aktif, dan buka Simulator")
                            .clicked()
                        {
                            match state.draft_config.validate() {
                                Ok(()) => {
                                    let slug = derive_bundle_slug(
                                        &state.save_filename,
                                        &state.draft_config.name,
                                    );
                                    let cfg = state.draft_config.clone();
                                    state.dirty = false;
                                    state.validation_error = None;
                                    state.status_banner = Some(format!(
                                        "Bundle '{slug}' disimpan & dijalankan di Simulator."
                                    ));
                                    out.save_bundle_to = Some((slug, cfg.clone()));
                                    out.apply_live_config = Some(cfg);
                                    out.switch_to_simulator = true;
                                }
                                Err(err) => {
                                    state.validation_error = Some(err);
                                }
                            }
                        }

                        // Reset button
                        if top_action_btn(ui, "Reset", false, theme.fg_color(), theme)
                            .on_hover_text("Kembalikan parameter ke kondisi awal preset")
                            .clicked()
                        {
                            if !preset_names.is_empty() {
                                out.select_preset_idx = Some(selected_preset_idx);
                            }
                            state.draft_config = state.baseline_config.clone();
                            state.json_buffer =
                                state.draft_config.to_json_pretty().unwrap_or_default();
                            state.json_error = None;
                            state.validation_error = state.draft_config.validate().err();
                            state.dirty = false;
                            clamp_selected_node_idx(state);
                            state.status_banner = Some("Draft direset ke konfigurasi awal.".to_owned());
                            if state.validation_error.is_none() {
                                out.apply_live_config = Some(state.draft_config.clone());
                            }
                        }

                        // Save Bundle button (opens 8-file bundle + raw JSON modal)
                        if top_action_btn(
                            ui,
                            if compact { "Bundle" } else { "Save Bundle" },
                            true,
                            theme.accent_color(),
                            theme,
                        )
                        .on_hover_text("Lihat & simpan struktur bundle modular 8 file JSON")
                        .clicked()
                        {
                            state.json_modal_open = !state.json_modal_open;
                            if state.json_modal_open {
                                refresh_json_buffer_from_draft(state);
                            }
                        }

                        // ← Simulator button
                        let sim_tip = if snap.ignition_on && snap.rpm > 100.0 {
                            format!("Kembali ke Simulator (mesin aktif {:.0} RPM)", snap.rpm)
                        } else {
                            "Kembali ke layar Simulator".to_owned()
                        };
                        if top_action_btn(
                            ui,
                            if compact { "← Sim" } else { "← Simulator" },
                            false,
                            theme.fg_color(),
                            theme,
                        )
                        .on_hover_text(sim_tip)
                        .clicked()
                        {
                            out.switch_to_simulator = true;
                        }
                    });
                },
            );
        },
    );
}

fn top_stat_pill(ui: &mut Ui, label: &str, value: &str, val_col: Color32, theme: &UiTheme) {
    egui::Frame::NONE
        .fill(STUDIO_INPUT_BG)
        .stroke(Stroke::new(1.0, theme.border_soft_color()))
        .corner_radius(theme.rounding())
        .inner_margin(egui::Margin::symmetric(8, 4))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 5.0;
                ui.label(
                    RichText::new(label)
                        .font(UiTheme::font_body(10.5))
                        .color(theme.fg_dim_color()),
                );
                ui.label(
                    RichText::new(value)
                        .font(UiTheme::font_mono_bold(11.0))
                        .color(val_col),
                );
            });
        });
}

fn top_action_btn(
    ui: &mut Ui,
    label: &str,
    sky_tint: bool,
    accent: Color32,
    theme: &UiTheme,
) -> Response {
    let fill = if sky_tint {
        studio_sky_bg()
    } else {
        theme.surface2_color()
    };
    let stroke_col = if sky_tint {
        accent
    } else {
        theme.border_color()
    };
    let text_col = if sky_tint {
        contrast_text_on(fill, accent, theme)
    } else {
        theme.fg_color()
    };
    ui.add(
        egui::Button::new(
            RichText::new(label)
                .font(UiTheme::font_body(11.5))
                .color(text_col),
        )
        .fill(fill)
        .stroke(Stroke::new(1.0, stroke_col))
        .corner_radius(theme.rounding())
        .min_size(Vec2::new(48.0, 28.0)),
    )
}

fn draw_left_sidebar(
    ui: &mut Ui,
    rect: Rect,
    state: &mut EngineDesignerState,
    theme: &UiTheme,
) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.surface_color());

    let cfg = &state.draft_config;
    let derived = cfg.auto_physics();

    let cyl_badge = if cfg.layout == EngineLayout::Rotary {
        format!("{} Rot", derived.total_cyls)
    } else {
        format!("{} Cyl", derived.total_cyls)
    };
    let cam_badge = if cfg.layout == EngineLayout::Rotary {
        "Port"
    } else {
        match cfg.effective_valvetrain_type() {
            ValvetrainType::Dohc4V => "DOHC",
            ValvetrainType::Sohc2V | ValvetrainType::Sohc4V => "SOHC",
            ValvetrainType::RotaryPort => "Port",
        }
    };
    let ind_badge = match cfg.induction.induction_type {
        InductionType::Na => "NA",
        InductionType::Turbo => "Turbo",
        InductionType::TwinTurbo => "Bi-T",
        InductionType::Supercharger => "SC",
        InductionType::Twincharged => "Twin",
    };
    let exh_badge = if cfg.exhaust_topology == ExhaustTopology::None {
        "Copot"
    } else if cfg.header_style == HeaderStyle::Uel {
        "UEL"
    } else {
        match cfg.exhaust_topology {
            ExhaustTopology::XPipe => "X-Pipe",
            ExhaustTopology::HPipe => "H-Pipe",
            ExhaustTopology::TrueDual => "Dual",
            ExhaustTopology::Zoomies => "Zoomie",
            ExhaustTopology::OpenDownpipe => "Downp",
            ExhaustTopology::SingleMerge => "1D EL",
            ExhaustTopology::None => "Copot",
        }
    };
    let fuel_badge = match cfg
        .fuel
        .as_ref()
        .map(|f| f.preset_id.to_ascii_lowercase())
        .as_deref()
    {
        Some("ron98") => "RON98",
        Some("e85") => "E85",
        Some("meth") => "Meth",
        Some("nitro") => "Nitro",
        _ => "RON92",
    };
    let veh_badge = if cfg.vehicle.vehicle_type == VehicleType::Motor {
        "Motor"
    } else {
        "Mobil"
    };

    let tabs = [
        (DesignerTab::MesinSilinder, "1. Mesin Dasar", cyl_badge.as_str()),
        (DesignerTab::KepalaValve, "2. Kepala & Klep", cam_badge),
        (DesignerTab::InduksiTurbo, "3. Turbo & Intake", ind_badge),
        (DesignerTab::IntakeKnalpot3D, "4. Knalpot", exh_badge),
        (DesignerTab::BensinApi, "5. Bensin & API", fuel_badge),
        (DesignerTab::KendaraanTransmisi, "6. Kendaraan", veh_badge),
    ];

    ui.scope_builder(
        UiBuilder::new()
            .max_rect(rect.shrink2(Vec2::new(10.0, 10.0)))
            .id_salt("designer_left_sidebar"),
        |sub_ui| {
            sub_ui.set_clip_rect(rect);
            ScrollArea::vertical()
                .id_salt("designer_left_sidebar_scroll")
                .auto_shrink([false, false])
                .show(sub_ui, |ui| {
                    let avail_w = ui.available_width();

                    ui.label(
                        RichText::new("BAGIAN MESIN")
                            .font(UiTheme::font_display(10.0))
                            .color(theme.fg_dim_color()),
                    );
                    ui.add_space(4.0);

                    // 6 single-line sidebar category buttons
                    ui.spacing_mut().item_spacing.y = 4.0;
                    for (tab, label, badge) in tabs {
                        let active = state.active_tab == tab;
                        if sidebar_nav_row(ui, avail_w, label, badge, active, theme).clicked() {
                            state.active_tab = tab;
                            match tab {
                                DesignerTab::MesinSilinder => {
                                    state.viewport_tab = DesignerViewportTab::PistonCutaway2D;
                                }
                                DesignerTab::InduksiTurbo | DesignerTab::IntakeKnalpot3D => {
                                    state.viewport_tab = DesignerViewportTab::PipeStudio3D;
                                }
                                _ => {}
                            }
                        }
                    }

                    ui.add_space(8.0);

                    // Segmented Pemula / Tuner toggle (WCAG >= 4.5:1 on active pill)
                    draw_mode_switch(ui, avail_w, &mut state.beginner_mode, theme);

                    ui.add_space(10.0);

                    // Bottom Auto-Calculated Summary Card
                    let remaining_h = ui.available_height();
                    if remaining_h > 175.0 {
                        ui.add_space((remaining_h - 172.0).max(0.0));
                    }

                    draw_auto_summary_card(ui, avail_w, &derived, theme);
                });
        },
    );
}

fn sidebar_nav_row(
    ui: &mut Ui,
    width: f32,
    label: &str,
    badge: &str,
    active: bool,
    theme: &UiTheme,
) -> Response {
    let (row_rect, resp) = ui.allocate_exact_size(Vec2::new(width, 32.0), Sense::click());
    if resp.hovered() {
        ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
    }

    let hovered = resp.hovered();
    let fill = if active {
        studio_sky_bg()
    } else if hovered {
        theme.surface2_color()
    } else {
        Color32::TRANSPARENT
    };
    let stroke = if active {
        Stroke::new(1.0, theme.accent_color())
    } else if hovered {
        Stroke::new(1.0, theme.border_soft_color())
    } else {
        Stroke::NONE
    };

    let painter = ui.painter_at(row_rect);
    painter.rect(row_rect, theme.rounding(), fill, stroke, StrokeKind::Inside);

    // Measure right badge pill first so label never wraps or overlaps
    let badge_galley = painter.layout_no_wrap(
        badge.to_owned(),
        UiTheme::font_mono(9.5),
        if active {
            theme.accent_color()
        } else {
            STUDIO_SUB_TEXT
        },
    );
    let badge_w = badge_galley.size().x + 10.0;
    let badge_h = 18.0;
    let badge_rect = Rect::from_min_size(
        Pos2::new(row_rect.right() - badge_w - 6.0, row_rect.center().y - badge_h * 0.5),
        Vec2::new(badge_w, badge_h),
    );
    painter.rect(
        badge_rect,
        CornerRadius::same(3),
        STUDIO_INPUT_BG,
        Stroke::new(1.0, theme.border_soft_color()),
        StrokeKind::Inside,
    );
    painter.galley(
        Pos2::new(badge_rect.left() + 5.0, badge_rect.center().y - badge_galley.size().y * 0.5),
        badge_galley,
        Color32::WHITE,
    );

    let text_col = if active || hovered {
        theme.fg_color()
    } else {
        STUDIO_SUB_TEXT
    };
    let max_lbl_w = (badge_rect.left() - row_rect.left() - 12.0).max(20.0);
    let mut lbl_galley = painter.layout_no_wrap(
        label.to_owned(),
        UiTheme::font_body(12.0),
        text_col,
    );
    if lbl_galley.size().x > max_lbl_w {
        let approx_chars = ((max_lbl_w / lbl_galley.size().x) * label.chars().count() as f32)
            .floor()
            .max(4.0) as usize;
        lbl_galley = painter.layout_no_wrap(
            truncate_str(label, approx_chars),
            UiTheme::font_body(12.0),
            text_col,
        );
    }
    painter.galley(
        Pos2::new(row_rect.left() + 8.0, row_rect.center().y - lbl_galley.size().y * 0.5),
        lbl_galley,
        text_col,
    );

    resp
}

fn draw_mode_switch(ui: &mut Ui, width: f32, beginner_mode: &mut bool, theme: &UiTheme) {
    egui::Frame::NONE
        .fill(STUDIO_INPUT_BG)
        .stroke(Stroke::new(1.0, theme.border_soft_color()))
        .corner_radius(theme.rounding())
        .inner_margin(egui::Margin::same(3))
        .show(ui, |ui| {
            let inner_w = (width - 8.0).max(80.0);
            let btn_w = ((inner_w - 4.0) * 0.5).floor().max(36.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                let pemula_active = *beginner_mode;
                let tuner_active = !*beginner_mode;

                let p_fill = if pemula_active {
                    STUDIO_MINT_BG
                } else {
                    Color32::TRANSPARENT
                };
                let p_stroke = if pemula_active {
                    Stroke::new(1.0, theme.green_color())
                } else {
                    Stroke::NONE
                };
                let p_txt = if pemula_active {
                    contrast_text_on(p_fill, theme.green_color(), theme)
                } else {
                    STUDIO_SUB_TEXT
                };
                if ui
                    .add_sized(
                        Vec2::new(btn_w, 26.0),
                        egui::Button::new(
                            RichText::new("Pemula")
                                .font(UiTheme::font_display(10.5))
                                .color(p_txt),
                        )
                        .fill(p_fill)
                        .stroke(p_stroke)
                        .corner_radius(CornerRadius::same(3)),
                    )
                    .on_hover_text("Mode ringkas untuk mengatur konfigurasi utama tanpa kerumitan teknis")
                    .clicked()
                {
                    *beginner_mode = true;
                }

                let t_fill = if tuner_active {
                    studio_amber_bg()
                } else {
                    Color32::TRANSPARENT
                };
                let t_stroke = if tuner_active {
                    Stroke::new(1.0, theme.orange_color())
                } else {
                    Stroke::NONE
                };
                let t_txt = if tuner_active {
                    contrast_text_on(t_fill, theme.orange_color(), theme)
                } else {
                    STUDIO_SUB_TEXT
                };
                if ui
                    .add_sized(
                        Vec2::new(btn_w, 26.0),
                        egui::Button::new(
                            RichText::new("Tuner")
                                .font(UiTheme::font_display(10.5))
                                .color(t_txt),
                        )
                        .fill(t_fill)
                        .stroke(t_stroke)
                        .corner_radius(CornerRadius::same(3)),
                    )
                    .on_hover_text("Buka kontrol fisika lanjutan, multi-bank, VVT, BBM & node pipa 3D")
                    .clicked()
                {
                    *beginner_mode = false;
                }
            });
        });
}

fn draw_auto_summary_card(
    ui: &mut Ui,
    width: f32,
    derived: &sim_core::schema::DerivedPhysics,
    theme: &UiTheme,
) {
    egui::Frame::NONE
        .fill(STUDIO_INPUT_BG)
        .stroke(Stroke::new(1.0, theme.border_soft_color()))
        .corner_radius(theme.rounding())
        .inner_margin(egui::Margin::same(9))
        .show(ui, |ui| {
            ui.set_width((width - 20.0).max(120.0));
            ui.spacing_mut().item_spacing.y = 4.0;

            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Otomatis Terhitung")
                        .font(UiTheme::font_display(10.0))
                        .color(theme.fg_dim_color()),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.label(
                        RichText::new("Auto")
                            .font(UiTheme::font_mono_bold(9.5))
                            .color(theme.accent_color()),
                    );
                });
            });

            auto_kv_row(ui, "Throw", &format!("{:.1} mm", derived.throw_mm), theme);
            auto_kv_row(ui, "Chamber", &format!("{:.1} cc", derived.chamber_cc), theme);
            auto_kv_row(ui, "CR", &format!("{:.2}:1", derived.compression_ratio), theme);
            auto_kv_row(
                ui,
                "Plenum L",
                &format!("{:.1} cm", derived.plenum_length_cm),
                theme,
            );
            auto_kv_row(
                ui,
                "Flywheel I",
                &format!("{:.4} kg·m²", derived.flywheel_inertia_kg_m2),
                theme,
            );

            let journal_txt = format_angles_preview(&derived.rod_journal_angles_deg);
            let wire_txt = format_angles_preview(&derived.ignition_wire_angles_deg);
            auto_kv_row(ui, "Journal", &journal_txt, theme)
                .on_hover_text(format_full_angles("Rod Journal Angles", &derived.rod_journal_angles_deg));
            auto_kv_row(ui, "Wire", &wire_txt, theme)
                .on_hover_text(format_full_angles("Ignition Wire Angles", &derived.ignition_wire_angles_deg));
        });
}

fn auto_kv_row(ui: &mut Ui, k: &str, v: &str, theme: &UiTheme) -> Response {
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(k)
                .font(UiTheme::font_body(10.5))
                .color(STUDIO_SUB_TEXT),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.label(
                RichText::new(v)
                    .font(UiTheme::font_mono_bold(10.0))
                    .color(theme.fg_color()),
            );
        });
    })
    .response
}

fn format_angles_preview(angles: &[f64]) -> String {
    if angles.is_empty() {
        return "—".to_owned();
    }
    let show = angles.len().min(4);
    let joined: Vec<String> = angles[..show].iter().map(|a| format!("{a:.0}")).collect();
    if angles.len() > show {
        format!("{}° +{}", joined.join("/"), angles.len() - show)
    } else {
        format!("{}°", joined.join("/"))
    }
}

fn format_full_angles(title: &str, angles: &[f64]) -> String {
    let items: Vec<String> = angles
        .iter()
        .enumerate()
        .map(|(i, a)| format!("#{}: {:.1}°", i + 1, a))
        .collect();
    format!("{title}: {}", items.join(", "))
}

#[allow(clippy::too_many_arguments)]
fn draw_center_panel(
    ui: &mut Ui,
    rect: Rect,
    state: &mut EngineDesignerState,
    transient: &mut DesignerTransientUi,
    theme: &UiTheme,
    pipe_metrics_bar: (f64, f64, usize, f64, f64, f64),
    out: &mut DesignerScreenOutput,
    draw_center_viewport: impl FnOnce(&mut egui::Ui, egui::Rect, DesignerViewportTab, &mut sim_core::EngineConfig),
) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.bg_color());

    let bar_h = 40.0;
    let footer_h = 40.0;
    let dim_h = 26.0;
    let alert_h = if state.validation_error.is_some() || state.status_banner.is_some() {
        24.0
    } else {
        0.0
    };

    let bar_rect = Rect::from_min_size(rect.min, Vec2::new(rect.width(), bar_h));
    let footer_rect = Rect::from_min_size(
        Pos2::new(rect.left(), (rect.bottom() - footer_h).max(bar_rect.bottom())),
        Vec2::new(rect.width(), footer_h),
    );
    let dim_rect = Rect::from_min_size(
        Pos2::new(rect.left(), (footer_rect.top() - dim_h).max(bar_rect.bottom())),
        Vec2::new(rect.width(), dim_h),
    );
    let alert_rect = Rect::from_min_size(
        Pos2::new(rect.left(), (dim_rect.top() - alert_h).max(bar_rect.bottom())),
        Vec2::new(rect.width(), alert_h),
    );
    let canvas_rect = Rect::from_min_max(
        Pos2::new(rect.left(), bar_rect.bottom()),
        Pos2::new(rect.right(), alert_rect.top().max(bar_rect.bottom() + 1.0)),
    );

    // 1. Center Viewport Top Bar
    painter.rect_filled(bar_rect, CornerRadius::ZERO, theme.surface_color());
    painter.line_segment(
        [
            Pos2::new(bar_rect.left(), bar_rect.bottom()),
            Pos2::new(bar_rect.right(), bar_rect.bottom()),
        ],
        Stroke::new(1.0, theme.border_soft_color()),
    );

    ui.scope_builder(
        UiBuilder::new()
            .max_rect(bar_rect.shrink2(Vec2::new(8.0, 5.0)))
            .id_salt("designer_vp_bar"),
        |sub_ui| {
            sub_ui.set_clip_rect(bar_rect);
            let compact = bar_rect.width() < 600.0;
            sub_ui.horizontal_centered(|ui| {
                ui.spacing_mut().item_spacing.x = 5.0;

                if vp_pill_btn(
                    ui,
                    if compact { "3D Pipa" } else { "Tampilan 3D Pipa" },
                    state.viewport_tab == DesignerViewportTab::PipeStudio3D,
                    theme.accent_color(),
                    theme,
                )
                .clicked()
                {
                    state.viewport_tab = DesignerViewportTab::PipeStudio3D;
                }
                if vp_pill_btn(
                    ui,
                    if compact { "2D Mesin" } else { "Potongan 2D Mesin" },
                    state.viewport_tab == DesignerViewportTab::PistonCutaway2D,
                    theme.accent_color(),
                    theme,
                )
                .clicked()
                {
                    state.viewport_tab = DesignerViewportTab::PistonCutaway2D;
                }

                // Pipe target quick toggle + camera presets on 3D view
                if state.viewport_tab == DesignerViewportTab::PipeStudio3D {
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;

                        if cam_pill_btn(ui, "Reset", false, theme.orange_color(), theme).clicked() {
                            transient.active_camera_preset = 0;
                            out.camera_reset = true;
                        }
                        for (idx, lbl) in [
                            (3u8, "Atas"),
                            (2u8, "Samping"),
                            (1u8, "Depan"),
                            (0u8, if compact { "Iso" } else { "3D Iso" }),
                        ] {
                            let is_active = transient.active_camera_preset == idx;
                            if cam_pill_btn(ui, lbl, is_active, theme.accent_color(), theme).clicked()
                            {
                                transient.active_camera_preset = idx;
                                out.camera_preset = Some(idx);
                            }
                        }

                        if !compact || bar_rect.width() >= 420.0 {
                            ui.separator();
                            if cam_pill_btn(
                                ui,
                                "Exhaust",
                                state.editing_exhaust_target,
                                theme.orange_color(),
                                theme,
                            )
                            .clicked()
                                && !state.editing_exhaust_target
                            {
                                state.editing_exhaust_target = true;
                                clamp_selected_node_idx(state);
                                out.pipe_target_changed = Some(true);
                                out.selected_node_changed = Some((true, state.selected_node_idx));
                            }
                            if cam_pill_btn(
                                ui,
                                "Intake",
                                !state.editing_exhaust_target,
                                theme.accent_color(),
                                theme,
                            )
                            .clicked()
                                && state.editing_exhaust_target
                            {
                                state.editing_exhaust_target = false;
                                clamp_selected_node_idx(state);
                                out.pipe_target_changed = Some(false);
                                out.selected_node_changed = Some((false, state.selected_node_idx));
                            }
                        }
                    });
                }
            });
        },
    );

    // 2. Bounded Center Canvas (3D Pipe Studio / 2D Cutaway)
    draw_center_viewport(ui, canvas_rect, state.viewport_tab, &mut state.draft_config);

    // 3. Optional Validation / Status Strip
    if alert_h > 0.0 {
        draw_validation_status_strip(ui, alert_rect, state, theme);
    }

    // 4. Pipe 3D -> 1D Telemetry Pill Bar
    painter.rect_filled(dim_rect, CornerRadius::ZERO, STUDIO_INPUT_BG);
    painter.line_segment(
        [
            Pos2::new(dim_rect.left(), dim_rect.top()),
            Pos2::new(dim_rect.right(), dim_rect.top()),
        ],
        Stroke::new(1.0, theme.border_soft_color()),
    );
    let (len_mm, vol_l, cells, max_bend_deg, k_bend, ram_rpm) = pipe_metrics_bar;
    let target_lbl = if state.editing_exhaust_target {
        "EXHAUST 3D→1D"
    } else {
        "INTAKE 3D→1D"
    };
    let target_col = if state.editing_exhaust_target {
        theme.orange_color()
    } else {
        theme.accent_color()
    };
    let dim_txt = format!(
        "{len_mm:.0} mm · {vol_l:.2} L · {cells} sel · Tekuk {max_bend_deg:.1}° · K={k_bend:.2} · Ram {ram_rpm:.0} RPM"
    );
    let dim_inner = dim_rect.shrink2(Vec2::new(10.0, 2.0));
    painter.text(
        Pos2::new(dim_inner.left(), dim_inner.center().y),
        Align2::LEFT_CENTER,
        target_lbl,
        UiTheme::font_mono_bold(10.0),
        target_col,
    );
    painter.text(
        Pos2::new(dim_inner.right(), dim_inner.center().y),
        Align2::RIGHT_CENTER,
        dim_txt,
        UiTheme::font_mono(10.0),
        STUDIO_SUB_TEXT,
    );

    // 5. Animation Footer (Play/Pause, Label Toggle, 0.2x / 0.5x / 1.0x Speed Pills)
    painter.rect_filled(footer_rect, CornerRadius::ZERO, theme.surface_color());
    painter.line_segment(
        [
            Pos2::new(footer_rect.left(), footer_rect.top()),
            Pos2::new(footer_rect.right(), footer_rect.top()),
        ],
        Stroke::new(1.0, theme.border_soft_color()),
    );

    ui.scope_builder(
        UiBuilder::new()
            .max_rect(footer_rect.shrink2(Vec2::new(10.0, 5.0)))
            .id_salt("designer_vp_footer"),
        |sub_ui| {
            sub_ui.set_clip_rect(footer_rect);
            sub_ui.horizontal_centered(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;

                let pause_lbl = if state.studio_anim_paused {
                    "Lanjut Animasi"
                } else {
                    "Jeda Animasi"
                };
                if cam_pill_btn(
                    ui,
                    pause_lbl,
                    state.studio_anim_paused,
                    theme.orange_color(),
                    theme,
                )
                .clicked()
                {
                    state.studio_anim_paused = !state.studio_anim_paused;
                }

                let lbl_txt = if state.studio_show_labels {
                    "Label: Nyala"
                } else {
                    "Label: Mati"
                };
                if cam_pill_btn(
                    ui,
                    lbl_txt,
                    state.studio_show_labels,
                    theme.accent_color(),
                    theme,
                )
                .clicked()
                {
                    state.studio_show_labels = !state.studio_show_labels;
                }

                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    for (spd, lbl) in [(1.0_f32, "1.0x"), (0.5_f32, "0.5x"), (0.2_f32, "0.2x")] {
                        let active = (state.studio_anim_speed - spd).abs() < 0.05;
                        if cam_pill_btn(ui, lbl, active, theme.accent_color(), theme).clicked() {
                            state.studio_anim_speed = spd;
                        }
                    }
                    ui.label(
                        RichText::new("Kecepatan:")
                            .font(UiTheme::font_body(10.5))
                            .color(STUDIO_SUB_TEXT),
                    );
                });
            });
        },
    );
}

fn vp_pill_btn(
    ui: &mut Ui,
    label: &str,
    active: bool,
    accent: Color32,
    theme: &UiTheme,
) -> Response {
    let fill = if active {
        studio_sky_bg()
    } else {
        STUDIO_INPUT_BG
    };
    let stroke_col = if active {
        accent
    } else {
        theme.border_color()
    };
    let text_col = if active {
        contrast_text_on(fill, accent, theme)
    } else {
        STUDIO_SUB_TEXT
    };
    ui.add(
        egui::Button::new(
            RichText::new(label)
                .font(UiTheme::font_body(11.5))
                .color(text_col),
        )
        .fill(fill)
        .stroke(Stroke::new(1.0, stroke_col))
        .corner_radius(theme.rounding())
        .min_size(Vec2::new(64.0, 26.0)),
    )
}

fn cam_pill_btn(
    ui: &mut Ui,
    label: &str,
    active: bool,
    accent: Color32,
    theme: &UiTheme,
) -> Response {
    let fill = if active {
        theme.surface2_color()
    } else {
        STUDIO_INPUT_BG
    };
    let stroke_col = if active {
        accent
    } else {
        theme.border_soft_color()
    };
    let text_col = if active {
        contrast_text_on(fill, accent, theme)
    } else {
        STUDIO_SUB_TEXT
    };
    ui.add(
        egui::Button::new(
            RichText::new(label)
                .font(UiTheme::font_body(10.5))
                .color(text_col),
        )
        .fill(fill)
        .stroke(Stroke::new(1.0, stroke_col))
        .corner_radius(theme.rounding())
        .min_size(Vec2::new(34.0, 24.0)),
    )
}

fn draw_validation_status_strip(
    ui: &mut Ui,
    rect: Rect,
    state: &mut EngineDesignerState,
    theme: &UiTheme,
) {
    let is_err = state.validation_error.is_some();
    let accent = if is_err {
        theme.red_color()
    } else {
        theme.green_color()
    };
    let bg = if is_err {
        STUDIO_CORAL_BG
    } else {
        STUDIO_MINT_BG
    };
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, bg);
    painter.line_segment(
        [
            Pos2::new(rect.left(), rect.top()),
            Pos2::new(rect.right(), rect.top()),
        ],
        Stroke::new(1.0, accent),
    );

    ui.scope_builder(
        UiBuilder::new()
            .max_rect(rect.shrink2(Vec2::new(10.0, 2.0)))
            .id_salt("designer_status_strip"),
        |sub_ui| {
            sub_ui.set_clip_rect(rect);
            sub_ui.horizontal_centered(|ui| {
                let msg = if let Some(ref err) = state.validation_error {
                    format!("Validasi: {err}")
                } else {
                    state.status_banner.clone().unwrap_or_default()
                };
                ui.label(
                    RichText::new(msg)
                        .font(UiTheme::font_mono(10.0))
                        .color(contrast_text_on(bg, accent, theme)),
                );
                if !is_err && state.status_banner.is_some() {
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if flat_btn(ui, "×", false, theme.fg_dim_color(), theme).clicked() {
                            state.status_banner = None;
                        }
                    });
                }
            });
        },
    );
}

fn draw_right_inspector(
    ui: &mut Ui,
    rect: Rect,
    state: &mut EngineDesignerState,
    theme: &UiTheme,
    cam_profiles: &[sim_core::CamProfileEntry],
    head_flows: &[sim_core::HeadFlowCurve],
    out: &mut DesignerScreenOutput,
) -> bool {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.surface_color());

    let (title, subtitle, file_tag) = match state.active_tab {
        DesignerTab::MesinSilinder => (
            "1. Mesin Dasar",
            "Pilih bentuk mesin & ukuran utama — ruang bakar dan inersia dihitung otomatis",
            "engine.json",
        ),
        DesignerTab::KepalaValve => (
            "2. Kepala & Klep",
            "Pilih SOHC / DOHC, profil cam, VTEC/VVA & Dual VVT",
            "parts/head.json · parts/camshaft.json",
        ),
        DesignerTab::InduksiTurbo => (
            "3. Turbo & Intake",
            "Atur NA / Turbo / Supercharger, ukuran plenum & panjang runner",
            "parts/intake.json",
        ),
        DesignerTab::IntakeKnalpot3D => (
            "4. Knalpot",
            "Sunting header, topologi, material & node pipa 3D -> 1D FVM",
            "parts/exhaust.json",
        ),
        DesignerTab::BensinApi => (
            "5. Bensin & API",
            "Pilih bahan bakar, karakter idle, timing busi & governor rev limiter",
            "parts/fuel.json · ignition.json",
        ),
        DesignerTab::KendaraanTransmisi => (
            "6. Kendaraan",
            "Pilih mode Mobil / Motor, penggerak, transmisi & rasio gigi",
            "vehicle.json",
        ),
    };

    let hdr_h = 68.0;
    let hdr_rect = Rect::from_min_size(rect.min, Vec2::new(rect.width(), hdr_h));
    let body_rect = Rect::from_min_max(Pos2::new(rect.left(), hdr_rect.bottom()), rect.max);

    painter.line_segment(
        [
            Pos2::new(hdr_rect.left(), hdr_rect.bottom()),
            Pos2::new(hdr_rect.right(), hdr_rect.bottom()),
        ],
        Stroke::new(1.0, theme.border_soft_color()),
    );

    ui.scope_builder(
        UiBuilder::new()
            .max_rect(hdr_rect.shrink2(Vec2::new(14.0, 8.0)))
            .id_salt("designer_insp_header"),
        |hdr_ui| {
            hdr_ui.set_clip_rect(hdr_rect);
            hdr_ui.spacing_mut().item_spacing.y = 3.0;
            hdr_ui.horizontal(|ui| {
                ui.label(
                    RichText::new(title)
                        .font(UiTheme::font_display(13.5))
                        .color(theme.fg_color()),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let mode_lbl = if state.beginner_mode { "PEMULA" } else { "TUNER" };
                    let mode_col = if state.beginner_mode {
                        theme.green_color()
                    } else {
                        theme.orange_color()
                    };
                    let mode_bg = if state.beginner_mode {
                        STUDIO_MINT_BG
                    } else {
                        studio_amber_bg()
                    };
                    egui::Frame::NONE
                        .fill(mode_bg)
                        .stroke(Stroke::new(1.0, mode_col))
                        .corner_radius(theme.rounding())
                        .inner_margin(egui::Margin::symmetric(5, 1))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(mode_lbl)
                                    .font(UiTheme::font_mono_bold(9.0))
                                    .color(contrast_text_on(mode_bg, mode_col, theme)),
                            );
                        });
                });
            });
            hdr_ui.label(
                RichText::new(subtitle)
                    .font(UiTheme::font_body(10.0))
                    .color(theme.fg_dim_color()),
            );
            egui::Frame::NONE
                .fill(STUDIO_INPUT_BG)
                .stroke(Stroke::new(1.0, theme.border_soft_color()))
                .corner_radius(theme.rounding())
                .inner_margin(egui::Margin::symmetric(6, 2))
                .show(hdr_ui, |ui| {
                    ui.label(
                        RichText::new(file_tag)
                            .font(UiTheme::font_mono(9.5))
                            .color(theme.accent_color()),
                    );
                });
        },
    );

    let mut changed = false;
    ui.scope_builder(
        UiBuilder::new()
            .max_rect(body_rect.shrink2(Vec2::new(12.0, 10.0)))
            .id_salt("designer_inspector_scroll_host"),
        |sub_ui| {
            sub_ui.set_clip_rect(body_rect);
            ScrollArea::vertical()
                .id_salt(("designer_tab_scroll", state.active_tab as u8, state.beginner_mode))
                .auto_shrink([false, false])
                .show(sub_ui, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    changed = match state.active_tab {
                        DesignerTab::MesinSilinder => {
                            draw_tab_mesin_silinder(ui, state, theme)
                        }
                        DesignerTab::KepalaValve => {
                            draw_tab_kepala_valve(ui, state, theme, cam_profiles, head_flows)
                        }
                        DesignerTab::InduksiTurbo => {
                            draw_tab_induksi_turbo(ui, state, theme)
                        }
                        DesignerTab::IntakeKnalpot3D => {
                            draw_tab_intake_knalpot_3d(ui, state, theme, out)
                        }
                        DesignerTab::BensinApi => {
                            draw_tab_bensin_api(ui, state, theme)
                        }
                        DesignerTab::KendaraanTransmisi => {
                            draw_tab_kendaraan_transmisi(ui, state, theme)
                        }
                    };
                });
        },
    );

    changed
}

// =========================================================================
// SHARED FLAT STUDIO UI PRIMITIVES & DOMAIN HELPERS
// =========================================================================

pub(crate) fn contrast_text_on(bg: Color32, preferred: Color32, theme: &UiTheme) -> Color32 {
    if wcag_contrast_ratio(preferred, bg) >= 4.5 {
        preferred
    } else if wcag_contrast_ratio(theme.fg_color(), bg) >= wcag_contrast_ratio(theme.bg_color(), bg)
    {
        theme.fg_color()
    } else {
        theme.bg_color()
    }
}

pub(crate) fn guide_banner(ui: &mut Ui, strong_prefix: &str, body: &str, theme: &UiTheme) {
    let fill = studio_sky_bg();
    let border_col = lerp_color(theme.border_color(), theme.accent_color(), 0.55);
    egui::Frame::NONE
        .fill(fill)
        .stroke(Stroke::new(1.0, border_col))
        .corner_radius(theme.rounding())
        .inner_margin(egui::Margin::symmetric(10, 8))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.label(
                RichText::new(format!("{strong_prefix} {body}"))
                    .font(UiTheme::font_body(11.0))
                    .color(Color32::from_rgb(0xD7, 0xEC, 0xFA)),
            );
        });
}

pub(crate) fn flat_btn(
    ui: &mut Ui,
    label: &str,
    active: bool,
    active_col: Color32,
    theme: &UiTheme,
) -> Response {
    let fill = if active {
        active_col
    } else {
        theme.surface2_color()
    };
    let text_col = if active {
        contrast_text_on(fill, theme.bg_color(), theme)
    } else {
        theme.fg_color()
    };
    let stroke_col = if active {
        active_col
    } else {
        theme.border_color()
    };
    ui.add(
        egui::Button::new(
            RichText::new(label)
                .font(UiTheme::font_display(10.0))
                .color(text_col),
        )
        .fill(fill)
        .stroke(Stroke::new(1.0, stroke_col))
        .corner_radius(theme.rounding()),
    )
}

pub(crate) fn preset_card_grid(
    ui: &mut Ui,
    cols: usize,
    items: &[(&str, &str, bool, Color32)],
    theme: &UiTheme,
) -> Option<usize> {
    let cols = cols.max(1);
    let mut clicked_idx = None;
    let spacing = 6.0_f32;
    let card_w = ((ui.available_width() - spacing * (cols as f32 - 1.0)) / cols as f32)
        .floor()
        .max(60.0);

    for (row_idx, chunk) in items.chunks(cols).enumerate() {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = spacing;
            for (local_i, &(title, desc, active, active_col)) in chunk.iter().enumerate() {
                let global_i = row_idx * cols + local_i;
                let (rect, resp) = ui.allocate_exact_size(Vec2::new(card_w, 56.0), Sense::click());
                if resp.hovered() {
                    ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
                }

                let fill = if active {
                    lerp_color(STUDIO_INPUT_BG, active_col, 0.16)
                } else if resp.hovered() {
                    theme.surface_hover_color()
                } else {
                    STUDIO_INPUT_BG
                };
                let stroke_col = if active {
                    active_col
                } else if resp.hovered() {
                    STUDIO_SUB_TEXT
                } else {
                    theme.border_color()
                };

                let painter = ui.painter_at(rect);
                painter.rect(
                    rect,
                    theme.rounding(),
                    fill,
                    Stroke::new(1.0, stroke_col),
                    StrokeKind::Inside,
                );

                let title_col = if active {
                    contrast_text_on(fill, active_col, theme)
                } else {
                    theme.fg_color()
                };
                let inner = rect.shrink2(Vec2::new(8.0, 6.0));
                let title_galley = painter.layout(
                    title.to_owned(),
                    UiTheme::font_display(11.0),
                    title_col,
                    inner.width(),
                );
                let title_h = title_galley.size().y;
                painter.galley(inner.min, title_galley, title_col);

                let desc_galley = painter.layout(
                    desc.to_owned(),
                    UiTheme::font_body(9.5),
                    theme.fg_dim_color(),
                    inner.width(),
                );
                painter.galley(
                    Pos2::new(inner.left(), inner.top() + title_h + 2.0),
                    desc_galley,
                    theme.fg_dim_color(),
                );

                if resp.clicked() {
                    clicked_idx = Some(global_i);
                }
            }
        });
    }
    clicked_idx
}

pub(crate) fn choice_grid(
    ui: &mut Ui,
    cols: usize,
    items: &[(&str, bool, Color32, &str)],
    theme: &UiTheme,
) -> Option<usize> {
    let cols = cols.max(1);
    let mut clicked_idx = None;
    let spacing = 5.0_f32;
    let btn_w = ((ui.available_width() - spacing * (cols as f32 - 1.0)) / cols as f32)
        .floor()
        .max(44.0);

    for (row_idx, chunk) in items.chunks(cols).enumerate() {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = spacing;
            for (local_i, &(label, active, active_col, tip)) in chunk.iter().enumerate() {
                let global_i = row_idx * cols + local_i;
                let fill = if active {
                    lerp_color(STUDIO_INPUT_BG, active_col, 0.18)
                } else {
                    STUDIO_INPUT_BG
                };
                let stroke_col = if active {
                    active_col
                } else {
                    theme.border_color()
                };
                let text_col = if active {
                    contrast_text_on(fill, active_col, theme)
                } else {
                    STUDIO_SUB_TEXT
                };
                let resp = ui
                    .add_sized(
                        Vec2::new(btn_w, 28.0),
                        egui::Button::new(
                            RichText::new(label)
                                .font(UiTheme::font_body(10.5))
                                .color(text_col),
                        )
                        .fill(fill)
                        .stroke(Stroke::new(1.0, stroke_col))
                        .corner_radius(theme.rounding()),
                    )
                    .on_hover_text(tip);
                if resp.clicked() {
                    clicked_idx = Some(global_i);
                }
            }
        });
    }
    clicked_idx
}

pub(crate) fn section_card(
    ui: &mut Ui,
    title: &str,
    subtitle: Option<&str>,
    theme: &UiTheme,
    add_contents: impl FnOnce(&mut Ui),
) {
    egui::Frame::NONE
        .fill(theme.surface2_color())
        .stroke(Stroke::new(1.0, theme.border_soft_color()))
        .corner_radius(theme.rounding())
        .inner_margin(egui::Margin::same(11))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 6.0;
            ui.label(
                RichText::new(title)
                    .font(UiTheme::font_display(11.5))
                    .color(theme.fg_color()),
            );
            if let Some(sub) = subtitle {
                ui.label(
                    RichText::new(sub)
                        .font(UiTheme::font_body(10.0))
                        .color(theme.dim_on_surface2_color()),
                );
            }
            add_contents(ui);
        });
}

pub(crate) fn tuner_section_card(
    ui: &mut Ui,
    title: &str,
    subtitle: Option<&str>,
    theme: &UiTheme,
    add_contents: impl FnOnce(&mut Ui),
) {
    egui::Frame::NONE
        .fill(theme.surface2_color())
        .stroke(Stroke::new(1.0, lerp_color(theme.border_color(), theme.orange_color(), 0.35)))
        .corner_radius(theme.rounding())
        .inner_margin(egui::Margin::same(11))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 6.0;
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(title)
                        .font(UiTheme::font_display(11.0))
                        .color(theme.fg_color()),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    egui::Frame::NONE
                        .fill(studio_amber_bg())
                        .stroke(Stroke::new(1.0, theme.orange_color()))
                        .corner_radius(theme.rounding())
                        .inner_margin(egui::Margin::symmetric(5, 1))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new("Mode Tuner")
                                    .font(UiTheme::font_mono_bold(9.0))
                                    .color(contrast_text_on(
                                        studio_amber_bg(),
                                        theme.orange_color(),
                                        theme,
                                    )),
                            );
                        });
                });
            });
            if let Some(sub) = subtitle {
                ui.label(
                    RichText::new(sub)
                        .font(UiTheme::font_body(10.0))
                        .color(theme.dim_on_surface2_color()),
                );
            }
            add_contents(ui);
        });
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn slider_f64_row(
    ui: &mut Ui,
    label: &str,
    help: &str,
    value: &mut f64,
    range: RangeInclusive<f64>,
    step: f64,
    unit: &str,
    decimals: usize,
    theme: &UiTheme,
) -> bool {
    let mut changed = false;
    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 2.0;
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(label)
                    .font(UiTheme::font_body(11.5))
                    .color(theme.fg_color()),
            );
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if !unit.is_empty() {
                    ui.label(
                        RichText::new(unit)
                            .font(UiTheme::font_mono(10.0))
                            .color(theme.dim_on_surface2_color()),
                    );
                }
                if ui
                    .add(
                        egui::DragValue::new(value)
                            .range(range.clone())
                            .speed(step * 0.5)
                            .fixed_decimals(decimals),
                    )
                    .changed()
                {
                    changed = true;
                }
            });
        });

        if !help.is_empty() {
            ui.label(
                RichText::new(help)
                    .font(UiTheme::font_body(9.5))
                    .color(theme.dim_on_surface2_color()),
            );
        }

        let prev_w = ui.spacing().slider_width;
        ui.spacing_mut().slider_width = (ui.available_width() - 6.0).max(80.0);
        if ui
            .add(
                Slider::new(value, range)
                    .clamping(SliderClamping::Edits)
                    .step_by(step)
                    .show_value(false),
            )
            .changed()
        {
            changed = true;
        }
        ui.spacing_mut().slider_width = prev_w;
    });
    changed
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn optional_slider_f64_row(
    ui: &mut Ui,
    label: &str,
    help: &str,
    opt_value: &mut Option<f64>,
    auto_fallback: f64,
    range: RangeInclusive<f64>,
    step: f64,
    unit: &str,
    decimals: usize,
    theme: &UiTheme,
) -> bool {
    let mut changed = false;
    let is_override = opt_value.is_some();
    let mut working = opt_value
        .unwrap_or(auto_fallback)
        .clamp(*range.start(), *range.end());

    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 2.0;
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(label)
                    .font(UiTheme::font_body(11.5))
                    .color(theme.fg_color()),
            );
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if is_override {
                    if ui
                        .add(
                            egui::Button::new(
                                RichText::new("Auto")
                                    .font(UiTheme::font_mono(9.0))
                                    .color(theme.orange_color()),
                            )
                            .fill(studio_amber_bg())
                            .stroke(Stroke::new(1.0, theme.orange_color()))
                            .corner_radius(theme.rounding())
                            .min_size(Vec2::new(34.0, 18.0)),
                        )
                        .on_hover_text("Kembalikan ke nilai Auto-Physics")
                        .clicked()
                    {
                        *opt_value = None;
                        changed = true;
                    }
                } else {
                    ui.label(
                        RichText::new("Auto")
                            .font(UiTheme::font_mono(9.5))
                            .color(theme.accent_color()),
                    );
                }
                if !unit.is_empty() {
                    ui.label(
                        RichText::new(unit)
                            .font(UiTheme::font_mono(10.0))
                            .color(theme.dim_on_surface2_color()),
                    );
                }
                if ui
                    .add(
                        egui::DragValue::new(&mut working)
                            .range(range.clone())
                            .speed(step * 0.5)
                            .fixed_decimals(decimals),
                    )
                    .changed()
                {
                    *opt_value = Some(working);
                    changed = true;
                }
            });
        });

        if !help.is_empty() {
            ui.label(
                RichText::new(help)
                    .font(UiTheme::font_body(9.5))
                    .color(theme.dim_on_surface2_color()),
            );
        }

        let prev_w = ui.spacing().slider_width;
        ui.spacing_mut().slider_width = (ui.available_width() - 6.0).max(80.0);
        if ui
            .add(
                Slider::new(&mut working, range)
                    .clamping(SliderClamping::Edits)
                    .step_by(step)
                    .show_value(false),
            )
            .changed()
        {
            *opt_value = Some(working);
            changed = true;
        }
        ui.spacing_mut().slider_width = prev_w;
    });
    changed
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn drag_f64_compact(
    ui: &mut Ui,
    label: &str,
    value: &mut f64,
    range: RangeInclusive<f64>,
    speed: f64,
    unit: &str,
    decimals: usize,
    theme: &UiTheme,
) -> bool {
    let mut changed = false;
    ui.label(
        RichText::new(label)
            .font(UiTheme::font_mono(10.0))
            .color(theme.dim_on_surface2_color()),
    );
    let mut dv = egui::DragValue::new(value)
        .range(range)
        .speed(speed)
        .fixed_decimals(decimals);
    if !unit.is_empty() {
        dv = dv.suffix(unit);
    }
    if ui.add(dv).changed() {
        changed = true;
    }
    changed
}

pub(crate) fn warning_box(
    ui: &mut Ui,
    title: &str,
    body: &str,
    color: Color32,
    theme: &UiTheme,
) {
    let fill = lerp_color(theme.surface_color(), color, 0.16);
    let title_col = contrast_text_on(fill, color, theme);
    egui::Frame::NONE
        .fill(fill)
        .stroke(Stroke::new(1.0, color))
        .corner_radius(theme.rounding())
        .inner_margin(egui::Margin::same(8))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.label(
                RichText::new(title)
                    .font(UiTheme::font_display(10.5))
                    .color(title_col),
            );
            ui.label(
                RichText::new(body)
                    .font(UiTheme::font_body(10.5))
                    .color(theme.fg_color()),
            );
        });
}

pub(crate) fn info_box(ui: &mut Ui, body: &str, color: Color32, theme: &UiTheme) {
    let stroke_col = lerp_color(theme.border_color(), color, 0.55);
    egui::Frame::NONE
        .fill(STUDIO_INPUT_BG)
        .stroke(Stroke::new(1.0, stroke_col))
        .corner_radius(theme.rounding())
        .inner_margin(egui::Margin::same(7))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.label(
                RichText::new(body)
                    .font(UiTheme::font_body(10.0))
                    .color(theme.fg_dim_color()),
            );
        });
}

#[inline]
pub(crate) fn has_turbo(ind: InductionType) -> bool {
    matches!(
        ind,
        InductionType::Turbo | InductionType::TwinTurbo | InductionType::Twincharged
    )
}

#[inline]
pub(crate) fn has_supercharger(ind: InductionType) -> bool {
    matches!(
        ind,
        InductionType::Supercharger | InductionType::Twincharged
    )
}

#[inline]
pub(crate) fn turbo_exhaust_blocked(cfg: &EngineConfig) -> bool {
    has_turbo(cfg.induction.induction_type)
        && matches!(
            cfg.exhaust_topology,
            ExhaustTopology::None | ExhaustTopology::Zoomies
        )
}

/// Generates a deterministic, interleaved firing order `0..total_cylinders` across all banks.
pub(crate) fn generate_balanced_firing_order(cfg: &EngineConfig) -> Vec<usize> {
    if cfg.layout == EngineLayout::Rotary {
        let count = cfg
            .rotary
            .as_ref()
            .map(|r| r.rotor_count.max(1))
            .unwrap_or(2);
        return (0..count).collect();
    }

    let total = cfg.total_cylinders().max(1);
    if total == 4 && cfg.banks.len() == 1 {
        return vec![0, 2, 3, 1];
    }
    if total == 6 && cfg.banks.len() == 1 {
        return vec![0, 4, 2, 5, 1, 3];
    }
    if total == 8 && cfg.banks.len() == 2 && cfg.banks[0].cyls == 4 && cfg.banks[1].cyls == 4 {
        return vec![0, 7, 3, 4, 2, 5, 1, 6];
    }

    let mut bank_queues: Vec<Vec<usize>> = Vec::with_capacity(cfg.banks.len().max(1));
    let mut base = 0usize;
    for bank in &cfg.banks {
        let c = bank.cyls.max(1);
        let mut q = Vec::with_capacity(c);
        for step in (0..c).step_by(2) {
            q.push(base + step);
        }
        for step in (1..c).step_by(2) {
            q.push(base + step);
        }
        bank_queues.push(q);
        base += c;
    }

    let mut order = Vec::with_capacity(total);
    let max_per_bank = bank_queues.iter().map(|q| q.len()).max().unwrap_or(0);
    for pos in 0..max_per_bank {
        for q in &bank_queues {
            if let Some(&cyl) = q.get(pos) {
                order.push(cyl);
            }
        }
    }
    if order.is_empty() {
        (0..total).collect()
    } else {
        order
    }
}

pub(crate) fn clamp_selected_node_idx(state: &mut EngineDesignerState) {
    let len = if state.editing_exhaust_target {
        state.draft_config.exhaust_nodes.len()
    } else {
        state.draft_config.intake_nodes.len()
    };
    if len == 0 {
        state.selected_node_idx = 0;
    } else if state.selected_node_idx >= len {
        state.selected_node_idx = len - 1;
    }
}

pub(crate) fn default_intake_nodes_for(ind: InductionType) -> Vec<PipeNode3D> {
    if has_turbo(ind) {
        let mut list = vec![
            PipeNode3D {
                id: "in_flt".into(),
                node_type: PipeNodeType::Filter,
                label: "Filter Udara".into(),
                x: 0.25,
                y: 0.42,
                z: -1.35,
                diameter_mm: 72.0,
                muffler_style: None,
                damping_db: None,
            },
            PipeNode3D {
                id: "in_ic".into(),
                node_type: PipeNodeType::Intercooler,
                label: "Intercooler".into(),
                x: -1.25,
                y: 0.08,
                z: 0.58,
                diameter_mm: 64.0,
                muffler_style: None,
                damping_db: None,
            },
            PipeNode3D {
                id: "in_pln".into(),
                node_type: PipeNodeType::Plenum,
                label: "Plenum".into(),
                x: -0.12,
                y: 0.88,
                z: 0.0,
                diameter_mm: 68.0,
                muffler_style: None,
                damping_db: None,
            },
        ];
        if ind == InductionType::Twincharged {
            list.insert(
                2,
                PipeNode3D {
                    id: "in_sc".into(),
                    node_type: PipeNodeType::Supercharger,
                    label: "Supercharger".into(),
                    x: -0.62,
                    y: 1.02,
                    z: 0.22,
                    diameter_mm: 70.0,
                    muffler_style: None,
                    damping_db: None,
                },
            );
        }
        list
    } else if ind == InductionType::Supercharger {
        vec![
            PipeNode3D {
                id: "in_flt".into(),
                node_type: PipeNodeType::Filter,
                label: "Filter Udara".into(),
                x: -1.65,
                y: 1.08,
                z: 0.30,
                diameter_mm: 78.0,
                muffler_style: None,
                damping_db: None,
            },
            PipeNode3D {
                id: "in_sc".into(),
                node_type: PipeNodeType::Supercharger,
                label: "Supercharger".into(),
                x: -0.58,
                y: 1.08,
                z: 0.0,
                diameter_mm: 74.0,
                muffler_style: None,
                damping_db: None,
            },
            PipeNode3D {
                id: "in_pln".into(),
                node_type: PipeNodeType::Plenum,
                label: "Plenum".into(),
                x: -0.08,
                y: 0.82,
                z: 0.0,
                diameter_mm: 74.0,
                muffler_style: None,
                damping_db: None,
            },
        ]
    } else {
        vec![
            PipeNode3D {
                id: "in_flt".into(),
                node_type: PipeNodeType::Filter,
                label: "Filter Udara".into(),
                x: -1.75,
                y: 0.72,
                z: 0.45,
                diameter_mm: 68.0,
                muffler_style: None,
                damping_db: None,
            },
            PipeNode3D {
                id: "in_b1".into(),
                node_type: PipeNodeType::Bend,
                label: "Pipa Intake".into(),
                x: -0.98,
                y: 0.96,
                z: 0.18,
                diameter_mm: 64.0,
                muffler_style: None,
                damping_db: None,
            },
            PipeNode3D {
                id: "in_pln".into(),
                node_type: PipeNodeType::Plenum,
                label: "Plenum".into(),
                x: -0.10,
                y: 0.85,
                z: 0.0,
                diameter_mm: 62.0,
                muffler_style: None,
                damping_db: None,
            },
        ]
    }
}

pub(crate) fn default_exhaust_nodes_for(is_motor: bool) -> Vec<PipeNode3D> {
    if is_motor {
        vec![
            PipeNode3D {
                id: "ex_col".into(),
                node_type: PipeNodeType::Collector,
                label: "Collector".into(),
                x: 0.82,
                y: -0.45,
                z: 0.0,
                diameter_mm: 52.0,
                muffler_style: None,
                damping_db: None,
            },
            PipeNode3D {
                id: "ex_b1".into(),
                node_type: PipeNodeType::Bend,
                label: "Midpipe".into(),
                x: 1.55,
                y: -0.35,
                z: 0.25,
                diameter_mm: 54.0,
                muffler_style: None,
                damping_db: None,
            },
            PipeNode3D {
                id: "ex_muf".into(),
                node_type: PipeNodeType::Muffler,
                label: "Slip-On Muffler".into(),
                x: 2.25,
                y: -0.12,
                z: 0.32,
                diameter_mm: 54.0,
                muffler_style: Some(MufflerStyle::Straight),
                damping_db: Some(9.0),
            },
            PipeNode3D {
                id: "ex_tip".into(),
                node_type: PipeNodeType::Tip,
                label: "Ujung Knalpot".into(),
                x: 2.72,
                y: -0.02,
                z: 0.32,
                diameter_mm: 60.0,
                muffler_style: None,
                damping_db: None,
            },
        ]
    } else {
        vec![
            PipeNode3D {
                id: "ex_col".into(),
                node_type: PipeNodeType::Collector,
                label: "Collector".into(),
                x: 0.86,
                y: -0.42,
                z: 0.0,
                diameter_mm: 60.0,
                muffler_style: None,
                damping_db: None,
            },
            PipeNode3D {
                id: "ex_cat".into(),
                node_type: PipeNodeType::Cat,
                label: "Catalytic".into(),
                x: 1.62,
                y: -0.44,
                z: 0.0,
                diameter_mm: 63.0,
                muffler_style: None,
                damping_db: Some(4.0),
            },
            PipeNode3D {
                id: "ex_muf".into(),
                node_type: PipeNodeType::Muffler,
                label: "Muffler".into(),
                x: 2.52,
                y: -0.32,
                z: 0.0,
                diameter_mm: 63.0,
                muffler_style: Some(MufflerStyle::Chambered),
                damping_db: Some(12.0),
            },
            PipeNode3D {
                id: "ex_tip".into(),
                node_type: PipeNodeType::Tip,
                label: "Ujung Knalpot".into(),
                x: 3.18,
                y: -0.32,
                z: 0.0,
                diameter_mm: 82.0,
                muffler_style: None,
                damping_db: None,
            },
        ]
    }
}

fn canonical_config_json(cfg: &EngineConfig) -> String {
    serde_json::to_string(cfg).unwrap_or_default()
}

fn derive_save_filename(cfg: &EngineConfig, hint: Option<&str>) -> String {
    if let Some(h) = hint {
        let trimmed = h.trim();
        if !trimmed.is_empty() {
            return normalize_save_filename(trimmed, &cfg.name);
        }
    }
    normalize_save_filename("", &cfg.name)
}

pub(crate) fn normalize_save_filename(raw: &str, engine_name: &str) -> String {
    if raw.trim().is_empty() {
        let slug = slugify_filename(engine_name);
        crate::app::sanitize_preset_filename(&slug)
    } else {
        crate::app::sanitize_preset_filename(raw)
    }
}

pub(crate) fn derive_bundle_slug(raw_filename: &str, engine_name: &str) -> String {
    let trimmed = raw_filename.trim();
    let stem = trimmed
        .strip_suffix(".json")
        .or_else(|| trimmed.strip_suffix(".JSON"))
        .unwrap_or(trimmed);
    let cleaned = slugify_filename(stem);
    if stem.is_empty()
        || (cleaned == "custom_engine" && !stem.eq_ignore_ascii_case("custom_engine"))
    {
        slugify_filename(engine_name)
    } else {
        cleaned
    }
}

fn slugify_filename(name: &str) -> String {
    let mut out = String::with_capacity(name.len());
    let mut prev_underscore = false;
    for ch in name.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
            prev_underscore = false;
        } else if !prev_underscore && !out.is_empty() {
            out.push('_');
            prev_underscore = true;
        }
    }
    let trimmed = out.trim_matches('_');
    if trimmed.is_empty() {
        "custom_engine".to_owned()
    } else {
        trimmed.to_owned()
    }
}

fn truncate_str(s: &str, max_chars: usize) -> String {
    let count = s.chars().count();
    if count <= max_chars {
        s.to_owned()
    } else {
        let mut out: String = s.chars().take(max_chars.saturating_sub(1)).collect();
        out.push('…');
        out
    }
}
