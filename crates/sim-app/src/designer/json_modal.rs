use egui::{Align, Align2, Color32, Id, Layout, RichText, ScrollArea, Stroke, TextEdit, Ui, Vec2, Window};
use sim_core::EngineConfig;

use super::{
    DesignerScreenOutput, EngineDesignerState, STUDIO_MINT_BG, apply_studio_widget_style,
    clamp_selected_node_idx, derive_bundle_slug, flat_btn, normalize_save_filename,
    studio_sky_bg, warning_box,
};
use crate::theme::UiTheme;

const ORDERED_BUNDLE_PATHS: [&str; 8] = [
    "engine.json",
    "parts/head.json",
    "parts/camshaft.json",
    "parts/intake.json",
    "parts/exhaust.json",
    "parts/fuel.json",
    "ignition.json",
    "vehicle.json",
];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum BundleModalView {
    #[default]
    Bundle8Files,
    RawSingleJson,
}

/// Populates `state.json_buffer` from `state.draft_config` and clears any previous JSON error.
pub(crate) fn refresh_json_buffer_from_draft(state: &mut EngineDesignerState) {
    match state.draft_config.to_json_pretty() {
        Ok(pretty) => {
            state.json_buffer = pretty;
            state.json_error = None;
        }
        Err(err) => {
            state.json_error = Some(err);
        }
    }
}

/// Parses and validates `state.json_buffer` into `state.draft_config`, returning `Some(cfg)` on success.
pub(crate) fn apply_json_buffer_to_state(state: &mut EngineDesignerState) -> Option<EngineConfig> {
    match EngineConfig::from_json_str(&state.json_buffer) {
        Ok(parsed) => {
            state.draft_config = parsed.clone();
            state.json_error = None;
            state.validation_error = None;
            state.dirty = true;
            clamp_selected_node_idx(state);
            state.status_banner = Some("JSON berhasil diterapkan ke simulasi langsung.".to_owned());
            Some(parsed)
        }
        Err(err) => {
            state.json_error = Some(err);
            None
        }
    }
}

/// Renders the Save Bundle (8-File Modular) + Raw Single JSON Modal when `state.json_modal_open` is `true`.
pub(super) fn draw_live_json_modal(
    ui: &mut Ui,
    total_rect: egui::Rect,
    state: &mut EngineDesignerState,
    theme: &UiTheme,
    out: &mut DesignerScreenOutput,
) {
    if !state.json_modal_open {
        return;
    }

    // Subtle dark backdrop scrim behind modal
    ui.painter_at(total_rect).rect_filled(
        total_rect,
        egui::CornerRadius::ZERO,
        Color32::from_rgba_unmultiplied(12, 14, 18, 200),
    );

    let view_id = Id::unique("designer_bundle_modal_view_v1");
    let mut modal_view = ui
        .ctx()
        .data(|d| d.get_temp::<BundleModalView>(view_id).unwrap_or_default());

    let modal_w = (total_rect.width() - 40.0).clamp(380.0, 860.0);
    let modal_h = (total_rect.height() - 40.0).clamp(320.0, 620.0);

    let mut open = state.json_modal_open;
    Window::new("SAVE BUNDLE & LIVE JSON")
        .open(&mut open)
        .title_bar(false)
        .collapsible(false)
        .resizable(false)
        .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
        .fixed_size(Vec2::new(modal_w, modal_h))
        .frame(
            egui::Frame::NONE
                .fill(theme.surface_color())
                .stroke(Stroke::new(1.0, theme.border_color()))
                .corner_radius(theme.rounding())
                .inner_margin(egui::Margin::same(14)),
        )
        .show(ui.ctx(), |ui| {
            apply_studio_widget_style(ui, theme);

            let bundle_slug = derive_bundle_slug(&state.save_filename, &state.draft_config.name);

            // Header bar
            ui.horizontal(|ui| {
                ui.vertical(|ui| {
                    ui.spacing_mut().item_spacing.y = 2.0;
                    ui.label(
                        RichText::new("Struktur Save Bundle Mesin (8 File)")
                            .font(UiTheme::font_display(14.0))
                            .color(theme.fg_color()),
                    );
                    ui.label(
                        RichText::new(format!("assets/engines/{bundle_slug}/"))
                            .font(UiTheme::font_mono(11.0))
                            .color(theme.accent_color()),
                    );
                });

                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if flat_btn(ui, "Tutup [×]", false, theme.red_color(), theme).clicked() {
                        state.json_modal_open = false;
                    }
                    if flat_btn(
                        ui,
                        "Raw Single JSON",
                        modal_view == BundleModalView::RawSingleJson,
                        theme.orange_color(),
                        theme,
                    )
                    .on_hover_text("Sunting atau tempel JSON EngineConfig tunggal secara langsung")
                    .clicked()
                    {
                        modal_view = BundleModalView::RawSingleJson;
                        refresh_json_buffer_from_draft(state);
                    }
                    if flat_btn(
                        ui,
                        "Bundle 8 File",
                        modal_view == BundleModalView::Bundle8Files,
                        theme.accent_color(),
                        theme,
                    )
                    .on_hover_text("Pratinjau 8 berkas modular (engine, parts/*, ignition, vehicle)")
                    .clicked()
                    {
                        modal_view = BundleModalView::Bundle8Files;
                    }
                });
            });

            ui.add_space(4.0);
            // Folder slug / preset file input bar
            egui::Frame::NONE
                .fill(theme.bg_color())
                .stroke(Stroke::new(1.0, theme.border_soft_color()))
                .corner_radius(theme.rounding())
                .inner_margin(egui::Margin::symmetric(10, 6))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Folder Bundle / Nama File:")
                                .font(UiTheme::font_body(11.0))
                                .color(theme.dim_on_surface2_color()),
                        );
                        ui.add(
                            TextEdit::singleline(&mut state.save_filename)
                                .desired_width(190.0)
                                .hint_text("custom_engine.json")
                                .font(UiTheme::font_mono(11.0)),
                        );
                        ui.label(
                            RichText::new(format!("Slug: {bundle_slug}"))
                                .font(UiTheme::font_mono(10.0))
                                .color(theme.accent_color()),
                        );
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            ui.label(
                                RichText::new("1 folder per mesin · aman dibagikan")
                                    .font(UiTheme::font_body(10.0))
                                    .color(theme.fg_dim_color()),
                            );
                        });
                    });
                });

            ui.add_space(4.0);

            if let Some(ref err) = state.json_error {
                warning_box(
                    ui,
                    "Kesalahan Parsing / Validasi JSON",
                    err,
                    theme.red_color(),
                    theme,
                );
                ui.add_space(4.0);
            }

            let content_h = (ui.available_height() - 44.0).max(110.0);

            match modal_view {
                BundleModalView::Bundle8Files => {
                    let bundle_files_res = state.draft_config.to_modular_bundle().to_json_files();
                    let ordered_files: [(&'static str, String); 8] = match bundle_files_res {
                        Ok(raw_files) => ORDERED_BUNDLE_PATHS.map(|target| {
                            let found = raw_files
                                .iter()
                                .find(|(p, _)| *p == target)
                                .map(|(_, content)| content.clone())
                                .unwrap_or_else(|| "{}\n".to_owned());
                            (target, found)
                        }),
                        Err(err) => ORDERED_BUNDLE_PATHS.map(|target| {
                            (target, format!("// Gagal serialisasi {target}: {err}\n"))
                        }),
                    };

                    state.selected_bundle_file_idx = state.selected_bundle_file_idx.min(7);
                    let active_idx = state.selected_bundle_file_idx;
                    let active_path = ordered_files[active_idx].0;
                    let mut active_json = ordered_files[active_idx].1.clone();

                    ui.allocate_ui_with_layout(
                        Vec2::new(ui.available_width(), content_h),
                        Layout::left_to_right(Align::Min),
                        |ui| {
                            let tree_w = (ui.available_width() * 0.29).clamp(165.0, 235.0);
                            // Left 8-file tree
                            egui::Frame::NONE
                                .fill(Color32::from_rgb(0x17, 0x1B, 0x22))
                                .stroke(Stroke::new(1.0, theme.border_soft_color()))
                                .corner_radius(theme.rounding())
                                .inner_margin(egui::Margin::same(8))
                                .show(ui, |ui| {
                                    ui.set_width(tree_w - 18.0);
                                    ui.set_height(content_h - 18.0);
                                    ScrollArea::vertical()
                                        .id_salt("designer_bundle_tree_scroll")
                                        .auto_shrink([false, false])
                                        .show(ui, |ui| {
                                            ui.spacing_mut().item_spacing.y = 4.0;
                                            for (idx, (path, _)) in ordered_files.iter().enumerate() {
                                                let selected = idx == active_idx;
                                                let display = if path.contains('/') {
                                                    format!("└ {path}")
                                                } else {
                                                    format!("• {path}")
                                                };
                                                let fill = if selected {
                                                    studio_sky_bg()
                                                } else {
                                                    Color32::TRANSPARENT
                                                };
                                                let stroke_col = if selected {
                                                    theme.accent_color()
                                                } else {
                                                    Color32::TRANSPARENT
                                                };
                                                let text_col = if selected {
                                                    theme.accent_color()
                                                } else {
                                                    Color32::from_rgb(0x9A, 0xA3, 0xB4)
                                                };
                                                let btn = egui::Button::new(
                                                    RichText::new(display)
                                                        .font(UiTheme::font_mono(11.0))
                                                        .color(text_col),
                                                )
                                                .fill(fill)
                                                .stroke(Stroke::new(1.0, stroke_col))
                                                .corner_radius(theme.rounding())
                                                .min_size(Vec2::new(ui.available_width(), 28.0));
                                                if ui.add(btn).clicked() {
                                                    state.selected_bundle_file_idx = idx;
                                                }
                                            }
                                        });
                                });

                            ui.add_space(6.0);

                            // Right formatted JSON viewer
                            egui::Frame::NONE
                                .fill(Color32::from_rgb(0x12, 0x15, 0x1C))
                                .stroke(Stroke::new(1.0, theme.border_soft_color()))
                                .corner_radius(theme.rounding())
                                .inner_margin(egui::Margin::same(8))
                                .show(ui, |ui| {
                                    ui.set_width(ui.available_width());
                                    ui.set_height(content_h - 18.0);
                                    ScrollArea::vertical()
                                        .id_salt(("designer_bundle_code_scroll", active_idx))
                                        .auto_shrink([false, false])
                                        .show(ui, |ui| {
                                            ui.add_sized(
                                                Vec2::new(ui.available_width(), (content_h - 22.0).max(80.0)),
                                                TextEdit::multiline(&mut active_json)
                                                    .code_editor()
                                                    .font(UiTheme::font_mono(11.0))
                                                    .text_color(Color32::from_rgb(0x8D, 0xE0, 0xB4))
                                                    .interactive(true),
                                            );
                                        });
                                });
                        },
                    );

                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if flat_btn(ui, "Salin File Aktif", false, theme.accent_color(), theme)
                            .on_hover_text(format!("Salin isi {active_path} ke clipboard"))
                            .clicked()
                        {
                            ui.ctx().copy_text(ordered_files[active_idx].1.clone());
                            state.status_banner = Some(format!("Disalin ke clipboard: {active_path}"));
                        }

                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if flat_btn(ui, "Tutup", false, theme.red_color(), theme).clicked() {
                                state.json_modal_open = false;
                            }
                            let save_btn = egui::Button::new(
                                RichText::new("Simpan Folder Bundle (8 File)")
                                    .font(UiTheme::font_display(11.0))
                                    .color(Color32::from_rgb(0x0F, 0x1C, 0x16)),
                            )
                            .fill(theme.green_color())
                            .stroke(Stroke::new(1.0, theme.green_color()))
                            .corner_radius(theme.rounding())
                            .min_size(Vec2::new(190.0, 28.0));

                            if ui
                                .add(save_btn)
                                .on_hover_text("Validasi dan ekspor 8 file bundle modular ke folder mesin")
                                .clicked()
                            {
                                match state.draft_config.validate() {
                                    Ok(()) => {
                                        let slug = derive_bundle_slug(
                                            &state.save_filename,
                                            &state.draft_config.name,
                                        );
                                        state.dirty = false;
                                        state.validation_error = None;
                                        state.status_banner = Some(format!(
                                            "Bundle 8 file disimpan ke folder '{slug}'."
                                        ));
                                        out.save_bundle_to = Some((slug, state.draft_config.clone()));
                                    }
                                    Err(err) => {
                                        state.validation_error = Some(err);
                                    }
                                }
                            }
                        });
                    });
                }
                BundleModalView::RawSingleJson => {
                    egui::Frame::NONE
                        .fill(Color32::from_rgb(0x12, 0x15, 0x1C))
                        .stroke(Stroke::new(1.0, theme.border_soft_color()))
                        .corner_radius(theme.rounding())
                        .inner_margin(egui::Margin::same(8))
                        .show(ui, |ui| {
                            ui.set_height(content_h - 16.0);
                            ScrollArea::vertical()
                                .id_salt("designer_json_modal_scroll")
                                .max_height(content_h - 20.0)
                                .show(ui, |ui| {
                                    ui.add_sized(
                                        Vec2::new(ui.available_width(), (content_h - 22.0).max(80.0)),
                                        TextEdit::multiline(&mut state.json_buffer)
                                            .code_editor()
                                            .font(UiTheme::font_mono(11.0))
                                            .text_color(Color32::from_rgb(0x8D, 0xE0, 0xB4))
                                            .lock_focus(true),
                                    );
                                });
                        });

                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if flat_btn(
                            ui,
                            "Muat Ulang dari Draft",
                            false,
                            theme.fg_color(),
                            theme,
                        )
                        .on_hover_text("Timpa isi editor dengan kondisi draft mesin saat ini")
                        .clicked()
                        {
                            refresh_json_buffer_from_draft(state);
                            state.status_banner =
                                Some("Editor JSON dimuat ulang dari draft.".to_owned());
                        }

                        if flat_btn(ui, "Salin JSON", false, theme.accent_color(), theme)
                            .on_hover_text("Salin seluruh teks JSON ke clipboard")
                            .clicked()
                        {
                            ui.ctx().copy_text(state.json_buffer.clone());
                            state.status_banner =
                                Some("JSON berhasil disalin ke clipboard.".to_owned());
                        }

                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if flat_btn(ui, "Tutup", false, theme.red_color(), theme).clicked() {
                                state.json_modal_open = false;
                            }
                            if flat_btn(
                                ui,
                                "Simpan Preset (.json)",
                                true,
                                theme.green_color(),
                                theme,
                            )
                            .on_hover_text("Validasi, terapkan live, dan simpan sebagai preset .json tunggal")
                            .clicked()
                                && let Some(parsed) = apply_json_buffer_to_state(state)
                            {
                                let normalized =
                                    normalize_save_filename(&state.save_filename, &parsed.name);
                                state.save_filename = normalized.clone();
                                state.dirty = false;
                                state.status_banner =
                                    Some(format!("Preset tunggal disimpan ke '{normalized}'."));
                                out.apply_live_config = Some(parsed.clone());
                                out.save_preset_to = Some((normalized, parsed));
                            }
                            if flat_btn(
                                ui,
                                "Terapkan Live",
                                false,
                                theme.accent_color(),
                                theme,
                            )
                            .on_hover_text("Validasi dan langsung jalankan konfigurasi JSON ini pada simulasi")
                            .clicked()
                                && let Some(parsed) = apply_json_buffer_to_state(state)
                            {
                                out.apply_live_config = Some(parsed);
                            }
                        });
                    });
                }
            }

            let _ = STUDIO_MINT_BG;
        });

    ui.ctx().data_mut(|d| d.insert_temp(view_id, modal_view));
    state.json_modal_open &= open;
}
