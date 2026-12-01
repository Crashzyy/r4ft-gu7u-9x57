use egui::{Align, Layout, RichText, Stroke, TextEdit, Ui};
use sim_core::schema::{
    DriveType, ExhaustAcousticsConfig, ExhaustMaterial, ExhaustTopology, HeaderStyle, MufflerStyle,
    PipeNode3D, PipeNodeType, TransmissionType, VehicleType,
};

use super::{
    DesignerScreenOutput, DesignerViewportTab, EngineDesignerState, choice_grid,
    clamp_selected_node_idx, default_exhaust_nodes_for, default_intake_nodes_for, drag_f64_compact,
    flat_btn, guide_banner, info_box, optional_slider_f64_row, preset_card_grid, section_card,
    slider_f64_row, turbo_exhaust_blocked, tuner_section_card, warning_box,
};
use crate::theme::UiTheme;

/// Tab 4: Knalpot & Pipa 3D (`parts/exhaust.json`).
pub(super) fn draw_tab_intake_knalpot_3d(
    ui: &mut Ui,
    state: &mut EngineDesignerState,
    theme: &UiTheme,
    out: &mut DesignerScreenOutput,
) -> bool {
    let mut changed = false;
    let beginner = state.beginner_mode;

    if beginner {
        guide_banner(
            ui,
            "Tips Pemula:",
            "Tarik titik pipa langsung di layar 3D — suara knalpot dihitung 100% dari geometri pipa fisik 1D FVM. Pilih Header UEL untuk rumble Boxer atau X-Pipe untuk lengkingan balap.",
            theme,
        );
    }

    // 1. Target Pipe Editor Switcher
    section_card(
        ui,
        "TARGET EDITOR PIPA 3D -> 1D",
        Some("Pilih jalur pipa yang sedang disunting pada layar 3D."),
        theme,
        |ui| {
            let target_items = [
                (
                    "Pipa Intake (Udara Masuk)",
                    !state.editing_exhaust_target,
                    theme.accent_color(),
                    "Sunting filter udara, intercooler, plenum & belokan pipa masuk",
                ),
                (
                    "Pipa Knalpot (Gas Buang)",
                    state.editing_exhaust_target,
                    theme.orange_color(),
                    "Sunting collector, catalytic, resonator, muffler & ujung knalpot",
                ),
            ];
            if let Some(idx) = choice_grid(ui, 2, &target_items, theme) {
                let next_exhaust = idx == 1;
                if state.editing_exhaust_target != next_exhaust {
                    state.editing_exhaust_target = next_exhaust;
                    clamp_selected_node_idx(state);
                    out.pipe_target_changed = Some(next_exhaust);
                    out.selected_node_changed = Some((next_exhaust, state.selected_node_idx));
                }
            }
        },
    );

    // 2. Exhaust Topology, Header Style & Material
    {
        let cfg = &mut state.draft_config;
        section_card(
            ui,
            "MODEL HEADER, TOPOLOGI & MATERIAL KNALPOT",
            Some("Mengatur jalur pembuangan gas, panjang primer header, dan resonansi logam."),
            theme,
            |ui| {
                if !matches!(
                    cfg.exhaust_topology,
                    ExhaustTopology::None | ExhaustTopology::Zoomies
                ) {
                    let hs = cfg.header_style;
                    let header_cards = [
                        (
                            "Equal-Length (EL)",
                            "Panjang seragam — suara bersih, rata & melengking",
                            hs == HeaderStyle::Equal,
                            theme.accent_color(),
                        ),
                        (
                            "Unequal (UEL)",
                            "Panjang tak rata — rumble berat khas Subaru Boxer",
                            hs == HeaderStyle::Uel,
                            theme.orange_color(),
                        ),
                        (
                            "Log Manifold",
                            "Kompak & pendek — hemat ruang untuk turbo",
                            hs == HeaderStyle::Log,
                            theme.fg_color(),
                        ),
                        (
                            "Tri-Y (4-2-1)",
                            "Penggabungan bertingkat — scavenging torsi tengah",
                            hs == HeaderStyle::TriY,
                            theme.green_color(),
                        ),
                    ];
                    if let Some(idx) = preset_card_grid(ui, 2, &header_cards, theme) {
                        cfg.header_style = [
                            HeaderStyle::Equal,
                            HeaderStyle::Uel,
                            HeaderStyle::Log,
                            HeaderStyle::TriY,
                        ][idx];
                        changed = true;
                    }
                    ui.separator();
                }

                let topo = cfg.exhaust_topology;
                let topo_items = [
                    (
                        "Single Merge (N-ke-1)",
                        topo == ExhaustTopology::SingleMerge,
                        theme.orange_color(),
                        "Semua silinder bergabung ke 1 jalur knalpot (standar mobil/motor)",
                    ),
                    (
                        "True Dual (Terpisah)",
                        topo == ExhaustTopology::TrueDual,
                        theme.orange_color(),
                        "Dua jalur knalpot terpisah kiri/kanan tanpa pipa penghubung",
                    ),
                    (
                        "Dual + H-Pipe",
                        topo == ExhaustTopology::HPipe,
                        theme.green_color(),
                        "Dual knalpot dengan jembatan H — suara dalam & torsi bawah kuat",
                    ),
                    (
                        "Dual + X-Pipe",
                        topo == ExhaustTopology::XPipe,
                        theme.accent_color(),
                        "Dual knalpot bersilang X — suara melengking eksotis & tenaga atas",
                    ),
                    (
                        "Zoomies (1/Silinder)",
                        topo == ExhaustTopology::Zoomies,
                        theme.pink_color(),
                        "Pipa pendek per silinder ala dragster (tidak memutar turbin turbo)",
                    ),
                    (
                        "Open Downpipe",
                        topo == ExhaustTopology::OpenDownpipe,
                        theme.accent_color(),
                        "Knalpot pendek langsung dari collector / downpipe turbo",
                    ),
                ];
                if let Some(idx) = choice_grid(ui, 2, &topo_items, theme) {
                    cfg.exhaust_topology = [
                        ExhaustTopology::SingleMerge,
                        ExhaustTopology::TrueDual,
                        ExhaustTopology::HPipe,
                        ExhaustTopology::XPipe,
                        ExhaustTopology::Zoomies,
                        ExhaustTopology::OpenDownpipe,
                    ][idx];
                    changed = true;
                }
                let none_items = [(
                    "Tanpa Knalpot (Copot Total / Open Port)",
                    topo == ExhaustTopology::None,
                    theme.red_color(),
                    "Copot total / open port langsung dari blok (sangat keras)",
                )];
                if choice_grid(ui, 1, &none_items, theme).is_some() {
                    cfg.exhaust_topology = ExhaustTopology::None;
                    changed = true;
                }

                if turbo_exhaust_blocked(cfg) {
                    warning_box(
                        ui,
                        "Peringatan Fisika Turbo-Exhaust",
                        "Knalpot terbuka: tidak ada aliran gas ke turbin (0.0 PSI boost)",
                        theme.red_color(),
                        theme,
                    );
                }

                if !matches!(
                    cfg.exhaust_topology,
                    ExhaustTopology::None | ExhaustTopology::Zoomies
                ) {
                    ui.separator();
                    ui.label(
                        RichText::new("Material Pipa Knalpot")
                            .font(UiTheme::font_body(11.0))
                            .color(theme.dim_on_surface2_color()),
                    );
                    let mat = cfg.exhaust_material;
                    let mat_items = [
                        (
                            "Cast Iron",
                            mat == ExhaustMaterial::CastIron,
                            theme.dim_on_surface2_color(),
                            "Besi cor tebal — meredam frekuensi tinggi, nada berat",
                        ),
                        (
                            "Stainless",
                            mat == ExhaustMaterial::Stainless,
                            theme.accent_color(),
                            "Baja tahan karat — karakter seimbang & awet",
                        ),
                        (
                            "Titanium",
                            mat == ExhaustMaterial::Titanium,
                            theme.orange_color(),
                            "Tipis & ringan — resonansi metalik nyaring",
                        ),
                        (
                            "Inconel",
                            mat == ExhaustMaterial::Inconel,
                            theme.pink_color(),
                            "Paduan balap F1 — nada tinggi tajam dan tahan panas ekstrem",
                        ),
                    ];
                    if let Some(idx) = choice_grid(ui, 2, &mat_items, theme) {
                        cfg.exhaust_material = [
                            ExhaustMaterial::CastIron,
                            ExhaustMaterial::Stainless,
                            ExhaustMaterial::Titanium,
                            ExhaustMaterial::Inconel,
                        ][idx];
                        changed = true;
                    }
                }
            },
        );
    }

    // 3. Quick Exhaust Diameter & Muffler Damping (Beginner-friendly)
    if state.draft_config.exhaust_topology != ExhaustTopology::None
        && !state.draft_config.exhaust_nodes.is_empty()
    {
        section_card(
            ui,
            "UKURAN PIPA & PEREDAMAN MUFFLER",
            Some("Diameter besar membuat suara lebih nge-bass; redaman kecil = suara lantang racing."),
            theme,
            |ui| {
                let muf_idx = state
                    .draft_config
                    .exhaust_nodes
                    .iter()
                    .position(|n| n.node_type == PipeNodeType::Muffler)
                    .unwrap_or(state.draft_config.exhaust_nodes.len().saturating_sub(1).min(1));
                let mut main_dia = state.draft_config.exhaust_nodes[muf_idx].diameter_mm;
                if slider_f64_row(
                    ui,
                    "Diameter Pipa Utama",
                    "Kecil = kecepatan gas & torsi bawah; besar = bass & nafas putaran atas.",
                    &mut main_dia,
                    22.0..=110.0,
                    1.0,
                    "mm",
                    0,
                    theme,
                ) {
                    for node in &mut state.draft_config.exhaust_nodes {
                        node.diameter_mm = main_dia;
                    }
                    changed = true;
                }

                let mut muf_db = state.draft_config.exhaust_nodes[muf_idx]
                    .damping_db
                    .unwrap_or(10.0);
                if slider_f64_row(
                    ui,
                    "Peredaman Muffler",
                    "0 dB = straight-pipe lantang; 14+ dB = hangat standar OEM.",
                    &mut muf_db,
                    0.0..=26.0,
                    0.5,
                    "dB",
                    1,
                    theme,
                ) {
                    state.draft_config.exhaust_nodes[muf_idx].damping_db = Some(muf_db);
                    changed = true;
                }
            },
        );
    }

    // 4. TUNER MODE ONLY: Header 3D Arch, Full PipeNode3D [X,Y,Z,Dia,Damping] Editor & Acoustics
    if !beginner {
        if !matches!(
            state.draft_config.exhaust_topology,
            ExhaustTopology::None | ExhaustTopology::Zoomies
        ) {
            tuner_section_card(
                ui,
                "LENGKUNGAN HEADER 3D (X / Y / Z)",
                Some("Mengatur posisi tekukan primer header pada ruang 3D."),
                theme,
                |ui| {
                    let cfg = &mut state.draft_config;
                    ui.horizontal(|ui| {
                        if drag_f64_compact(
                            ui,
                            "X",
                            &mut cfg.header_arch.x,
                            -1.5..=2.0,
                            0.02,
                            "",
                            2,
                            theme,
                        ) {
                            changed = true;
                        }
                        if drag_f64_compact(
                            ui,
                            "Y",
                            &mut cfg.header_arch.y,
                            -1.5..=1.0,
                            0.02,
                            "",
                            2,
                            theme,
                        ) {
                            changed = true;
                        }
                        if drag_f64_compact(
                            ui,
                            "Z",
                            &mut cfg.header_arch.z,
                            -1.5..=1.5,
                            0.02,
                            "",
                            2,
                            theme,
                        ) {
                            changed = true;
                        }
                    });
                },
            );
        }

        let is_exhaust = state.editing_exhaust_target;
        let is_motor = state.draft_config.vehicle.vehicle_type == VehicleType::Motor;
        let ind_type = state.draft_config.induction.induction_type;
        let exh_topo = state.draft_config.exhaust_topology;

        tuner_section_card(
            ui,
            if is_exhaust {
                "DAFTAR NODE PIPA KNALPOT 3D"
            } else {
                "DAFTAR NODE PIPA INTAKE 3D"
            },
            Some("Tambah/hapus node pipa; setiap perubahan panjang & tekukan memperbarui sel FVM 1D."),
            theme,
            |ui| {
                if is_exhaust
                    && matches!(
                        exh_topo,
                        ExhaustTopology::None
                            | ExhaustTopology::Zoomies
                            | ExhaustTopology::OpenDownpipe
                    )
                {
                    info_box(
                        ui,
                        "Catatan: Pada topologi Tanpa Knalpot / Zoomies / Open Downpipe, jalur muffler panjang dilewati oleh solver 3D->1D.",
                        theme.orange_color(),
                        theme,
                    );
                }

                let nodes = if is_exhaust {
                    &mut state.draft_config.exhaust_nodes
                } else {
                    &mut state.draft_config.intake_nodes
                };

                let add_presets: &[(&str, PipeNodeType)] = if is_exhaust {
                    &[
                        ("+ Collector", PipeNodeType::Collector),
                        ("+ Belokan", PipeNodeType::Bend),
                        ("+ Cat", PipeNodeType::Cat),
                        ("+ Resonator", PipeNodeType::Resonator),
                        ("+ Muffler", PipeNodeType::Muffler),
                        ("+ Silencer", PipeNodeType::Silencer),
                        ("+ Tip", PipeNodeType::Tip),
                    ]
                } else {
                    &[
                        ("+ Filter", PipeNodeType::Filter),
                        ("+ Intercooler", PipeNodeType::Intercooler),
                        ("+ Supercharger", PipeNodeType::Supercharger),
                        ("+ Belokan", PipeNodeType::Bend),
                        ("+ Plenum", PipeNodeType::Plenum),
                    ]
                };

                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(4.0, 4.0);
                    let btn_col = if is_exhaust {
                        theme.orange_color()
                    } else {
                        theme.accent_color()
                    };
                    for &(lbl, n_type) in add_presets {
                        if flat_btn(ui, lbl, false, btn_col, theme).clicked() {
                            let new_idx = insert_pipe_node(nodes, is_exhaust, n_type);
                            state.selected_node_idx = new_idx;
                            state.viewport_tab = DesignerViewportTab::PipeStudio3D;
                            out.selected_node_changed = Some((is_exhaust, new_idx));
                            changed = true;
                        }
                    }
                    if flat_btn(ui, "Reset Jalur", false, theme.dim_on_surface2_color(), theme)
                        .on_hover_text("Isi ulang node pipa dengan rute standar")
                        .clicked()
                    {
                        *nodes = if is_exhaust {
                            default_exhaust_nodes_for(is_motor)
                        } else {
                            default_intake_nodes_for(ind_type)
                        };
                        state.selected_node_idx = 0;
                        state.viewport_tab = DesignerViewportTab::PipeStudio3D;
                        out.selected_node_changed = Some((is_exhaust, 0));
                        changed = true;
                    }
                });

                if nodes.is_empty() {
                    state.selected_node_idx = 0;
                    info_box(
                        ui,
                        "Belum ada node pipa kustom (solver memakai jalur default). Klik 'Reset Jalur' atau tombol '+' di atas.",
                        theme.fg_dim_color(),
                        theme,
                    );
                } else {
                    if state.selected_node_idx >= nodes.len() {
                        state.selected_node_idx = nodes.len() - 1;
                    }
                    let mut clicked_idx: Option<usize> = None;
                    let mut remove_idx: Option<usize> = None;
                    let accent = if is_exhaust {
                        theme.orange_color()
                    } else {
                        theme.accent_color()
                    };

                    for (idx, node) in nodes.iter().enumerate() {
                        let is_sel = idx == state.selected_node_idx;
                        let stroke_col = if is_sel {
                            accent
                        } else {
                            theme.border_soft_color()
                        };
                        let fill_col = if is_sel {
                            theme.surface_hover_color()
                        } else {
                            theme.bg_color()
                        };
                        egui::Frame::NONE
                            .fill(fill_col)
                            .stroke(Stroke::new(1.0, stroke_col))
                            .corner_radius(theme.rounding())
                            .inner_margin(egui::Margin::symmetric(7, 4))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    let row_label = format!(
                                        "{}. {} [{}]",
                                        idx + 1,
                                        node.label,
                                        pipe_node_type_label(node.node_type)
                                    );
                                    if ui
                                        .selectable_label(
                                            is_sel,
                                            RichText::new(row_label)
                                                .font(UiTheme::font_body(11.0))
                                                .color(if is_sel { accent } else { theme.fg_color() }),
                                        )
                                        .clicked()
                                    {
                                        clicked_idx = Some(idx);
                                    }
                                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                        if flat_btn(ui, "×", false, theme.red_color(), theme)
                                            .on_hover_text("Hapus node pipa ini")
                                            .clicked()
                                        {
                                            remove_idx = Some(idx);
                                        }
                                        ui.label(
                                            RichText::new(format!("Ø{:.0}mm", node.diameter_mm))
                                                .font(UiTheme::font_mono(10.0))
                                                .color(theme.fg_dim_color()),
                                        );
                                    });
                                });
                            });
                    }

                    if let Some(sel) = clicked_idx {
                        state.selected_node_idx = sel;
                        state.viewport_tab = DesignerViewportTab::PipeStudio3D;
                        out.selected_node_changed = Some((is_exhaust, sel));
                    }
                    if let Some(rm) = remove_idx
                        && rm < nodes.len()
                    {
                        nodes.remove(rm);
                        state.selected_node_idx = if nodes.is_empty() {
                            0
                        } else {
                            state.selected_node_idx.min(nodes.len() - 1)
                        };
                        out.selected_node_changed = Some((is_exhaust, state.selected_node_idx));
                        changed = true;
                    }
                }
            },
        );

        let nodes = if is_exhaust {
            &mut state.draft_config.exhaust_nodes
        } else {
            &mut state.draft_config.intake_nodes
        };
        if !nodes.is_empty() {
            let sel_idx = state.selected_node_idx.min(nodes.len() - 1);
            let node = &mut nodes[sel_idx];
            tuner_section_card(
                ui,
                &format!("EDITOR NODE #{}: {}", sel_idx + 1, node.label),
                Some("Ubah koordinat [X, Y, Z], diameter, gaya muffler & redaman suara."),
                theme,
                |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Label")
                                .font(UiTheme::font_body(11.0))
                                .color(theme.fg_color()),
                        );
                        if ui
                            .add(
                                TextEdit::singleline(&mut node.label)
                                    .desired_width(ui.available_width())
                                    .font(UiTheme::font_mono(11.0)),
                            )
                            .changed()
                        {
                            changed = true;
                        }
                    });

                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Tipe Node")
                                .font(UiTheme::font_body(11.0))
                                .color(theme.fg_color()),
                        );
                        let all_types = [
                            PipeNodeType::Filter,
                            PipeNodeType::Intercooler,
                            PipeNodeType::Supercharger,
                            PipeNodeType::Plenum,
                            PipeNodeType::Collector,
                            PipeNodeType::Bend,
                            PipeNodeType::Cat,
                            PipeNodeType::Resonator,
                            PipeNodeType::Muffler,
                            PipeNodeType::Silencer,
                            PipeNodeType::Tip,
                        ];
                        egui::ComboBox::from_id_salt(("designer_node_type_combo", is_exhaust, sel_idx))
                            .width((ui.available_width() - 8.0).max(120.0))
                            .selected_text(
                                RichText::new(pipe_node_type_label(node.node_type))
                                    .font(UiTheme::font_mono(10.5)),
                            )
                            .show_ui(ui, |ui| {
                                for nt in all_types {
                                    if ui
                                        .selectable_label(
                                            node.node_type == nt,
                                            pipe_node_type_label(nt),
                                        )
                                        .clicked()
                                    {
                                        node.node_type = nt;
                                        changed = true;
                                    }
                                }
                            });
                    });

                    if slider_f64_row(
                        ui,
                        "Koordinat X (Depan-Belakang)",
                        "",
                        &mut node.x,
                        -4.0..=5.0,
                        0.02,
                        "u",
                        2,
                        theme,
                    ) {
                        changed = true;
                    }
                    if slider_f64_row(
                        ui,
                        "Koordinat Y (Tinggi)",
                        "",
                        &mut node.y,
                        -2.0..=3.0,
                        0.02,
                        "u",
                        2,
                        theme,
                    ) {
                        changed = true;
                    }
                    if slider_f64_row(
                        ui,
                        "Koordinat Z (Sisi Kiri-Kanan)",
                        "",
                        &mut node.z,
                        -3.0..=3.0,
                        0.02,
                        "u",
                        2,
                        theme,
                    ) {
                        changed = true;
                    }
                    if slider_f64_row(
                        ui,
                        "Diameter Pipa",
                        "Besar = aliran lancar & suara nge-bass; kecil = kecepatan gas tinggi.",
                        &mut node.diameter_mm,
                        16.0..=160.0,
                        1.0,
                        "mm",
                        0,
                        theme,
                    ) {
                        changed = true;
                    }

                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Gaya Muffler")
                                .font(UiTheme::font_body(11.0))
                                .color(theme.fg_color()),
                        );
                        let style_lbl = match node.muffler_style {
                            None => "Tidak Ada",
                            Some(MufflerStyle::Chambered) => "Chambered (Beruang)",
                            Some(MufflerStyle::Straight) => "Straight-Through",
                            Some(MufflerStyle::SFlow) => "S-Flow (Halus)",
                        };
                        egui::ComboBox::from_id_salt(("designer_muffler_style_combo", is_exhaust, sel_idx))
                            .width((ui.available_width() - 8.0).max(120.0))
                            .selected_text(RichText::new(style_lbl).font(UiTheme::font_mono(10.5)))
                            .show_ui(ui, |ui| {
                                for (opt, lbl) in [
                                    (None, "Tidak Ada"),
                                    (Some(MufflerStyle::Chambered), "Chambered (Beruang)"),
                                    (Some(MufflerStyle::Straight), "Straight-Through"),
                                    (Some(MufflerStyle::SFlow), "S-Flow (Halus)"),
                                ] {
                                    if ui.selectable_label(node.muffler_style == opt, lbl).clicked() {
                                        node.muffler_style = opt;
                                        changed = true;
                                    }
                                }
                            });
                    });

                    let mut has_damping = node.damping_db.is_some();
                    if ui
                        .checkbox(
                            &mut has_damping,
                            RichText::new("Aktifkan Redaman Akustik (dB)")
                                .font(UiTheme::font_body(11.0)),
                        )
                        .changed()
                    {
                        node.damping_db = if has_damping {
                            Some(default_damping_for_type(node.node_type).max(4.0))
                        } else {
                            None
                        };
                        changed = true;
                    }
                    if let Some(ref mut db) = node.damping_db
                        && slider_f64_row(
                            ui,
                            "Nilai Redaman Suara",
                            "Mengurangi desibel puncak ledakan knalpot pada komponen ini.",
                            db,
                            0.0..=30.0,
                            0.5,
                            "dB",
                            1,
                            theme,
                        )
                    {
                        changed = true;
                    }
                },
            );
        }

        // Optional ExhaustAcousticsConfig overrides
        tuner_section_card(
            ui,
            "AKUSTIK MUFFLER & TAILPIPE (EXHAUST ACOUSTICS)",
            Some("Override volume ruang muffler, damping & dimensi tailpipe."),
            theme,
            |ui| {
                let mut ac = state.draft_config.exhaust_acoustics.unwrap_or_default();
                let mut ac_changed = false;

                if optional_slider_f64_row(
                    ui,
                    "Volume Ruang Muffler",
                    "Mempengaruhi resonansi rendah (Helmholtz muffler).",
                    &mut ac.muffler_volume_cc,
                    4500.0,
                    500.0..=20000.0,
                    100.0,
                    "cc",
                    0,
                    theme,
                ) {
                    ac_changed = true;
                }
                if optional_slider_f64_row(
                    ui,
                    "Chamber Damping",
                    "Koefisien redaman akustik dalam ruang peredam.",
                    &mut ac.chamber_damping,
                    0.55,
                    0.05..=1.50,
                    0.02,
                    "",
                    2,
                    theme,
                ) {
                    ac_changed = true;
                }
                if optional_slider_f64_row(
                    ui,
                    "Panjang Tailpipe",
                    "Panjang pipa ujung knalpot (mm).",
                    &mut ac.tailpipe_length_mm,
                    450.0,
                    80.0..=1800.0,
                    10.0,
                    "mm",
                    0,
                    theme,
                ) {
                    ac_changed = true;
                }
                if optional_slider_f64_row(
                    ui,
                    "Diameter Tailpipe",
                    "Diameter pipa keluaran akhir (mm).",
                    &mut ac.tailpipe_diameter_mm,
                    60.0,
                    22.0..=150.0,
                    1.0,
                    "mm",
                    0,
                    theme,
                ) {
                    ac_changed = true;
                }

                if ac_changed {
                    let all_none = ac.muffler_volume_cc.is_none()
                        && ac.chamber_damping.is_none()
                        && ac.tailpipe_length_mm.is_none()
                        && ac.tailpipe_diameter_mm.is_none();
                    state.draft_config.exhaust_acoustics = if all_none {
                        None
                    } else {
                        Some(ExhaustAcousticsConfig {
                            muffler_volume_cc: ac.muffler_volume_cc,
                            chamber_damping: ac.chamber_damping,
                            tailpipe_length_mm: ac.tailpipe_length_mm,
                            tailpipe_diameter_mm: ac.tailpipe_diameter_mm,
                        })
                    };
                    changed = true;
                }
            },
        );
    }

    changed
}

/// Tab 6: Kendaraan & Transmisi (`vehicle.json`).
pub(super) fn draw_tab_kendaraan_transmisi(
    ui: &mut Ui,
    state: &mut EngineDesignerState,
    theme: &UiTheme,
) -> bool {
    let mut changed = false;
    let beginner = state.beginner_mode;
    let derived = state.draft_config.auto_physics();
    let v = &mut state.draft_config.vehicle;

    if beginner {
        guide_banner(
            ui,
            "Tips Pemula:",
            "Pilih mode Mobil atau Motor untuk mengatur bobot, penggerak (Gardan / Rantai / CVT), dan rasio akhir agar nilai HP/Ton dan akselerasi realistis.",
            theme,
        );
    }

    // 1. Vehicle Type Switcher: Mobil vs Motor
    section_card(
        ui,
        "JENIS KENDARAAN (MOBIL VS MOTOR)",
        Some("Menyesuaikan drivetrain (Gardan vs Sprocket Rantai/Belt/CVT), bobot & beban jalan."),
        theme,
        |ui| {
            let mode_items = [
                (
                    "MOBIL (CAR)",
                    v.vehicle_type == VehicleType::Mobil,
                    theme.green_color(),
                    "Penggerak FWD/RWD/AWD dengan gardan & girboks mobil",
                ),
                (
                    "MOTOR (MOTORCYCLE)",
                    v.vehicle_type == VehicleType::Motor,
                    theme.accent_color(),
                    "Bobot ringan + pengendara, Gir Depan & Gir Belakang (Sprocket)",
                ),
            ];
            if let Some(idx) = choice_grid(ui, 2, &mode_items, theme) {
                let target = if idx == 0 {
                    VehicleType::Mobil
                } else {
                    VehicleType::Motor
                };
                if v.vehicle_type != target {
                    switch_vehicle_type(v, target);
                    changed = true;
                }
            }
        },
    );

    if v.vehicle_type == VehicleType::Motor {
        // MOTORCYCLE MODE
        section_card(
            ui,
            "PENGGERAK, SPROCKET & BOBOT MOTOR",
            Some("Kombinasi Gir Depan & Gir Belakang langsung menentukan rasio akhir dan akselerasi."),
            theme,
            |ui| {
                let drv_items = [
                    (
                        "Chain (Rantai 96%)",
                        v.drive == DriveType::Chain,
                        theme.accent_color(),
                        "Efisiensi mekanis tertinggi (~96%), mudah ubah rasio gir",
                    ),
                    (
                        "Belt (Sabuk 94%)",
                        v.drive == DriveType::Belt,
                        theme.green_color(),
                        "Halus, senyap & minim perawatan (~94%)",
                    ),
                    (
                        "Shaft (Gardan 91%)",
                        v.drive == DriveType::Shaft,
                        theme.orange_color(),
                        "Tangguh untuk motor turing berat (~91%)",
                    ),
                    (
                        "CVT Belt (86%)",
                        v.drive == DriveType::Cvt,
                        theme.pink_color(),
                        "Sabuk variabel matic — otomatis menjaga RPM puncak (~86%)",
                    ),
                ];
                if let Some(idx) = choice_grid(ui, 2, &drv_items, theme) {
                    let next_drive = [
                        DriveType::Chain,
                        DriveType::Belt,
                        DriveType::Shaft,
                        DriveType::Cvt,
                    ][idx];
                    v.drive = next_drive;
                    if next_drive == DriveType::Cvt {
                        v.trans_type = TransmissionType::Cvt;
                    } else if v.trans_type == TransmissionType::Cvt {
                        v.trans_type = TransmissionType::Manual;
                    }
                    changed = true;
                }

                ui.label(
                    RichText::new("Jenis Transmisi Motor")
                        .font(UiTheme::font_body(11.0))
                        .color(theme.dim_on_surface2_color()),
                );
                let tr_items = [
                    (
                        "Manual Kopling",
                        v.trans_type == TransmissionType::Manual,
                        theme.accent_color(),
                        "Kontrol kopling penuh, cocok untuk sport & trail",
                    ),
                    (
                        "Sequential",
                        v.trans_type == TransmissionType::Sequential,
                        theme.orange_color(),
                        "Perpindahan berurutan cepat khas balap",
                    ),
                    (
                        "Quickshifter",
                        v.trans_type == TransmissionType::Quickshifter,
                        theme.green_color(),
                        "Cut pengapian instan saat naik gigi tanpa tarik kopling",
                    ),
                    (
                        "CVT Matic",
                        v.trans_type == TransmissionType::Cvt,
                        theme.pink_color(),
                        "Otomatis tanpa pindah gigi — menjaga RPM di puncak tenaga",
                    ),
                ];
                if let Some(idx) = choice_grid(ui, 2, &tr_items, theme) {
                    let next_trans = [
                        TransmissionType::Manual,
                        TransmissionType::Sequential,
                        TransmissionType::Quickshifter,
                        TransmissionType::Cvt,
                    ][idx];
                    v.trans_type = next_trans;
                    if next_trans == TransmissionType::Cvt {
                        v.drive = DriveType::Cvt;
                    } else if v.drive == DriveType::Cvt {
                        v.drive = DriveType::Chain;
                    }
                    changed = true;
                }

                let sprocket_ratio =
                    (v.rear_sprocket.max(1) as f64) / (v.front_sprocket.max(1) as f64);
                info_box(
                    ui,
                    &format!(
                        "Rasio Sprocket (Belakang / Depan): {}T / {}T = {:.2} : 1",
                        v.rear_sprocket, v.front_sprocket, sprocket_ratio
                    ),
                    theme.accent_color(),
                    theme,
                );

                let mut front_f = v.front_sprocket as f64;
                if slider_f64_row(
                    ui,
                    "Gir Depan (Front Sprocket)",
                    "Makin besar = nafas gigi lebih panjang & top speed naik.",
                    &mut front_f,
                    10.0..=24.0,
                    1.0,
                    "T",
                    0,
                    theme,
                ) {
                    v.front_sprocket = front_f.round().clamp(10.0, 24.0) as u16;
                    v.diff_ratio =
                        (v.rear_sprocket.max(1) as f64) / (v.front_sprocket.max(1) as f64);
                    changed = true;
                }

                let mut rear_f = v.rear_sprocket as f64;
                if slider_f64_row(
                    ui,
                    "Gir Belakang (Rear Sprocket)",
                    "Makin besar = tarikan bawah enteng & akselerasi galak.",
                    &mut rear_f,
                    24.0..=65.0,
                    1.0,
                    "T",
                    0,
                    theme,
                ) {
                    v.rear_sprocket = rear_f.round().clamp(24.0, 65.0) as u16;
                    v.diff_ratio =
                        (v.rear_sprocket.max(1) as f64) / (v.front_sprocket.max(1) as f64);
                    changed = true;
                }

                if slider_f64_row(
                    ui,
                    "Berat Motor (Kosong)",
                    "Bobot motor ringan menghasilkan rasio power-to-weight tinggi.",
                    &mut v.mass_kg,
                    60.0..=500.0,
                    2.0,
                    "kg",
                    0,
                    theme,
                ) {
                    changed = true;
                }
                if slider_f64_row(
                    ui,
                    "Berat Pengendara",
                    "Ditambahkan ke bobot total motor saat menghitung akselerasi.",
                    &mut v.rider_kg,
                    35.0..=150.0,
                    1.0,
                    "kg",
                    0,
                    theme,
                ) {
                    changed = true;
                }
                if slider_f64_row(
                    ui,
                    "Ukuran Velg Motor",
                    "Ring 14\" (Matic), 17\" (Sport/Superbike), 18-21\" (Trail).",
                    &mut v.wheel_in,
                    10.0..=21.0,
                    0.5,
                    "in",
                    1,
                    theme,
                ) {
                    changed = true;
                }
            },
        );
    } else {
        // CAR MODE
        section_card(
            ui,
            "PENGGERAK, TRANSMISI & BOBOT MOBIL",
            Some("Pilih sistem penggerak roda, jenis girboks, rasio gardan, dan bobot mobil."),
            theme,
            |ui| {
                let drv_items = [
                    (
                        "FWD (Depan)",
                        v.drive == DriveType::Fwd,
                        theme.accent_color(),
                        "Penggerak roda depan — efisiensi baik & kompak",
                    ),
                    (
                        "RWD (Belakang)",
                        v.drive == DriveType::Rwd,
                        theme.green_color(),
                        "Penggerak roda belakang — klasik sport/drift",
                    ),
                    (
                        "AWD (4 Roda)",
                        v.drive == DriveType::Awd,
                        theme.orange_color(),
                        "Traksi maksimal di 4 roda dengan rugi mekanis sedikit lebih tinggi",
                    ),
                ];
                if let Some(idx) = choice_grid(ui, 3, &drv_items, theme) {
                    v.drive = [DriveType::Fwd, DriveType::Rwd, DriveType::Awd][idx];
                    changed = true;
                }

                ui.label(
                    RichText::new("Jenis Transmisi Mobil")
                        .font(UiTheme::font_body(11.0))
                        .color(theme.dim_on_surface2_color()),
                );
                let tr_items = [
                    (
                        "Manual (MT)",
                        v.trans_type == TransmissionType::Manual,
                        theme.accent_color(),
                        "Kontrol kopling penuh (clutch-kick & rev-match), ringan (92% eff)",
                    ),
                    (
                        "Automatic (AT)",
                        v.trans_type == TransmissionType::Auto,
                        theme.orange_color(),
                        "Torque converter halus dengan penggandaan torsi start (~86% eff)",
                    ),
                    (
                        "DCT (Dual-Clutch)",
                        v.trans_type == TransmissionType::Dct,
                        theme.green_color(),
                        "Pindah gigi kilat (~40ms) tanpa putus tenaga + pop DCT (94% eff)",
                    ),
                    (
                        "CVT Matic",
                        v.trans_type == TransmissionType::Cvt,
                        theme.pink_color(),
                        "Rasio sabuk kontinu menjaga mesin di RPM puncak tenaga",
                    ),
                    (
                        "Sequential Balap",
                        v.trans_type == TransmissionType::Sequential,
                        theme.red_color(),
                        "Girboks dog-box balap super cepat dengan karakter gear whine",
                    ),
                ];
                if let Some(idx) = choice_grid(ui, 3, &tr_items, theme) {
                    v.trans_type = [
                        TransmissionType::Manual,
                        TransmissionType::Auto,
                        TransmissionType::Dct,
                        TransmissionType::Cvt,
                        TransmissionType::Sequential,
                    ][idx];
                    changed = true;
                }

                let trans_note = match v.trans_type {
                    TransmissionType::Manual => {
                        "Manual: Kontrol kopling langsung; jeda pindah gigi bergantung pengemudi."
                    }
                    TransmissionType::Auto => {
                        "Automatic: Torque converter melipatgandakan torsi awal namun sedikit slip."
                    }
                    TransmissionType::Dct => {
                        "DCT: Kopling ganda super cepat tanpa kehilangan boost turbo saat upshift."
                    }
                    TransmissionType::Cvt => {
                        "CVT: Tanpa hentakan perpindahan gigi; putaran ditahan di kurva torsi optimal."
                    }
                    TransmissionType::Sequential => {
                        "Sequential: Straight-cut dog-ring sangat responsif untuk balap lintasan."
                    }
                    TransmissionType::Quickshifter => {
                        "Quickshifter: Pemutus pengapian instan saat naik gigi."
                    }
                };
                info_box(ui, trans_note, theme.accent_color(), theme);

                if slider_f64_row(
                    ui,
                    "Rasio Gardan (Diff Ratio)",
                    "Makin besar (mis. 4.30) = akselerasi galak; kecil (3.08) = top speed tinggi.",
                    &mut v.diff_ratio,
                    1.50..=7.50,
                    0.05,
                    ":1",
                    2,
                    theme,
                ) {
                    changed = true;
                }
                if slider_f64_row(
                    ui,
                    "Ukuran Velg Mobil",
                    "Mempengaruhi radius efektif roda dan kecepatan jalan.",
                    &mut v.wheel_in,
                    12.0..=26.0,
                    0.5,
                    "in",
                    1,
                    theme,
                ) {
                    changed = true;
                }
                if slider_f64_row(
                    ui,
                    "Berat Mobil",
                    "Massa total kendaraan (termasuk pengemudi +75 kg saat simulasi).",
                    &mut v.mass_kg,
                    400.0..=4500.0,
                    15.0,
                    "kg",
                    0,
                    theme,
                ) {
                    changed = true;
                }
            },
        );
    }

    // 3. TUNER MODE ONLY: Gear Ratios G1..G8 & Drivetrain Flex Overrides
    if !beginner {
        tuner_section_card(
            ui,
            &format!("TABEL RASIO GIGI ({} SPEED)", v.gears.len()),
            Some("Rasio besar = tarikan kuat (Gigi 1); rasio < 1.0 = overdrive hemat RPM di tol."),
            theme,
            |ui| {
                ui.horizontal(|ui| {
                    let can_add = v.gears.len() < 8;
                    ui.add_enabled_ui(can_add, |ui| {
                        if flat_btn(ui, "+ TAMBAH GIGI", false, theme.accent_color(), theme)
                            .on_hover_text("Tambahkan rasio gigi berikutnya (maksimal 8 gigi)")
                            .clicked()
                        {
                            let last = v.gears.last().copied().unwrap_or(1.0);
                            let next_ratio = ((last * 0.82) * 100.0).round() / 100.0;
                            v.gears.push(next_ratio.max(0.45));
                            changed = true;
                        }
                    });
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.label(
                            RichText::new(format!(
                                "Final Efektif: {:.2} : 1",
                                derived.effective_final_drive
                            ))
                            .font(UiTheme::font_mono(10.0))
                            .color(theme.dim_on_surface2_color()),
                        );
                    });
                });

                if v.trans_type == TransmissionType::Cvt {
                    info_box(
                        ui,
                        "Mode CVT memakai variasi rasio kontinu; tabel gigi tetap disimpan sebagai batas rentang.",
                        theme.fg_dim_color(),
                        theme,
                    );
                }

                let gear_count = v.gears.len();
                let mut remove_idx: Option<usize> = None;
                for (idx, gear) in v.gears.iter_mut().enumerate() {
                    egui::Frame::NONE
                        .fill(theme.bg_color())
                        .stroke(Stroke::new(1.0, theme.border_soft_color()))
                        .corner_radius(theme.rounding())
                        .inner_margin(egui::Margin::symmetric(8, 4))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new(format!("G{}", idx + 1))
                                        .font(UiTheme::font_mono_bold(11.0))
                                        .color(theme.accent_color()),
                                );
                                ui.label(
                                    RichText::new(format!("Gigi {}", idx + 1))
                                        .font(UiTheme::font_body(11.0))
                                        .color(theme.fg_dim_color()),
                                );
                                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                    ui.add_enabled_ui(gear_count > 1, |ui| {
                                        if flat_btn(ui, "×", false, theme.red_color(), theme)
                                            .on_hover_text("Hapus gigi ini (minimal 1 gigi)")
                                            .clicked()
                                        {
                                            remove_idx = Some(idx);
                                        }
                                    });
                                    if ui
                                        .add(
                                            egui::DragValue::new(gear)
                                                .range(0.30..=6.00)
                                                .speed(0.01)
                                                .fixed_decimals(3)
                                                .suffix(" :1"),
                                        )
                                        .changed()
                                    {
                                        changed = true;
                                    }
                                });
                            });
                        });
                }

                if let Some(rm) = remove_idx
                    && v.gears.len() > 1
                {
                    v.gears.remove(rm);
                    changed = true;
                }
            },
        );

        tuner_section_card(
            ui,
            "KELENTURAN DRIVETRAIN (OPSIONAL OVERRIDE)",
            Some("Atur manual kekakuan puntir & redaman poros penggerak, atau biarkan Auto-Physics."),
            theme,
            |ui| {
                let mut ov_stiff = v.flex_stiffness_nm_rad.is_some();
                if ui
                    .checkbox(
                        &mut ov_stiff,
                        RichText::new("Override Kekakuan Drivetrain (flex_stiffness)")
                            .font(UiTheme::font_body(11.0)),
                    )
                    .changed()
                {
                    v.flex_stiffness_nm_rad = if ov_stiff {
                        Some(derived.flex_stiffness_nm_rad)
                    } else {
                        None
                    };
                    changed = true;
                }
                if let Some(ref mut k) = v.flex_stiffness_nm_rad {
                    if slider_f64_row(
                        ui,
                        "Kekakuan Puntir (Stiffness)",
                        "Rendah = sensasi hentakan suspensi/ban lebih lentur.",
                        k,
                        200.0..=25000.0,
                        50.0,
                        "Nm/rad",
                        0,
                        theme,
                    ) {
                        changed = true;
                    }
                } else {
                    ui.label(
                        RichText::new(format!("Otomatis: {:.0} Nm/rad", derived.flex_stiffness_nm_rad))
                            .font(UiTheme::font_mono(10.0))
                            .color(theme.dim_on_surface2_color()),
                    );
                }

                let mut ov_damp = v.flex_damping.is_some();
                if ui
                    .checkbox(
                        &mut ov_damp,
                        RichText::new("Override Redaman Drivetrain (flex_damping)")
                            .font(UiTheme::font_body(11.0)),
                    )
                    .changed()
                {
                    v.flex_damping = if ov_damp {
                        Some(derived.flex_damping)
                    } else {
                        None
                    };
                    changed = true;
                }
                if let Some(ref mut c) = v.flex_damping {
                    if slider_f64_row(
                        ui,
                        "Redaman Puntir (Damping)",
                        "Meredam osilasi drivetrain setelah perpindahan gigi keras.",
                        c,
                        5.0..=600.0,
                        2.0,
                        "Nms/rad",
                        1,
                        theme,
                    ) {
                        changed = true;
                    }
                } else {
                    ui.label(
                        RichText::new(format!("Otomatis: {:.1} Nms/rad", derived.flex_damping))
                            .font(UiTheme::font_mono(10.0))
                            .color(theme.dim_on_surface2_color()),
                    );
                }
            },
        );
    }

    changed
}

fn switch_vehicle_type(v: &mut sim_core::schema::VehicleConfig, next: VehicleType) {
    v.vehicle_type = next;
    match next {
        VehicleType::Motor => {
            if v.mass_kg > 500.0 {
                v.mass_kg = 185.0;
            }
            v.wheel_in = v.wheel_in.clamp(10.0, 21.0);
            if matches!(v.drive, DriveType::Fwd | DriveType::Rwd | DriveType::Awd) {
                v.drive = DriveType::Chain;
            }
            if matches!(v.trans_type, TransmissionType::Dct | TransmissionType::Auto) {
                v.trans_type = TransmissionType::Manual;
            }
            if v.trans_type == TransmissionType::Cvt {
                v.drive = DriveType::Cvt;
            }
            v.diff_ratio = (v.rear_sprocket.max(1) as f64) / (v.front_sprocket.max(1) as f64);
        }
        VehicleType::Mobil => {
            if v.mass_kg < 500.0 {
                v.mass_kg = 1350.0;
            }
            if matches!(
                v.drive,
                DriveType::Chain | DriveType::Belt | DriveType::Shaft | DriveType::Cvt
            ) {
                v.drive = DriveType::Rwd;
            }
            if v.trans_type == TransmissionType::Quickshifter {
                v.trans_type = TransmissionType::Manual;
            }
            if v.diff_ratio < 1.5 {
                v.diff_ratio = 3.73;
            }
        }
    }
}

fn insert_pipe_node(
    nodes: &mut Vec<PipeNode3D>,
    is_exhaust: bool,
    node_type: PipeNodeType,
) -> usize {
    let insert_at = if nodes.len() >= 2 {
        nodes.len() - 1
    } else {
        nodes.len()
    };

    let (x, y, z, dia) = if insert_at > 0 && insert_at < nodes.len() {
        let a = &nodes[insert_at - 1];
        let b = &nodes[insert_at];
        (
            0.5 * (a.x + b.x),
            0.5 * (a.y + b.y) + if node_type == PipeNodeType::Bend { 0.14 } else { 0.0 },
            0.5 * (a.z + b.z),
            0.5 * (a.diameter_mm + b.diameter_mm),
        )
    } else if let Some(last) = nodes.last() {
        (
            last.x + if is_exhaust { 0.6 } else { -0.6 },
            last.y,
            last.z,
            last.diameter_mm,
        )
    } else if is_exhaust {
        (0.85, -0.40, 0.0, 58.0)
    } else {
        (-0.85, 0.85, 0.0, 64.0)
    };

    let damping = default_damping_for_type(node_type);
    let muffler_style = if matches!(node_type, PipeNodeType::Muffler | PipeNodeType::Silencer) {
        Some(MufflerStyle::Chambered)
    } else {
        None
    };

    let prefix = if is_exhaust { "ex" } else { "in" };
    let slug = pipe_node_id_slug(node_type);
    let mut seq = nodes.len() + 1;
    let id = loop {
        let cand = format!("{prefix}_{slug}_{seq}");
        if !nodes.iter().any(|n| n.id == cand) {
            break cand;
        }
        seq += 1;
    };
    let node = PipeNode3D {
        id,
        node_type,
        label: pipe_node_type_label(node_type).to_owned(),
        x,
        y,
        z,
        diameter_mm: if node_type == PipeNodeType::Silencer {
            dia.min(48.0)
        } else {
            dia
        },
        muffler_style,
        damping_db: (damping > 0.0).then_some(damping),
    };
    nodes.insert(insert_at, node);
    insert_at
}

fn default_damping_for_type(nt: PipeNodeType) -> f64 {
    match nt {
        PipeNodeType::Muffler => 11.0,
        PipeNodeType::Silencer => 7.0,
        PipeNodeType::Resonator => 5.0,
        PipeNodeType::Cat => 4.0,
        _ => 0.0,
    }
}

fn pipe_node_id_slug(nt: PipeNodeType) -> &'static str {
    match nt {
        PipeNodeType::Filter => "flt",
        PipeNodeType::Intercooler => "ic",
        PipeNodeType::Supercharger => "sc",
        PipeNodeType::Plenum => "pln",
        PipeNodeType::Collector => "col",
        PipeNodeType::Bend => "bnd",
        PipeNodeType::Cat => "cat",
        PipeNodeType::Resonator => "res",
        PipeNodeType::Muffler => "muf",
        PipeNodeType::Silencer => "sil",
        PipeNodeType::Tip => "tip",
    }
}

fn pipe_node_type_label(nt: PipeNodeType) -> &'static str {
    match nt {
        PipeNodeType::Filter => "Filter Udara",
        PipeNodeType::Intercooler => "Intercooler",
        PipeNodeType::Supercharger => "Supercharger",
        PipeNodeType::Plenum => "Plenum",
        PipeNodeType::Collector => "Collector",
        PipeNodeType::Bend => "Belokan (Bend)",
        PipeNodeType::Cat => "Catalytic",
        PipeNodeType::Resonator => "Resonator",
        PipeNodeType::Muffler => "Muffler",
        PipeNodeType::Silencer => "Silencer",
        PipeNodeType::Tip => "Ujung Knalpot (Tip)",
    }
}
