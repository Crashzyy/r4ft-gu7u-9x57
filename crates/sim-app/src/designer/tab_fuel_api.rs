use egui::{Align, Color32, Layout, RichText, Stroke, Ui};
use sim_core::schema::FuelConfig;

use super::{
    EngineDesignerState, STUDIO_CORAL_BG, STUDIO_MINT_BG, choice_grid, flat_btn, guide_banner,
    info_box, preset_card_grid, section_card, slider_f64_row, studio_amber_bg, studio_sky_bg,
    tuner_section_card,
};
use crate::theme::UiTheme;

struct FuelPresetCardMeta {
    id: &'static str,
    title: &'static str,
    desc: &'static str,
}

const FUEL_PRESETS: [FuelPresetCardMeta; 5] = [
    FuelPresetCardMeta {
        id: "ron92",
        title: "Bensin RON 92",
        desc: "Harian ekonomis · 14.7 AFR · 46.4 MJ/kg · Eff 76%",
    },
    FuelPresetCardMeta {
        id: "ron98",
        title: "Bensin RON 98",
        desc: "Kompresi tinggi/turbo · 14.2 AFR · 48.1 MJ/kg · Eff 80%",
    },
    FuelPresetCardMeta {
        id: "e85",
        title: "E85 Ethanol",
        desc: "Tahan boost tinggi · 9.8 AFR · 32.8 MJ/kg · Eff 86%",
    },
    FuelPresetCardMeta {
        id: "meth",
        title: "Methanol Race",
        desc: "Balap drag/sirkuit · 6.4 AFR · 22.7 MJ/kg · Eff 89%",
    },
    FuelPresetCardMeta {
        id: "nitro",
        title: "Nitromethane",
        desc: "Ledakan ekstrem · 1.7 AFR · 11.3 MJ/kg · Eff 93%",
    },
];

struct IdleProfileMeta {
    id: &'static str,
    title: &'static str,
    desc: &'static str,
    lsa_deg: f64,
    dilution: f64,
    randomness: f64,
    blowby_var: f64,
    limiter_s: f64,
}

const IDLE_PROFILES: [IdleProfileMeta; 4] = [
    IdleProfileMeta {
        id: "smooth",
        title: "Halus Standar",
        desc: "Stabil seperti injeksi pabrik",
        lsa_deg: 115.0,
        dilution: 7.0,
        randomness: 0.14,
        blowby_var: 0.001,
        limiter_s: 0.070,
    },
    IdleProfileMeta {
        id: "rumble",
        title: "Rumble Boxer",
        desc: "Berdenyut dalam khas UEL",
        lsa_deg: 113.0,
        dilution: 9.2,
        randomness: 0.28,
        blowby_var: 0.002,
        limiter_s: 0.080,
    },
    IdleProfileMeta {
        id: "choppy",
        title: "Pincang / Choppy",
        desc: "Cam balap, overlap besar",
        lsa_deg: 106.0,
        dilution: 13.5,
        randomness: 0.45,
        blowby_var: 0.004,
        limiter_s: 0.055,
    },
    IdleProfileMeta {
        id: "brap",
        title: "Brap Rotary",
        desc: "Porting agresif khas 13B",
        lsa_deg: 104.0,
        dilution: 12.0,
        randomness: 0.36,
        blowby_var: 0.003,
        limiter_s: 0.042,
    },
];

/// Tab 5: Bensin & API (`parts/fuel.json · ignition.json`).
pub(super) fn draw_tab_bensin_api(
    ui: &mut Ui,
    state: &mut EngineDesignerState,
    theme: &UiTheme,
) -> bool {
    let mut changed = false;
    let beginner = state.beginner_mode;
    let cfg = &mut state.draft_config;
    let derived = cfg.auto_physics();

    if beginner {
        guide_banner(
            ui,
            "Tips Pemula:",
            "Pilih jenis Bahan Bakar (RON 92 hingga Nitromethane) dan karakter Idle. Mode pengapian & limiter menentukan respons putaran atas dan suara letupan saat redline.",
            theme,
        );
    }

    // 1. Fuel Presets Card (parts/fuel.json)
    section_card(
        ui,
        "JENIS BAHAN BAKAR (FUEL PRESET)",
        Some("Mengatur stoich AFR, densitas energi (MJ/kg), dan efisiensi pembakaran."),
        theme,
        |ui| {
            let active_fuel = cfg.fuel.clone().unwrap_or_default();
            let cards: Vec<(&str, &str, bool, Color32)> = FUEL_PRESETS
                .iter()
                .map(|p| {
                    let is_active = active_fuel.preset_id.eq_ignore_ascii_case(p.id);
                    (p.title, p.desc, is_active, theme.green_color())
                })
                .collect();

            if let Some(idx) = preset_card_grid(ui, 2, &cards, theme) {
                let chosen = FuelConfig::from_preset_id(FUEL_PRESETS[idx].id);
                cfg.fuel = Some(chosen);
                changed = true;
            }

            // Active Fuel Telemetry Readout Bar
            egui::Frame::NONE
                .fill(theme.bg_color())
                .stroke(Stroke::new(1.0, theme.border_soft_color()))
                .corner_radius(theme.rounding())
                .inner_margin(egui::Margin::symmetric(8, 6))
                .show(ui, |ui| {
                    ui.set_min_width(ui.available_width());
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing = egui::vec2(10.0, 2.0);
                        ui.label(
                            RichText::new(format!("AFR: {:.1}:1", active_fuel.stoich_afr))
                                .font(UiTheme::font_mono_bold(10.5))
                                .color(theme.accent_color()),
                        );
                        ui.label(
                            RichText::new(format!("{:.1} MJ/kg", active_fuel.energy_density_kj_g))
                                .font(UiTheme::font_mono_bold(10.5))
                                .color(theme.orange_color()),
                        );
                        ui.label(
                            RichText::new(format!(
                                "Burn Eff: {:.0}%",
                                active_fuel.max_burning_efficiency * 100.0
                            ))
                            .font(UiTheme::font_mono_bold(10.5))
                            .color(theme.green_color()),
                        );
                    });
                });

            if cfg.fuel.is_some() {
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if flat_btn(ui, "Reset ke RON 92 Default", false, theme.dim_on_surface2_color(), theme)
                        .on_hover_text("Kembalikan konfigurasi BBM ke standar RON 92")
                        .clicked()
                    {
                        cfg.fuel = None;
                        changed = true;
                    }
                });
            }
        },
    );

    // 2. Idle Character 1-Click Profiles
    section_card(
        ui,
        "KARAKTER IDLE & OVERLAP (1-KLIK)",
        Some("Pilih suara idle halus pabrik atau pincang (choppy) berbasis fisika LSA & dilution."),
        theme,
        |ui| {
            let active_prof = cfg.idle_profile.as_deref().unwrap_or("");
            let prof_cards: Vec<(&str, &str, bool, Color32)> = IDLE_PROFILES
                .iter()
                .map(|p| {
                    let is_active = active_prof.eq_ignore_ascii_case(p.id);
                    (p.title, p.desc, is_active, theme.orange_color())
                })
                .collect();

            if let Some(idx) = preset_card_grid(ui, 2, &prof_cards, theme) {
                let p = &IDLE_PROFILES[idx];
                cfg.idle_profile = Some(p.id.to_owned());
                cfg.valvetrain.lsa_deg = p.lsa_deg;
                let fuel = cfg.fuel.get_or_insert_with(FuelConfig::default);
                fuel.max_dilution_effect = p.dilution;
                fuel.burning_efficiency_randomness = p.randomness;
                cfg.per_cyl_blowby_var = Some(p.blowby_var);
                cfg.limiter_duration_s = Some(p.limiter_s);
                changed = true;
            }
        },
    );

    // 3. Ignition, Rev Limiter & Governor Mode (ignition.json)
    section_card(
        ui,
        "PENGAPIAN, REV LIMITER & GOVERNOR",
        Some("Timing busi, batas redline, durasi cut limiter, dan mode pemutus daya."),
        theme,
        |ui| {
            let mut idle_btdc = cfg
                .idle_timing_btdc
                .unwrap_or(cfg.valvetrain.spark_advance_base_deg);
            if slider_f64_row(
                ui,
                "Idle Timing (BTDC)",
                "Sudut pengapian khusus saat putaran langsam (override spark base saat idle).",
                &mut idle_btdc,
                -5.0..=35.0,
                0.5,
                "°BTDC",
                1,
                theme,
            ) {
                cfg.idle_timing_btdc = Some(idle_btdc);
                changed = true;
            }

            if slider_f64_row(
                ui,
                "Spark Advance Base",
                "Timing pengapian dasar pada putaran rendah.",
                &mut cfg.valvetrain.spark_advance_base_deg,
                0.0..=30.0,
                0.5,
                "°",
                1,
                theme,
            ) {
                if cfg.valvetrain.spark_advance_max_deg < cfg.valvetrain.spark_advance_base_deg {
                    cfg.valvetrain.spark_advance_max_deg = cfg.valvetrain.spark_advance_base_deg;
                }
                changed = true;
            }

            if slider_f64_row(
                ui,
                "Spark Advance Max",
                "Total advance pengapian maksimal pada putaran tinggi.",
                &mut cfg.valvetrain.spark_advance_max_deg,
                cfg.valvetrain.spark_advance_base_deg..=55.0,
                0.5,
                "°",
                1,
                theme,
            ) {
                changed = true;
            }

            if slider_f64_row(
                ui,
                "Batas Putaran (Redline)",
                "Putaran puncak sebelum governor/rev limiter memutus tenaga.",
                &mut cfg.redline_rpm,
                1500.0..=22000.0,
                100.0,
                "RPM",
                0,
                theme,
            ) {
                if cfg.idle_rpm > cfg.redline_rpm * 0.55 {
                    cfg.idle_rpm = (cfg.redline_rpm * 0.35).max(450.0);
                }
                changed = true;
            }

            let mut lim_s = cfg.limiter_duration_s.unwrap_or(0.065);
            if slider_f64_row(
                ui,
                "Durasi Cut Limiter",
                &format!(
                    "Jeda pemutusan saat menyentuh redline ({:.0} ms). Pendek = bap-bap cepat.",
                    lim_s * 1000.0
                ),
                &mut lim_s,
                0.015..=0.350,
                0.005,
                "s",
                3,
                theme,
            ) {
                cfg.limiter_duration_s = Some(lim_s);
                changed = true;
            }

            ui.label(
                RichText::new("Mode Governor (Rev Limiter)")
                    .font(UiTheme::font_body(11.0))
                    .color(theme.dim_on_surface2_color()),
            );
            let cur_gov = cfg.governor_mode.as_deref().unwrap_or("FuelCut");
            let is_fuel_cut = cur_gov.eq_ignore_ascii_case("FuelCut")
                || cur_gov.eq_ignore_ascii_case("fuel_cut")
                || cur_gov.eq_ignore_ascii_case("idle_stabilizer");
            let is_spark_cut = cur_gov.eq_ignore_ascii_case("SparkCut")
                || cur_gov.eq_ignore_ascii_case("spark_cut");
            let is_soft_throttle = cur_gov.eq_ignore_ascii_case("SoftThrottle")
                || cur_gov.eq_ignore_ascii_case("soft_throttle")
                || cur_gov.eq_ignore_ascii_case("off");

            let gov_items = [
                (
                    "FuelCut",
                    is_fuel_cut,
                    theme.accent_color(),
                    "Memutus suplai bahan bakar di redline — bersih & aman untuk katalitik",
                ),
                (
                    "SparkCut",
                    is_spark_cut,
                    theme.orange_color(),
                    "Memutus percikan busi — menghasilkan letupan keras & nyala knalpot balap",
                ),
                (
                    "SoftThrottle",
                    is_soft_throttle,
                    theme.green_color(),
                    "Melunakkan bukaan throttle secara halus mendekati redline",
                ),
            ];
            if let Some(idx) = choice_grid(ui, 3, &gov_items, theme) {
                cfg.governor_mode = Some(["FuelCut", "SparkCut", "SoftThrottle"][idx].to_owned());
                changed = true;
            }

            let mut blowby = cfg.per_cyl_blowby_var.unwrap_or(0.001);
            if slider_f64_row(
                ui,
                "Variasi Blowby per Silinder",
                "Ketidakseragaman kompresi antar silinder untuk suara idle organik.",
                &mut blowby,
                0.0..=0.050,
                0.0005,
                "",
                4,
                theme,
            ) {
                cfg.per_cyl_blowby_var = Some(blowby);
                changed = true;
            }
        },
    );

    // 4. Tuner Mode: Direct Fuel & Combustion Fine-Tuning
    if !beginner {
        tuner_section_card(
            ui,
            "KALIBRASI KIMIA BBM & DILUTION",
            Some("Penyetelan mendalam energi spesifik, AFR stoikiometri & sensitivitas overlap."),
            theme,
            |ui| {
                let mut fuel_draft = cfg.fuel.clone().unwrap_or_default();
                let mut fuel_edited = false;

                if slider_f64_row(
                    ui,
                    "Densitas Energi BBM",
                    "Nilai kalor pembakaran (MJ/kg atau kJ/g).",
                    &mut fuel_draft.energy_density_kj_g,
                    5.0..=120.0,
                    0.5,
                    "MJ/kg",
                    1,
                    theme,
                ) {
                    fuel_edited = true;
                }
                if slider_f64_row(
                    ui,
                    "Stoich AFR",
                    "Rasio udara:BBM ideal (14.7 bensin, 9.8 E85, 1.7 nitromethane).",
                    &mut fuel_draft.stoich_afr,
                    1.2..=22.0,
                    0.1,
                    ":1",
                    1,
                    theme,
                ) {
                    fuel_edited = true;
                }
                if slider_f64_row(
                    ui,
                    "Efisiensi Pembakaran Maks",
                    "Fraksi energi kimia yang terkonversi menjadi panas efektif.",
                    &mut fuel_draft.max_burning_efficiency,
                    0.35..=1.00,
                    0.01,
                    "",
                    2,
                    theme,
                ) {
                    fuel_edited = true;
                }
                if slider_f64_row(
                    ui,
                    "Keacakan Pembakaran",
                    "Rendah = injeksi modern stabil; tinggi = karburator / cam liar.",
                    &mut fuel_draft.burning_efficiency_randomness,
                    0.0..=0.75,
                    0.01,
                    "",
                    2,
                    theme,
                ) {
                    fuel_edited = true;
                }
                if slider_f64_row(
                    ui,
                    "Efek Dilution Overlap",
                    "Sensitivitas pembakaran terhadap sisa gas buang (menimbulkan idle chop).",
                    &mut fuel_draft.max_dilution_effect,
                    0.0..=25.0,
                    0.2,
                    "",
                    1,
                    theme,
                ) {
                    fuel_edited = true;
                }

                if fuel_edited {
                    let slot = cfg.fuel.get_or_insert_with(FuelConfig::default);
                    *slot = fuel_draft;
                    changed = true;
                }
            },
        );
    }

    // 5. Live Ignition Wire Timing Readout (derived.ignition_wire_angles_deg)
    section_card(
        ui,
        "LIVE IGNITION WIRE TIMING",
        Some("Sudut pengapian per silinder/rotor dihitung otomatis dari crank plane & firing order."),
        theme,
        |ui| {
            let angles = &derived.ignition_wire_angles_deg;
            if angles.is_empty() {
                info_box(ui, "Tidak ada data sudut pengapian.", theme.fg_dim_color(), theme);
            } else {
                let show_limit = 16usize;
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(5.0, 5.0);
                    for (idx, deg) in angles.iter().take(show_limit).enumerate() {
                        let bg = if idx % 2 == 0 {
                            studio_sky_bg()
                        } else {
                            studio_amber_bg()
                        };
                        let col = if idx % 2 == 0 {
                            theme.accent_color()
                        } else {
                            theme.orange_color()
                        };
                        egui::Frame::NONE
                            .fill(bg)
                            .stroke(Stroke::new(1.0, col))
                            .corner_radius(theme.rounding())
                            .inner_margin(egui::Margin::symmetric(6, 3))
                            .show(ui, |ui| {
                                ui.label(
                                    RichText::new(format!("C{}: {:.0}°", idx + 1, deg))
                                        .font(UiTheme::font_mono_bold(10.0))
                                        .color(theme.fg_color()),
                                );
                            });
                    }
                    if angles.len() > show_limit {
                        egui::Frame::NONE
                            .fill(STUDIO_MINT_BG)
                            .stroke(Stroke::new(1.0, theme.green_color()))
                            .corner_radius(theme.rounding())
                            .inner_margin(egui::Margin::symmetric(6, 3))
                            .show(ui, |ui| {
                                ui.label(
                                    RichText::new(format!("+{} silinder lagi", angles.len() - show_limit))
                                        .font(UiTheme::font_mono(10.0))
                                        .color(theme.green_color()),
                                );
                            });
                    }
                });

                if !beginner {
                    let cam_preview: Vec<String> = derived
                        .cam_lobe_angles_deg
                        .iter()
                        .take(8)
                        .map(|d| format!("{d:.0}°"))
                        .collect();
                    let extra = derived.cam_lobe_angles_deg.len().saturating_sub(8);
                    let suffix = if extra > 0 {
                        format!(" (+{extra})")
                    } else {
                        String::new()
                    };
                    ui.label(
                        RichText::new(format!("Cam Lobes: {}{}", cam_preview.join(" · "), suffix))
                            .font(UiTheme::font_mono(10.0))
                            .color(theme.dim_on_surface2_color()),
                    );
                }
            }

            let _ = (STUDIO_CORAL_BG,);
        },
    );

    changed
}
