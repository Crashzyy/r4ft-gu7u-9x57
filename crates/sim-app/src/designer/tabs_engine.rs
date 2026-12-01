use egui::{Align, Color32, Id, Layout, RichText, Stroke, TextEdit, Ui};
use sim_core::schema::{
    BankConfig, CamMode, CamProfileEntry, CrankPlane, EngineConfig, EngineLayout,
    ExhaustTopology, HeadFlowCurve, InductionType, PipeNodeType, PlenumShape, RadialConfig,
    RotaryConfig, RotaryPorting, SuperchargerType, ValvetrainType,
};

use super::{
    EngineDesignerState, choice_grid, default_intake_nodes_for, drag_f64_compact, flat_btn,
    generate_balanced_firing_order, guide_banner, has_supercharger, has_turbo, info_box,
    optional_slider_f64_row, preset_card_grid, section_card, slider_f64_row,
    turbo_exhaust_blocked, tuner_section_card, warning_box,
};
use crate::theme::UiTheme;

#[derive(Debug, Clone, Default)]
struct FiringOrderEditBuffer {
    synced_order: Option<Vec<usize>>,
    text: String,
    parse_error: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ArchStyle {
    Inline,
    Boxer,
    VEngine,
    Radial,
    Rotary,
}

fn detect_arch_style(cfg: &EngineConfig) -> ArchStyle {
    match cfg.layout {
        EngineLayout::Rotary => ArchStyle::Rotary,
        EngineLayout::Radial => ArchStyle::Radial,
        EngineLayout::Piston => {
            if cfg.banks.len() == 2
                && (cfg.banks[0].angle_deg - cfg.banks[1].angle_deg).abs() >= 170.0
            {
                ArchStyle::Boxer
            } else if cfg.banks.len() > 1 {
                ArchStyle::VEngine
            } else {
                ArchStyle::Inline
            }
        }
    }
}

fn apply_arch_style(cfg: &mut EngineConfig, style: ArchStyle) {
    let avg_bore = if cfg.banks.is_empty() {
        86.0
    } else {
        let tot = cfg.total_cylinders().max(1) as f64;
        cfg.banks
            .iter()
            .map(|b| b.bore_mm * b.cyls.max(1) as f64)
            .sum::<f64>()
            / tot
    };
    let cur_cyls = cfg.total_cylinders().max(1);

    match style {
        ArchStyle::Inline => {
            cfg.layout = EngineLayout::Piston;
            cfg.rotary = None;
            cfg.radial = None;
            if matches!(
                cfg.crank_plane,
                CrankPlane::RadialMaster | CrankPlane::Rotary2to3
            ) {
                cfg.crank_plane = CrankPlane::EvenFire;
            }
            if cfg.valvetrain.architecture == ValvetrainType::RotaryPort {
                cfg.valvetrain.architecture = ValvetrainType::Dohc4V;
                cfg.valvetrain_type = Some(ValvetrainType::Dohc4V);
            }
            cfg.banks = vec![BankConfig {
                id: "b0".to_owned(),
                angle_deg: 0.0,
                bore_mm: avg_bore,
                cyls: cur_cyls.min(12),
                rod_journal_offset_deg: None,
            }];
        }
        ArchStyle::Boxer => {
            cfg.layout = EngineLayout::Piston;
            cfg.rotary = None;
            cfg.radial = None;
            if matches!(
                cfg.crank_plane,
                CrankPlane::RadialMaster | CrankPlane::Rotary2to3
            ) {
                cfg.crank_plane = CrankPlane::EvenFire;
            }
            if cfg.valvetrain.architecture == ValvetrainType::RotaryPort {
                cfg.valvetrain.architecture = ValvetrainType::Dohc4V;
                cfg.valvetrain_type = Some(ValvetrainType::Dohc4V);
            }
            let c = if cur_cyls >= 2 && cur_cyls.is_multiple_of(2) {
                cur_cyls.min(12)
            } else {
                4
            };
            let half = (c / 2).max(1);
            cfg.banks = vec![
                BankConfig {
                    id: "b0".to_owned(),
                    angle_deg: 90.0,
                    bore_mm: avg_bore,
                    cyls: half,
                    rod_journal_offset_deg: Some(0.0),
                },
                BankConfig {
                    id: "b1".to_owned(),
                    angle_deg: -90.0,
                    bore_mm: avg_bore,
                    cyls: half,
                    rod_journal_offset_deg: Some(180.0),
                },
            ];
        }
        ArchStyle::VEngine => {
            cfg.layout = EngineLayout::Piston;
            cfg.rotary = None;
            cfg.radial = None;
            if matches!(
                cfg.crank_plane,
                CrankPlane::RadialMaster | CrankPlane::Rotary2to3
            ) {
                cfg.crank_plane = CrankPlane::EvenFire;
            }
            if cfg.valvetrain.architecture == ValvetrainType::RotaryPort {
                cfg.valvetrain.architecture = ValvetrainType::Dohc4V;
                cfg.valvetrain_type = Some(ValvetrainType::Dohc4V);
            }
            let c = if cur_cyls >= 2 && cur_cyls.is_multiple_of(2) {
                cur_cyls.min(12)
            } else {
                6
            };
            let half = (c / 2).max(1);
            cfg.banks = vec![
                BankConfig {
                    id: "b0".to_owned(),
                    angle_deg: -45.0,
                    bore_mm: avg_bore,
                    cyls: half,
                    rod_journal_offset_deg: None,
                },
                BankConfig {
                    id: "b1".to_owned(),
                    angle_deg: 45.0,
                    bore_mm: avg_bore,
                    cyls: half,
                    rod_journal_offset_deg: None,
                },
            ];
        }
        ArchStyle::Radial => switch_engine_layout(cfg, EngineLayout::Radial),
        ArchStyle::Rotary => switch_engine_layout(cfg, EngineLayout::Rotary),
    }
    sync_firing_order_after_cyl_change(cfg);
}

fn set_uniform_cylinder_count(cfg: &mut EngineConfig, count: usize) {
    let style = detect_arch_style(cfg);
    match style {
        ArchStyle::Rotary => {
            let r = cfg.rotary.get_or_insert_with(RotaryConfig::default);
            r.rotor_count = count.clamp(1, 6);
        }
        ArchStyle::Radial => {
            if let Some(b0) = cfg.banks.first_mut() {
                b0.cyls = count.clamp(3, 18);
            }
        }
        ArchStyle::Boxer | ArchStyle::VEngine => {
            let c = count.max(2);
            let half = (c / 2).max(1);
            if cfg.banks.len() >= 2 {
                cfg.banks[0].cyls = half;
                cfg.banks[1].cyls = c.saturating_sub(half).max(1);
            }
        }
        ArchStyle::Inline => {
            if let Some(b0) = cfg.banks.first_mut() {
                b0.cyls = count.clamp(1, 12);
            }
        }
    }
    sync_firing_order_after_cyl_change(cfg);
}

/// Tab 1: Mesin Dasar (`engine.json`).
pub(super) fn draw_tab_mesin_silinder(
    ui: &mut Ui,
    state: &mut EngineDesignerState,
    theme: &UiTheme,
) -> bool {
    let mut changed = false;
    let beginner = state.beginner_mode;
    let cfg = &mut state.draft_config;

    if beginner {
        guide_banner(
            ui,
            "Tips Pemula:",
            "Cukup pilih Bentuk Mesin, geser Bore / Stroke, dan Rasio Kompresi. Angka teknis seperti Throw, Chamber CC, dan Flywheel Inertia otomatis dihitung di panel kiri bawah.",
            theme,
        );
    }

    // 1. Quick Layout Presets (1-Klik)
    section_card(
        ui,
        "TATA LETAK CEPAT (1-KLIK)",
        Some("Mulai cepat dari konfigurasi mesin populer (1 hingga 60 silinder / rotary)."),
        theme,
        |ui| {
            let presets: [(&str, &str); 9] = [
                ("I1", "1-Silinder 250cc (Motor Trail/Komuter)"),
                ("I4", "Inline-4 2.0L DOHC"),
                ("V6", "V6 60° 3.0L Even-Fire"),
                ("V8", "V8 90° 5.7L Cross-Plane"),
                ("Boxer-4", "Boxer-4 180° 2.5L Flat-4"),
                ("W16", "W16 4-Bank 8.0L (16 Silinder)"),
                ("Radial-5", "Radial 5-Silinder Master-Slave"),
                ("60-Cyl", "W60 6-Bank 30.0L Ekstrem (60 Silinder)"),
                ("Rotary", "Wankel 2-Rotor 1.3L Peripheral Port"),
            ];
            let items: Vec<(&str, bool, Color32, &str)> = presets
                .iter()
                .map(|&(lbl, tip)| {
                    let active = is_quick_preset_active(cfg, lbl);
                    (lbl, active, theme.accent_color(), tip)
                })
                .collect();

            if let Some(idx) = choice_grid(ui, 3, &items, theme) {
                apply_quick_layout_preset(cfg, presets[idx].0);
                changed = true;
            }
        },
    );

    // 2. Shape & Cylinder Count (Beginner-friendly visual cards)
    section_card(
        ui,
        "BENTUK & JUMLAH SILINDER",
        Some("Pilih arsitektur mesin & jumlah silinder atau rotor."),
        theme,
        |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Nama Mesin")
                        .font(UiTheme::font_body(11.5))
                        .color(theme.fg_color()),
                );
                let resp = ui.add(
                    TextEdit::singleline(&mut cfg.name)
                        .desired_width(ui.available_width())
                        .font(UiTheme::font_mono(11.5)),
                );
                if resp.changed() {
                    changed = true;
                }
            });

            let cur_arch = detect_arch_style(cfg);
            let arch_cards = [
                (
                    "Inline (Segaris)",
                    "Halus, umum di motor & mobil",
                    cur_arch == ArchStyle::Inline,
                    theme.accent_color(),
                ),
                (
                    "Boxer (Flat 180°)",
                    "Gravitasi rendah, rumble khas",
                    cur_arch == ArchStyle::Boxer,
                    theme.accent_color(),
                ),
                (
                    "V-Engine",
                    "Kompak & bertenaga (V2–V12)",
                    cur_arch == ArchStyle::VEngine,
                    theme.accent_color(),
                ),
                (
                    "Rotary Wankel",
                    "Tanpa piston, putaran tinggi",
                    cur_arch == ArchStyle::Rotary,
                    theme.pink_color(),
                ),
            ];
            if let Some(idx) = preset_card_grid(ui, 2, &arch_cards, theme) {
                let target = [
                    ArchStyle::Inline,
                    ArchStyle::Boxer,
                    ArchStyle::VEngine,
                    ArchStyle::Rotary,
                ][idx];
                apply_arch_style(cfg, target);
                changed = true;
            }

            let radial_item = [(
                "Radial Bintang (Master-Slave Rod)",
                cur_arch == ArchStyle::Radial,
                theme.orange_color(),
                "Silinder melingkar 360° dengan sistem Master-Slave Rod",
            )];
            if choice_grid(ui, 1, &radial_item, theme).is_some() {
                apply_arch_style(cfg, ArchStyle::Radial);
                changed = true;
            }

            let cyl_opts: &[usize] = match cur_arch {
                ArchStyle::Rotary => &[1, 2, 3],
                ArchStyle::Radial => &[5, 7, 9],
                ArchStyle::Boxer | ArchStyle::VEngine => &[2, 4, 6, 8],
                ArchStyle::Inline => &[1, 2, 4, 6],
            };
            let total_c = cfg.total_cylinders();
            let cyl_items: Vec<(String, bool, Color32, &'static str)> = cyl_opts
                .iter()
                .map(|&n| {
                    let lbl = if cur_arch == ArchStyle::Rotary {
                        format!("{n} Rotor")
                    } else {
                        format!("{n} Silinder")
                    };
                    (lbl, total_c == n, theme.green_color(), "Ubah jumlah unit aktif")
                })
                .collect();
            let cyl_refs: Vec<(&str, bool, Color32, &str)> = cyl_items
                .iter()
                .map(|(s, a, c, t)| (s.as_str(), *a, *c, *t))
                .collect();
            if let Some(idx) = choice_grid(ui, cyl_opts.len().min(4), &cyl_refs, theme) {
                set_uniform_cylinder_count(cfg, cyl_opts[idx]);
                changed = true;
            }
        },
    );

    // 3. Core Geometry & RPM Limits (Auto-Derived Active)
    section_card(
        ui,
        "UKURAN UTAMA & BATAS PUTARAN",
        Some("Bore, Stroke & Rasio Kompresi otomatis menghitung kapasitas dan ruang bakar."),
        theme,
        |ui| {
            let derived = cfg.auto_physics();

            if cfg.layout != EngineLayout::Rotary && !cfg.banks.is_empty() {
                let mut uniform_bore = cfg.banks.iter().map(|b| b.bore_mm).sum::<f64>()
                    / (cfg.banks.len().max(1) as f64);
                if slider_f64_row(
                    ui,
                    "Diameter Piston (Bore)",
                    "Makin besar = kapasitas (cc) naik & nafas putaran atas lebih lega.",
                    &mut uniform_bore,
                    32.0..=150.0,
                    0.5,
                    "mm",
                    1,
                    theme,
                ) {
                    for bank in &mut cfg.banks {
                        bank.bore_mm = uniform_bore;
                    }
                    changed = true;
                }
            }

            if slider_f64_row(
                ui,
                "Langkah Piston (Stroke)",
                "Jarak gerak piston TDC–BDC. Pendek = RPM tinggi; panjang = torsi besar.",
                &mut cfg.stroke_mm,
                15.0..=200.0,
                0.5,
                "mm",
                1,
                theme,
            ) {
                changed = true;
            }

            let mut target_cr = derived.compression_ratio;
            if slider_f64_row(
                ui,
                "Rasio Kompresi (CR)",
                &format!(
                    "Otomatis mengatur volume ruang bakar ({:.1} cc).",
                    cfg.chamber_cc
                ),
                &mut target_cr,
                6.0..=16.5,
                0.1,
                ":1",
                1,
                theme,
            ) {
                cfg.chamber_cc = cfg.chamber_cc_from_compression_ratio(target_cr);
                changed = true;
            }

            if slider_f64_row(
                ui,
                "Batas Putaran (Redline)",
                "Frekuensi simulasi & batas rev limiter otomatis mengikuti redline.",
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

            let max_idle = (cfg.redline_rpm * 0.55).clamp(800.0, 3500.0);
            if slider_f64_row(
                ui,
                "Putaran Langsam (Idle)",
                "Target putaran mesin saat throttle 0%.",
                &mut cfg.idle_rpm,
                450.0..=max_idle,
                25.0,
                "RPM",
                0,
                theme,
            ) {
                changed = true;
            }
        },
    );

    // 4. Layout-specific geometry (Rotary / Radial)
    if cfg.layout == EngineLayout::Rotary {
        let mut rotor_count_changed = false;
        let rotary = cfg.rotary.get_or_insert_with(RotaryConfig::default);
        section_card(
            ui,
            "KONFIGURASI ROTARY WANKEL",
            Some("Geometri housing epitrokoid & tipe porting ruang bakar."),
            theme,
            |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Jumlah Rotor")
                            .font(UiTheme::font_body(11.5))
                            .color(theme.fg_color()),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let mut rotors = rotary.rotor_count.clamp(1, 6);
                        if ui
                            .add(egui::DragValue::new(&mut rotors).range(1..=6).suffix(" rotor"))
                            .changed()
                        {
                            rotary.rotor_count = rotors;
                            rotor_count_changed = true;
                            changed = true;
                        }
                    });
                });
                if slider_f64_row(
                    ui,
                    "Eksentrisitas (e)",
                    "Offset poros eksentrik penggerak rotor.",
                    &mut rotary.eccentricity_mm,
                    5.0..=35.0,
                    0.5,
                    "mm",
                    1,
                    theme,
                ) {
                    changed = true;
                }
                if slider_f64_row(
                    ui,
                    "Radius Pembangkit (R)",
                    "Menentukan ukuran housing & swept volume per rotor.",
                    &mut rotary.generating_radius_mm,
                    50.0..=180.0,
                    1.0,
                    "mm",
                    1,
                    theme,
                ) {
                    changed = true;
                }
                if slider_f64_row(
                    ui,
                    "Lebar Rotor",
                    "Ketebalan aksial housing rotor.",
                    &mut rotary.rotor_width_mm,
                    30.0..=150.0,
                    1.0,
                    "mm",
                    1,
                    theme,
                ) {
                    changed = true;
                }

                ui.label(
                    RichText::new("Jenis Porting Rotary")
                        .font(UiTheme::font_body(11.0))
                        .color(theme.dim_on_surface2_color()),
                );
                let port_items = [
                    (
                        "Side Port (Harian)",
                        rotary.porting == RotaryPorting::SidePort,
                        theme.green_color(),
                        "Overlap rendah, idle halus dan torsi bawah terjaga",
                    ),
                    (
                        "Peripheral Port (Balap)",
                        rotary.porting == RotaryPorting::PeripheralPort,
                        theme.orange_color(),
                        "Aliran besar RPM tinggi dengan karakter suara brap-brap khas",
                    ),
                ];
                if let Some(idx) = choice_grid(ui, 2, &port_items, theme) {
                    rotary.porting = if idx == 0 {
                        RotaryPorting::SidePort
                    } else {
                        RotaryPorting::PeripheralPort
                    };
                    changed = true;
                }
            },
        );
        if rotor_count_changed {
            sync_firing_order_after_cyl_change(cfg);
        }
    } else if cfg.layout == EngineLayout::Radial {
        let total_c = cfg.total_cylinders().max(1);
        let radial = cfg.radial.get_or_insert(RadialConfig {
            master_rod_cyl: 0,
            link_pin_radius_mm: 32.0,
        });
        let max_idx = total_c.saturating_sub(1);
        if radial.master_rod_cyl > max_idx {
            radial.master_rod_cyl = max_idx;
        }
        section_card(
            ui,
            "KONFIGURASI RADIAL MASTER-SLAVE",
            Some("Satu master rod terhubung ke kruk as; silinder lain terhubung via link-pin."),
            theme,
            |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("Silinder Master Rod")
                            .font(UiTheme::font_body(11.5))
                            .color(theme.fg_color()),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let mut m = radial.master_rod_cyl.min(max_idx);
                        if ui
                            .add(egui::DragValue::new(&mut m).range(0..=max_idx).prefix("#"))
                            .changed()
                        {
                            radial.master_rod_cyl = m;
                            changed = true;
                        }
                    });
                });
                if slider_f64_row(
                    ui,
                    "Radius Pin Link",
                    "Jarak pin sambungan slave rod pada kepala master rod.",
                    &mut radial.link_pin_radius_mm,
                    8.0..=80.0,
                    0.5,
                    "mm",
                    1,
                    theme,
                ) {
                    changed = true;
                }
            },
        );
    }

    // 5. TUNER MODE ONLY: Mechanical Overrides, Crank Plane, Multi-Bank Manager, Firing Order
    if !beginner {
        let derived = cfg.auto_physics();
        tuner_section_card(
            ui,
            "PENYETELAN MEKANIK, FLYWHEEL & IDLE ECU",
            Some("Override manual rod, flywheel, gesekan, celah throttle idle & crank plane."),
            theme,
            |ui| {
                if slider_f64_row(
                    ui,
                    "Volume Ruang Bakar Langsung",
                    "Atur volume clearance chamber secara langsung (cc).",
                    &mut cfg.chamber_cc,
                    3.0..=250.0,
                    0.5,
                    "cc",
                    1,
                    theme,
                ) {
                    changed = true;
                }

                let mut rod_opt = cfg.overrides.as_ref().and_then(|o| o.rod_length_mm);
                if optional_slider_f64_row(
                    ui,
                    "Panjang Conrod (rod_length_mm)",
                    "Mempengaruhi rasio rod/stroke & sudut dorong dinding piston.",
                    &mut rod_opt,
                    derived.rod_length_m * 1000.0,
                    60.0..=260.0,
                    0.5,
                    "mm",
                    1,
                    theme,
                ) {
                    if rod_opt.is_some() {
                        cfg.overrides.get_or_insert_with(Default::default).rod_length_mm = rod_opt;
                    } else if let Some(ref mut ov) = cfg.overrides {
                        ov.rod_length_mm = None;
                    }
                    changed = true;
                }

                let est_fw_kg = (derived.flywheel_inertia_kg_m2 / (0.5 * 0.14 * 0.14)).clamp(0.8, 25.0);
                if optional_slider_f64_row(
                    ui,
                    "Berat Flywheel (flywheel_mass_kg)",
                    "Ringan = respon blip gas lebih liar; berat = idle lebih stabil.",
                    &mut cfg.flywheel_mass_kg,
                    est_fw_kg,
                    0.5..=25.0,
                    0.1,
                    "kg",
                    1,
                    theme,
                ) {
                    changed = true;
                }

                if optional_slider_f64_row(
                    ui,
                    "Inersia Flywheel Override",
                    "Atur momen inersia rotasi flywheel secara langsung (kg·m²).",
                    &mut cfg.flywheel_inertia,
                    derived.crank_flywheel_inertia,
                    0.005..=2.500,
                    0.005,
                    "kg·m²",
                    3,
                    theme,
                ) {
                    changed = true;
                }

                if optional_slider_f64_row(
                    ui,
                    "Skala Gesekan Internal (friction_scale)",
                    "Pengali gesekan piston, ring & bearing (1.0 = standar).",
                    &mut cfg.friction_scale,
                    derived.friction_scale,
                    0.20..=3.00,
                    0.02,
                    "x",
                    2,
                    theme,
                ) {
                    changed = true;
                }

                let mut idle_plate_pct = cfg.idle_throttle_plate.map(|v| v * 100.0);
                if optional_slider_f64_row(
                    ui,
                    "Celah Throttle Idle (idle_throttle_plate)",
                    "Bukaan pelat kupu-kupu saat TPS 0% (%).",
                    &mut idle_plate_pct,
                    derived.idle_throttle_plate * 100.0,
                    0.1..=12.0,
                    0.05,
                    "%",
                    2,
                    theme,
                ) {
                    cfg.idle_throttle_plate = idle_plate_pct.map(|p| (p * 0.01).clamp(0.001, 1.0));
                    changed = true;
                }

                if optional_slider_f64_row(
                    ui,
                    "Target Idle RPM Override",
                    "Target RPM untuk stabilizer katup udara idle (IAC).",
                    &mut cfg.target_idle_rpm,
                    derived.target_idle_rpm,
                    350.0..=3500.0,
                    25.0,
                    "RPM",
                    0,
                    theme,
                ) {
                    changed = true;
                }

                ui.label(
                    RichText::new("Profil Idle (idle_profile)")
                        .font(UiTheme::font_body(11.0))
                        .color(theme.dim_on_surface2_color()),
                );
                let cur_prof = cfg.idle_profile.as_deref().unwrap_or("");
                let prof_opts = [
                    ("Auto", "", theme.dim_on_surface2_color()),
                    ("smooth", "smooth", theme.green_color()),
                    ("rumble", "rumble", theme.orange_color()),
                    ("choppy", "choppy", theme.red_color()),
                    ("brap", "brap", theme.pink_color()),
                ];
                let p_items: Vec<(&str, bool, Color32, &str)> = prof_opts
                    .iter()
                    .map(|&(lbl, val, col)| {
                        let active = if val.is_empty() {
                            cfg.idle_profile.is_none()
                        } else {
                            cur_prof.eq_ignore_ascii_case(val)
                        };
                        (lbl, active, col, "Tag profil idle yang disimpan ke ignition.json")
                    })
                    .collect();
                if let Some(idx) = choice_grid(ui, 3, &p_items, theme) {
                    let chosen = prof_opts[idx].1;
                    cfg.idle_profile = if chosen.is_empty() {
                        None
                    } else {
                        Some(chosen.to_owned())
                    };
                    changed = true;
                }

                ui.separator();
                ui.label(
                    RichText::new("Sudut Kruk As (Crank Plane)")
                        .font(UiTheme::font_body(11.0))
                        .color(theme.dim_on_surface2_color()),
                );
                match cfg.layout {
                    EngineLayout::Piston => {
                        let cp_items = [
                            (
                                "Even-Fire",
                                cfg.crank_plane == CrankPlane::EvenFire,
                                theme.accent_color(),
                                "Interval pengapian rata dan seimbang",
                            ),
                            (
                                "Flat-Plane",
                                cfg.crank_plane == CrankPlane::FlatPlane,
                                theme.accent_color(),
                                "Pin kruk 180° — respons gas tajam & lengking tinggi",
                            ),
                            (
                                "Cross-Plane",
                                cfg.crank_plane == CrankPlane::CrossPlane,
                                theme.orange_color(),
                                "Pin kruk 90° — suara gemuruh V8 / R1 Crossplane khas",
                            ),
                        ];
                        if let Some(idx) = choice_grid(ui, 3, &cp_items, theme) {
                            cfg.crank_plane = [
                                CrankPlane::EvenFire,
                                CrankPlane::FlatPlane,
                                CrankPlane::CrossPlane,
                            ][idx];
                            changed = true;
                        }
                    }
                    EngineLayout::Radial => {
                        let cp_items = [
                            (
                                "Radial Master",
                                cfg.crank_plane == CrankPlane::RadialMaster,
                                theme.orange_color(),
                                "Semua link-rod mengikuti pin master radial",
                            ),
                            (
                                "Even-Fire",
                                cfg.crank_plane == CrankPlane::EvenFire,
                                theme.accent_color(),
                                "Jarak pengapian merata di seluruh silinder radial",
                            ),
                        ];
                        if let Some(idx) = choice_grid(ui, 2, &cp_items, theme) {
                            cfg.crank_plane = [CrankPlane::RadialMaster, CrankPlane::EvenFire][idx];
                            changed = true;
                        }
                    }
                    EngineLayout::Rotary => {
                        info_box(
                            ui,
                            "Poros Eksentrik Rotary 2:3 aktif otomatis.",
                            theme.pink_color(),
                            theme,
                        );
                    }
                }
            },
        );

        if cfg.layout != EngineLayout::Rotary {
            let total_cyls = cfg.total_cylinders();
            let mut cyl_count_mutated = false;
            tuner_section_card(
                ui,
                &format!("BANK SILINDER MULTI-BANK ({total_cyls} SILINDER)"),
                Some("Tambah/hapus bank bebas (Inline, V, Boxer, W16, hingga 64 silinder)."),
                theme,
                |ui| {
                    ui.horizontal(|ui| {
                        if flat_btn(ui, "+ TAMBAH BANK", false, theme.accent_color(), theme)
                            .on_hover_text("Tambahkan bank silinder baru")
                            .clicked()
                        {
                            let next_idx = next_unique_bank_index(&cfg.banks);
                            let default_bore = cfg.banks.first().map(|b| b.bore_mm).unwrap_or(86.0);
                            let angle = if cfg.banks.len().is_multiple_of(2) {
                                35.0
                            } else {
                                -35.0
                            };
                            cfg.banks.push(BankConfig {
                                id: format!("b{next_idx}"),
                                angle_deg: angle,
                                bore_mm: default_bore,
                                cyls: 1,
                                rod_journal_offset_deg: None,
                            });
                            cyl_count_mutated = true;
                            changed = true;
                        }
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            let col = if total_cyls > sim_core::MAX_CYLS {
                                theme.orange_color()
                            } else {
                                theme.accent_color()
                            };
                            ui.label(
                                RichText::new(format!("{} BANK · {} SIL", cfg.banks.len(), total_cyls))
                                    .font(UiTheme::font_mono_bold(10.5))
                                    .color(col),
                            );
                        });
                    });

                    if total_cyls > sim_core::MAX_CYLS {
                        warning_box(
                            ui,
                            "Batas Kernel Real-Time",
                            "Simulasi fisik membatasi maksimal 64 silinder aktif secara paralel.",
                            theme.orange_color(),
                            theme,
                        );
                    }

                    let bank_len = cfg.banks.len();
                    let mut remove_idx: Option<usize> = None;
                    for (idx, bank) in cfg.banks.iter_mut().enumerate() {
                        egui::Frame::NONE
                            .fill(theme.bg_color())
                            .stroke(Stroke::new(1.0, theme.border_soft_color()))
                            .corner_radius(theme.rounding())
                            .inner_margin(egui::Margin::same(7))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    ui.label(
                                        RichText::new(format!("Bank {} ({})", idx + 1, bank.id))
                                            .font(UiTheme::font_display(11.0))
                                            .color(theme.accent_color()),
                                    );
                                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                        ui.add_enabled_ui(bank_len > 1, |ui| {
                                            if flat_btn(ui, "Hapus", false, theme.red_color(), theme)
                                                .clicked()
                                            {
                                                remove_idx = Some(idx);
                                            }
                                        });
                                    });
                                });

                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 6.0;
                                    ui.label(
                                        RichText::new("Sil")
                                            .font(UiTheme::font_mono(10.0))
                                            .color(theme.fg_dim_color()),
                                    );
                                    let mut c = bank.cyls.clamp(1, 64);
                                    if ui
                                        .add(egui::DragValue::new(&mut c).range(1..=64))
                                        .changed()
                                    {
                                        bank.cyls = c;
                                        cyl_count_mutated = true;
                                        changed = true;
                                    }

                                    if drag_f64_compact(
                                        ui,
                                        "Bore",
                                        &mut bank.bore_mm,
                                        20.0..=180.0,
                                        0.2,
                                        "mm",
                                        1,
                                        theme,
                                    ) {
                                        changed = true;
                                    }

                                    if drag_f64_compact(
                                        ui,
                                        "Sudut",
                                        &mut bank.angle_deg,
                                        -180.0..=180.0,
                                        0.5,
                                        "°",
                                        1,
                                        theme,
                                    ) {
                                        changed = true;
                                    }
                                });

                                ui.horizontal(|ui| {
                                    let mut has_off = bank.rod_journal_offset_deg.is_some();
                                    if ui
                                        .checkbox(
                                            &mut has_off,
                                            RichText::new("Offset Pin Kruk")
                                                .font(UiTheme::font_body(10.5))
                                                .color(theme.fg_dim_color()),
                                        )
                                        .on_hover_text("Pisahkan sudut pin connecting rod untuk V-angle ganjil")
                                        .changed()
                                    {
                                        bank.rod_journal_offset_deg =
                                            if has_off { Some(0.0) } else { None };
                                        changed = true;
                                    }
                                    if let Some(ref mut off) = bank.rod_journal_offset_deg
                                        && ui
                                            .add(
                                                egui::DragValue::new(off)
                                                    .range(-180.0..=180.0)
                                                    .speed(0.5)
                                                    .suffix("°"),
                                            )
                                            .changed()
                                    {
                                        changed = true;
                                    }
                                });
                            });
                    }

                    if let Some(rm) = remove_idx
                        && cfg.banks.len() > 1
                    {
                        cfg.banks.remove(rm);
                        cyl_count_mutated = true;
                        changed = true;
                    }
                },
            );
            if cyl_count_mutated {
                sync_firing_order_after_cyl_change(cfg);
                let max_idx = cfg.total_cylinders().saturating_sub(1);
                if cfg.layout == EngineLayout::Radial
                    && let Some(ref mut radial) = cfg.radial
                {
                    radial.master_rod_cyl = radial.master_rod_cyl.min(max_idx);
                }
            }
        }

        tuner_section_card(
            ui,
            "URUTAN PENGAPIAN (FIRING ORDER)",
            Some("Urutan penyalaan 0-based dipisah koma (mis. 0, 2, 3, 1). Kosong = otomatis."),
            theme,
            |ui| {
                let total_c = cfg.total_cylinders().max(1);
                let fo_id = Id::unique("designer_firing_order_buf");
                let mut buf = ui
                    .ctx()
                    .data(|d| d.get_temp::<FiringOrderEditBuffer>(fo_id).unwrap_or_default());

                if buf.synced_order != cfg.firing_order {
                    buf.synced_order = cfg.firing_order.clone();
                    buf.text = format_firing_order(cfg.firing_order.as_deref());
                    buf.parse_error = None;
                }

                ui.horizontal(|ui| {
                    if flat_btn(ui, "AUTO-GENERATE", false, theme.green_color(), theme)
                        .on_hover_text("Buat urutan pengapian seimbang untuk semua bank & silinder")
                        .clicked()
                    {
                        let generated = generate_balanced_firing_order(cfg);
                        cfg.firing_order = Some(generated.clone());
                        buf.synced_order = Some(generated.clone());
                        buf.text = format_firing_order(Some(&generated));
                        buf.parse_error = None;
                        changed = true;
                    }
                    if flat_btn(
                        ui,
                        "KOSONGKAN (AUTO)",
                        false,
                        theme.dim_on_surface2_color(),
                        theme,
                    )
                    .on_hover_text("Serahkan penjadwalan fase 4-tak otomatis ke solver fisika")
                    .clicked()
                    {
                        cfg.firing_order = None;
                        buf.synced_order = None;
                        buf.text.clear();
                        buf.parse_error = None;
                        changed = true;
                    }
                });

                let resp = ui.add(
                    TextEdit::singleline(&mut buf.text)
                        .desired_width(ui.available_width())
                        .hint_text("Contoh: 0, 2, 3, 1")
                        .font(UiTheme::font_mono(11.0)),
                );
                if resp.changed() {
                    match parse_firing_order(&buf.text, total_c) {
                        Ok(parsed) => {
                            cfg.firing_order = parsed.clone();
                            buf.synced_order = parsed;
                            buf.parse_error = None;
                            changed = true;
                        }
                        Err(err) => {
                            buf.parse_error = Some(err);
                        }
                    }
                }

                if let Some(ref err) = buf.parse_error {
                    info_box(ui, err, theme.red_color(), theme);
                } else {
                    let preview = match cfg.firing_order.as_ref() {
                        Some(v) if v.len() > 16 => {
                            format!("Aktif: {} indeks (0..{})", v.len(), total_c - 1)
                        }
                        Some(v) => format!("Aktif: {:?}", v),
                        None => format!("Mode Otomatis Seimbang ({total_c} silinder)"),
                    };
                    ui.label(
                        RichText::new(preview)
                            .font(UiTheme::font_mono(10.0))
                            .color(theme.dim_on_surface2_color()),
                    );
                }

                ui.ctx().data_mut(|d| d.insert_temp(fo_id, buf));
            },
        );
    }

    changed
}

/// Tab 2: Kepala & Klep (`parts/head.json · parts/camshaft.json`).
pub(super) fn draw_tab_kepala_valve(
    ui: &mut Ui,
    state: &mut EngineDesignerState,
    theme: &UiTheme,
    cam_profiles: &[CamProfileEntry],
    head_flows: &[HeadFlowCurve],
) -> bool {
    let mut changed = false;
    let beginner = state.beginner_mode;
    let cfg = &mut state.draft_config;
    let derived = cfg.auto_physics();
    let is_rotary = cfg.layout == EngineLayout::Rotary;

    if beginner {
        guide_banner(
            ui,
            "Tips Pemula:",
            "Pilih tipe SOHC atau DOHC dan atur profil cam. LSA kecil (104°–108°) menghasilkan suara idle pincang (choppy); VTEC/VVA memberi torsi bawah plus tenaga putaran atas.",
            theme,
        );
    }

    // 1. Valvetrain Architecture selector
    section_card(
        ui,
        "ARSITEKTUR KEPALA SILINDER (VALVETRAIN)",
        Some("Menentukan jumlah katup, inersia rocker arm, aliran udara, dan batas valve float."),
        theme,
        |ui| {
            let arch = cfg.effective_valvetrain_type();
            let arch_items = [
                (
                    "SOHC 2V",
                    ValvetrainType::Sohc2V,
                    !is_rotary,
                    theme.orange_color(),
                    "1 Intake + 1 Exhaust/silinder. Torsi bawah kuat, valve float lebih rendah.",
                ),
                (
                    "SOHC 4V",
                    ValvetrainType::Sohc4V,
                    !is_rotary,
                    theme.accent_color(),
                    "2 Intake + 2 Exhaust dengan 1 noken as. Mendukung VVA/VTEC, Dual VVT terkunci.",
                ),
                (
                    "DOHC 4V",
                    ValvetrainType::Dohc4V,
                    !is_rotary,
                    theme.green_color(),
                    "2 noken as terpisah, 4 katup. RPM tertinggi & mendukung penuh Dual VVT.",
                ),
                (
                    "Rotary Port",
                    ValvetrainType::RotaryPort,
                    is_rotary,
                    theme.pink_color(),
                    "Tanpa katup mekanis — aliran langsung lewat porting housing Wankel.",
                ),
            ];
            let spacing = 5.0_f32;
            let btn_w = ((ui.available_width() - spacing) / 2.0).floor().max(44.0);
            for chunk in arch_items.chunks(2) {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = spacing;
                    for &(label, variant, enabled, active_col, tip) in chunk {
                        let active = arch == variant;
                        let fill = if active {
                            crate::theme::lerp_color(theme.bg_color(), active_col, 0.18)
                        } else {
                            theme.bg_color()
                        };
                        let stroke_col = if active {
                            active_col
                        } else {
                            theme.border_soft_color()
                        };
                        let text_col = if !enabled {
                            theme.dim_on_surface2_color()
                        } else if active {
                            if crate::theme::wcag_contrast_ratio(active_col, fill) >= 4.5 {
                                active_col
                            } else {
                                theme.fg_color()
                            }
                        } else {
                            theme.fg_color()
                        };
                        ui.add_enabled_ui(enabled, |ui| {
                            if ui
                                .add_sized(
                                    egui::Vec2::new(btn_w, 28.0),
                                    egui::Button::new(
                                        RichText::new(label)
                                            .font(UiTheme::font_body(10.5))
                                            .color(text_col),
                                    )
                                    .fill(fill)
                                    .stroke(Stroke::new(1.0, stroke_col))
                                    .corner_radius(theme.rounding()),
                                )
                                .on_hover_text(tip)
                                .clicked()
                            {
                                cfg.valvetrain.architecture = variant;
                                cfg.valvetrain_type = Some(variant);
                                if variant != ValvetrainType::Dohc4V {
                                    cfg.valvetrain.dual_vvt_enabled = false;
                                }
                                changed = true;
                            }
                        });
                    }
                });
            }

            let float_note = if is_rotary {
                "Mesin Rotary tidak memiliki pegas katup (bebas valve float mekanis)."
            } else {
                match arch {
                    ValvetrainType::Sohc2V => {
                        "SOHC 2V: 1 katup in/ex besar, kecepatan aliran rendah kuat, tanpa Dual VVT."
                    }
                    ValvetrainType::Sohc4V => {
                        "SOHC 4V: 4 katup digerakkan 1 camshaft, efisien & siap VVA/VTEC."
                    }
                    ValvetrainType::Dohc4V => {
                        "DOHC 4V: Noken as terpisah membuka kontrol penuh Dual VVT & putaran tinggi."
                    }
                    ValvetrainType::RotaryPort => "Mode Rotary Port: membuka fase porting eksentrik.",
                }
            };
            info_box(
                ui,
                &format!(
                    "{float_note} Estimasi Valve Float: {:.0} RPM.",
                    derived.valve_float_rpm
                ),
                theme.accent_color(),
                theme,
            );
        },
    );

    // 2. Quick Cam Profile Selector from cam_profiles
    if !cam_profiles.is_empty() {
        section_card(
            ui,
            "PRESET PROFIL CAM (PUSTAKA PART)",
            Some("Pilih profil noken as siap pakai untuk langsung mengisi durasi, lift & LSA."),
            theme,
            |ui| {
                let selected_id = Id::unique("designer_cam_preset_idx");
                let mut cur_idx = ui
                    .ctx()
                    .data(|d| d.get_temp::<usize>(selected_id).unwrap_or(0))
                    .min(cam_profiles.len().saturating_sub(1));

                let cur_label = &cam_profiles[cur_idx].name;
                egui::ComboBox::from_id_salt("designer_cam_profile_combo")
                    .width((ui.available_width() - 8.0).max(120.0))
                    .selected_text(RichText::new(cur_label).font(UiTheme::font_mono(10.5)))
                    .show_ui(ui, |ui| {
                        for (idx, p) in cam_profiles.iter().enumerate() {
                            let tag = match p.architecture {
                                ValvetrainType::Sohc2V => "[SOHC 2V]",
                                ValvetrainType::Sohc4V => "[SOHC 4V]",
                                ValvetrainType::Dohc4V => "[DOHC 4V]",
                                ValvetrainType::RotaryPort => "[ROTARY]",
                            };
                            let text = format!("{tag} {}", p.name);
                            if ui.selectable_label(idx == cur_idx, text).clicked() {
                                cur_idx = idx;
                                apply_cam_profile(cfg, p);
                                changed = true;
                            }
                        }
                    });

                let p = &cam_profiles[cur_idx];
                ui.label(
                    RichText::new(format!(
                        "In {:.0}°/{:.1}mm · Ex {:.0}°/{:.1}mm · LSA {:.1}°",
                        p.intake_duration_deg,
                        p.intake_lift_mm,
                        p.exhaust_duration_deg,
                        p.exhaust_lift_mm,
                        p.lsa_deg
                    ))
                    .font(UiTheme::font_mono(10.0))
                    .color(theme.dim_on_surface2_color()),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if flat_btn(ui, "TERAPKAN PROFIL", false, theme.green_color(), theme).clicked() {
                        apply_cam_profile(cfg, p);
                        changed = true;
                    }
                });

                ui.ctx().data_mut(|d| d.insert_temp(selected_id, cur_idx));
            },
        );
    }

    // 3. Cam Mode (Standard vs VTEC/VVA)
    section_card(
        ui,
        "MODE CAM & VTEC / VVA",
        Some("Atur transisi profil tinggi VTEC/VVA di RPM menengah-atas."),
        theme,
        |ui| {
            let vt = &mut cfg.valvetrain;
            let mode_items = [
                (
                    "Standard (1 Profil)",
                    vt.mode == CamMode::Standard,
                    theme.accent_color(),
                    "Satu profil cam tetap di seluruh rentang RPM",
                ),
                (
                    "VTEC / VVA (2 Profil)",
                    vt.mode == CamMode::VtecVva,
                    theme.orange_color(),
                    "Profil rendah torsi bawah + profil tinggi aktif saat RPM crossover",
                ),
            ];
            if let Some(idx) = choice_grid(ui, 2, &mode_items, theme) {
                vt.mode = if idx == 0 {
                    CamMode::Standard
                } else {
                    CamMode::VtecVva
                };
                changed = true;
            }

            if vt.mode == CamMode::VtecVva {
                if !matches!(
                    vt.architecture,
                    ValvetrainType::Sohc4V | ValvetrainType::Dohc4V
                ) {
                    warning_box(
                        ui,
                        "Catatan Arsitektur VTEC/VVA",
                        "Crossover hidrolik VTEC/VVA aktif pada arsitektur SOHC 4V atau DOHC 4V.",
                        theme.orange_color(),
                        theme,
                    );
                }
                if slider_f64_row(
                    ui,
                    "RPM Aktif VTEC / VVA",
                    "Batas putaran saat cam berpindah ke profil agresif.",
                    &mut vt.vtec_rpm,
                    2000.0..=16000.0,
                    100.0,
                    "RPM",
                    0,
                    theme,
                ) {
                    changed = true;
                }
            }
        },
    );

    // 4. Duration / Lift / LSA + `Samakan Intake & Exhaust`
    section_card(
        ui,
        "DURASI, LIFT & LSA NOKEN AS",
        Some("Durasi besar menghasilkan idle agresif (lope) dan tenaga di putaran tinggi."),
        theme,
        |ui| {
            let mut linked_now = cfg.effective_link_intake_exhaust();
            let link_label_col = if linked_now {
                theme.accent_color()
            } else {
                theme.fg_color()
            };
            if ui
                .checkbox(
                    &mut linked_now,
                    RichText::new("Samakan Intake & Exhaust")
                        .font(UiTheme::font_display(11.5))
                        .color(link_label_col),
                )
                .on_hover_text("Kunci profil Exhaust agar identik dengan Intake, atau matikan untuk Split-Pattern (Turbo/Race)")
                .changed()
            {
                cfg.valvetrain.link_intake_exhaust = linked_now;
                cfg.cam_pattern = Some(if linked_now { "single" } else { "split" }.to_owned());
                if linked_now {
                    cfg.valvetrain.exhaust_duration_deg = cfg.valvetrain.intake_duration_deg;
                    cfg.valvetrain.exhaust_lift_mm = cfg.valvetrain.intake_lift_mm;
                    cfg.valvetrain.exhaust_base_radius_mm = cfg.valvetrain.intake_base_radius_mm;
                }
                changed = true;
            }

            let vt = &mut cfg.valvetrain;
            if slider_f64_row(
                ui,
                "Durasi Intake",
                "Lama katup intake terbuka dalam derajat putaran kruk as.",
                &mut vt.intake_duration_deg,
                120.0..=340.0,
                1.0,
                "°",
                0,
                theme,
            ) {
                if linked_now {
                    vt.exhaust_duration_deg = vt.intake_duration_deg;
                }
                changed = true;
            }

            if slider_f64_row(
                ui,
                "Tinggi Bukaan (Lift) Intake",
                "Seberapa jauh katup intake membuka (mm).",
                &mut vt.intake_lift_mm,
                2.0..=22.0,
                0.1,
                "mm",
                1,
                theme,
            ) {
                if linked_now {
                    vt.exhaust_lift_mm = vt.intake_lift_mm;
                }
                changed = true;
            }

            if !linked_now {
                ui.separator();
                ui.label(
                    RichText::new("Profil Exhaust (Split-Pattern Bebas)")
                        .font(UiTheme::font_body(10.5))
                        .color(theme.orange_color()),
                );
                if slider_f64_row(
                    ui,
                    "Durasi Exhaust",
                    "Durasi lebih panjang membantu pembuangan pada mesin Turbo.",
                    &mut vt.exhaust_duration_deg,
                    120.0..=340.0,
                    1.0,
                    "°",
                    0,
                    theme,
                ) {
                    changed = true;
                }
                if slider_f64_row(
                    ui,
                    "Tinggi Bukaan (Lift) Exhaust",
                    "Bukaan katup buang maksimal (mm).",
                    &mut vt.exhaust_lift_mm,
                    2.0..=22.0,
                    0.1,
                    "mm",
                    1,
                    theme,
                ) {
                    changed = true;
                }
            }

            ui.separator();
            if slider_f64_row(
                ui,
                "LSA (Lobe Separation Angle)",
                "LSA kecil (104°) = overlap besar & idle choppy; LSA besar (114°) = halus & ramah turbo.",
                &mut vt.lsa_deg,
                90.0..=130.0,
                0.5,
                "°",
                1,
                theme,
            ) {
                changed = true;
            }
        },
    );

    // 5. TUNER MODE ONLY: Dual VVT, Flow Attenuation, Base Radius, Thermal & Head Flow
    if !beginner {
        let vt = &mut cfg.valvetrain;
        let eff_arch = if is_rotary {
            ValvetrainType::RotaryPort
        } else {
            cfg.valvetrain_type.unwrap_or(vt.architecture)
        };
        let dual_vvt_supported = eff_arch == ValvetrainType::Dohc4V && !is_rotary;

        tuner_section_card(
            ui,
            "DUAL VVT & PORTING FLOW (MODE TUNER)",
            Some("Phase advance/retard noken as DOHC, pengali porting head & geometri base radius."),
            theme,
            |ui| {
                if !dual_vvt_supported {
                    info_box(
                        ui,
                        "Dual VVT dinonaktifkan pada SOHC 2V / SOHC 4V / Rotary karena intake dan exhaust tidak memakai dua noken as terpisah.",
                        theme.fg_dim_color(),
                        theme,
                    );
                }

                ui.add_enabled_ui(dual_vvt_supported, |ui| {
                    if ui
                        .checkbox(
                            &mut vt.dual_vvt_enabled,
                            RichText::new("Aktifkan Dual VVT (Phase Advance / Retard)")
                                .font(UiTheme::font_body(11.5)),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                });

                ui.add_enabled_ui(dual_vvt_supported && vt.dual_vvt_enabled, |ui| {
                    if slider_f64_row(
                        ui,
                        "Intake Cam Advance",
                        "Memajukan bukaan intake untuk mengisi silinder lebih awal.",
                        &mut vt.intake_cam_advance_deg,
                        -30.0..=30.0,
                        0.5,
                        "°",
                        1,
                        theme,
                    ) {
                        changed = true;
                    }
                    if slider_f64_row(
                        ui,
                        "Exhaust Cam Retard",
                        "Menunda penutupan exhaust untuk memperbesar efek scavenging.",
                        &mut vt.exhaust_cam_retard_deg,
                        -30.0..=30.0,
                        0.5,
                        "°",
                        1,
                        theme,
                    ) {
                        changed = true;
                    }
                });

                ui.separator();

                if slider_f64_row(
                    ui,
                    "Porting Flow Multiplier (flow_attenuation)",
                    "Pengali aliran head porting-polish (<1.0 = restriktif; >1.0 = porting CNC).",
                    &mut vt.flow_attenuation,
                    0.30..=2.00,
                    0.02,
                    "x",
                    2,
                    theme,
                ) {
                    changed = true;
                }

                if slider_f64_row(
                    ui,
                    "Base Radius Cam Intake",
                    "Radius lingkaran dasar lobe intake pada animasi 2D.",
                    &mut vt.intake_base_radius_mm,
                    8.0..=30.0,
                    0.5,
                    "mm",
                    1,
                    theme,
                ) {
                    if vt.link_intake_exhaust {
                        vt.exhaust_base_radius_mm = vt.intake_base_radius_mm;
                    }
                    changed = true;
                }

                ui.add_enabled_ui(!vt.link_intake_exhaust, |ui| {
                    if slider_f64_row(
                        ui,
                        "Base Radius Cam Exhaust",
                        "Radius dasar lobe exhaust pada animasi 2D.",
                        &mut vt.exhaust_base_radius_mm,
                        8.0..=30.0,
                        0.5,
                        "mm",
                        1,
                        theme,
                    ) {
                        changed = true;
                    }
                });

                if slider_f64_row(
                    ui,
                    "Suhu Blok Mesin",
                    "Suhu dinding ruang bakar untuk perpindahan panas gas.",
                    &mut vt.block_temperature_c,
                    40.0..=135.0,
                    1.0,
                    "°C",
                    0,
                    theme,
                ) {
                    changed = true;
                }
                if slider_f64_row(
                    ui,
                    "Koefisien Transfer Panas (HTC)",
                    "Laju kehilangan kalor gas pembakaran ke dinding silinder.",
                    &mut vt.heat_transfer_coefficient,
                    50.0..=450.0,
                    5.0,
                    "W/m²K",
                    0,
                    theme,
                ) {
                    changed = true;
                }

                let matching: Vec<&HeadFlowCurve> = head_flows
                    .iter()
                    .filter(|h| h.architecture == eff_arch)
                    .collect();

                ui.separator();
                ui.label(
                    RichText::new("Pratinjau Aliran Head (@ 28 inH2O)")
                        .font(UiTheme::font_display(11.0))
                        .color(theme.accent_color()),
                );

                if matching.is_empty() {
                    ui.label(
                        RichText::new("Tidak ada kurva head flow termuat untuk arsitektur ini.")
                            .font(UiTheme::font_mono(10.0))
                            .color(theme.dim_on_surface2_color()),
                    );
                } else {
                    let eff_ex_lift = if vt.link_intake_exhaust {
                        vt.intake_lift_mm
                    } else {
                        vt.exhaust_lift_mm
                    };
                    for curve in matching {
                        let in_cfm = interpolate_cfm(&curve.lift_mm, &curve.intake_cfm, vt.intake_lift_mm)
                            * vt.flow_attenuation;
                        let ex_cfm = interpolate_cfm(&curve.lift_mm, &curve.exhaust_cfm, eff_ex_lift)
                            * vt.flow_attenuation;
                        let peak_in = curve.intake_cfm.iter().copied().fold(0.0_f64, f64::max)
                            * vt.flow_attenuation;
                        let peak_ex = curve.exhaust_cfm.iter().copied().fold(0.0_f64, f64::max)
                            * vt.flow_attenuation;

                        egui::Frame::NONE
                            .fill(theme.bg_color())
                            .stroke(Stroke::new(1.0, theme.border_soft_color()))
                            .corner_radius(theme.rounding())
                            .inner_margin(egui::Margin::same(6))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    ui.label(
                                        RichText::new(&curve.id)
                                            .font(UiTheme::font_mono_bold(10.0))
                                            .color(theme.fg_color()),
                                    );
                                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                        ui.label(
                                            RichText::new(format!("Peak {:.0}/{:.0} SCFM", peak_in, peak_ex))
                                                .font(UiTheme::font_mono(9.5))
                                                .color(theme.fg_dim_color()),
                                        );
                                    });
                                });
                                ui.horizontal_wrapped(|ui| {
                                    ui.spacing_mut().item_spacing = egui::vec2(8.0, 2.0);
                                    ui.label(
                                        RichText::new(format!("Intake @ {:.1}mm: {:.1} SCFM", vt.intake_lift_mm, in_cfm))
                                            .font(UiTheme::font_mono(10.0))
                                            .color(theme.accent_color()),
                                    );
                                    ui.label(
                                        RichText::new(format!("Ex @ {:.1}mm: {:.1} SCFM", eff_ex_lift, ex_cfm))
                                            .font(UiTheme::font_mono(10.0))
                                            .color(theme.orange_color()),
                                    );
                                });
                            });
                    }
                }
            },
        );
    }

    changed
}

/// Tab 3: Turbo & Intake (`parts/intake.json`).
pub(super) fn draw_tab_induksi_turbo(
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
            "Pilih NA untuk hisap udara alami atau Turbo/Supercharger untuk tekanan boost. Panjang runner intake menentukan rentang RPM puncak torsi (gelombang Helmholtz).",
            theme,
        );
    }

    // 1. Induction Type Selector + Real-time Turbo/Exhaust warning
    section_card(
        ui,
        "SISTEM INDUKSI UDARA (FORCED INDUCTION)",
        Some("Atmosferik murni atau dorongan udara bertekanan (Turbo / Supercharger)."),
        theme,
        |ui| {
            let cur = cfg.induction.induction_type;
            let items = [
                (
                    "NA (Atmosferik)",
                    cur == InductionType::Na,
                    theme.green_color(),
                    "Hisap udara alami tanpa boost. Respons gas linear & suara intake murni.",
                ),
                (
                    "Single Turbo",
                    cur == InductionType::Turbo,
                    theme.accent_color(),
                    "1 turbin diputar gas buang knalpot. Tenaga besar dengan spool/lag.",
                ),
                (
                    "Twin-Turbo (Bi)",
                    cur == InductionType::TwinTurbo,
                    theme.accent_color(),
                    "2 turbo paralel/seimbang — spool lebih cepat & aliran udara ganda.",
                ),
                (
                    "Supercharger",
                    cur == InductionType::Supercharger,
                    theme.pink_color(),
                    "Diputar sabuk kruk as — 0 lag, ada beban parasitik mekanis.",
                ),
            ];
            let mut picked: Option<InductionType> = None;
            if let Some(idx) = choice_grid(ui, 2, &items, theme) {
                picked = Some(
                    [
                        InductionType::Na,
                        InductionType::Turbo,
                        InductionType::TwinTurbo,
                        InductionType::Supercharger,
                    ][idx],
                );
            }
            let twin_items = [(
                "Twincharged (Turbo + Supercharger)",
                cur == InductionType::Twincharged,
                theme.orange_color(),
                "Kombinasi Supercharger (torsi bawah) + Turbocharger (tenaga atas).",
            )];
            if choice_grid(ui, 1, &twin_items, theme).is_some() {
                picked = Some(InductionType::Twincharged);
            }

            if let Some(next) = picked
                && cfg.induction.induction_type != next
            {
                cfg.induction.induction_type = next;
                if next != InductionType::Na && cfg.induction.plenum_shape == PlenumShape::Itb {
                    cfg.induction.plenum_shape = PlenumShape::ItbPlenum;
                }
                if cfg.intake_nodes.is_empty() {
                    cfg.intake_nodes = default_intake_nodes_for(next);
                }
                changed = true;
            }

            let ind_now = cfg.induction.induction_type;
            let has_ic_node = cfg
                .intake_nodes
                .iter()
                .any(|n| n.node_type == PipeNodeType::Intercooler);
            let has_sc_node = cfg
                .intake_nodes
                .iter()
                .any(|n| n.node_type == PipeNodeType::Supercharger);
            let route_mismatch = (has_turbo(ind_now) && !has_ic_node)
                || (has_supercharger(ind_now) && !has_sc_node)
                || (ind_now == InductionType::Na && (has_ic_node || has_sc_node));
            if route_mismatch
                && flat_btn(
                    ui,
                    "SESUAIKAN RUTE PIPA INTAKE 3D",
                    false,
                    theme.accent_color(),
                    theme,
                )
                .on_hover_text("Perbarui node pipa intake 3D agar sesuai dengan sistem induksi aktif")
                .clicked()
            {
                cfg.intake_nodes = default_intake_nodes_for(ind_now);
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
                if flat_btn(
                    ui,
                    "UBAH KNALPOT KE SINGLE MERGE",
                    false,
                    theme.orange_color(),
                    theme,
                )
                .clicked()
                {
                    cfg.exhaust_topology = ExhaustTopology::SingleMerge;
                    changed = true;
                }
            }
        },
    );

    // 2. Turbocharger Parameters
    if has_turbo(cfg.induction.induction_type) {
        section_card(
            ui,
            "PARAMETER TURBOCHARGER",
            Some("Tekanan boost target wastegate (PSI)."),
            theme,
            |ui| {
                if slider_f64_row(
                    ui,
                    "Target Boost Turbo (Wastegate)",
                    "Tekanan puncak sebelum wastegate membuka.",
                    &mut cfg.induction.turbo_boost_psi,
                    0.0..=45.0,
                    0.5,
                    "PSI",
                    1,
                    theme,
                ) {
                    changed = true;
                }

                if !beginner {
                    let ar_help = if cfg.induction.induction_type == InductionType::TwinTurbo {
                        "Twin-Turbo spool lebih cepat; A/R kecil = respons bawah instan."
                    } else {
                        "A/R kecil (0.45) = cepat spool; A/R besar (1.0) = tenaga puncak atas."
                    };
                    if slider_f64_row(
                        ui,
                        "Ukuran Turbin (A/R)",
                        ar_help,
                        &mut cfg.induction.turbo_ar,
                        0.30..=1.30,
                        0.02,
                        "A/R",
                        2,
                        theme,
                    ) {
                        changed = true;
                    }

                    ui.separator();
                    if slider_f64_row(
                        ui,
                        "Posisi Turbo X (Depan-Belakang)",
                        "Koordinat X rumah turbin pada viewport 3D.",
                        &mut cfg.turbo_pos.x,
                        -2.5..=3.0,
                        0.02,
                        "u",
                        2,
                        theme,
                    ) {
                        changed = true;
                    }
                    if slider_f64_row(
                        ui,
                        "Posisi Turbo Y (Tinggi)",
                        "Koordinat Y elevasi turbin pada viewport 3D.",
                        &mut cfg.turbo_pos.y,
                        -1.5..=2.0,
                        0.02,
                        "u",
                        2,
                        theme,
                    ) {
                        changed = true;
                    }
                    if slider_f64_row(
                        ui,
                        "Posisi Turbo Z (Sisi Kiri-Kanan)",
                        "Koordinat Z jarak samping turbin pada viewport 3D.",
                        &mut cfg.turbo_pos.z,
                        -2.0..=2.0,
                        0.02,
                        "u",
                        2,
                        theme,
                    ) {
                        changed = true;
                    }
                }
            },
        );
    }

    // 3. Supercharger Parameters
    if has_supercharger(cfg.induction.induction_type) {
        section_card(
            ui,
            "PARAMETER SUPERCHARGER",
            Some("Kompresor mekanis digerakkan sabuk kruk as tanpa lag."),
            theme,
            |ui| {
                let sc = cfg.induction.sc_type;
                let sc_items = [
                    (
                        "Roots (Drag 16%)",
                        sc == SuperchargerType::Roots,
                        theme.orange_color(),
                        "Torsi bawah instan & suara whine keras khas muscle car",
                    ),
                    (
                        "Twin-Screw (Drag 12%)",
                        sc == SuperchargerType::TwinScrew,
                        theme.accent_color(),
                        "Kompresi internal efisien, torsi tinggi dari RPM rendah ke atas",
                    ),
                    (
                        "Centrifugal (Drag 9%)",
                        sc == SuperchargerType::Centrifugal,
                        theme.green_color(),
                        "Mirip kompresor turbo, boost naik progresif mengikuti RPM",
                    ),
                ];
                if let Some(idx) = choice_grid(ui, 3, &sc_items, theme) {
                    cfg.induction.sc_type = [
                        SuperchargerType::Roots,
                        SuperchargerType::TwinScrew,
                        SuperchargerType::Centrifugal,
                    ][idx];
                    changed = true;
                }

                if slider_f64_row(
                    ui,
                    "Target Boost Supercharger",
                    "Beban mekanis kruk as meningkat sesuai tipe supercharger.",
                    &mut cfg.induction.sc_boost_psi,
                    0.0..=30.0,
                    0.5,
                    "PSI",
                    1,
                    theme,
                ) {
                    changed = true;
                }
            },
        );
    }

    // 4. Intercooler, Plenum & Runner
    section_card(
        ui,
        "INTERCOOLER, PLENUM & RUNNER",
        Some("Mengatur resonansi Helmholtz, suhu udara masuk, dan karakter respons gas."),
        theme,
        |ui| {
            if ui
                .checkbox(
                    &mut cfg.induction.intercooler,
                    RichText::new("Intercooler Aktif (Pendingin Udara Bertekanan)")
                        .font(UiTheme::font_body(11.5)),
                )
                .on_hover_text("Menurunkan suhu udara boost sehingga densitas oksigen & aman detonasi meningkat")
                .changed()
            {
                changed = true;
            }

            ui.label(
                RichText::new("Bentuk Plenum Intake")
                    .font(UiTheme::font_body(11.0))
                    .color(theme.dim_on_surface2_color()),
            );
            let p_shape = cfg.induction.plenum_shape;
            let plenum_items = [
                (
                    "Single-Plane",
                    p_shape == PlenumShape::SinglePlane,
                    theme.accent_color(),
                    "Ruang plenum tunggal — aliran puncak optimal di RPM menengah-atas",
                ),
                (
                    "Dual-Plane",
                    p_shape == PlenumShape::DualPlane,
                    theme.green_color(),
                    "Plenum terbagi 2 — meningkatkan torsi putaran bawah & menengah",
                ),
                (
                    "ITB Open Stack",
                    p_shape == PlenumShape::Itb,
                    theme.orange_color(),
                    "Individual Throttle Bodies terbuka — suara teriakan intake paling murni (NA)",
                ),
                (
                    "ITB + Plenum",
                    p_shape == PlenumShape::ItbPlenum,
                    theme.accent_color(),
                    "ITB terbungkus kotak plenum — menjaga respons cepat untuk mesin Turbo/SC",
                ),
            ];
            if let Some(idx) = choice_grid(ui, 2, &plenum_items, theme) {
                cfg.induction.plenum_shape = [
                    PlenumShape::SinglePlane,
                    PlenumShape::DualPlane,
                    PlenumShape::Itb,
                    PlenumShape::ItbPlenum,
                ][idx];
                changed = true;
            }

            if cfg.induction.induction_type != InductionType::Na
                && cfg.induction.plenum_shape == PlenumShape::Itb
            {
                warning_box(
                    ui,
                    "ITB Open + Forced Induction",
                    "Gunakan 'ITB + Plenum' agar tekanan boost tidak bocor keluar dari velocity stack.",
                    theme.orange_color(),
                    theme,
                );
            }

            let ram_rpm = (1_550_000.0 / cfg.induction.runner_len_mm.max(60.0)).clamp(1000.0, 20000.0);
            if slider_f64_row(
                ui,
                "Panjang Runner Intake",
                &format!("Pendek = RPM tinggi; Panjang = torsi bawah. Puncak Ram ~{:.0} RPM.", ram_rpm),
                &mut cfg.induction.runner_len_mm,
                60.0..=550.0,
                5.0,
                "mm",
                0,
                theme,
            ) {
                changed = true;
            }
        },
    );

    // 5. TUNER MODE ONLY: Plenum Volume/Dia, Runner Dia, Carb CFM, Molecular AFR, Runner 3D Arch
    if !beginner {
        tuner_section_card(
            ui,
            "DIMENSI PLENUM, RUNNER & KARBURATOR (TUNER)",
            Some("Override volume/diameter plenum (memperbarui Plenum L otomatis), diameter runner & CFM."),
            theme,
            |ui| {
                let disp_l = (derived.disp_cc / 1000.0).max(0.1);
                let default_vol_l = match cfg.induction.plenum_shape {
                    PlenumShape::SinglePlane => (disp_l * 1.15).clamp(0.45, 25.0),
                    PlenumShape::DualPlane => (disp_l * 0.65).clamp(0.35, 15.0),
                    PlenumShape::Itb => (disp_l * 0.25).clamp(0.25, 8.0),
                    PlenumShape::ItbPlenum => (disp_l * 0.85).clamp(0.40, 20.0),
                };
                if optional_slider_f64_row(
                    ui,
                    "Volume Plenum (plenum_volume_l)",
                    &format!("Panjang Plenum Otomatis: {:.1} cm.", derived.plenum_length_cm),
                    &mut cfg.induction.plenum_volume_l,
                    default_vol_l,
                    0.15..=12.0,
                    0.05,
                    "L",
                    2,
                    theme,
                ) {
                    changed = true;
                }

                let auto_plenum_dia = (44.0 * (disp_l / 1.8).powf(0.42)).clamp(26.0, 140.0);
                if optional_slider_f64_row(
                    ui,
                    "Diameter Plenum (plenum_diameter_mm)",
                    "Mengatur penampang plenum & panjang efektif plenum.",
                    &mut cfg.induction.plenum_diameter_mm,
                    auto_plenum_dia,
                    20.0..=150.0,
                    1.0,
                    "mm",
                    1,
                    theme,
                ) {
                    changed = true;
                }

                let auto_runner_dia = ((derived.runner_area_m2 * 4.0 / std::f64::consts::PI).sqrt() * 1000.0)
                    .clamp(16.0, 90.0);
                if optional_slider_f64_row(
                    ui,
                    "Diameter Runner (runner_diameter_mm)",
                    &format!("Luas penampang runner: {:.2} cm².", derived.runner_area_m2 * 1e4),
                    &mut cfg.induction.runner_diameter_mm,
                    auto_runner_dia,
                    16.0..=90.0,
                    0.5,
                    "mm",
                    1,
                    theme,
                ) {
                    changed = true;
                }

                if optional_slider_f64_row(
                    ui,
                    "Kapasitas Carb / Throttle Body (carb_flow_cfm)",
                    "Batasan aliran udara puncak throttle body / karburator.",
                    &mut cfg.induction.carb_flow_cfm,
                    750.0,
                    80.0..=1800.0,
                    10.0,
                    "CFM",
                    0,
                    theme,
                ) {
                    changed = true;
                }

                let fuel_afr = cfg.fuel.as_ref().map(|f| f.stoich_afr).unwrap_or(14.7);
                if optional_slider_f64_row(
                    ui,
                    "Target Molecular AFR (molecular_afr)",
                    "Override rasio udara:BBM target campuran masuk (kecil = lebih kaya/rich).",
                    &mut cfg.induction.molecular_afr,
                    fuel_afr,
                    1.5..=20.0,
                    0.1,
                    ":1",
                    1,
                    theme,
                ) {
                    changed = true;
                }

                ui.separator();
                ui.label(
                    RichText::new("Lengkungan Runner 3D (X / Y / Z)")
                        .font(UiTheme::font_body(10.5))
                        .color(theme.dim_on_surface2_color()),
                );
                ui.horizontal(|ui| {
                    if drag_f64_compact(
                        ui,
                        "X",
                        &mut cfg.induction.runner_arch.x,
                        -1.5..=1.5,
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
                        &mut cfg.induction.runner_arch.y,
                        -0.5..=2.0,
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
                        &mut cfg.induction.runner_arch.z,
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

    changed
}

fn next_unique_bank_index(banks: &[BankConfig]) -> usize {
    let mut idx = 0usize;
    while banks.iter().any(|b| b.id == format!("b{idx}")) {
        idx += 1;
    }
    idx
}

pub(super) fn sync_firing_order_after_cyl_change(cfg: &mut EngineConfig) {
    let total = cfg.total_cylinders().max(1);
    let needs_regen = match cfg.firing_order.as_ref() {
        None => false,
        Some(order) => {
            if order.len() != total {
                true
            } else {
                let mut seen = vec![false; total];
                let mut invalid = false;
                for &idx in order {
                    if idx >= total || seen[idx] {
                        invalid = true;
                        break;
                    }
                    seen[idx] = true;
                }
                invalid
            }
        }
    };
    if needs_regen {
        cfg.firing_order = Some(generate_balanced_firing_order(cfg));
    }
}

fn switch_engine_layout(cfg: &mut EngineConfig, next: EngineLayout) {
    cfg.layout = next;
    match next {
        EngineLayout::Rotary => {
            if cfg.rotary.is_none() {
                cfg.rotary = Some(RotaryConfig::default());
            }
            cfg.crank_plane = CrankPlane::Rotary2to3;
            cfg.valvetrain.architecture = ValvetrainType::RotaryPort;
            cfg.valvetrain_type = Some(ValvetrainType::RotaryPort);
            cfg.valvetrain.dual_vvt_enabled = false;
            cfg.firing_order = Some(generate_balanced_firing_order(cfg));
        }
        EngineLayout::Radial => {
            if cfg.banks.is_empty() {
                cfg.banks.push(BankConfig {
                    id: "radial0".to_owned(),
                    angle_deg: 0.0,
                    bore_mm: 96.0,
                    cyls: 5,
                    rod_journal_offset_deg: None,
                });
            }
            if cfg.radial.is_none() {
                cfg.radial = Some(RadialConfig {
                    master_rod_cyl: 0,
                    link_pin_radius_mm: 32.0,
                });
            }
            cfg.crank_plane = CrankPlane::RadialMaster;
            if cfg.valvetrain.architecture == ValvetrainType::RotaryPort {
                cfg.valvetrain.architecture = ValvetrainType::Sohc2V;
                cfg.valvetrain_type = Some(ValvetrainType::Sohc2V);
            }
            cfg.firing_order = Some(generate_balanced_firing_order(cfg));
        }
        EngineLayout::Piston => {
            if cfg.banks.is_empty() {
                cfg.banks.push(BankConfig {
                    id: "b0".to_owned(),
                    angle_deg: 0.0,
                    bore_mm: 86.0,
                    cyls: 4,
                    rod_journal_offset_deg: None,
                });
            }
            if matches!(
                cfg.crank_plane,
                CrankPlane::RadialMaster | CrankPlane::Rotary2to3
            ) {
                cfg.crank_plane = CrankPlane::EvenFire;
            }
            if cfg.valvetrain.architecture == ValvetrainType::RotaryPort {
                cfg.valvetrain.architecture = ValvetrainType::Dohc4V;
                cfg.valvetrain_type = Some(ValvetrainType::Dohc4V);
            }
        }
    }
}

fn is_quick_preset_active(cfg: &EngineConfig, key: &str) -> bool {
    let total = cfg.total_cylinders();
    match key {
        "I1" => cfg.layout == EngineLayout::Piston && cfg.banks.len() == 1 && total == 1,
        "I4" => cfg.layout == EngineLayout::Piston && cfg.banks.len() == 1 && total == 4,
        "V6" => cfg.layout == EngineLayout::Piston && cfg.banks.len() == 2 && total == 6,
        "V8" => {
            cfg.layout == EngineLayout::Piston
                && cfg.banks.len() == 2
                && total == 8
                && cfg.crank_plane == CrankPlane::CrossPlane
        }
        "Boxer-4" => {
            cfg.layout == EngineLayout::Piston
                && cfg.banks.len() == 2
                && total == 4
                && cfg.banks[0].angle_deg.abs() > 75.0
        }
        "W16" => cfg.layout == EngineLayout::Piston && cfg.banks.len() == 4 && total == 16,
        "Radial-5" => cfg.layout == EngineLayout::Radial && total == 5,
        "60-Cyl" => cfg.layout == EngineLayout::Piston && cfg.banks.len() == 6 && total == 60,
        "Rotary" => cfg.layout == EngineLayout::Rotary,
        _ => false,
    }
}

fn apply_quick_layout_preset(cfg: &mut EngineConfig, key: &str) {
    match key {
        "I1" => {
            cfg.name = "Single 250cc 1-Silinder".to_owned();
            cfg.layout = EngineLayout::Piston;
            cfg.stroke_mm = 55.0;
            cfg.chamber_cc = 24.0;
            cfg.redline_rpm = 10500.0;
            cfg.idle_rpm = 1350.0;
            cfg.crank_plane = CrankPlane::EvenFire;
            cfg.rotary = None;
            cfg.radial = None;
            cfg.banks = vec![BankConfig {
                id: "b0".to_owned(),
                angle_deg: 10.0,
                bore_mm: 76.0,
                cyls: 1,
                rod_journal_offset_deg: None,
            }];
            cfg.valvetrain.architecture = ValvetrainType::Dohc4V;
            cfg.valvetrain_type = Some(ValvetrainType::Dohc4V);
        }
        "I4" => {
            cfg.name = "Inline-4 2.0L DOHC".to_owned();
            cfg.layout = EngineLayout::Piston;
            cfg.stroke_mm = 86.0;
            cfg.chamber_cc = 48.0;
            cfg.redline_rpm = 8200.0;
            cfg.idle_rpm = 900.0;
            cfg.crank_plane = CrankPlane::FlatPlane;
            cfg.rotary = None;
            cfg.radial = None;
            cfg.banks = vec![BankConfig {
                id: "b0".to_owned(),
                angle_deg: 0.0,
                bore_mm: 86.0,
                cyls: 4,
                rod_journal_offset_deg: None,
            }];
            cfg.valvetrain.architecture = ValvetrainType::Dohc4V;
            cfg.valvetrain_type = Some(ValvetrainType::Dohc4V);
        }
        "V6" => {
            cfg.name = "V6 60° 3.0L Sport".to_owned();
            cfg.layout = EngineLayout::Piston;
            cfg.stroke_mm = 79.0;
            cfg.chamber_cc = 50.0;
            cfg.redline_rpm = 7500.0;
            cfg.idle_rpm = 850.0;
            cfg.crank_plane = CrankPlane::EvenFire;
            cfg.rotary = None;
            cfg.radial = None;
            cfg.banks = vec![
                BankConfig {
                    id: "b0".to_owned(),
                    angle_deg: -30.0,
                    bore_mm: 89.0,
                    cyls: 3,
                    rod_journal_offset_deg: None,
                },
                BankConfig {
                    id: "b1".to_owned(),
                    angle_deg: 30.0,
                    bore_mm: 89.0,
                    cyls: 3,
                    rod_journal_offset_deg: None,
                },
            ];
            cfg.valvetrain.architecture = ValvetrainType::Dohc4V;
            cfg.valvetrain_type = Some(ValvetrainType::Dohc4V);
        }
        "V8" => {
            cfg.name = "V8 90° Cross-Plane 5.7L".to_owned();
            cfg.layout = EngineLayout::Piston;
            cfg.stroke_mm = 92.0;
            cfg.chamber_cc = 68.0;
            cfg.redline_rpm = 7200.0;
            cfg.idle_rpm = 800.0;
            cfg.crank_plane = CrankPlane::CrossPlane;
            cfg.rotary = None;
            cfg.radial = None;
            cfg.banks = vec![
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
            ];
            cfg.valvetrain.architecture = ValvetrainType::Dohc4V;
            cfg.valvetrain_type = Some(ValvetrainType::Dohc4V);
        }
        "Boxer-4" => {
            cfg.name = "Boxer-4 2.5L Flat-4".to_owned();
            cfg.layout = EngineLayout::Piston;
            cfg.stroke_mm = 79.0;
            cfg.chamber_cc = 67.0;
            cfg.redline_rpm = 7000.0;
            cfg.idle_rpm = 850.0;
            cfg.crank_plane = CrankPlane::EvenFire;
            cfg.rotary = None;
            cfg.radial = None;
            cfg.banks = vec![
                BankConfig {
                    id: "b0".to_owned(),
                    angle_deg: 90.0,
                    bore_mm: 99.5,
                    cyls: 2,
                    rod_journal_offset_deg: None,
                },
                BankConfig {
                    id: "b1".to_owned(),
                    angle_deg: -90.0,
                    bore_mm: 99.5,
                    cyls: 2,
                    rod_journal_offset_deg: None,
                },
            ];
            cfg.valvetrain.architecture = ValvetrainType::Dohc4V;
            cfg.valvetrain_type = Some(ValvetrainType::Dohc4V);
        }
        "W16" => {
            cfg.name = "W16 Quad-Bank 8.0L".to_owned();
            cfg.layout = EngineLayout::Piston;
            cfg.stroke_mm = 86.0;
            cfg.chamber_cc = 48.0;
            cfg.redline_rpm = 6800.0;
            cfg.idle_rpm = 750.0;
            cfg.crank_plane = CrankPlane::EvenFire;
            cfg.rotary = None;
            cfg.radial = None;
            cfg.banks = [-52.5_f64, -17.5, 17.5, 52.5]
                .into_iter()
                .enumerate()
                .map(|(i, ang)| BankConfig {
                    id: format!("b{i}"),
                    angle_deg: ang,
                    bore_mm: 86.0,
                    cyls: 4,
                    rod_journal_offset_deg: None,
                })
                .collect();
            cfg.valvetrain.architecture = ValvetrainType::Dohc4V;
            cfg.valvetrain_type = Some(ValvetrainType::Dohc4V);
        }
        "Radial-5" => {
            cfg.name = "Radial 5-Silinder Bintang".to_owned();
            cfg.layout = EngineLayout::Radial;
            cfg.stroke_mm = 98.0;
            cfg.chamber_cc = 78.0;
            cfg.redline_rpm = 3800.0;
            cfg.idle_rpm = 650.0;
            cfg.crank_plane = CrankPlane::RadialMaster;
            cfg.rotary = None;
            cfg.banks = vec![BankConfig {
                id: "radial0".to_owned(),
                angle_deg: 0.0,
                bore_mm: 96.0,
                cyls: 5,
                rod_journal_offset_deg: None,
            }];
            cfg.radial = Some(RadialConfig {
                master_rod_cyl: 0,
                link_pin_radius_mm: 32.0,
            });
            cfg.valvetrain.architecture = ValvetrainType::Sohc2V;
            cfg.valvetrain_type = Some(ValvetrainType::Sohc2V);
            cfg.valvetrain.dual_vvt_enabled = false;
        }
        "60-Cyl" => {
            cfg.name = "Mesin W60 60-Silinder 30.0L".to_owned();
            cfg.layout = EngineLayout::Piston;
            cfg.stroke_mm = 86.0;
            cfg.chamber_cc = 50.0;
            cfg.redline_rpm = 6500.0;
            cfg.idle_rpm = 650.0;
            cfg.crank_plane = CrankPlane::EvenFire;
            cfg.rotary = None;
            cfg.radial = None;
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
            cfg.valvetrain.architecture = ValvetrainType::Dohc4V;
            cfg.valvetrain_type = Some(ValvetrainType::Dohc4V);
        }
        "Rotary" => {
            cfg.name = "Rotary Wankel 2-Rotor 1.3L".to_owned();
            cfg.layout = EngineLayout::Rotary;
            cfg.stroke_mm = 60.0;
            cfg.chamber_cc = 72.0;
            cfg.redline_rpm = 9500.0;
            cfg.idle_rpm = 1250.0;
            cfg.banks.clear();
            cfg.crank_plane = CrankPlane::Rotary2to3;
            cfg.radial = None;
            cfg.rotary = Some(RotaryConfig::default());
            cfg.valvetrain.architecture = ValvetrainType::RotaryPort;
            cfg.valvetrain_type = Some(ValvetrainType::RotaryPort);
            cfg.valvetrain.dual_vvt_enabled = false;
        }
        _ => {}
    }
    cfg.firing_order = Some(generate_balanced_firing_order(cfg));
}

fn apply_cam_profile(cfg: &mut EngineConfig, entry: &CamProfileEntry) {
    if cfg.layout != EngineLayout::Rotary {
        cfg.valvetrain.architecture = entry.architecture;
        cfg.valvetrain_type = Some(entry.architecture);
        if entry.architecture != ValvetrainType::Dohc4V {
            cfg.valvetrain.dual_vvt_enabled = false;
        }
    }
    cfg.valvetrain.intake_duration_deg = entry.intake_duration_deg;
    cfg.valvetrain.intake_lift_mm = entry.intake_lift_mm;
    cfg.valvetrain.exhaust_duration_deg = entry.exhaust_duration_deg;
    cfg.valvetrain.exhaust_lift_mm = entry.exhaust_lift_mm;
    cfg.valvetrain.lsa_deg = entry.lsa_deg;
    let is_symmetric = (entry.intake_duration_deg - entry.exhaust_duration_deg).abs() < 1e-6
        && (entry.intake_lift_mm - entry.exhaust_lift_mm).abs() < 1e-6;
    cfg.valvetrain.link_intake_exhaust = is_symmetric;
    cfg.cam_pattern = Some(if is_symmetric { "single" } else { "split" }.to_owned());
}

fn interpolate_cfm(lifts: &[f64], cfms: &[f64], target_lift: f64) -> f64 {
    let n = lifts.len().min(cfms.len());
    if n == 0 {
        return 0.0;
    }
    if target_lift <= lifts[0] {
        return cfms[0];
    }
    if target_lift >= lifts[n - 1] {
        return cfms[n - 1];
    }
    for i in 0..(n - 1) {
        let l0 = lifts[i];
        let l1 = lifts[i + 1];
        if target_lift >= l0 && target_lift <= l1 && (l1 - l0).abs() > 1e-9 {
            let t = (target_lift - l0) / (l1 - l0);
            return cfms[i] + t * (cfms[i + 1] - cfms[i]);
        }
    }
    cfms[n - 1]
}

fn format_firing_order(order: Option<&[usize]>) -> String {
    let Some(list) = order else {
        return String::new();
    };
    list.iter()
        .map(|n| n.to_string())
        .collect::<Vec<_>>()
        .join(", ")
}

pub(super) fn parse_firing_order(raw: &str, max_cyls: usize) -> Result<Option<Vec<usize>>, String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Ok(None);
    }
    let mut out = Vec::new();
    let mut seen = vec![false; max_cyls.max(1)];
    for tok in trimmed.split([',', ' ', ';']).filter(|s| !s.is_empty()) {
        let idx = tok
            .parse::<usize>()
            .map_err(|_| format!("Token '{tok}' bukan angka bulat non-negatif"))?;
        if idx >= max_cyls {
            return Err(format!(
                "Indeks silinder {idx} di luar batas (harus 0..{})",
                max_cyls.saturating_sub(1)
            ));
        }
        if seen[idx] {
            return Err(format!("Indeks silinder {idx} duplikat"));
        }
        seen[idx] = true;
        out.push(idx);
    }
    if out.is_empty() {
        return Ok(None);
    }
    if out.len() != max_cyls {
        return Err(format!(
            "Harus berisi tepat {max_cyls} indeks unik (0..{}); saat ini {}.",
            max_cyls.saturating_sub(1),
            out.len()
        ));
    }
    Ok(Some(out))
}
