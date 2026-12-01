pub mod piston_view;
pub mod rotary_view;
pub mod sprites;

use std::f32::consts::{PI, TAU};
use std::path::PathBuf;

use sim_core::{EngineConfig, EngineLayout, TelemetrySnapshot};

use sprites::SpriteAtlas;

/// Strict `z = 0` depth offset matching `ange-yaghi/engine-sim`: rear slices share exact `(x, y)` alignment.
pub(crate) const DEPTH_OFFSET: egui::Vec2 = egui::Vec2::ZERO;

/// Per-press camera rotation step (`15°`) for `F1` / `F2`.
const VIEW_ROTATION_STEP_RAD: f32 = PI / 12.0;

/// Progressive depth dimming curve (`1.0 -> 0.62 -> 0.42 -> 0.28`) for back-to-front cutaway layers.
#[inline]
pub(crate) fn compute_depth_shade(slice: usize, max_slice: usize) -> f32 {
    const LUT: [f32; 4] = [1.0, 0.62, 0.42, 0.28];
    if slice == 0 || max_slice == 0 {
        return 1.0;
    }
    if max_slice <= 3 {
        return LUT[slice.min(3)];
    }
    let depth_t = (slice as f32) / (max_slice as f32);
    (1.0 - 0.74 * depth_t.powf(0.72)).max(0.24)
}

/// Rotates a screen-space vector (`+X` right, `+Y` down) clockwise by `angle_rad`.
#[inline]
pub(crate) fn rotate_scr_vec(v: egui::Vec2, angle_rad: f32) -> egui::Vec2 {
    if angle_rad == 0.0 || !angle_rad.is_finite() {
        return v;
    }
    let (s, c) = angle_rad.sin_cos();
    egui::vec2(v.x * c - v.y * s, v.x * s + v.y * c)
}

/// Rotates a world-space point (`+X` right, `+Y` up) clockwise in screen space by `angle_rad`.
#[inline]
pub(crate) fn rotate_world_xy(wx: f32, wy: f32, angle_rad: f32) -> (f32, f32) {
    if angle_rad == 0.0 || !angle_rad.is_finite() {
        return (wx, wy);
    }
    let (s, c) = angle_rad.sin_cos();
    (wx * c + wy * s, -wx * s + wy * c)
}

#[inline]
fn normalize_angle_rad(angle: f32) -> f32 {
    if !angle.is_finite() {
        return 0.0;
    }
    let mut a = (angle + PI).rem_euclid(TAU) - PI;
    if a <= -PI {
        a += TAU;
    }
    if a.abs() < 1e-5 { 0.0 } else { a }
}

/// Flat solid color palette passed from the UI theme into the 2D engine renderer.
#[derive(Debug, Clone, Copy)]
pub struct RendererPalette {
    pub bg: egui::Color32,
    pub surface: egui::Color32,
    pub border: egui::Color32,
    pub border_soft: egui::Color32,
    pub fg: egui::Color32,
    pub fg_dim: egui::Color32,
    pub accent: egui::Color32,
    pub orange: egui::Color32,
    pub green: egui::Color32,
    pub red: egui::Color32,
    pub pink: egui::Color32,
}

impl Default for RendererPalette {
    /// Defaults to `FLAT DARK` tokens from `DESIGN.md`.
    fn default() -> Self {
        Self {
            bg: egui::Color32::from_rgb(0x0B, 0x0C, 0x0F),
            surface: egui::Color32::from_rgb(0x12, 0x14, 0x19),
            border: egui::Color32::from_rgb(0x23, 0x27, 0x30),
            border_soft: egui::Color32::from_rgb(0x32, 0x38, 0x46),
            fg: egui::Color32::from_rgb(0xF1, 0xF3, 0xF5),
            fg_dim: egui::Color32::from_rgb(0x8A, 0x91, 0x9E),
            accent: egui::Color32::from_rgb(0x4C, 0xC2, 0xFF),
            orange: egui::Color32::from_rgb(0xE8, 0x9B, 0x3C),
            green: egui::Color32::from_rgb(0x30, 0xB8, 0x78),
            red: egui::Color32::from_rgb(0xE5, 0x48, 0x4D),
            pink: egui::Color32::from_rgb(0xE8, 0x7E, 0xB0),
        }
    }
}

/// GPU-accelerated 2D cross-section engine renderer backed by 14 CAD sprites and vector fallbacks.
pub struct Engine2DRenderer {
    atlas: SpriteAtlas,
    /// Optional 2D view-angle rotation in radians (`F1`/`F2` step, `F3` reset).
    pub view_rotation_rad: f32,
    /// Optional cap on visible axial depth layers (`M`/`,` step +/-; `None` renders all layers).
    pub render_layer_limit: Option<usize>,
}

impl Engine2DRenderer {
    /// Creates a new renderer configured to load CAD sprites from `assets_dir`.
    pub fn new(assets_dir: PathBuf) -> Self {
        Self {
            atlas: SpriteAtlas::new(assets_dir),
            view_rotation_rad: 0.0,
            render_layer_limit: None,
        }
    }

    /// Uploads sprite textures to `egui` GPU memory once on first call.
    pub fn ensure_textures(&mut self, ctx: &egui::Context) {
        self.atlas.ensure_textures(ctx);
    }

    /// Returns the number of CAD PNG sprites successfully loaded onto the GPU.
    pub fn sprite_count_loaded(&self) -> usize {
        self.atlas.loaded_count()
    }

    fn handle_keyboard_controls(&mut self, ui: &egui::Ui, total_layers: usize) {
        if ui.ctx().egui_wants_keyboard_input() {
            return;
        }

        let (f1, f2, f3, step_up, step_down) = ui.input_mut(|i| {
            (
                i.consume_key(egui::Modifiers::NONE, egui::Key::F1),
                i.consume_key(egui::Modifiers::NONE, egui::Key::F2),
                i.consume_key(egui::Modifiers::NONE, egui::Key::F3),
                i.consume_key(egui::Modifiers::NONE, egui::Key::M),
                i.consume_key(egui::Modifiers::NONE, egui::Key::Comma),
            )
        });

        if f1 {
            self.view_rotation_rad =
                normalize_angle_rad(self.view_rotation_rad - VIEW_ROTATION_STEP_RAD);
        }
        if f2 {
            self.view_rotation_rad =
                normalize_angle_rad(self.view_rotation_rad + VIEW_ROTATION_STEP_RAD);
        }
        if f3 {
            self.view_rotation_rad = 0.0;
        }

        if step_up || step_down {
            let max_layers = total_layers.max(1);
            let current = self
                .render_layer_limit
                .map(|l| l.min(max_layers))
                .unwrap_or(max_layers);
            if step_down {
                let next = current.saturating_sub(1).max(1);
                self.render_layer_limit = if next >= max_layers { None } else { Some(next) };
            } else if step_up {
                let next = (current + 1).min(max_layers);
                self.render_layer_limit = if next >= max_layers { None } else { Some(next) };
            }
        }
    }

    /// Renders the active engine cross-section into `rect` with strict flat CAD styling.
    pub fn render(
        &mut self,
        ui: &mut egui::Ui,
        rect: egui::Rect,
        snap: &TelemetrySnapshot,
        cfg: Option<&EngineConfig>,
        palette: &RendererPalette,
        zoom: f32,
    ) {
        if rect.width() < 4.0 || rect.height() < 4.0 {
            return;
        }

        let total_layers = match snap.engine_layout {
            EngineLayout::Rotary => rotary_view::layer_count(snap, cfg),
            EngineLayout::Piston | EngineLayout::Radial => piston_view::layer_count(snap, cfg),
        };
        self.handle_keyboard_controls(ui, total_layers);

        let view_rot = if self.view_rotation_rad.is_finite() {
            self.view_rotation_rad
        } else {
            0.0
        };

        self.ensure_textures(ui.ctx());
        let painter = ui.painter_at(rect);

        // Strict No-Gradient Rule: solid matte background fill.
        painter.rect_filled(rect, 0.0, palette.bg);

        match snap.engine_layout {
            EngineLayout::Rotary => {
                rotary_view::render_rotary_with_options(
                    &painter,
                    rect,
                    &self.atlas,
                    snap,
                    cfg,
                    palette,
                    zoom,
                    view_rot,
                    self.render_layer_limit,
                );
            }
            EngineLayout::Piston | EngineLayout::Radial => {
                piston_view::render_piston_or_radial_with_options(
                    &painter,
                    rect,
                    &self.atlas,
                    snap,
                    cfg,
                    palette,
                    zoom,
                    view_rot,
                    self.render_layer_limit,
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::{RotaryPorting, SimulationEngine, ValvetrainType};
    use sprites::SpriteKind;

    fn assets_root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .and_then(|p| p.parent())
            .map(|p| p.join("assets"))
            .unwrap_or_else(|| PathBuf::from("assets"))
    }

    fn drain_textures_delta(ctx: &egui::Context, out: &mut egui::FullOutput) {
        out.textures_delta.clear();
        // Also clear any pending texture deltas created before/outside run_ui on headless contexts.
        let mgr = ctx.tex_manager();
        mgr.write().take_delta().clear();
    }

    fn assert_shapes_finite(out: &egui::FullOutput) {
        assert!(!out.shapes.is_empty(), "renderer must emit paint shapes");
        for clipped in &out.shapes {
            match &clipped.shape {
                egui::Shape::Mesh(mesh) => {
                    for v in &mesh.vertices {
                        assert!(v.pos.x.is_finite() && v.pos.y.is_finite());
                    }
                }
                egui::Shape::LineSegment { points, .. } => {
                    assert!(points[0].x.is_finite() && points[0].y.is_finite());
                    assert!(points[1].x.is_finite() && points[1].y.is_finite());
                }
                _ => {}
            }
        }
    }

    #[test]
    fn sprite_manifest_and_14_sprites_load_cleanly() {
        let assets = assets_root();
        let engine_sprites_dir = assets.join("sprites").join("engine");
        let manifest_path = engine_sprites_dir.join("sprite_manifest.json");
        let manifest_raw =
            std::fs::read_to_string(&manifest_path).expect("sprite_manifest.json readable");
        let manifest_json: serde_json::Value =
            serde_json::from_str(&manifest_raw).expect("sprite_manifest.json valid JSON");
        let sprites_obj = manifest_json["sprites"]
            .as_object()
            .expect("manifest must have sprites map");

        let mut on_disk_count = 0usize;
        for kind in SpriteKind::ALL {
            let key = kind.manifest_key();
            let entry = sprites_obj
                .get(key)
                .unwrap_or_else(|| panic!("missing manifest key '{key}'"));
            let file_name = entry["file"].as_str().expect("sprite entry must have file");
            let size = entry["size"].as_array().expect("sprite entry must have size");
            assert_eq!(size.len(), 2);
            assert!(size[0].as_u64().unwrap_or(0) > 0);
            assert!(size[1].as_u64().unwrap_or(0) > 0);

            let png_path = engine_sprites_dir.join(file_name);
            if png_path.exists() {
                let bytes = std::fs::read(&png_path).expect("sprite PNG readable");
                let decoded = image::load_from_memory(&bytes)
                    .unwrap_or_else(|e| panic!("failed decoding {file_name}: {e}"));
                assert!(decoded.width() > 0 && decoded.height() > 0);
                on_disk_count += 1;
            }
        }
        assert!(
            on_disk_count >= 13,
            "expected at least 13 PNG sprites on disk, found {on_disk_count}"
        );

        let ctx = egui::Context::default();
        let mut renderer = Engine2DRenderer::new(assets.clone());
        renderer.ensure_textures(&ctx);
        assert_eq!(renderer.sprite_count_loaded(), on_disk_count);

        // Also prove full 14/14 sprite loading in a temporary directory where all 14 PNGs exist.
        let pid = std::process::id();
        let tmp_dir = std::env::temp_dir().join(format!("engine_sim_14sprites_{pid}"));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let tmp_engine = tmp_dir.join("sprites").join("engine");
        std::fs::create_dir_all(&tmp_engine).expect("create temp sprite dir");
        std::fs::copy(&manifest_path, tmp_engine.join("sprite_manifest.json"))
            .expect("copy manifest");

        for kind in SpriteKind::ALL {
            let file_name = sprites_obj[kind.manifest_key()]["file"]
                .as_str()
                .expect("file name");
            let src = engine_sprites_dir.join(file_name);
            let dst = tmp_engine.join(file_name);
            if src.exists() {
                std::fs::copy(&src, &dst).expect("copy sprite PNG");
            } else {
                let img = image::RgbaImage::from_pixel(16, 16, image::Rgba([184, 192, 202, 255]));
                let mut f = std::fs::File::create(&dst).expect("create synthetic sprite PNG");
                img.write_to(&mut f, image::ImageFormat::Png)
                    .expect("encode synthetic PNG");
            }
        }

        let mut full_renderer = Engine2DRenderer::new(tmp_dir.clone());
        full_renderer.ensure_textures(&ctx);
        assert_eq!(
            full_renderer.sprite_count_loaded(),
            SpriteKind::COUNT,
            "all 14 manifest sprites must upload when present on disk"
        );
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn loads_available_cad_sprites_and_renders_all_layouts() {
        let assets = assets_root();
        let ctx = egui::Context::default();
        let mut renderer = Engine2DRenderer::new(assets.clone());
        renderer.ensure_textures(&ctx);

        // 13 PNGs are present on disk (block_frame.png falls back gracefully to CAD vectors).
        assert!(renderer.sprite_count_loaded() >= 13);

        let presets = [
            "moto_155_sohc_vva.json",
            "moto_250_single_dohc.json",
            "moto_1000_i4_superbike.json",
            "car_boxer_ej25_turbo.json",
            "car_v8_twinturbo_dct.json",
            "car_60cyl_stress.json",
            "car_rotary_2rotor.json",
        ];

        let amber_palette = RendererPalette {
            bg: egui::Color32::from_rgb(0x0E, 0x0B, 0x08),
            surface: egui::Color32::from_rgb(0x16, 0x12, 0x0C),
            accent: egui::Color32::from_rgb(0xE8, 0x9B, 0x3C),
            ..RendererPalette::default()
        };

        for preset in presets {
            let json_path = assets.join("engines").join(preset);
            let json = std::fs::read_to_string(&json_path).expect("preset readable");
            let cfg = EngineConfig::from_json_str(&json).expect("preset valid");
            let mut sim = SimulationEngine::new(cfg.clone());
            sim.ignition_on = true;
            sim.starter_on = true;
            sim.step_frame(1.0 / 60.0, |_, _| {});
            let mut snap = TelemetrySnapshot::default();
            sim.build_snapshot(&mut snap);

            let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 600.0));
            let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
                renderer.render(ui, rect, &snap, Some(&cfg), &RendererPalette::default(), 1.0);
                // Also verify rendering with cfg = None fallback and alternate palette
                renderer.render(ui, rect, &snap, None, &amber_palette, 1.25);
            });
            assert_shapes_finite(&out);
            drain_textures_delta(&ctx, &mut out);
        }

        // Also test Rotary SidePort variant and Piston SOHC 2V variant explicitly.
        let mut rotary_side_cfg = EngineConfig::from_json_str(
            &std::fs::read_to_string(assets.join("engines/car_rotary_2rotor.json"))
                .expect("rotary preset"),
        )
        .expect("valid rotary");
        if let Some(ref mut rot) = rotary_side_cfg.rotary {
            rot.porting = RotaryPorting::SidePort;
        }
        let mut rotary_snap = TelemetrySnapshot::default();
        SimulationEngine::new(rotary_side_cfg.clone()).build_snapshot(&mut rotary_snap);
        rotary_snap.ignition_on = true;
        rotary_snap.cyls[0].combustion_glow = 0.90;
        rotary_snap.cyls[0].intake_lift_mm = 8.0;
        rotary_snap.cyls[0].exhaust_lift_mm = 7.0;

        let mut sohc_2v_snap = TelemetrySnapshot {
            valvetrain_type: ValvetrainType::Sohc2V,
            ignition_on: true,
            ..Default::default()
        };
        sohc_2v_snap.cyls[0].intake_lift_mm = 7.5;
        sohc_2v_snap.cyls[0].combustion_glow = 0.85;

        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(640.0, 480.0));
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            renderer.render(
                ui,
                rect,
                &rotary_snap,
                Some(&rotary_side_cfg),
                &RendererPalette::default(),
                1.0,
            );
            renderer.render(
                ui,
                rect,
                &sohc_2v_snap,
                None,
                &RendererPalette::default(),
                1.0,
            );
        });
        assert_shapes_finite(&out);
        drain_textures_delta(&ctx, &mut out);
    }

    #[test]
    fn renders_radial_and_sohc_vtec_states() {
        let mut cfg = EngineConfig::from_json_str(
            &std::fs::read_to_string(assets_root().join("engines/moto_155_sohc_vva.json"))
                .expect("sohc preset"),
        )
        .expect("valid");
        cfg.layout = EngineLayout::Radial;
        cfg.banks[0].cyls = 7;
        cfg.firing_order = Some((0..7).collect());

        let sim = SimulationEngine::new(cfg.clone());
        let mut snap = TelemetrySnapshot::default();
        sim.build_snapshot(&mut snap);
        snap.vtec_engaged = true;
        snap.ignition_on = true;
        snap.cyls[0].combustion_glow = 0.92;
        snap.cyls[0].intake_lift_mm = 7.5;
        snap.cyls[1].exhaust_lift_mm = 6.8;

        let ctx = egui::Context::default();
        let mut renderer = Engine2DRenderer::new(assets_root());
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(640.0, 480.0));
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            renderer.render(ui, rect, &snap, Some(&cfg), &RendererPalette::default(), 1.0);
        });
        assert_shapes_finite(&out);
        drain_textures_delta(&ctx, &mut out);
    }

    #[test]
    fn handles_extreme_rects_and_snapshot_bounds_without_panic() {
        let ctx = egui::Context::default();
        let mut renderer = Engine2DRenderer::new(assets_root());
        let mut snap = TelemetrySnapshot {
            cyl_count: 0,
            ignition_on: true,
            ..Default::default()
        };

        let tiny = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(2.0, 2.0));
        let normal = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(400.0, 400.0));
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            renderer.render(ui, tiny, &snap, None, &RendererPalette::default(), 1.0);
            for layout in [EngineLayout::Piston, EngineLayout::Radial, EngineLayout::Rotary] {
                snap.engine_layout = layout;
                renderer.render(
                    ui,
                    normal,
                    &snap,
                    None,
                    &RendererPalette::default(),
                    f32::NAN,
                );
            }
        });
        assert_shapes_finite(&out);
        drain_textures_delta(&ctx, &mut out);
    }

    #[test]
    fn graceful_vector_fallback_when_sprites_missing() {
        let ctx = egui::Context::default();
        let mut renderer = Engine2DRenderer::new(PathBuf::from("/nonexistent_assets_dir"));
        renderer.ensure_textures(&ctx);
        assert_eq!(renderer.sprite_count_loaded(), 0);

        let mut snap = TelemetrySnapshot {
            ignition_on: true,
            valvetrain_type: ValvetrainType::Sohc4V,
            ..Default::default()
        };
        snap.cyls[0].combustion_glow = 0.85;
        snap.cyls[0].intake_lift_mm = 6.0;
        snap.cyls[0].exhaust_lift_mm = 4.0;

        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(500.0, 500.0));
        for (layout, vt) in [
            (EngineLayout::Piston, ValvetrainType::Sohc4V),
            (EngineLayout::Piston, ValvetrainType::Dohc4V),
            (EngineLayout::Radial, ValvetrainType::Dohc4V),
            (EngineLayout::Rotary, ValvetrainType::RotaryPort),
        ] {
            snap.engine_layout = layout;
            snap.valvetrain_type = vt;
            let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
                renderer.render(ui, rect, &snap, None, &RendererPalette::default(), 1.0);
            });
            assert_shapes_finite(&out);
            drain_textures_delta(&ctx, &mut out);
        }
    }

    fn key_press_input(key: egui::Key) -> egui::RawInput {
        egui::RawInput {
            events: vec![egui::Event::Key {
                key,
                physical_key: Some(key),
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers::NONE,
            }],
            ..Default::default()
        }
    }

    #[test]
    fn boxer_and_rotary_rear_alignment_has_zero_offset() {
        assert_eq!(DEPTH_OFFSET, egui::Vec2::ZERO);
        assert!((compute_depth_shade(0, 3) - 1.0).abs() < 1e-5);
        assert!((compute_depth_shade(1, 3) - 0.62).abs() < 1e-5);
        assert!((compute_depth_shade(2, 3) - 0.42).abs() < 1e-5);
        assert!((compute_depth_shade(3, 3) - 0.28).abs() < 1e-5);
        assert!((compute_depth_shade(1, 1) - 0.62).abs() < 1e-5);

        let assets = assets_root();
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 600.0));
        let ctx = egui::Context::default();
        let mut renderer = Engine2DRenderer::new(assets.clone());
        renderer.ensure_textures(&ctx);

        // 1. Boxer-4 (car_boxer_ej25_turbo): front & rear cylinders on each bank share exact (0, 0) offset.
        let boxer_json =
            std::fs::read_to_string(assets.join("engines/car_boxer_ej25_turbo.json"))
                .expect("boxer preset readable");
        let boxer_cfg = EngineConfig::from_json_str(&boxer_json).expect("boxer preset valid");
        let mut boxer_sim = SimulationEngine::new(boxer_cfg.clone());
        boxer_sim.ignition_on = true;
        boxer_sim.starter_on = true;
        for _ in 0..8 {
            boxer_sim.step_frame(1.0 / 60.0, |_, _| {});
        }
        let mut boxer_snap = TelemetrySnapshot::default();
        boxer_sim.build_snapshot(&mut boxer_snap);

        let boxer_centers =
            piston_view::cylinder_head_centers(rect, &boxer_snap, Some(&boxer_cfg), 1.0, 0.0);
        assert_eq!(boxer_centers.len(), 4);
        // Bank 0 (+90 deg): cyl 0 (front) vs cyl 1 (rear)
        assert!((boxer_centers[1].0 - boxer_centers[0].0).length() < 1e-4);
        assert!(
            (boxer_centers[1].1 - boxer_centers[0].1).length() < 1e-4,
            "Boxer Bank 0 rear cylinder bore/head center must have (0, 0) offset"
        );
        // Bank 1 (-90 deg): cyl 2 (front) vs cyl 3 (rear)
        assert!((boxer_centers[3].0 - boxer_centers[2].0).length() < 1e-4);
        assert!(
            (boxer_centers[3].1 - boxer_centers[2].1).length() < 1e-4,
            "Boxer Bank 1 rear cylinder bore/head center must have (0, 0) offset"
        );
        // Opposed banks remain mirrored horizontally with zero vertical stagger
        assert!(boxer_centers[0].1.x > boxer_centers[0].0.x);
        assert!(boxer_centers[2].1.x < boxer_centers[2].0.x);
        assert!((boxer_centers[0].1.y - boxer_centers[2].1.y).abs() < 1e-4);
        // Depth is separated by piston/crankpin phase, not geometric offset
        assert!(
            (boxer_snap.cyls[0].wrist_y - boxer_snap.cyls[1].wrist_y).abs() > 1e-3,
            "Boxer front/rear pistons must have distinct kinematic phase"
        );

        let mut boxer_out = ctx.run_ui(egui::RawInput::default(), |ui| {
            renderer.render(
                ui,
                rect,
                &boxer_snap,
                Some(&boxer_cfg),
                &RendererPalette::default(),
                1.0,
            );
        });
        assert_shapes_finite(&boxer_out);
        drain_textures_delta(&ctx, &mut boxer_out);

        // 2. 2-Rotor Rotary (car_rotary_2rotor): front & rear housings share exact (0, 0) offset.
        let rotary_json =
            std::fs::read_to_string(assets.join("engines/car_rotary_2rotor.json"))
                .expect("rotary preset readable");
        let rotary_cfg = EngineConfig::from_json_str(&rotary_json).expect("rotary preset valid");
        let mut rotary_sim = SimulationEngine::new(rotary_cfg.clone());
        rotary_sim.ignition_on = true;
        rotary_sim.starter_on = true;
        for _ in 0..8 {
            rotary_sim.step_frame(1.0 / 60.0, |_, _| {});
        }
        let mut rotary_snap = TelemetrySnapshot::default();
        rotary_sim.build_snapshot(&mut rotary_snap);

        let rotary_centers =
            rotary_view::rotor_housing_centers(rect, &rotary_snap, Some(&rotary_cfg), 1.0, 0.0);
        assert_eq!(rotary_centers.len(), 2);
        assert!((rotary_centers[0].0 - rect.center()).length() < 1e-4);
        assert!(
            (rotary_centers[1].0 - rotary_centers[0].0).length() < 1e-4,
            "2-Rotor rear housing center must have (0, 0) offset"
        );
        assert!(
            (rotary_centers[1].1 - rotary_centers[0].1).length() > 1.0,
            "Front and rear rotor eccentric centers must stay 180 deg out of phase"
        );

        let mut rotary_out = ctx.run_ui(egui::RawInput::default(), |ui| {
            renderer.render(
                ui,
                rect,
                &rotary_snap,
                Some(&rotary_cfg),
                &RendererPalette::default(),
                1.0,
            );
        });
        assert_shapes_finite(&rotary_out);
        drain_textures_delta(&ctx, &mut rotary_out);
    }

    #[test]
    fn view_rotation_and_render_layer_shortcuts_work() {
        let assets = assets_root();
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 600.0));
        let ctx = egui::Context::default();
        let mut renderer = Engine2DRenderer::new(assets.clone());
        assert_eq!(renderer.view_rotation_rad, 0.0);
        assert_eq!(renderer.render_layer_limit, None);

        let i4_json = std::fs::read_to_string(assets.join("engines/moto_1000_i4_superbike.json"))
            .expect("i4 preset readable");
        let i4_cfg = EngineConfig::from_json_str(&i4_json).expect("i4 preset valid");
        let i4_sim = SimulationEngine::new(i4_cfg.clone());
        let mut i4_snap = TelemetrySnapshot::default();
        i4_sim.build_snapshot(&mut i4_snap);

        // View rotation via F2 (+15 deg), F1 (-15 deg), F3 (reset 0.0)
        let mut out = ctx.run_ui(key_press_input(egui::Key::F2), |ui| {
            renderer.render(
                ui,
                rect,
                &i4_snap,
                Some(&i4_cfg),
                &RendererPalette::default(),
                1.0,
            );
        });
        assert!((renderer.view_rotation_rad - VIEW_ROTATION_STEP_RAD).abs() < 1e-5);
        assert_shapes_finite(&out);
        drain_textures_delta(&ctx, &mut out);

        // Even while rotated, rear cylinders maintain exact (0, 0) offset with front cylinder
        let rot_centers = piston_view::cylinder_head_centers(
            rect,
            &i4_snap,
            Some(&i4_cfg),
            1.0,
            renderer.view_rotation_rad,
        );
        for cyl_idx in 1..rot_centers.len() {
            assert!((rot_centers[cyl_idx].1 - rot_centers[0].1).length() < 1e-4);
        }

        let mut out = ctx.run_ui(key_press_input(egui::Key::F1), |ui| {
            renderer.render(
                ui,
                rect,
                &i4_snap,
                Some(&i4_cfg),
                &RendererPalette::default(),
                1.0,
            );
        });
        assert_eq!(renderer.view_rotation_rad, 0.0);
        drain_textures_delta(&ctx, &mut out);

        let mut out = ctx.run_ui(key_press_input(egui::Key::F1), |ui| {
            renderer.render(
                ui,
                rect,
                &i4_snap,
                Some(&i4_cfg),
                &RendererPalette::default(),
                1.0,
            );
        });
        assert!((renderer.view_rotation_rad + VIEW_ROTATION_STEP_RAD).abs() < 1e-5);
        drain_textures_delta(&ctx, &mut out);

        let mut out = ctx.run_ui(key_press_input(egui::Key::F3), |ui| {
            renderer.render(
                ui,
                rect,
                &i4_snap,
                Some(&i4_cfg),
                &RendererPalette::default(),
                1.0,
            );
        });
        assert_eq!(renderer.view_rotation_rad, 0.0);
        drain_textures_delta(&ctx, &mut out);

        // Baseline shape count with all 4 layers
        let mut full_out = ctx.run_ui(egui::RawInput::default(), |ui| {
            renderer.render(
                ui,
                rect,
                &i4_snap,
                Some(&i4_cfg),
                &RendererPalette::default(),
                1.0,
            );
        });
        let full_shapes = full_out.shapes.len();
        drain_textures_delta(&ctx, &mut full_out);

        // Step down layers via Comma (None -> Some(3) -> Some(2) -> Some(1) -> clamped Some(1))
        for expected in [Some(3), Some(2), Some(1), Some(1)] {
            let mut out = ctx.run_ui(key_press_input(egui::Key::Comma), |ui| {
                renderer.render(
                    ui,
                    rect,
                    &i4_snap,
                    Some(&i4_cfg),
                    &RendererPalette::default(),
                    1.0,
                );
            });
            assert_eq!(renderer.render_layer_limit, expected);
            assert_shapes_finite(&out);
            if expected == Some(1) {
                assert!(out.shapes.len() < full_shapes);
            }
            drain_textures_delta(&ctx, &mut out);
        }

        // Step up layers via M (Some(1) -> Some(2) -> Some(3) -> None)
        for expected in [Some(2), Some(3), None] {
            let mut out = ctx.run_ui(key_press_input(egui::Key::M), |ui| {
                renderer.render(
                    ui,
                    rect,
                    &i4_snap,
                    Some(&i4_cfg),
                    &RendererPalette::default(),
                    1.0,
                );
            });
            assert_eq!(renderer.render_layer_limit, expected);
            assert_shapes_finite(&out);
            drain_textures_delta(&ctx, &mut out);
        }

        // Verify rotary + Some(0) + rotated rendering stay finite and clean
        let rotary_json =
            std::fs::read_to_string(assets.join("engines/car_rotary_2rotor.json"))
                .expect("rotary preset");
        let rotary_cfg = EngineConfig::from_json_str(&rotary_json).expect("valid rotary");
        let mut rotary_snap = TelemetrySnapshot::default();
        SimulationEngine::new(rotary_cfg.clone()).build_snapshot(&mut rotary_snap);
        renderer.view_rotation_rad = std::f32::consts::FRAC_PI_2;
        renderer.render_layer_limit = Some(1);
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            renderer.render(
                ui,
                rect,
                &rotary_snap,
                Some(&rotary_cfg),
                &RendererPalette::default(),
                1.0,
            );
        });
        assert_shapes_finite(&out);
        drain_textures_delta(&ctx, &mut out);

        renderer.render_layer_limit = Some(0);
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            renderer.render(
                ui,
                rect,
                &i4_snap,
                Some(&i4_cfg),
                &RendererPalette::default(),
                1.0,
            );
        });
        assert_shapes_finite(&out);
        drain_textures_delta(&ctx, &mut out);
    }
}
