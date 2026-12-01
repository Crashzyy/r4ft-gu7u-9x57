use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use serde::Deserialize;

/// Logical identifier for each of the 14 CAD engine sprites in `sprite_manifest.json`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(usize)]
pub enum SpriteKind {
    Piston = 0,
    ConrodBigEnd = 1,
    CrankCounterweight = 2,
    CrankHub = 3,
    CrankTriggerWheel = 4,
    CylinderHead = 5,
    IntakeValve = 6,
    ExhaustValve = 7,
    BlockFrame = 8,
    CamLobe = 9,
    SparkPlug = 10,
    RotaryRotor = 11,
    RotaryHousing = 12,
    RockerArm = 13,
}

impl SpriteKind {
    pub const COUNT: usize = 14;

    pub const ALL: [Self; Self::COUNT] = [
        Self::Piston,
        Self::ConrodBigEnd,
        Self::CrankCounterweight,
        Self::CrankHub,
        Self::CrankTriggerWheel,
        Self::CylinderHead,
        Self::IntakeValve,
        Self::ExhaustValve,
        Self::BlockFrame,
        Self::CamLobe,
        Self::SparkPlug,
        Self::RotaryRotor,
        Self::RotaryHousing,
        Self::RockerArm,
    ];

    pub const fn manifest_key(self) -> &'static str {
        match self {
            Self::Piston => "piston",
            Self::ConrodBigEnd => "conrod_big_end",
            Self::CrankCounterweight => "crank_counterweight",
            Self::CrankHub => "crank_hub",
            Self::CrankTriggerWheel => "crank_trigger_wheel",
            Self::CylinderHead => "cylinder_head",
            Self::IntakeValve => "intake_valve",
            Self::ExhaustValve => "exhaust_valve",
            Self::BlockFrame => "block_frame",
            Self::CamLobe => "cam_lobe",
            Self::SparkPlug => "spark_plug",
            Self::RotaryRotor => "rotary_rotor",
            Self::RotaryHousing => "rotary_housing",
            Self::RockerArm => "rocker_arm",
        }
    }

    pub const fn default_file(self) -> &'static str {
        match self {
            Self::Piston => "piston.png",
            Self::ConrodBigEnd => "conrod_big_end.png",
            Self::CrankCounterweight => "crank_counterweight.png",
            Self::CrankHub => "crank_hub.png",
            Self::CrankTriggerWheel => "crank_trigger_wheel.png",
            Self::CylinderHead => "cylinder_head.png",
            Self::IntakeValve => "intake_valve.png",
            Self::ExhaustValve => "exhaust_valve.png",
            Self::BlockFrame => "block_frame.png",
            Self::CamLobe => "cam_lobe.png",
            Self::SparkPlug => "spark_plug.png",
            Self::RotaryRotor => "rotary_rotor.png",
            Self::RotaryHousing => "rotary_housing.png",
            Self::RockerArm => "rocker_arm.png",
        }
    }

    pub const fn default_size(self) -> [u32; 2] {
        match self {
            Self::SparkPlug => [256, 512],
            _ => [512, 512],
        }
    }

    pub const fn default_pivot(self) -> [f32; 2] {
        match self {
            Self::Piston => [0.5, 0.58],
            Self::ConrodBigEnd => [0.5, 0.36],
            Self::CrankCounterweight => [0.42, 0.5],
            Self::CrankHub => [0.5, 0.5],
            Self::CrankTriggerWheel => [0.5, 0.5],
            Self::CylinderHead => [0.5, 0.72],
            Self::IntakeValve => [0.5, 0.92],
            Self::ExhaustValve => [0.5, 0.92],
            Self::BlockFrame => [0.5, 0.5],
            Self::CamLobe => [0.5, 0.58],
            Self::SparkPlug => [0.5, 0.94],
            Self::RotaryRotor => [0.5, 0.5],
            Self::RotaryHousing => [0.5, 0.5],
            Self::RockerArm => [0.5, 0.5],
        }
    }
}

/// Deserialized sprite entry from `sprite_manifest.json`.
#[derive(Debug, Clone, Deserialize)]
pub struct SpriteManifestEntry {
    #[serde(alias = "path")]
    pub file: String,
    #[serde(default)]
    pub size: Option<[u32; 2]>,
    #[serde(default)]
    pub width: Option<u32>,
    #[serde(default)]
    pub height: Option<u32>,
    #[serde(default = "default_pivot")]
    pub pivot: [f32; 2],
    #[serde(default)]
    pub note: Option<String>,
}

fn default_pivot() -> [f32; 2] {
    [0.5, 0.5]
}

impl SpriteManifestEntry {
    pub fn resolved_size(&self, actual_w: u32, actual_h: u32) -> [u32; 2] {
        if let Some([w, h]) = self.size {
            return [w.max(1), h.max(1)];
        }
        if let (Some(w), Some(h)) = (self.width, self.height) {
            return [w.max(1), h.max(1)];
        }
        [actual_w.max(1), actual_h.max(1)]
    }

    pub fn resolved_pivot_norm(&self, w: u32, h: u32) -> [f32; 2] {
        let [px, py] = self.pivot;
        let nx = if px > 1.0 && w > 0 {
            px / w as f32
        } else {
            px
        };
        let ny = if py > 1.0 && h > 0 {
            py / h as f32
        } else {
            py
        };
        [nx.clamp(0.0, 1.0), ny.clamp(0.0, 1.0)]
    }
}

#[derive(Debug, Clone, Deserialize)]
struct SpriteManifestDoc {
    #[serde(default)]
    sprites: BTreeMap<String, SpriteManifestEntry>,
}

/// GPU-uploaded sprite handle paired with its pixel dimensions and normalized pivot.
#[derive(Clone)]
pub struct LoadedSprite {
    _handle: egui::TextureHandle,
    pub texture_id: egui::TextureId,
    pub size_px: [u32; 2],
    pub pivot_norm: [f32; 2],
}

/// Fixed-array sprite atlas holding up to 14 CAD sprites with graceful missing-file fallback.
pub struct SpriteAtlas {
    sprites_dir: PathBuf,
    slots: [Option<LoadedSprite>; SpriteKind::COUNT],
    load_attempted: bool,
    loaded_count: usize,
}

impl SpriteAtlas {
    pub fn new(assets_dir: PathBuf) -> Self {
        let sprites_dir = resolve_sprites_dir(&assets_dir);
        Self {
            sprites_dir,
            slots: std::array::from_fn(|_| None),
            load_attempted: false,
            loaded_count: 0,
        }
    }

    pub fn ensure_textures(&mut self, ctx: &egui::Context) {
        if self.load_attempted {
            return;
        }
        self.load_attempted = true;

        let manifest_path = self.sprites_dir.join("sprite_manifest.json");
        let parsed_manifest = std::fs::read_to_string(&manifest_path)
            .ok()
            .and_then(|txt| serde_json::from_str::<SpriteManifestDoc>(&txt).ok());

        let mut loaded = 0usize;
        for kind in SpriteKind::ALL {
            let key = kind.manifest_key();
            let entry = parsed_manifest
                .as_ref()
                .and_then(|doc| doc.sprites.get(key));

            let rel_path = entry
                .map(|e| e.file.as_str())
                .unwrap_or_else(|| kind.default_file());
            let full_path = self.sprites_dir.join(rel_path);

            let Ok(bytes) = std::fs::read(&full_path) else {
                continue;
            };
            let Ok(dyn_img) = image::load_from_memory(&bytes) else {
                continue;
            };

            let mut rgba = dyn_img.to_rgba8();
            let (actual_w, actual_h) = rgba.dimensions();
            if actual_w == 0 || actual_h == 0 {
                continue;
            }

            // Normalize the CAD metallic fill (#B8C0CA) to pure white so runtime palette tinting
            // hits DESIGN.md flat colors exactly while preserving the darker #74787E outline.
            normalize_cad_fill_to_white(rgba.as_mut());

            let color_image = egui::ColorImage::from_rgba_unmultiplied(
                [actual_w as usize, actual_h as usize],
                rgba.as_raw(),
            );
            let tex_name = format!("engine_cad_{key}");
            let handle = ctx.load_texture(tex_name, color_image, egui::TextureOptions::LINEAR);
            let texture_id = handle.id();

            let (size_px, pivot_norm) = if let Some(meta) = entry {
                let sz = meta.resolved_size(actual_w, actual_h);
                let pv = meta.resolved_pivot_norm(sz[0], sz[1]);
                (sz, pv)
            } else {
                ([actual_w, actual_h], kind.default_pivot())
            };

            self.slots[kind as usize] = Some(LoadedSprite {
                _handle: handle,
                texture_id,
                size_px,
                pivot_norm,
            });
            loaded += 1;
        }
        self.loaded_count = loaded;
    }

    #[inline]
    pub fn get(&self, kind: SpriteKind) -> Option<&LoadedSprite> {
        self.slots[kind as usize].as_ref()
    }

    #[inline]
    pub fn loaded_count(&self) -> usize {
        self.loaded_count
    }
}

fn resolve_sprites_dir(assets_dir: &Path) -> PathBuf {
    let nested = assets_dir.join("sprites").join("engine");
    if nested.join("sprite_manifest.json").exists() || nested.exists() {
        return nested;
    }
    if assets_dir.join("sprite_manifest.json").exists() {
        return assets_dir.to_path_buf();
    }
    nested
}

fn normalize_cad_fill_to_white(rgba: &mut [u8]) {
    // Source CAD fill in sprite_manifest.json is #B8C0CA (184, 192, 202).
    // Scaling RGB channels onto 255 preserves alpha and keeps #74787E outlines around ~62%.
    const SCALE_R: f32 = 255.0 / 184.0;
    const SCALE_G: f32 = 255.0 / 192.0;
    const SCALE_B: f32 = 255.0 / 202.0;

    let (pixels, _) = rgba.as_chunks_mut::<4>();
    for px in pixels {
        if px[3] == 0 {
            continue;
        }
        px[0] = ((px[0] as f32) * SCALE_R).round().clamp(0.0, 255.0) as u8;
        px[1] = ((px[1] as f32) * SCALE_G).round().clamp(0.0, 255.0) as u8;
        px[2] = ((px[2] as f32) * SCALE_B).round().clamp(0.0, 255.0) as u8;
    }
}

/// Draws a textured sprite quad rotated around `pivot_norm` at screen position `world_pos`.
pub fn draw_rotated_sprite(
    painter: &egui::Painter,
    texture: egui::TextureId,
    world_pos: egui::Pos2,
    size_px: egui::Vec2,
    angle_rad: f32,
    pivot_norm: [f32; 2],
    tint: egui::Color32,
) {
    draw_rotated_sprite_flipped(
        painter,
        texture,
        world_pos,
        size_px,
        angle_rad,
        pivot_norm,
        false,
        tint,
    );
}

/// Draws a textured sprite quad rotated around `pivot_norm`, with optional horizontal mirroring.
#[allow(clippy::too_many_arguments)]
pub fn draw_rotated_sprite_flipped(
    painter: &egui::Painter,
    texture: egui::TextureId,
    world_pos: egui::Pos2,
    size_px: egui::Vec2,
    angle_rad: f32,
    pivot_norm: [f32; 2],
    flip_x: bool,
    tint: egui::Color32,
) {
    if size_px.x <= 0.2 || size_px.y <= 0.2 || tint.a() == 0 {
        return;
    }

    let eff_px = if flip_x {
        1.0 - pivot_norm[0]
    } else {
        pivot_norm[0]
    };
    let left = -eff_px * size_px.x;
    let right = (1.0 - eff_px) * size_px.x;
    let top = -pivot_norm[1] * size_px.y;
    let bottom = (1.0 - pivot_norm[1]) * size_px.y;

    let (u_left, u_right) = if flip_x { (1.0, 0.0) } else { (0.0, 1.0) };
    let (sin_a, cos_a) = angle_rad.sin_cos();

    let transform = |lx: f32, ly: f32| -> egui::Pos2 {
        egui::pos2(
            world_pos.x + lx * cos_a - ly * sin_a,
            world_pos.y + lx * sin_a + ly * cos_a,
        )
    };

    let mut mesh = egui::epaint::Mesh::with_texture(texture);
    mesh.vertices.reserve_exact(4);
    mesh.indices.reserve_exact(6);

    mesh.vertices.push(egui::epaint::Vertex {
        pos: transform(left, top),
        uv: egui::pos2(u_left, 0.0),
        color: tint,
    });
    mesh.vertices.push(egui::epaint::Vertex {
        pos: transform(right, top),
        uv: egui::pos2(u_right, 0.0),
        color: tint,
    });
    mesh.vertices.push(egui::epaint::Vertex {
        pos: transform(right, bottom),
        uv: egui::pos2(u_right, 1.0),
        color: tint,
    });
    mesh.vertices.push(egui::epaint::Vertex {
        pos: transform(left, bottom),
        uv: egui::pos2(u_left, 1.0),
        color: tint,
    });
    mesh.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);

    painter.add(mesh);
}

/// Draws a flat-colored 4-corner oriented quad (used for rotated sleeves, beams, and ports).
pub fn draw_flat_quad(
    painter: &egui::Painter,
    corners: [egui::Pos2; 4],
    color: egui::Color32,
) {
    if color.a() == 0 {
        return;
    }
    let mut mesh = egui::epaint::Mesh::default();
    mesh.reserve_vertices(4);
    mesh.reserve_triangles(2);
    for pos in corners {
        mesh.colored_vertex(pos, color);
    }
    mesh.indices.extend_from_slice(&[0, 1, 2, 0, 2, 3]);
    painter.add(mesh);
}

/// Draws multiple flat-colored 4-corner quads in a single untextured mesh.
pub fn draw_flat_quads(
    painter: &egui::Painter,
    quads: &[[egui::Pos2; 4]],
    color: egui::Color32,
) {
    if quads.is_empty() || color.a() == 0 {
        return;
    }
    let mut mesh = egui::epaint::Mesh::default();
    mesh.reserve_vertices(quads.len() * 4);
    mesh.reserve_triangles(quads.len() * 2);
    for corners in quads {
        let base = mesh.vertices.len() as u32;
        for pos in *corners {
            mesh.colored_vertex(pos, color);
        }
        mesh.indices
            .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    painter.add(mesh);
}

/// Draws a flat-colored convex or star-shaped polygon around `center` using stack points.
pub fn draw_flat_fan(
    painter: &egui::Painter,
    center: egui::Pos2,
    ring_pts: &[egui::Pos2],
    color: egui::Color32,
) {
    if ring_pts.len() < 3 || color.a() == 0 {
        return;
    }
    let mut mesh = egui::epaint::Mesh::default();
    mesh.reserve_vertices(ring_pts.len() + 1);
    mesh.reserve_triangles(ring_pts.len());
    mesh.colored_vertex(center, color);
    for &p in ring_pts {
        mesh.colored_vertex(p, color);
    }
    let n = ring_pts.len() as u32;
    for i in 0..n {
        let next = if i + 1 < n { i + 1 } else { 0 };
        mesh.add_triangle(0, 1 + i, 1 + next);
    }
    painter.add(mesh);
}

/// Draws a closed polyline from stack points without heap-allocating a `Vec<Pos2>`.
pub fn draw_closed_outline(
    painter: &egui::Painter,
    pts: &[egui::Pos2],
    stroke: impl Into<egui::Stroke> + Copy,
) {
    let n = pts.len();
    if n < 2 {
        return;
    }
    let s: egui::Stroke = stroke.into();
    for i in 0..n {
        let next = if i + 1 < n { i + 1 } else { 0 };
        painter.line_segment([pts[i], pts[next]], s);
    }
}

/// Draws a tapered CAD rod beam between `a` and `b` with flat fill and optional crisp border.
pub fn draw_tapered_beam(
    painter: &egui::Painter,
    a: egui::Pos2,
    b: egui::Pos2,
    half_width_a: f32,
    half_width_b: f32,
    fill: egui::Color32,
    outline: Option<egui::Color32>,
) {
    let delta = b - a;
    let len = delta.length();
    if len <= 0.5 {
        return;
    }
    let dir = delta / len;
    let perp = egui::vec2(-dir.y, dir.x);
    let corners = [
        a - perp * half_width_a,
        a + perp * half_width_a,
        b + perp * half_width_b,
        b - perp * half_width_b,
    ];
    draw_flat_quad(painter, corners, fill);
    if let Some(stroke_col) = outline {
        let stroke = egui::Stroke::new(1.0, stroke_col);
        painter.line_segment([corners[0], corners[3]], stroke);
        painter.line_segment([corners[1], corners[2]], stroke);
    }
}

/// Linearly blends `color` toward `target` where `amount = 1.0` preserves `color`.
#[inline]
pub fn shade_color(color: egui::Color32, target: egui::Color32, amount: f32) -> egui::Color32 {
    let t = amount.clamp(0.0, 1.0);
    let c = color.to_srgba_unmultiplied();
    let b = target.to_srgba_unmultiplied();
    let lerp = |x: u8, y: u8| -> u8 {
        ((y as f32) + ((x as f32) - (y as f32)) * t)
            .round()
            .clamp(0.0, 255.0) as u8
    };
    egui::Color32::from_rgba_unmultiplied(
        lerp(c[0], b[0]),
        lerp(c[1], b[1]),
        lerp(c[2], b[2]),
        c[3],
    )
}

/// Applies normalized alpha `[0.0..=1.0]` onto `color` preserving unmultiplied sRGB hue.
#[inline]
pub fn color_with_alpha(color: egui::Color32, alpha_norm: f32) -> egui::Color32 {
    let [r, g, b, _] = color.to_srgba_unmultiplied();
    let a = (alpha_norm.clamp(0.0, 1.0) * 255.0).round() as u8;
    egui::Color32::from_rgba_unmultiplied(r, g, b, a)
}
