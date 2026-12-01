use std::f32::consts::{FRAC_PI_2, PI, TAU};

use egui::epaint::{PathShape, PathStroke};
use egui::{Color32, Pos2, Rect, Shape, Stroke};
use glam::{Mat3, Vec3};
use sim_core::{
    EngineConfig, EngineLayout, ExhaustMaterial, ExhaustTopology, HeaderStyle, InductionType,
    MufflerStyle, PipeNode3D, PipeNodeType, PlenumShape, RotaryPorting, SuperchargerType,
    ValvetrainType, Vec3Pos,
};

use super::Studio3DPalette;
use super::camera::Camera3D;

const FLOOR_Y: f32 = -0.85;
const MAX_LEGIBLE_RUNNERS: usize = 20;

/// Projected 2D primitive tagged with view-space depth for painter's sorting.
#[derive(Debug, Clone)]
pub enum RenderGeom {
    Poly {
        pts: [Pos2; 4],
        len: u8,
        fill: Color32,
        stroke: Stroke,
    },
    Line {
        a: Pos2,
        b: Pos2,
        stroke: Stroke,
    },
    Circle {
        center: Pos2,
        radius: f32,
        fill: Color32,
        stroke: Stroke,
    },
}

#[derive(Debug, Clone)]
pub struct RenderItem {
    pub depth: f32,
    pub geom: RenderGeom,
}

/// 2D signed area `(p1 - p0) x (p2 - p0)` in screen coordinates (Y-down).
///
/// For outward-wound 3D polygons projected by `Camera3D::project_3d`, front-facing
/// faces have strictly positive signed area (`> 0.0`) and back-facing faces have `<= 0.0`.
#[inline]
pub fn signed_screen_area_2d(p0: Pos2, p1: Pos2, p2: Pos2) -> f32 {
    (p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x)
}

/// Pseudo-directional flat CAD shading (zero gradients: one solid color per polygon face).
#[inline]
pub fn shade_flat_cad(base: Color32, normal: Vec3) -> Color32 {
    let key_dir = Vec3::new(-0.42, 0.84, -0.34).normalize();
    let rim_dir = Vec3::new(0.35, -0.22, 0.72).normalize();
    let n = normal.normalize_or_zero();
    let k = (0.5 * n.dot(key_dir) + 0.5).clamp(0.0, 1.0);
    let r = (0.5 * n.dot(rim_dir) + 0.5).clamp(0.0, 1.0);
    let factor = (0.56 + 0.40 * k + 0.08 * r).clamp(0.45, 1.12);
    scale_color(base, factor)
}

#[inline]
pub fn scale_color(c: Color32, factor: f32) -> Color32 {
    let f = factor.max(0.0);
    let r = ((c.r() as f32) * f).round().clamp(0.0, 255.0) as u8;
    let g = ((c.g() as f32) * f).round().clamp(0.0, 255.0) as u8;
    let b = ((c.b() as f32) * f).round().clamp(0.0, 255.0) as u8;
    Color32::from_rgba_unmultiplied(r, g, b, c.a())
}

#[inline]
pub fn lerp_color(a: Color32, b: Color32, t: f32) -> Color32 {
    let k = t.clamp(0.0, 1.0);
    let r = (a.r() as f32 + (b.r() as f32 - a.r() as f32) * k).round() as u8;
    let g = (a.g() as f32 + (b.g() as f32 - a.g() as f32) * k).round() as u8;
    let bl = (a.b() as f32 + (b.b() as f32 - a.b() as f32) * k).round() as u8;
    let al = (a.a() as f32 + (b.a() as f32 - a.a() as f32) * k).round() as u8;
    Color32::from_rgba_unmultiplied(r, g, bl, al)
}

/// Sorts all projected faces/lines strictly back-to-front (largest `z_cam` drawn first).
pub fn sort_render_items_back_to_front(items: &mut [RenderItem]) {
    items.sort_by(|a, b| b.depth.total_cmp(&a.depth));
}

/// Emits sorted flat CAD geometry into `egui::Painter`.
pub fn emit_render_items(painter: &egui::Painter, items: &[RenderItem]) {
    for item in items {
        match &item.geom {
            RenderGeom::Poly {
                pts,
                len,
                fill,
                stroke,
            } => {
                let count = (*len as usize).min(4);
                if count >= 3 {
                    let path_stroke = if stroke.width > 0.0 {
                        PathStroke::new(stroke.width, stroke.color)
                    } else {
                        PathStroke::NONE
                    };
                    painter.add(Shape::Path(PathShape::convex_polygon(
                        pts[..count].to_vec(),
                        *fill,
                        path_stroke,
                    )));
                }
            }
            RenderGeom::Line { a, b, stroke } => {
                painter.line_segment([*a, *b], *stroke);
            }
            RenderGeom::Circle {
                center,
                radius,
                fill,
                stroke,
            } => {
                painter.circle(*center, *radius, *fill, *stroke);
            }
        }
    }
}

/// Projects a 3- or 4-vertex outward-wound polygon with strict backface culling and flat CAD shading.
pub fn push_polygon_face(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    verts: &[Vec3],
    base_color: Color32,
    stroke: Stroke,
    cull_backface: bool,
) -> bool {
    let count = verts.len();
    if count != 3 && count != 4 {
        return false;
    }

    let mut pts = [Pos2::ZERO; 4];
    let mut depth_sum = 0.0_f32;
    for (i, &v) in verts.iter().enumerate() {
        let Some((p, z_cam, _)) = cam.project_3d(v, rect) else {
            return false;
        };
        pts[i] = p;
        depth_sum += z_cam;
    }

    if cull_backface && signed_screen_area_2d(pts[0], pts[1], pts[2]) <= 0.0 {
        return false;
    }

    let n = (verts[1] - verts[0]).cross(verts[2] - verts[0]);
    let fill = shade_flat_cad(base_color, n);
    items.push(RenderItem {
        depth: depth_sum / count as f32,
        geom: RenderGeom::Poly {
            pts,
            len: count as u8,
            fill,
            stroke,
        },
    });
    true
}

/// Pushes an arbitrary oriented 3D box with outward-wound faces and backface culling.
#[allow(clippy::too_many_arguments)]
pub fn push_transformed_box(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    center: Vec3,
    size: Vec3,
    rot: Mat3,
    base_color: Color32,
    edge_color: Color32,
) {
    let hx = (size.x * 0.5).max(0.004);
    let hy = (size.y * 0.5).max(0.004);
    let hz = (size.z * 0.5).max(0.004);

    let local = [
        Vec3::new(-hx, -hy, -hz),
        Vec3::new(hx, -hy, -hz),
        Vec3::new(hx, hy, -hz),
        Vec3::new(-hx, hy, -hz),
        Vec3::new(-hx, -hy, hz),
        Vec3::new(hx, -hy, hz),
        Vec3::new(hx, hy, hz),
        Vec3::new(-hx, hy, hz),
    ];
    let world: [Vec3; 8] = std::array::from_fn(|i| center + rot * local[i]);

    // Strictly outward-wound faces assuming det(rot) == +1.
    const QUADS: [[usize; 4]; 6] = [
        [3, 7, 6, 2], // +Y top
        [0, 1, 5, 4], // -Y bottom
        [0, 3, 2, 1], // -Z front
        [5, 6, 7, 4], // +Z back
        [1, 2, 6, 5], // +X right
        [4, 7, 3, 0], // -X left
    ];

    let stroke = Stroke::new(1.0, edge_color);
    for q in QUADS {
        let face = [world[q[0]], world[q[1]], world[q[2]], world[q[3]]];
        push_polygon_face(items, cam, rect, &face, base_color, stroke, true);
    }
}

/// Convenience Z-axis-rotated 3D box for cylinder banks, valve covers, and mufflers.
#[allow(clippy::too_many_arguments)]
pub fn push_oriented_box(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    center: Vec3,
    size: Vec3,
    rot_z_rad: f32,
    base_color: Color32,
    edge_color: Color32,
) {
    let rot = Mat3::from_rotation_z(-rot_z_rad);
    push_transformed_box(items, cam, rect, center, size, rot, base_color, edge_color);
}

#[inline]
fn frame_from_dir(dir: Vec3, prev_u: Option<Vec3>) -> (Vec3, Vec3) {
    let mut u = if let Some(pu) = prev_u {
        let proj = pu - dir * pu.dot(dir);
        if proj.length_squared() > 1e-4 {
            proj.normalize()
        } else {
            Vec3::ZERO
        }
    } else {
        Vec3::ZERO
    };

    if u.length_squared() < 0.5 {
        let up_ref = if dir.y.abs() < 0.9 { Vec3::Y } else { Vec3::X };
        u = dir.cross(up_ref).normalize_or_zero();
        if u.length_squared() < 0.5 {
            u = Vec3::X;
        }
    }
    let v = dir.cross(u).normalize_or_zero();
    (u, v)
}

/// Pushes an N-sided tapered 3D tube segment between `p0` and `p1` (`sides = 8` for octagonal pipes).
#[allow(clippy::too_many_arguments)]
pub fn push_ngon_tube(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    p0: Vec3,
    p1: Vec3,
    r0: f32,
    r1: f32,
    sides: usize,
    color: Color32,
    edge: Color32,
    cap_start: bool,
    cap_end: bool,
) {
    let delta = p1 - p0;
    let len = delta.length();
    if !len.is_finite() || len < 1e-4 {
        return;
    }
    let dir = delta / len;
    let n = sides.clamp(5, 16);
    let (u, v) = frame_from_dir(dir, None);

    let mut ring0 = [Vec3::ZERO; 16];
    let mut ring1 = [Vec3::ZERO; 16];
    for k in 0..n {
        let a = (k as f32) * TAU / (n as f32);
        let radial = u * a.cos() + v * a.sin();
        ring0[k] = p0 + radial * r0.max(0.005);
        ring1[k] = p1 + radial * r1.max(0.005);
    }

    let stroke = Stroke::new(0.85, edge);
    for k in 0..n {
        let kn = (k + 1) % n;
        let quad = [ring0[k], ring0[kn], ring1[kn], ring1[k]];
        push_polygon_face(items, cam, rect, &quad, color, stroke, true);
    }

    if cap_start {
        let cap_col = scale_color(color, 0.85);
        for k in 0..n {
            let kn = (k + 1) % n;
            let tri = [ring0[kn], ring0[k], p0];
            push_polygon_face(items, cam, rect, &tri, cap_col, Stroke::NONE, true);
        }
    }
    if cap_end {
        let cap_col = scale_color(color, 0.90);
        for k in 0..n {
            let kn = (k + 1) % n;
            let tri = [ring1[k], ring1[kn], p1];
            push_polygon_face(items, cam, rect, &tri, cap_col, Stroke::NONE, true);
        }
    }
}

/// Renders a continuous multi-segment octagonal 3D tube polyline with parallel-transport rings
/// so elbows/bends remain cleanly joined without gaps.
#[allow(clippy::too_many_arguments)]
pub fn push_tube_polyline(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    pts: &[Vec3],
    radii: &[f32],
    colors: &[Color32],
    edge: Color32,
    cap_start: bool,
    cap_end: bool,
) {
    if pts.len() < 2 || radii.len() != pts.len() || colors.len() != pts.len() {
        return;
    }

    const SIDES: usize = 8;
    let mut rings: Vec<[Vec3; SIDES]> = Vec::with_capacity(pts.len());
    let mut prev_u: Option<Vec3> = None;

    for i in 0..pts.len() {
        let tangent = if i == 0 {
            (pts[1] - pts[0]).normalize_or_zero()
        } else if i + 1 == pts.len() {
            (pts[i] - pts[i - 1]).normalize_or_zero()
        } else {
            let d0 = (pts[i] - pts[i - 1]).normalize_or_zero();
            let d1 = (pts[i + 1] - pts[i]).normalize_or_zero();
            let sum = d0 + d1;
            if sum.length_squared() > 1e-4 {
                sum.normalize()
            } else {
                d1
            }
        };

        let dir = if tangent.length_squared() > 0.2 {
            tangent
        } else {
            Vec3::X
        };
        let (u, v) = frame_from_dir(dir, prev_u);
        prev_u = Some(u);

        let r = radii[i].max(0.01);
        let mut ring = [Vec3::ZERO; SIDES];
        for (k, slot) in ring.iter_mut().enumerate() {
            let a = (k as f32) * TAU / (SIDES as f32);
            *slot = pts[i] + (u * a.cos() + v * a.sin()) * r;
        }
        rings.push(ring);
    }

    let stroke = Stroke::new(0.85, edge);
    for i in 0..(pts.len() - 1) {
        if (pts[i + 1] - pts[i]).length_squared() < 1e-7 {
            continue;
        }
        let seg_col = lerp_color(colors[i], colors[i + 1], 0.5);
        for k in 0..SIDES {
            let kn = (k + 1) % SIDES;
            let quad = [rings[i][k], rings[i][kn], rings[i + 1][kn], rings[i + 1][k]];
            push_polygon_face(items, cam, rect, &quad, seg_col, stroke, true);
        }
    }

    if cap_start {
        for k in 0..SIDES {
            let kn = (k + 1) % SIDES;
            let tri = [rings[0][kn], rings[0][k], pts[0]];
            push_polygon_face(items, cam, rect, &tri, colors[0], Stroke::NONE, true);
        }
    }
    if cap_end {
        let last = pts.len() - 1;
        for k in 0..SIDES {
            let kn = (k + 1) % SIDES;
            let tri = [rings[last][k], rings[last][kn], pts[last]];
            push_polygon_face(items, cam, rect, &tri, colors[last], Stroke::NONE, true);
        }
    }
}

/// Extruded 3D Wankel epitrochoid rotor housing along Z.
#[allow(clippy::too_many_arguments)]
fn push_rotary_housing(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    center: Vec3,
    width_z: f32,
    gen_r: f32,
    ecc: f32,
    body_col: Color32,
    face_col: Color32,
    edge: Color32,
) {
    const N: usize = 20;
    let hz = width_z * 0.5;
    let c0 = center - Vec3::Z * hz;
    let c1 = center + Vec3::Z * hz;

    let mut r0 = [Vec3::ZERO; N];
    let mut r1 = [Vec3::ZERO; N];
    for k in 0..N {
        let t = (k as f32) * TAU / (N as f32);
        // Pinched 2-lobe epitrochoid silhouette (outer wall)
        let px = gen_r * t.cos() - ecc * (3.0 * t).cos() * 0.55;
        let py = gen_r * t.sin() * 0.84 - ecc * (3.0 * t).sin() * 0.55;
        r0[k] = Vec3::new(center.x + px, center.y + py, c0.z);
        r1[k] = Vec3::new(center.x + px, center.y + py, c1.z);
    }

    let stroke = Stroke::new(0.85, edge);
    for k in 0..N {
        let kn = (k + 1) % N;
        let quad = [r0[k], r0[kn], r1[kn], r1[k]];
        push_polygon_face(items, cam, rect, &quad, body_col, stroke, true);
        let front_tri = [r0[kn], r0[k], c0];
        push_polygon_face(items, cam, rect, &front_tri, face_col, Stroke::NONE, true);
        let back_tri = [r1[k], r1[kn], c1];
        push_polygon_face(items, cam, rect, &back_tri, face_col, Stroke::NONE, true);
    }
}

#[inline]
fn node_to_vec3(n: &PipeNode3D) -> Vec3 {
    Vec3::new(
        if n.x.is_finite() { n.x as f32 } else { 0.0 },
        if n.y.is_finite() { n.y as f32 } else { 0.0 },
        if n.z.is_finite() { n.z as f32 } else { 0.0 },
    )
}

#[inline]
fn vec3pos_to_vec3(p: Vec3Pos) -> Vec3 {
    Vec3::new(
        if p.x.is_finite() { p.x as f32 } else { 0.0 },
        if p.y.is_finite() { p.y as f32 } else { 0.0 },
        if p.z.is_finite() { p.z as f32 } else { 0.0 },
    )
}

#[inline]
fn pipe_radius_world(diameter_mm: f64) -> f32 {
    let d = if diameter_mm.is_finite() {
        diameter_mm as f32
    } else {
        56.0
    };
    (d * 0.00118).clamp(0.026, 0.125)
}

#[inline]
fn exhaust_material_color(mat: ExhaustMaterial) -> Color32 {
    match mat {
        ExhaustMaterial::CastIron => Color32::from_rgb(0x6E, 0x69, 0x65),
        ExhaustMaterial::Stainless => Color32::from_rgb(0xB4, 0xBC, 0xC8),
        ExhaustMaterial::Titanium => Color32::from_rgb(0x7B, 0xA6, 0xD8),
        ExhaustMaterial::Inconel => Color32::from_rgb(0xC9, 0xA2, 0x65),
    }
}

#[inline]
fn exhaust_heat_color(mat: ExhaustMaterial, heat: f32, palette: &Studio3DPalette) -> Color32 {
    let base = exhaust_material_color(mat);
    let hot = match mat {
        ExhaustMaterial::Titanium => lerp_color(Color32::from_rgb(0x9A, 0x7E, 0xD8), palette.orange, 0.45),
        _ => palette.orange,
    };
    lerp_color(base, hot, heat.clamp(0.0, 1.0))
}

#[inline]
fn quad_bezier(p0: Vec3, p1: Vec3, p2: Vec3, t: f32) -> Vec3 {
    let u = 1.0 - t;
    p0 * (u * u) + p1 * (2.0 * u * t) + p2 * (t * t)
}

#[allow(clippy::too_many_arguments)]
fn push_curved_tube(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    p0: Vec3,
    ctrl: Vec3,
    p2: Vec3,
    r0: f32,
    r2: f32,
    c0: Color32,
    c2: Color32,
    edge: Color32,
    segments: usize,
) {
    let segs = segments.clamp(2, 8);
    let mut pts = Vec::with_capacity(segs + 1);
    let mut radii = Vec::with_capacity(segs + 1);
    let mut cols = Vec::with_capacity(segs + 1);
    for i in 0..=segs {
        let t = i as f32 / segs as f32;
        pts.push(quad_bezier(p0, ctrl, p2, t));
        radii.push(r0 + (r2 - r0) * t);
        cols.push(lerp_color(c0, c2, t));
    }
    push_tube_polyline(items, cam, rect, &pts, &radii, &cols, edge, false, false);
}

fn push_line_3d(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    a: Vec3,
    b: Vec3,
    stroke: Stroke,
) {
    let Some((pa, za, _)) = cam.project_3d(a, rect) else {
        return;
    };
    let Some((pb, zb, _)) = cam.project_3d(b, rect) else {
        return;
    };
    items.push(RenderItem {
        depth: 0.5 * (za + zb),
        geom: RenderGeom::Line {
            a: pa,
            b: pb,
            stroke,
        },
    });
}

/// Builds the complete backface-culled 3D engine & piping scene into `items`.
pub fn build_scene_mesh(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    config: &EngineConfig,
    palette: &Studio3DPalette,
) {
    build_floor_grid(items, cam, rect, palette);
    let (in_ports, ex_ports) = build_engine_core(items, cam, rect, config, palette);
    build_induction_and_intake(items, cam, rect, config, &in_ports, palette);
    build_exhaust_and_turbo(items, cam, rect, config, &ex_ports, palette);
}

fn build_floor_grid(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    palette: &Studio3DPalette,
) {
    let grid_stroke = Stroke::new(1.0, palette.border);
    let x_axis_stroke = Stroke::new(1.1, lerp_color(palette.border, palette.red, 0.38));
    let z_axis_stroke = Stroke::new(1.1, lerp_color(palette.border, palette.accent, 0.38));

    for ix in -5..=5 {
        let x = ix as f32 * 0.68 + 0.35;
        let a = Vec3::new(x, FLOOR_Y, -2.1);
        let b = Vec3::new(x, FLOOR_Y, 2.1);
        let st = if ix == 0 { z_axis_stroke } else { grid_stroke };
        push_line_3d(items, cam, rect, a, b, st);
    }
    for iz in -3..=3 {
        let z = iz as f32 * 0.68;
        let a = Vec3::new(-3.05, FLOOR_Y, z);
        let b = Vec3::new(3.75, FLOOR_Y, z);
        let st = if iz == 0 { x_axis_stroke } else { grid_stroke };
        push_line_3d(items, cam, rect, a, b, st);
    }
}

/// Builds the engine block, cylinder banks / rotary housings / radial star, valve cover cues,
/// and returns representative intake/exhaust port anchor points for piping connections.
fn build_engine_core(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    config: &EngineConfig,
    palette: &Studio3DPalette,
) -> (Vec<Vec3>, Vec<Vec3>) {
    let block_col = lerp_color(palette.surface, palette.fg_dim, 0.22);
    let sump_col = lerp_color(palette.surface, palette.fg_dim, 0.12);
    let edge_col = palette.border_soft;
    let head_col = palette.pink;
    let pulley_col = lerp_color(palette.surface, palette.fg, 0.42);

    let mut intake_ports = Vec::new();
    let mut exhaust_ports = Vec::new();

    match config.layout {
        EngineLayout::Rotary => {
            let rot = config.rotary.clone().unwrap_or_default();
            let rotor_count = rot.rotor_count.clamp(1, 6);
            let w_z = ((rot.rotor_width_mm as f32) * 0.0024).clamp(0.14, 0.24);
            let pitch_z = w_z + 0.06;
            let z0 = -0.5 * (rotor_count as f32 - 1.0) * pitch_z;
            let gen_r = ((rot.generating_radius_mm as f32) * 0.0032).clamp(0.28, 0.44);
            let ecc = ((rot.eccentricity_mm as f32) * 0.0032).clamp(0.04, 0.09);

            let housing_col = match rot.porting {
                RotaryPorting::PeripheralPort => lerp_color(palette.pink, palette.fg, 0.18),
                RotaryPorting::SidePort => lerp_color(palette.surface, palette.fg_dim, 0.34),
            };
            let iron_col = lerp_color(palette.surface, palette.fg_dim, 0.16);

            // Front & rear irons
            let total_span = (rotor_count as f32) * pitch_z + 0.08;
            push_oriented_box(
                items,
                cam,
                rect,
                Vec3::new(0.0, 0.02, -total_span * 0.5),
                Vec3::new(gen_r * 1.7, gen_r * 1.55, 0.06),
                0.0,
                iron_col,
                edge_col,
            );
            push_oriented_box(
                items,
                cam,
                rect,
                Vec3::new(0.0, 0.02, total_span * 0.5),
                Vec3::new(gen_r * 1.7, gen_r * 1.55, 0.06),
                0.0,
                iron_col,
                edge_col,
            );

            for ri in 0..rotor_count {
                let rz = z0 + ri as f32 * pitch_z;
                push_rotary_housing(
                    items,
                    cam,
                    rect,
                    Vec3::new(0.0, 0.02, rz),
                    w_z,
                    gen_r,
                    ecc,
                    housing_col,
                    head_col,
                    edge_col,
                );
                if ri + 1 < rotor_count {
                    push_oriented_box(
                        items,
                        cam,
                        rect,
                        Vec3::new(0.0, 0.02, rz + pitch_z * 0.5),
                        Vec3::new(gen_r * 1.7, gen_r * 1.55, 0.045),
                        0.0,
                        iron_col,
                        edge_col,
                    );
                }
                // Peripheral vs Side port cues
                let in_port = match rot.porting {
                    RotaryPorting::PeripheralPort => Vec3::new(-gen_r * 0.85, 0.24, rz),
                    RotaryPorting::SidePort => Vec3::new(-gen_r * 0.52, 0.28, rz - w_z * 0.38),
                };
                intake_ports.push(in_port);
                exhaust_ports.push(Vec3::new(gen_r * 0.88, -0.08, rz));
            }

            // Eccentric shaft pulley & flywheel
            push_ngon_tube(
                items,
                cam,
                rect,
                Vec3::new(0.0, 0.02, -total_span * 0.5 - 0.08),
                Vec3::new(0.0, 0.02, -total_span * 0.5 - 0.01),
                0.13,
                0.13,
                8,
                pulley_col,
                edge_col,
                true,
                true,
            );
            push_ngon_tube(
                items,
                cam,
                rect,
                Vec3::new(0.0, 0.02, total_span * 0.5 + 0.01),
                Vec3::new(0.0, 0.02, total_span * 0.5 + 0.08),
                0.24,
                0.24,
                10,
                pulley_col,
                edge_col,
                true,
                true,
            );
        }

        EngineLayout::Radial => {
            let total_cyls = config.total_cylinders().clamp(1, 60);
            let rows = total_cyls.div_ceil(9).clamp(1, 5);
            let cyls_per_row = total_cyls.div_ceil(rows);
            let row_pitch = 0.26;
            let hub_len = (rows as f32 * row_pitch + 0.24).clamp(0.42, 1.50);

            // Central cylindrical radial crankcase
            push_ngon_tube(
                items,
                cam,
                rect,
                Vec3::new(0.0, 0.05, -hub_len * 0.5),
                Vec3::new(0.0, 0.05, hub_len * 0.5),
                0.24,
                0.24,
                10,
                block_col,
                edge_col,
                true,
                true,
            );
            // Prop hub nose
            push_ngon_tube(
                items,
                cam,
                rect,
                Vec3::new(0.0, 0.05, -hub_len * 0.5 - 0.12),
                Vec3::new(0.0, 0.05, -hub_len * 0.5),
                0.08,
                0.15,
                8,
                pulley_col,
                edge_col,
                true,
                false,
            );

            let mut idx = 0usize;
            for r_idx in 0..rows {
                let rz = -0.5 * (rows as f32 - 1.0) * row_pitch + r_idx as f32 * row_pitch;
                let row_count = (total_cyls - idx).min(cyls_per_row);
                let stagger = (r_idx as f32) * (PI / row_count.max(1) as f32);
                for ci in 0..row_count {
                    let ang = stagger + (ci as f32) * TAU / (row_count.max(1) as f32);
                    let dir = Vec3::new(ang.sin(), ang.cos(), 0.0);
                    let p0 = Vec3::new(0.0, 0.05, rz) + dir * 0.21;
                    let p1 = Vec3::new(0.0, 0.05, rz) + dir * 0.50;
                    push_ngon_tube(items, cam, rect, p0, p1, 0.075, 0.075, 6, block_col, edge_col, false, false);
                    let head_center = Vec3::new(0.0, 0.05, rz) + dir * 0.55;
                    push_oriented_box(
                        items,
                        cam,
                        rect,
                        head_center,
                        Vec3::new(0.16, 0.10, 0.16),
                        ang,
                        head_col,
                        edge_col,
                    );
                    if idx < MAX_LEGIBLE_RUNNERS {
                        intake_ports.push(head_center - Vec3::Z * 0.06);
                        exhaust_ports.push(head_center + Vec3::Z * 0.07);
                    }
                    idx += 1;
                }
            }
        }

        EngineLayout::Piston => {
            let max_cyls_bank = config
                .banks
                .iter()
                .map(|b| b.cyls.max(1))
                .max()
                .unwrap_or(1)
                .clamp(1, 60);
            let total_cyls = config.total_cylinders().clamp(1, 60);
            let block_z = (0.44 + (max_cyls_bank as f32 - 1.0) * 0.135).clamp(0.44, 1.80);

            // Crankcase & sump
            push_oriented_box(
                items,
                cam,
                rect,
                Vec3::new(0.0, -0.16, 0.0),
                Vec3::new(0.62, 0.34, block_z),
                0.0,
                block_col,
                edge_col,
            );
            push_oriented_box(
                items,
                cam,
                rect,
                Vec3::new(0.0, -0.39, 0.0),
                Vec3::new(0.50, 0.14, block_z * 0.88),
                0.0,
                sump_col,
                edge_col,
            );

            // Front crank pulley (-Z) & rear flywheel (+Z)
            push_ngon_tube(
                items,
                cam,
                rect,
                Vec3::new(0.0, -0.20, -block_z * 0.5 - 0.07),
                Vec3::new(0.0, -0.20, -block_z * 0.5),
                0.13,
                0.13,
                8,
                pulley_col,
                edge_col,
                true,
                false,
            );
            push_ngon_tube(
                items,
                cam,
                rect,
                Vec3::new(0.0, -0.20, block_z * 0.5),
                Vec3::new(0.0, -0.20, block_z * 0.5 + 0.07),
                0.24,
                0.24,
                10,
                pulley_col,
                edge_col,
                false,
                true,
            );

            let cyl_h = ((config.stroke_mm as f32) * 0.0036).clamp(0.20, 0.40);
            let barrel_sides = if total_cyls > 16 { 6 } else { 8 };
            let is_dohc = matches!(config.valvetrain.architecture, ValvetrainType::Dohc4V);
            let bank_count = config.banks.len().max(1);
            let ports_per_bank = if total_cyls <= 12 {
                usize::MAX
            } else {
                (MAX_LEGIBLE_RUNNERS / bank_count).clamp(2, 4)
            };

            let vc_sohc = lerp_color(palette.surface, palette.fg, 0.36);
            let vc_dohc = lerp_color(palette.pink, palette.fg, 0.18);

            for bank in &config.banks {
                let ang_rad = (bank.angle_deg as f32).to_radians();
                let dir = Vec3::new(ang_rad.sin(), ang_rad.cos(), 0.0);
                let tang = Vec3::new(ang_rad.cos(), -ang_rad.sin(), 0.0);
                let bore_r = ((bank.bore_mm as f32) * 0.00125).clamp(0.055, 0.125);
                let bank_cyls = bank.cyls.clamp(1, 60);
                let bank_span = (block_z * 0.84).max(0.24);
                let cyl_pitch = bank_span / bank_cyls as f32;
                let z_start = -0.5 * bank_span + 0.5 * cyl_pitch;

                // Individual cylinder barrels
                for ci in 0..bank_cyls {
                    let cz = z_start + ci as f32 * cyl_pitch;
                    let base_p = Vec3::new(0.0, -0.04, cz) + dir * 0.12;
                    let top_p = base_p + dir * cyl_h;
                    push_ngon_tube(
                        items,
                        cam,
                        rect,
                        base_p,
                        top_p,
                        bore_r,
                        bore_r,
                        barrel_sides,
                        block_col,
                        edge_col,
                        false,
                        false,
                    );
                }

                // Cylinder head slab
                let head_center = Vec3::new(0.0, -0.04, 0.0) + dir * (0.12 + cyl_h + 0.075);
                let head_w = (bore_r * 2.4).clamp(0.18, 0.36);
                push_oriented_box(
                    items,
                    cam,
                    rect,
                    head_center,
                    Vec3::new(head_w, 0.15, bank_span + bore_r * 0.7),
                    ang_rad,
                    head_col,
                    edge_col,
                );

                // Valve cover cue: SOHC single central cam ridge vs DOHC twin-cam ridges
                if is_dohc {
                    let offset = head_w * 0.27;
                    for side in [-1.0_f32, 1.0_f32] {
                        let vc_center = head_center + dir * 0.105 + tang * (side * offset);
                        push_oriented_box(
                            items,
                            cam,
                            rect,
                            vc_center,
                            Vec3::new(head_w * 0.38, 0.075, bank_span + bore_r * 0.45),
                            ang_rad,
                            vc_dohc,
                            edge_col,
                        );
                    }
                } else {
                    let vc_center = head_center + dir * 0.10;
                    push_oriented_box(
                        items,
                        cam,
                        rect,
                        vc_center,
                        Vec3::new(head_w * 0.56, 0.07, bank_span + bore_r * 0.45),
                        ang_rad,
                        vc_sohc,
                        edge_col,
                    );
                    // SOHC front cam sprocket indicator
                    let gear_c = vc_center - Vec3::Z * (bank_span * 0.5 + 0.03);
                    push_ngon_tube(
                        items,
                        cam,
                        rect,
                        gear_c - Vec3::Z * 0.025,
                        gear_c + Vec3::Z * 0.025,
                        0.055,
                        0.055,
                        8,
                        palette.orange,
                        edge_col,
                        true,
                        false,
                    );
                }

                // Collect representative intake & exhaust port anchors
                let emit_n = bank_cyls.min(ports_per_bank);
                for pi in 0..emit_n {
                    let pz = if emit_n == 1 {
                        0.0
                    } else {
                        -0.5 * (bank_span - cyl_pitch)
                            + (pi as f32 / (emit_n - 1) as f32) * (bank_span - cyl_pitch)
                    };
                    // Intake generally on -X side (or inner V valley), exhaust on +X / outer side
                    let in_side = if bank.angle_deg < -15.0 { 1.0 } else { -1.0 };
                    let ex_side = -in_side;
                    let port_base = Vec3::new(0.0, -0.04, pz) + dir * (0.12 + cyl_h + 0.08);
                    intake_ports.push(port_base + tang * (in_side * head_w * 0.44));
                    exhaust_ports.push(port_base + tang * (ex_side * head_w * 0.44));
                }
            }
        }
    }

    if intake_ports.is_empty() {
        intake_ports.push(Vec3::new(-0.14, 0.34, 0.0));
    }
    if exhaust_ports.is_empty() {
        exhaust_ports.push(Vec3::new(0.28, -0.18, 0.0));
    }

    (intake_ports, exhaust_ports)
}

fn build_induction_and_intake(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    config: &EngineConfig,
    in_ports: &[Vec3],
    palette: &Studio3DPalette,
) {
    let in_col = palette.accent;
    let edge = palette.border_soft;
    let p_shape = config.induction.plenum_shape;
    let runner_arch = vec3pos_to_vec3(config.induction.runner_arch);

    let plenum_pos = config
        .intake_nodes
        .last()
        .map(node_to_vec3)
        .unwrap_or_else(|| Vec3::new(-0.10, 0.85, 0.0));

    let runner_r = 0.030;
    if p_shape == PlenumShape::Itb {
        // Flared open velocity stack trumpets
        for &port in in_ports {
            let stack_top = Vec3::new(
                port.x + (runner_arch.x * 0.45),
                port.y + 0.30 + (runner_arch.y - 0.68) * 0.35,
                port.z,
            );
            push_curved_tube(
                items,
                cam,
                rect,
                port,
                (port + stack_top) * 0.5 + Vec3::new(-0.08, 0.08, 0.0),
                stack_top,
                runner_r,
                runner_r * 1.45,
                in_col,
                lerp_color(in_col, palette.fg, 0.25),
                edge,
                4,
            );
            // Dark intake throat cap
            push_ngon_tube(
                items,
                cam,
                rect,
                stack_top - Vec3::Y * 0.02,
                stack_top + Vec3::Y * 0.02,
                runner_r * 1.55,
                runner_r * 1.65,
                8,
                lerp_color(in_col, palette.fg, 0.32),
                edge,
                false,
                true,
            );
        }
    } else {
        // Plenum chamber(s)
        let plenum_col = lerp_color(palette.surface, palette.accent, 0.34);
        match p_shape {
            PlenumShape::DualPlane => {
                push_oriented_box(
                    items,
                    cam,
                    rect,
                    plenum_pos - Vec3::Z * 0.22,
                    Vec3::new(0.34, 0.19, 0.34),
                    0.0,
                    plenum_col,
                    in_col,
                );
                push_oriented_box(
                    items,
                    cam,
                    rect,
                    plenum_pos + Vec3::Z * 0.22,
                    Vec3::new(0.34, 0.19, 0.34),
                    0.0,
                    plenum_col,
                    in_col,
                );
            }
            PlenumShape::ItbPlenum => {
                push_oriented_box(
                    items,
                    cam,
                    rect,
                    plenum_pos,
                    Vec3::new(0.38, 0.24, 0.82),
                    0.0,
                    lerp_color(palette.surface, palette.fg_dim, 0.25),
                    in_col,
                );
            }
            _ => {
                push_oriented_box(
                    items,
                    cam,
                    rect,
                    plenum_pos,
                    Vec3::new(0.34, 0.21, 0.78),
                    0.0,
                    plenum_col,
                    in_col,
                );
            }
        }

        // Curved intake runners from plenum to cylinder head ports
        for &port in in_ports {
            let z_attach = match p_shape {
                PlenumShape::DualPlane => {
                    if port.z >= 0.0 {
                        plenum_pos.z + 0.22 + (port.z * 0.25).clamp(-0.12, 0.12)
                    } else {
                        plenum_pos.z - 0.22 + (port.z * 0.25).clamp(-0.12, 0.12)
                    }
                }
                _ => plenum_pos.z + (port.z * 0.65).clamp(-0.32, 0.32),
            };
            let start = Vec3::new(plenum_pos.x, plenum_pos.y - 0.07, z_attach);
            let ctrl = Vec3::new(runner_arch.x, runner_arch.y, port.z * 0.85);
            push_curved_tube(
                items, cam, rect, start, ctrl, port, runner_r, runner_r, in_col, in_col, edge, 4,
            );
        }
    }

    // Intake piping chain (skipped only when NA + open ITB velocity stacks without tubing)
    let in_nodes = &config.intake_nodes;
    let has_turbo = matches!(
        config.induction.induction_type,
        InductionType::Turbo | InductionType::TwinTurbo | InductionType::Twincharged
    );
    let is_twin_turbo = config.induction.induction_type == InductionType::TwinTurbo;
    let tp = vec3pos_to_vec3(config.turbo_pos);
    let cold_l = Vec3::new(tp.x, tp.y, tp.z - 0.16);
    let cold_r = Vec3::new(tp.x, tp.y, -tp.z + 0.16);

    if p_shape != PlenumShape::Itb && !in_nodes.is_empty() {
        if has_turbo && in_nodes.len() >= 2 {
            let p0 = node_to_vec3(&in_nodes[0]);
            let r0 = pipe_radius_world(in_nodes[0].diameter_mm);
            let p1 = node_to_vec3(&in_nodes[1]);
            let r1 = pipe_radius_world(in_nodes[1].diameter_mm);
            push_tube_polyline(
                items,
                cam,
                rect,
                &[p0, cold_l, p1],
                &[r0, 0.068, r1],
                &[in_col, in_col, in_col],
                edge,
                false,
                false,
            );
            if is_twin_turbo {
                let p0_mirror = Vec3::new(p0.x, p0.y, -p0.z);
                push_tube_polyline(
                    items,
                    cam,
                    rect,
                    &[p0_mirror, cold_r, p1],
                    &[r0, 0.068, r1],
                    &[in_col, in_col, in_col],
                    edge,
                    false,
                    false,
                );
            }
            if in_nodes.len() > 2 {
                let tail_pts: Vec<Vec3> = in_nodes[1..].iter().map(node_to_vec3).collect();
                let tail_r: Vec<f32> = in_nodes[1..]
                    .iter()
                    .map(|n| pipe_radius_world(n.diameter_mm))
                    .collect();
                let tail_c = vec![in_col; tail_pts.len()];
                push_tube_polyline(
                    items, cam, rect, &tail_pts, &tail_r, &tail_c, edge, false, false,
                );
            }
        } else if in_nodes.len() >= 2 {
            let pts: Vec<Vec3> = in_nodes.iter().map(node_to_vec3).collect();
            let radii: Vec<f32> = in_nodes
                .iter()
                .map(|n| pipe_radius_world(n.diameter_mm))
                .collect();
            let cols = vec![in_col; pts.len()];
            push_tube_polyline(items, cam, rect, &pts, &radii, &cols, edge, false, false);
        }

        // Intake node bodies
        for (idx, n) in in_nodes.iter().enumerate() {
            let p = node_to_vec3(n);
            let next_dir = in_nodes
                .get(idx + 1)
                .map(|nxt| (node_to_vec3(nxt) - p).normalize_or_zero())
                .filter(|d| d.length_squared() > 0.2)
                .unwrap_or(Vec3::X);

            match n.node_type {
                PipeNodeType::Filter => {
                    let r_base = pipe_radius_world(n.diameter_mm) * 1.45;
                    let r_tip = r_base * 0.72;
                    let tip_p = p - next_dir * 0.22;
                    let filter_col = lerp_color(palette.red, palette.accent, 0.22);
                    push_ngon_tube(
                        items, cam, rect, tip_p, p, r_tip, r_base, 8, filter_col, in_col, true, true,
                    );
                }
                PipeNodeType::Intercooler => {
                    let ic_core = lerp_color(palette.surface, palette.accent, 0.28);
                    let ic_tank = lerp_color(palette.surface, palette.fg_dim, 0.42);
                    push_oriented_box(
                        items,
                        cam,
                        rect,
                        p,
                        Vec3::new(0.20, 0.40, 0.66),
                        0.0,
                        ic_core,
                        in_col,
                    );
                    push_oriented_box(
                        items,
                        cam,
                        rect,
                        p - Vec3::Z * 0.36,
                        Vec3::new(0.22, 0.36, 0.09),
                        0.0,
                        ic_tank,
                        in_col,
                    );
                    push_oriented_box(
                        items,
                        cam,
                        rect,
                        p + Vec3::Z * 0.36,
                        Vec3::new(0.22, 0.36, 0.09),
                        0.0,
                        ic_tank,
                        in_col,
                    );
                }
                PipeNodeType::Supercharger => {
                    draw_supercharger_body(items, cam, rect, p, config, palette);
                }
                PipeNodeType::Bend => {
                    push_ngon_tube(
                        items,
                        cam,
                        rect,
                        p - next_dir * 0.045,
                        p + next_dir * 0.045,
                        pipe_radius_world(n.diameter_mm) * 1.18,
                        pipe_radius_world(n.diameter_mm) * 1.18,
                        8,
                        in_col,
                        edge,
                        false,
                        false,
                    );
                }
                _ => {}
            }
        }
    }

    // If supercharger is enabled in config even without an explicit `Supercharger` node, show blower
    let has_sc_node = in_nodes
        .iter()
        .any(|n| n.node_type == PipeNodeType::Supercharger);
    if matches!(
        config.induction.induction_type,
        InductionType::Supercharger | InductionType::Twincharged
    ) && !has_sc_node
    {
        draw_supercharger_body(
            items,
            cam,
            rect,
            plenum_pos + Vec3::new(-0.35, 0.22, 0.0),
            config,
            palette,
        );
    }
}

fn draw_supercharger_body(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    pos: Vec3,
    config: &EngineConfig,
    palette: &Studio3DPalette,
) {
    let sc_col = lerp_color(palette.pink, palette.accent, 0.45);
    let edge = palette.border_soft;
    match config.induction.sc_type {
        SuperchargerType::Centrifugal => {
            push_ngon_tube(
                items,
                cam,
                rect,
                pos - Vec3::Z * 0.11,
                pos + Vec3::Z * 0.11,
                0.20,
                0.18,
                10,
                sc_col,
                palette.fg_dim,
                true,
                true,
            );
        }
        SuperchargerType::Roots | SuperchargerType::TwinScrew => {
            push_oriented_box(
                items,
                cam,
                rect,
                pos,
                Vec3::new(0.42, 0.26, 0.56),
                0.0,
                sc_col,
                palette.fg_dim,
            );
            // Twin rotor lobe ribs on top
            for side in [-0.11_f32, 0.11_f32] {
                push_ngon_tube(
                    items,
                    cam,
                    rect,
                    pos + Vec3::new(side, 0.11, -0.26),
                    pos + Vec3::new(side, 0.11, 0.26),
                    0.075,
                    0.075,
                    8,
                    lerp_color(sc_col, palette.fg, 0.25),
                    edge,
                    true,
                    true,
                );
            }
        }
    }

    // Drive belt from supercharger snout pulley to crankshaft front pulley
    let max_cyls_bank = config
        .banks
        .iter()
        .map(|b| b.cyls.max(1))
        .max()
        .unwrap_or(1)
        .clamp(1, 60);
    let block_z = (0.44 + (max_cyls_bank as f32 - 1.0) * 0.135).clamp(0.44, 1.80);
    let front_pulley_z = -block_z * 0.5 - 0.035;
    let sc_pulley = Vec3::new(pos.x, pos.y, front_pulley_z);
    let crank_pulley = Vec3::new(0.0, -0.20, front_pulley_z);
    push_ngon_tube(
        items,
        cam,
        rect,
        sc_pulley - Vec3::Z * 0.03,
        sc_pulley + Vec3::Z * 0.03,
        0.085,
        0.085,
        8,
        palette.fg_dim,
        edge,
        true,
        true,
    );
    let belt_stroke = Stroke::new(2.4, palette.pink);
    push_line_3d(items, cam, rect, sc_pulley + Vec3::X * 0.06, crank_pulley + Vec3::X * 0.09, belt_stroke);
    push_line_3d(items, cam, rect, sc_pulley - Vec3::X * 0.06, crank_pulley - Vec3::X * 0.09, belt_stroke);
}

fn build_exhaust_and_turbo(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    config: &EngineConfig,
    ex_ports: &[Vec3],
    palette: &Studio3DPalette,
) {
    let mat = config.exhaust_material;
    let edge = palette.border_soft;
    let topo = config.exhaust_topology;
    let has_turbo = matches!(
        config.induction.induction_type,
        InductionType::Turbo | InductionType::TwinTurbo | InductionType::Twincharged
    );
    let is_twin_turbo = config.induction.induction_type == InductionType::TwinTurbo;
    let turbo_blocked = has_turbo && matches!(topo, ExhaustTopology::None | ExhaustTopology::Zoomies);

    let tp = vec3pos_to_vec3(config.turbo_pos);
    let hot_l = Vec3::new(tp.x, tp.y, tp.z + 0.14);
    let cold_l = Vec3::new(tp.x, tp.y, tp.z - 0.16);
    let hot_r = Vec3::new(tp.x, tp.y, -tp.z - 0.14);
    let cold_r = Vec3::new(tp.x, tp.y, -tp.z + 0.16);

    if has_turbo {
        let hot_col = if turbo_blocked {
            palette.red
        } else {
            lerp_color(palette.red, palette.orange, 0.52)
        };
        let cold_col = if turbo_blocked {
            lerp_color(palette.red, palette.orange, 0.30)
        } else {
            palette.accent
        };
        let warn_edge = if turbo_blocked { palette.red } else { edge };

        draw_turbo_assembly(items, cam, rect, hot_l, cold_l, hot_col, cold_col, warn_edge);
        if is_twin_turbo {
            draw_turbo_assembly(items, cam, rect, hot_r, cold_r, hot_col, cold_col, warn_edge);
        }
    }

    let hdr_arch = vec3pos_to_vec3(config.header_arch);
    let hot_hdr_col = exhaust_heat_color(mat, 0.72, palette);
    let warm_col = exhaust_heat_color(mat, 0.42, palette);
    let mid_col = exhaust_heat_color(mat, 0.16, palette);
    let cool_col = exhaust_heat_color(mat, 0.0, palette);

    match topo {
        ExhaustTopology::None => {
            // Open exhaust port cones on cylinder head
            for &port in ex_ports {
                push_ngon_tube(
                    items,
                    cam,
                    rect,
                    port,
                    port + Vec3::new(0.14, -0.04, 0.0),
                    0.042,
                    0.056,
                    8,
                    palette.red,
                    palette.orange,
                    false,
                    true,
                );
            }
        }
        ExhaustTopology::Zoomies => {
            for (ci, &port) in ex_ports.iter().enumerate() {
                let z_splay = port.z * 1.38;
                let tip = Vec3::new(
                    port.x + 0.65,
                    port.y + 0.24 + ((ci % 2) as f32) * 0.10,
                    z_splay,
                );
                let ctrl = Vec3::new(port.x + 0.34, port.y - 0.12, (port.z + z_splay) * 0.5);
                push_curved_tube(
                    items, cam, rect, port, ctrl, tip, 0.044, 0.052, hot_hdr_col, warm_col, edge, 4,
                );
            }
        }
        ExhaustTopology::TrueDual | ExhaustTopology::HPipe | ExhaustTopology::XPipe => {
            let ex_nodes = &config.exhaust_nodes;
            let z_sep = 0.44_f32;
            let first_p = ex_nodes
                .first()
                .map(node_to_vec3)
                .unwrap_or_else(|| Vec3::new(0.86, -0.42, 0.0));
            let second_p = ex_nodes.get(1).map(node_to_vec3).unwrap_or(first_p);

            for side_sign in [-1.0_f32, 1.0_f32] {
                let col_p = first_p + Vec3::Z * (side_sign * z_sep);
                let down_start = second_p + Vec3::Z * (side_sign * z_sep);
                let header_dest = if is_twin_turbo {
                    if side_sign < 0.0 { hot_l } else { hot_r }
                } else if has_turbo {
                    hot_l
                } else {
                    col_p
                };

                // Route ports on this side (or split evenly when inline)
                let side_ports: Vec<Vec3> = ex_ports
                    .iter()
                    .enumerate()
                    .filter(|(i, p)| {
                        if ex_ports.len() == 1 {
                            true
                        } else if p.z.abs() > 0.04 {
                            (p.z >= 0.0) == (side_sign > 0.0)
                        } else {
                            (i % 2 == 0) == (side_sign < 0.0)
                        }
                    })
                    .map(|(_, &p)| p)
                    .collect();

                for (pi, &port) in side_ports.iter().enumerate() {
                    let ctrl = header_control_point(
                        config.header_style,
                        port,
                        header_dest,
                        hdr_arch + Vec3::Z * (side_sign * 0.16),
                        pi,
                        side_sign,
                    );
                    push_curved_tube(
                        items,
                        cam,
                        rect,
                        port,
                        ctrl,
                        header_dest,
                        0.036,
                        0.042,
                        hot_hdr_col,
                        warm_col,
                        edge,
                        4,
                    );
                }

                if is_twin_turbo {
                    let src = if side_sign < 0.0 { hot_l } else { hot_r };
                    push_ngon_tube(
                        items, cam, rect, src, down_start, 0.068, 0.064, 8, warm_col, edge, false, false,
                    );
                } else if has_turbo {
                    push_ngon_tube(
                        items, cam, rect, hot_l, down_start, 0.068, 0.064, 8, warm_col, edge, false, false,
                    );
                }

                let start_idx = usize::from(has_turbo && ex_nodes.len() > 1);
                if ex_nodes.len() > start_idx + 1 {
                    let slice = &ex_nodes[start_idx..];
                    let pts: Vec<Vec3> = slice
                        .iter()
                        .map(|n| node_to_vec3(n) + Vec3::Z * (side_sign * z_sep))
                        .collect();
                    let radii: Vec<f32> = slice
                        .iter()
                        .map(|n| pipe_radius_world(n.diameter_mm))
                        .collect();
                    let cols: Vec<Color32> = (0..slice.len())
                        .map(|i| {
                            let heat = 0.35 * (1.0 - i as f32 / (slice.len().max(2) - 1) as f32);
                            exhaust_heat_color(mat, heat, palette)
                        })
                        .collect();
                    push_tube_polyline(items, cam, rect, &pts, &radii, &cols, edge, false, false);
                }

                for (idx, n) in ex_nodes.iter().enumerate() {
                    if has_turbo && idx == 0 {
                        continue;
                    }
                    let offset_node = node_to_vec3(n) + Vec3::Z * (side_sign * z_sep);
                    let next_dir = ex_nodes
                        .get(idx + 1)
                        .map(|nx| (node_to_vec3(nx) - node_to_vec3(n)).normalize_or_zero())
                        .filter(|d| d.length_squared() > 0.2)
                        .unwrap_or(Vec3::X);
                    draw_exhaust_component(
                        items,
                        cam,
                        rect,
                        n,
                        offset_node,
                        next_dir,
                        mat,
                        palette,
                    );
                }
            }

            // H-Pipe or X-Pipe crossover bridge
            let mid_p = ex_nodes.get(1).or_else(|| ex_nodes.first()).map(node_to_vec3)
                .unwrap_or_else(|| Vec3::new(1.5, -0.44, 0.0));
            if topo == ExhaustTopology::HPipe {
                push_ngon_tube(
                    items,
                    cam,
                    rect,
                    mid_p - Vec3::Z * z_sep,
                    mid_p + Vec3::Z * z_sep,
                    0.052,
                    0.052,
                    8,
                    lerp_color(mid_col, palette.green, 0.42),
                    edge,
                    false,
                    false,
                );
            } else if topo == ExhaustTopology::XPipe {
                let x_col = lerp_color(mid_col, palette.accent, 0.35);
                push_ngon_tube(
                    items,
                    cam,
                    rect,
                    mid_p + Vec3::new(-0.24, 0.0, -z_sep),
                    mid_p + Vec3::new(0.24, 0.0, z_sep),
                    0.056,
                    0.056,
                    8,
                    x_col,
                    edge,
                    false,
                    false,
                );
                push_ngon_tube(
                    items,
                    cam,
                    rect,
                    mid_p + Vec3::new(-0.24, 0.0, z_sep),
                    mid_p + Vec3::new(0.24, 0.0, -z_sep),
                    0.056,
                    0.056,
                    8,
                    x_col,
                    edge,
                    false,
                    false,
                );
            }
        }
        ExhaustTopology::SingleMerge | ExhaustTopology::OpenDownpipe => {
            let ex_nodes = &config.exhaust_nodes;
            let col_p = ex_nodes
                .first()
                .map(node_to_vec3)
                .unwrap_or_else(|| Vec3::new(0.86, -0.42, 0.0));

            for (pi, &port) in ex_ports.iter().enumerate() {
                let target = if is_twin_turbo {
                    if port.z < 0.0 { hot_l } else { hot_r }
                } else if has_turbo {
                    hot_l
                } else {
                    col_p
                };
                let ctrl = header_control_point(
                    config.header_style,
                    port,
                    target,
                    hdr_arch,
                    pi,
                    if port.z < 0.0 { -1.0 } else { 1.0 },
                );
                push_curved_tube(
                    items,
                    cam,
                    rect,
                    port,
                    ctrl,
                    target,
                    0.038,
                    0.044,
                    hot_hdr_col,
                    warm_col,
                    edge,
                    4,
                );
            }

            if topo == ExhaustTopology::OpenDownpipe {
                let dp_start = if has_turbo { hot_l } else { col_p };
                let dp_end = dp_start + Vec3::new(0.82, -0.28, 0.12);
                push_ngon_tube(
                    items, cam, rect, dp_start, dp_end, 0.072, 0.082, 8, warm_col, edge, false, true,
                );
                if is_twin_turbo {
                    let dp_end_r = hot_r + Vec3::new(0.82, -0.28, -0.12);
                    push_ngon_tube(
                        items, cam, rect, hot_r, dp_end_r, 0.072, 0.082, 8, warm_col, edge, false, true,
                    );
                }
            } else if !ex_nodes.is_empty() {
                if has_turbo {
                    let next_p = ex_nodes.get(1).map(node_to_vec3).unwrap_or(col_p);
                    push_ngon_tube(
                        items, cam, rect, hot_l, next_p, 0.070, 0.068, 8, warm_col, edge, false, false,
                    );
                    if is_twin_turbo {
                        push_ngon_tube(
                            items, cam, rect, hot_r, next_p, 0.070, 0.068, 8, warm_col, edge, false, false,
                        );
                    }
                    if ex_nodes.len() > 2 {
                        let pts: Vec<Vec3> = ex_nodes[1..].iter().map(node_to_vec3).collect();
                        let radii: Vec<f32> = ex_nodes[1..]
                            .iter()
                            .map(|n| pipe_radius_world(n.diameter_mm))
                            .collect();
                        let cols: Vec<Color32> = (0..pts.len())
                            .map(|i| {
                                let heat = 0.25 * (1.0 - i as f32 / (pts.len().max(2) - 1) as f32);
                                exhaust_heat_color(mat, heat, palette)
                            })
                            .collect();
                        push_tube_polyline(
                            items, cam, rect, &pts, &radii, &cols, edge, false, false,
                        );
                    }
                } else if ex_nodes.len() >= 2 {
                    let pts: Vec<Vec3> = ex_nodes.iter().map(node_to_vec3).collect();
                    let radii: Vec<f32> = ex_nodes
                        .iter()
                        .map(|n| pipe_radius_world(n.diameter_mm))
                        .collect();
                    let cols: Vec<Color32> = (0..pts.len())
                        .map(|i| {
                            let heat = 0.45 * (1.0 - i as f32 / (pts.len().max(2) - 1) as f32);
                            exhaust_heat_color(mat, heat, palette)
                        })
                        .collect();
                    push_tube_polyline(items, cam, rect, &pts, &radii, &cols, edge, false, false);
                }

                for (idx, n) in ex_nodes.iter().enumerate() {
                    if has_turbo && idx == 0 {
                        continue;
                    }
                    let p = node_to_vec3(n);
                    let next_dir = ex_nodes
                        .get(idx + 1)
                        .map(|nx| (node_to_vec3(nx) - p).normalize_or_zero())
                        .or_else(|| {
                            idx.checked_sub(1)
                                .and_then(|pi| ex_nodes.get(pi))
                                .map(|pv| (p - node_to_vec3(pv)).normalize_or_zero())
                        })
                        .filter(|d| d.length_squared() > 0.2)
                        .unwrap_or(Vec3::X);
                    draw_exhaust_component(items, cam, rect, n, p, next_dir, mat, palette);
                }
            }
        }
    }
    let _ = cool_col;
}

fn header_control_point(
    style: HeaderStyle,
    port: Vec3,
    target: Vec3,
    arch: Vec3,
    idx: usize,
    side_sign: f32,
) -> Vec3 {
    match style {
        HeaderStyle::Log => (port + target) * 0.5 + Vec3::new(0.08, -0.04, 0.0),
        HeaderStyle::Equal => Vec3::new(
            arch.x,
            arch.y,
            port.z * 0.55 + arch.z * side_sign * 0.45,
        ),
        HeaderStyle::Uel => {
            let asym = if idx.is_multiple_of(2) { 0.30 } else { -0.10 };
            Vec3::new(
                arch.x + asym * 0.28,
                arch.y - asym * 0.34,
                port.z * 0.60 + side_sign * 0.18,
            )
        }
        HeaderStyle::TriY => {
            let stage = if idx.is_multiple_of(2) { 0.14 } else { -0.06 };
            Vec3::new(
                arch.x + stage,
                arch.y - 0.08,
                (port.z + target.z) * 0.5,
            )
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_turbo_assembly(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    hot: Vec3,
    cold: Vec3,
    hot_col: Color32,
    cold_col: Color32,
    edge: Color32,
) {
    // Center bearing CHRA cartridge connecting turbine & compressor
    push_ngon_tube(
        items,
        cam,
        rect,
        cold,
        hot,
        0.075,
        0.075,
        8,
        Color32::from_rgb(0x88, 0x90, 0x9E),
        edge,
        false,
        false,
    );
    // Hot turbine volute
    push_ngon_tube(
        items,
        cam,
        rect,
        hot - Vec3::Z * 0.07,
        hot + Vec3::Z * 0.07,
        0.145,
        0.135,
        10,
        hot_col,
        edge,
        true,
        true,
    );
    // Cold compressor volute
    push_ngon_tube(
        items,
        cam,
        rect,
        cold - Vec3::Z * 0.07,
        cold + Vec3::Z * 0.07,
        0.155,
        0.145,
        10,
        cold_col,
        edge,
        true,
        true,
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_exhaust_component(
    items: &mut Vec<RenderItem>,
    cam: &Camera3D,
    rect: Rect,
    node: &PipeNode3D,
    pos: Vec3,
    dir: Vec3,
    mat: ExhaustMaterial,
    palette: &Studio3DPalette,
) {
    let base_r = pipe_radius_world(node.diameter_mm);
    let edge = palette.border_soft;
    let body_mat = exhaust_material_color(mat);
    let yaw_dir = dir.z.atan2(dir.x);
    let rot_y = Mat3::from_rotation_y(-yaw_dir);

    match node.node_type {
        PipeNodeType::Collector => {
            let col = exhaust_heat_color(mat, 0.50, palette);
            push_ngon_tube(
                items,
                cam,
                rect,
                pos - dir * 0.11,
                pos + dir * 0.11,
                base_r * 1.45,
                base_r * 1.05,
                8,
                col,
                palette.orange,
                true,
                false,
            );
        }
        PipeNodeType::Bend => {
            push_ngon_tube(
                items,
                cam,
                rect,
                pos - dir * 0.04,
                pos + dir * 0.04,
                base_r * 1.16,
                base_r * 1.16,
                8,
                exhaust_heat_color(mat, 0.22, palette),
                edge,
                false,
                false,
            );
        }
        PipeNodeType::Cat => {
            let cat_col = lerp_color(body_mat, palette.green, 0.42);
            let r_cat = base_r * 1.85;
            push_ngon_tube(
                items,
                cam,
                rect,
                pos - dir * 0.19,
                pos - dir * 0.11,
                base_r,
                r_cat,
                8,
                cat_col,
                palette.green,
                false,
                false,
            );
            push_ngon_tube(
                items,
                cam,
                rect,
                pos - dir * 0.11,
                pos + dir * 0.11,
                r_cat,
                r_cat,
                8,
                cat_col,
                palette.green,
                false,
                false,
            );
            push_ngon_tube(
                items,
                cam,
                rect,
                pos + dir * 0.11,
                pos + dir * 0.19,
                r_cat,
                base_r,
                8,
                cat_col,
                palette.green,
                false,
                false,
            );
        }
        PipeNodeType::Resonator => {
            let res_col = lerp_color(body_mat, palette.fg_dim, 0.18);
            let r_res = base_r * 1.55;
            push_ngon_tube(
                items,
                cam,
                rect,
                pos - dir * 0.22,
                pos + dir * 0.22,
                r_res,
                r_res,
                8,
                res_col,
                edge,
                true,
                true,
            );
        }
        PipeNodeType::Muffler => {
            let muf_col = lerp_color(body_mat, palette.orange, 0.16);
            match node.muffler_style.unwrap_or(MufflerStyle::Chambered) {
                MufflerStyle::Straight => {
                    let r_muf = (base_r * 2.1).clamp(0.11, 0.18);
                    push_ngon_tube(
                        items,
                        cam,
                        rect,
                        pos - dir * 0.25,
                        pos + dir * 0.25,
                        r_muf,
                        r_muf,
                        10,
                        muf_col,
                        palette.orange,
                        true,
                        true,
                    );
                }
                MufflerStyle::SFlow => {
                    // Wide transverse oval S-flow canister
                    push_transformed_box(
                        items,
                        cam,
                        rect,
                        pos,
                        Vec3::new(0.32, 0.22, 0.44),
                        rot_y,
                        muf_col,
                        palette.orange,
                    );
                }
                MufflerStyle::Chambered => {
                    // Classic rectangular baffled muffler box
                    push_transformed_box(
                        items,
                        cam,
                        rect,
                        pos,
                        Vec3::new(0.46, 0.22, 0.30),
                        rot_y,
                        muf_col,
                        palette.orange,
                    );
                }
            }
        }
        PipeNodeType::Silencer => {
            let sil_col = lerp_color(palette.surface, palette.red, 0.45);
            push_ngon_tube(
                items,
                cam,
                rect,
                pos - dir * 0.12,
                pos + dir * 0.12,
                base_r * 1.38,
                base_r * 1.12,
                8,
                sil_col,
                palette.red,
                true,
                true,
            );
        }
        PipeNodeType::Tip => {
            let tip_col = lerp_color(body_mat, palette.fg, 0.22);
            let r_tip = (base_r * 1.32).clamp(0.055, 0.155);
            push_ngon_tube(
                items,
                cam,
                rect,
                pos - dir * 0.12,
                pos + dir * 0.08,
                base_r * 0.96,
                r_tip,
                10,
                tip_col,
                palette.orange,
                false,
                false,
            );
            // Inner dark bore cap at tip exit
            push_ngon_tube(
                items,
                cam,
                rect,
                pos + dir * 0.06,
                pos + dir * 0.082,
                r_tip * 0.78,
                r_tip * 0.78,
                8,
                palette.bg,
                tip_col,
                false,
                true,
            );
        }
        _ => {}
    }

    let _ = FRAC_PI_2;
}
