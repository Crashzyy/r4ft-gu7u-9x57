use std::f32::consts::{FRAC_PI_2, PI};

use glam::Vec2 as GlamVec2;
use sim_core::{CamMode, EngineConfig, EngineLayout, MAX_CYLS, TelemetrySnapshot, ValvetrainType};

use super::{DEPTH_OFFSET, RendererPalette, compute_depth_shade, rotate_world_xy};
use super::sprites::{
    SpriteAtlas, SpriteKind, color_with_alpha, draw_flat_fan, draw_flat_quad, draw_flat_quads,
    draw_rotated_sprite, draw_rotated_sprite_flipped, draw_tapered_beam, shade_color,
};

/// Returns the number of depth slices (`max_slice + 1`) for piston/radial configurations.
pub(crate) fn layer_count(snap: &TelemetrySnapshot, cfg: Option<&EngineConfig>) -> usize {
    let cyl_count = snap.cyl_count.clamp(1, MAX_CYLS);
    (extract_engine_geom(snap, cfg, cyl_count).max_slice as usize) + 1
}

/// Returns `(bank_origin, head_roof_center)` in screen space for each cylinder.
#[cfg(test)]
pub(crate) fn cylinder_head_centers(
    rect: egui::Rect,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    zoom: f32,
    view_rotation_rad: f32,
) -> Vec<(egui::Pos2, egui::Pos2)> {
    let cyl_count = snap.cyl_count.clamp(1, MAX_CYLS);
    let info = extract_engine_geom(snap, cfg, cyl_count);
    let (origin, scale) = compute_projection(rect, snap, &info, cyl_count, zoom, view_rotation_rad);
    let crank_r_px = info.crank_r_m * scale;

    (0..cyl_count)
        .map(|i| {
            let meta = info.cyls[i];
            let bore_px = meta.bore_m * scale;
            let piston_size = bore_px * 0.955 * (512.0 / 466.0);
            let crown_above_wrist_px = ((297.0 - 105.0) / 512.0) * piston_size;
            let tdc_dist_px = (info.crank_r_m + info.rod_len_m) * scale;
            let squish_px = (0.14 * bore_px).max(crank_r_px * 0.22);
            let head_roof_dist = tdc_dist_px + crown_above_wrist_px + squish_px;
            let beta = snap.cyls[i].bank_angle_rad + view_rotation_rad;
            let (sb, cb) = beta.sin_cos();
            let u_scr = egui::vec2(sb, -cb);
            let bank_origin = origin + DEPTH_OFFSET;
            (bank_origin, bank_origin + u_scr * head_roof_dist)
        })
        .collect()
}

#[derive(Clone, Copy)]
struct CylMeta {
    bore_m: f32,
    slice_in_bank: u16,
    is_radial_master: bool,
}

impl Default for CylMeta {
    fn default() -> Self {
        Self {
            bore_m: 0.086,
            slice_in_bank: 0,
            is_radial_master: false,
        }
    }
}

struct EngineGeomInfo {
    crank_r_m: f32,
    rod_len_m: f32,
    avg_bore_m: f32,
    max_slice: u16,
    lsa_deg: f32,
    in_adv_deg: f32,
    ex_ret_deg: f32,
    is_radial: bool,
    vtec_capable: bool,
    cyls: [CylMeta; MAX_CYLS],
}

/// Renders Piston (Inline, V, Boxer, W up to 60+ cyls) and Radial engines with CAD sprites.
pub fn render_piston_or_radial(
    painter: &egui::Painter,
    rect: egui::Rect,
    atlas: &SpriteAtlas,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    palette: &RendererPalette,
    zoom: f32,
) {
    render_piston_or_radial_with_options(
        painter,
        rect,
        atlas,
        snap,
        cfg,
        palette,
        zoom,
        0.0,
        None,
    );
}

/// Renders Piston and Radial engines with explicit camera rotation and optional layer limit.
#[allow(clippy::too_many_arguments)]
pub fn render_piston_or_radial_with_options(
    painter: &egui::Painter,
    rect: egui::Rect,
    atlas: &SpriteAtlas,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    palette: &RendererPalette,
    zoom: f32,
    view_rotation_rad: f32,
    render_layer_limit: Option<usize>,
) {
    let cyl_count = snap.cyl_count.clamp(1, MAX_CYLS);
    let info = extract_engine_geom(snap, cfg, cyl_count);
    let (origin, scale) = compute_projection(rect, snap, &info, cyl_count, zoom, view_rotation_rad);

    if scale <= 1.0 || !scale.is_finite() {
        return;
    }

    let crank_r_px = info.crank_r_m * scale;
    let avg_bore_px = info.avg_bore_m * scale;

    if info.is_radial {
        render_radial_engine(
            painter,
            atlas,
            snap,
            &info,
            cyl_count,
            origin,
            scale,
            crank_r_px,
            avg_bore_px,
            view_rotation_rad,
            render_layer_limit,
            palette,
        );
    } else {
        render_piston_banks(
            painter,
            atlas,
            snap,
            &info,
            cyl_count,
            origin,
            scale,
            crank_r_px,
            avg_bore_px,
            view_rotation_rad,
            render_layer_limit,
            palette,
        );
    }
}

fn extract_engine_geom(
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    cyl_count: usize,
) -> EngineGeomInfo {
    let is_radial = snap.engine_layout == EngineLayout::Radial;
    let mut cyls = [CylMeta::default(); MAX_CYLS];

    let mut crank_r_m = 0.043_f32;
    let mut rod_len_m = 0.150_f32;
    let mut avg_bore_m = 0.086_f32;
    let mut max_slice = 0_u16;
    let mut lsa_deg = 110.0_f32;
    let mut in_adv_deg = 0.0_f32;
    let mut ex_ret_deg = 0.0_f32;
    let mut vtec_capable = snap.vtec_engaged;

    if let Some(c) = cfg {
        let stroke_m = (c.stroke_mm as f32).max(10.0) * 1e-3;
        crank_r_m = stroke_m * 0.5;
        rod_len_m = c
            .overrides
            .as_ref()
            .and_then(|o| o.rod_length_mm)
            .map(|mm| (mm as f32 * 1e-3).max(crank_r_m * 2.1))
            .unwrap_or(stroke_m * 1.75);

        let master_idx = c
            .radial
            .as_ref()
            .map(|r| r.master_rod_cyl % cyl_count)
            .unwrap_or(0);

        let mut bore_sum = 0.0_f32;
        let mut cursor = 0usize;
        for bank in &c.banks {
            let b_m = (bank.bore_mm as f32).clamp(15.0, 220.0) * 1e-3;
            let count = bank.cyls.max(1);
            for local_i in 0..count {
                if cursor >= cyl_count {
                    break;
                }
                let slice = if is_radial { 0 } else { local_i as u16 };
                max_slice = max_slice.max(slice);
                cyls[cursor] = CylMeta {
                    bore_m: b_m,
                    slice_in_bank: slice,
                    is_radial_master: is_radial && cursor == master_idx,
                };
                bore_sum += b_m;
                cursor += 1;
            }
        }
        if cursor > 0 {
            avg_bore_m = bore_sum / cursor as f32;
        }
        while cursor < cyl_count {
            cyls[cursor] = CylMeta {
                bore_m: avg_bore_m,
                slice_in_bank: 0,
                is_radial_master: is_radial && cursor == master_idx,
            };
            cursor += 1;
        }

        lsa_deg = c.valvetrain.lsa_deg as f32;
        if snap.valvetrain_type == ValvetrainType::Dohc4V && c.valvetrain.dual_vvt_enabled {
            in_adv_deg = c.valvetrain.intake_cam_advance_deg as f32;
            ex_ret_deg = c.valvetrain.exhaust_cam_retard_deg as f32;
        }
        vtec_capable = c.valvetrain.mode == CamMode::VtecVva;
    } else {
        // Infer dimensions from snapshot alone when EngineConfig is absent.
        let pin0 = GlamVec2::new(snap.cyls[0].crank_pin_x, snap.cyls[0].crank_pin_y);
        let r_est = pin0.length();
        if r_est.is_finite() && r_est > 0.008 && r_est < 0.25 {
            crank_r_m = r_est;
            rod_len_m = r_est * 3.5;
        }
        if snap.disp_cc > 10.0 {
            let cyl_vol_m3 = (snap.disp_cc as f32 * 1e-6) / (cyl_count as f32);
            let stroke_m = (crank_r_m * 2.0).max(0.02);
            avg_bore_m = (4.0 * cyl_vol_m3 / (PI * stroke_m))
                .sqrt()
                .clamp(0.035, 0.160);
        }
        let mut bank_counts = [0_u16; MAX_CYLS];
        for i in 0..cyl_count {
            let b = (snap.cyls[i].bank_idx as usize).min(MAX_CYLS - 1);
            let slice = if is_radial { 0 } else { bank_counts[b] };
            bank_counts[b] = bank_counts[b].saturating_add(1);
            max_slice = max_slice.max(slice);
            cyls[i] = CylMeta {
                bore_m: avg_bore_m,
                slice_in_bank: slice,
                is_radial_master: is_radial && i == 0,
            };
        }
    }

    EngineGeomInfo {
        crank_r_m,
        rod_len_m,
        avg_bore_m,
        max_slice,
        lsa_deg,
        in_adv_deg,
        ex_ret_deg,
        is_radial,
        vtec_capable,
        cyls,
    }
}

fn compute_projection(
    rect: egui::Rect,
    snap: &TelemetrySnapshot,
    info: &EngineGeomInfo,
    cyl_count: usize,
    zoom: f32,
    view_rotation_rad: f32,
) -> (egui::Pos2, f32) {
    let r = info.crank_r_m;
    let tdc_y = r + info.rod_len_m;
    let crank_env = r * 1.48;

    let mut min_x = -crank_env;
    let mut max_x = crank_env;
    let mut min_y = -crank_env;
    let mut max_y = crank_env;

    for i in 0..cyl_count {
        let beta = snap.cyls[i].bank_angle_rad + view_rotation_rad;
        let (sb, cb) = beta.sin_cos();
        let u = GlamVec2::new(sb, cb);
        let n = GlamVec2::new(cb, -sb);
        let bore = info.cyls[i].bore_m;
        // Account for piston crown + squish + cylinder head + valves + overhead cam lobes.
        let top_dist = tdc_y + bore * 1.85;
        let half_w = bore * 0.72;

        let corners = [
            u * top_dist - n * half_w,
            u * top_dist + n * half_w,
            u * (r * 0.6) - n * half_w,
            u * (r * 0.6) + n * half_w,
        ];
        for p in corners {
            min_x = min_x.min(p.x);
            max_x = max_x.max(p.x);
            min_y = min_y.min(p.y);
            max_y = max_y.max(p.y);
        }
    }

    let world_w = (max_x - min_x).max(0.05);
    let world_h = (max_y - min_y).max(0.05);
    let avail_w = (rect.width() * 0.88).max(32.0);
    let avail_h = (rect.height() * 0.88).max(32.0);

    let safe_zoom = if zoom.is_finite() {
        zoom.clamp(0.25, 4.0)
    } else {
        1.0
    };
    let scale = (avail_w / world_w).min(avail_h / world_h) * safe_zoom;
    let world_cx = 0.5 * (min_x + max_x);
    let world_cy = 0.5 * (min_y + max_y);
    let origin = egui::pos2(
        rect.center().x - world_cx * scale,
        rect.center().y + world_cy * scale,
    );
    (origin, scale)
}

#[inline]
fn world_to_screen(origin: egui::Pos2, scale: f32, wx: f32, wy: f32) -> egui::Pos2 {
    egui::pos2(origin.x + wx * scale, origin.y - wy * scale)
}

#[allow(clippy::too_many_arguments)]
fn render_piston_banks(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    snap: &TelemetrySnapshot,
    info: &EngineGeomInfo,
    cyl_count: usize,
    origin: egui::Pos2,
    scale: f32,
    crank_r_px: f32,
    avg_bore_px: f32,
    view_rotation_rad: f32,
    render_layer_limit: Option<usize>,
    palette: &RendererPalette,
) {
    let dense_mode = cyl_count > 16;
    if render_layer_limit == Some(0) {
        draw_crank_hub(
            painter,
            atlas,
            origin,
            crank_r_px,
            avg_bore_px,
            (snap.crank_angle_rad as f32) + view_rotation_rad,
            palette,
        );
        return;
    }

    let effective_max_slice = render_layer_limit
        .map(|limit| (limit.saturating_sub(1) as u16).min(info.max_slice))
        .unwrap_or(info.max_slice);

    for slice in (0..=effective_max_slice).rev() {
        let shade = compute_depth_shade(slice as usize, info.max_slice as usize);
        // Strict z=0 cutaway matching ange-yaghi/engine-sim: zero (x, y) offset for rear slices.
        let slice_crank_pos = origin + DEPTH_OFFSET;

        if slice == effective_max_slice {
            draw_trigger_wheel(
                painter,
                atlas,
                slice_crank_pos,
                crank_r_px,
                (snap.crank_angle_rad as f32) + view_rotation_rad,
                shade_color(
                    egui::Color32::from_rgb(0x8E, 0x97, 0xA6),
                    palette.bg,
                    shade * 0.72,
                ),
            );
        }

        // Draw crank counterweights for throws in this axial slice first.
        for i in 0..cyl_count {
            if info.cyls[i].slice_in_bank != slice {
                continue;
            }
            let cyl = &snap.cyls[i];
            let (rpx, rpy) = rotate_world_xy(cyl.crank_pin_x, cyl.crank_pin_y, view_rotation_rad);
            let pin_angle = rpx.atan2(rpy);
            draw_counterweight(
                painter,
                atlas,
                slice_crank_pos,
                crank_r_px,
                pin_angle,
                shade_color(
                    egui::Color32::from_rgb(0x9A, 0xA3, 0xB2),
                    palette.bg,
                    shade,
                ),
            );
        }

        // Draw cylinders in this axial slice (chamber -> rod -> piston -> sleeves -> head/valves).
        for i in 0..cyl_count {
            if info.cyls[i].slice_in_bank != slice {
                continue;
            }
            let detailed_head = slice == 0 || !dense_mode;
            let is_backmost_slice = slice == effective_max_slice;
            draw_single_cylinder(
                painter,
                atlas,
                snap,
                info,
                i,
                origin,
                DEPTH_OFFSET,
                scale,
                crank_r_px,
                view_rotation_rad,
                shade,
                detailed_head,
                false,
                is_backmost_slice,
                palette,
            );
        }
    }

    // Main front crank hub & journal cap centered on crank axis.
    draw_crank_hub(
        painter,
        atlas,
        origin,
        crank_r_px,
        avg_bore_px,
        (snap.crank_angle_rad as f32) + view_rotation_rad,
        palette,
    );
}

#[allow(clippy::too_many_arguments)]
fn render_radial_engine(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    snap: &TelemetrySnapshot,
    info: &EngineGeomInfo,
    cyl_count: usize,
    origin: egui::Pos2,
    scale: f32,
    crank_r_px: f32,
    avg_bore_px: f32,
    view_rotation_rad: f32,
    render_layer_limit: Option<usize>,
    palette: &RendererPalette,
) {
    if render_layer_limit == Some(0) {
        draw_crank_hub(
            painter,
            atlas,
            origin,
            crank_r_px,
            avg_bore_px,
            (snap.crank_angle_rad as f32) + view_rotation_rad,
            palette,
        );
        return;
    }

    draw_trigger_wheel(
        painter,
        atlas,
        origin,
        crank_r_px,
        (snap.crank_angle_rad as f32) + view_rotation_rad,
        shade_color(
            egui::Color32::from_rgb(0x8E, 0x97, 0xA6),
            palette.bg,
            0.72,
        ),
    );

    // Master crank throw counterweight rotates at master crankpin angle.
    let master_idx = (0..cyl_count)
        .find(|&i| info.cyls[i].is_radial_master)
        .unwrap_or(0);
    let m_cyl = &snap.cyls[master_idx];
    let (m_rpx, m_rpy) = rotate_world_xy(m_cyl.crank_pin_x, m_cyl.crank_pin_y, view_rotation_rad);
    let master_pin_ang = m_rpx.atan2(m_rpy);
    draw_counterweight(
        painter,
        atlas,
        origin,
        crank_r_px,
        master_pin_ang,
        egui::Color32::from_rgb(0x9A, 0xA3, 0xB2),
    );

    let detailed = cyl_count <= 18;

    // Draw articulated slave cylinders first so master rod knuckle ring renders cleanly in front.
    for i in 0..cyl_count {
        if info.cyls[i].is_radial_master {
            continue;
        }
        draw_single_cylinder(
            painter,
            atlas,
            snap,
            info,
            i,
            origin,
            DEPTH_OFFSET,
            scale,
            crank_r_px,
            view_rotation_rad,
            0.84,
            detailed,
            true,
            true,
            palette,
        );
    }

    // Draw radial master cylinder in full front contrast.
    draw_single_cylinder(
        painter,
        atlas,
        snap,
        info,
        master_idx,
        origin,
        DEPTH_OFFSET,
        scale,
        crank_r_px,
        view_rotation_rad,
        1.0,
        true,
        false,
        true,
        palette,
    );

    // Draw master knuckle ring connecting master pin to slave link pins.
    if cyl_count > 1 {
        let master_pin_scr = world_to_screen(origin, scale, m_rpx, m_rpy);
        let ring_col = egui::Color32::from_rgb(0xB8, 0xC0, 0xCA);
        let cad_stroke = egui::Color32::from_rgb(0x74, 0x78, 0x7E);
        for i in 0..cyl_count {
            if info.cyls[i].is_radial_master {
                continue;
            }
            let sc = &snap.cyls[i];
            let (l_rpx, l_rpy) = rotate_world_xy(sc.crank_pin_x, sc.crank_pin_y, view_rotation_rad);
            let link_scr = world_to_screen(origin, scale, l_rpx, l_rpy);
            draw_tapered_beam(
                painter,
                master_pin_scr,
                link_scr,
                (avg_bore_px * 0.08).clamp(1.5, 4.5),
                (avg_bore_px * 0.06).clamp(1.2, 3.5),
                ring_col,
                Some(cad_stroke),
            );
            painter.circle_filled(
                link_scr,
                (avg_bore_px * 0.075).clamp(1.8, 4.2),
                egui::Color32::from_rgb(0x4E, 0x56, 0x64),
            );
        }
        // Keep master crankpin journal cap crisp above the knuckle spokes.
        let master_bore_px = info.cyls[master_idx].bore_m * scale;
        let master_pin_r = (master_bore_px * 0.64 * 0.14).clamp(1.6, 8.5);
        painter.circle(
            master_pin_scr,
            master_pin_r,
            egui::Color32::from_rgb(0x4E, 0x56, 0x64),
            egui::Stroke::new(1.0, cad_stroke),
        );
    }

    draw_crank_hub(
        painter,
        atlas,
        origin,
        crank_r_px,
        avg_bore_px,
        (snap.crank_angle_rad as f32) + view_rotation_rad,
        palette,
    );
}

#[inline]
fn compute_combustion_glow_intensity(
    snap: &TelemetrySnapshot,
    cyl: &sim_core::CylinderTelemetry,
) -> (f32, f32) {
    let raw_glow = if cyl.combustion_glow.is_finite() {
        cyl.combustion_glow.clamp(0.0, 1.0)
    } else {
        0.0
    };
    if snap.rpm < 5.0 && raw_glow <= 0.02 {
        return (0.0, 0.0);
    }
    let thermal_glow = if snap.rpm >= 5.0
        && cyl.chamber_temp_k > 880.0
        && cyl.chamber_pressure_bar > 1.8
        && cyl.exhaust_lift_mm < 1.5
    {
        let t_norm = ((cyl.chamber_temp_k - 880.0) / 1400.0).clamp(0.0, 1.0);
        let p_norm = ((cyl.chamber_pressure_bar - 1.8) / 18.0).clamp(0.0, 1.0);
        ((0.42 + 0.58 * t_norm).min(1.0) * (0.58 + 0.42 * p_norm.sqrt())).clamp(0.0, 0.92)
    } else {
        0.0
    };
    (raw_glow.max(thermal_glow), raw_glow)
}

#[allow(clippy::too_many_arguments)]
fn draw_single_cylinder(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    snap: &TelemetrySnapshot,
    info: &EngineGeomInfo,
    cyl_idx: usize,
    origin: egui::Pos2,
    depth_offset: egui::Vec2,
    scale: f32,
    crank_r_px: f32,
    view_rotation_rad: f32,
    shade: f32,
    detailed_head: bool,
    is_radial_slave: bool,
    is_backmost_slice: bool,
    palette: &RendererPalette,
) {
    let cyl = &snap.cyls[cyl_idx];
    let meta = info.cyls[cyl_idx];
    let bore_px = meta.bore_m * scale;
    let half_bore = bore_px * 0.5;
    let wall_t = (bore_px * 0.105).clamp(1.5, 8.0);

    let beta = cyl.bank_angle_rad + view_rotation_rad;
    let (sb, cb) = beta.sin_cos();
    // Bank unit axis in screen space (+Y down): u_scr = (sin beta, -cos beta), n_scr = (cos beta, sin beta).
    let u_scr = egui::vec2(sb, -cb);
    let n_scr = egui::vec2(cb, sb);
    let bank_origin = origin + depth_offset;

    let piston_size = bore_px * 0.955 * (512.0 / 466.0);
    // Align crown distance exactly to `piston.png` top crown pixel (y=105 vs wrist pivot y=297).
    let crown_above_wrist_px = ((297.0 - 105.0) / 512.0) * piston_size;
    let skirt_below_wrist_px = ((409.0 - 297.0) / 512.0) * piston_size;

    let tdc_dist_px = (info.crank_r_m + info.rod_len_m) * scale;
    let bdc_dist_px = (info.rod_len_m - info.crank_r_m).max(info.crank_r_m * 0.5) * scale;
    let squish_px = (0.14 * bore_px).max(crank_r_px * 0.22);
    let head_roof_dist = tdc_dist_px + crown_above_wrist_px + squish_px;
    let min_cyl_bot = if info.is_radial {
        crank_r_px * 1.42
    } else {
        crank_r_px * 1.24
    };
    let cyl_bot_dist = (bdc_dist_px - skirt_below_wrist_px * 0.60).max(min_cyl_bot);

    let wrist_dist_px = cyl.wrist_y * scale;
    let wrist_scr = bank_origin + u_scr * wrist_dist_px;
    let (rpx, rpy) = rotate_world_xy(cyl.crank_pin_x, cyl.crank_pin_y, view_rotation_rad);
    let pin_scr = world_to_screen(origin, scale, rpx, rpy) + depth_offset;

    let crown_dist_px = wrist_dist_px + crown_above_wrist_px;
    let chamber_depth_px = (head_roof_dist - crown_dist_px).max(2.0);
    let head_roof_center = bank_origin + u_scr * head_roof_dist;
    let crown_center = bank_origin + u_scr * crown_dist_px;

    // 1. Subtle cylinder bore dark interior (always drawn BEFORE BlockFrame and combustion flame).
    let bore_bg = shade_color(palette.surface, palette.bg, 0.35 * shade);
    let bore_alpha = if info.is_radial || is_backmost_slice {
        0.45
    } else {
        0.08
    };
    let bore_quad = [
        head_roof_center - n_scr * half_bore,
        head_roof_center + n_scr * half_bore,
        bank_origin + u_scr * cyl_bot_dist + n_scr * half_bore,
        bank_origin + u_scr * cyl_bot_dist - n_scr * half_bore,
    ];
    draw_flat_quad(painter, bore_quad, color_with_alpha(bore_bg, bore_alpha));

    // Optional block_frame sprite MUST sit behind the chamber gas & combustion flame so an opaque
    // frame body never masks the combustion chamber interior.
    let block_col = shade_color(palette.pink, palette.bg, shade);
    if let Some(sp) = atlas.get(SpriteKind::BlockFrame) {
        let cyl_mid = bank_origin + u_scr * (0.5 * (head_roof_dist + cyl_bot_dist));
        let sleeve_h = (head_roof_dist - cyl_bot_dist).abs().max(4.0);
        let sleeve_w = bore_px + 2.0 * wall_t;
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            cyl_mid,
            egui::vec2(sleeve_w, sleeve_h),
            beta,
            sp.pivot_norm,
            block_col,
        );
    }

    let (effective_glow, raw_glow) = compute_combustion_glow_intensity(snap, cyl);

    // Chamber pressure tint (compression stroke visibility)
    if cyl.chamber_pressure_bar > 1.8 && effective_glow <= 0.04 {
        let p_norm = ((cyl.chamber_pressure_bar - 1.8) / 48.0).clamp(0.0, 1.0);
        let p_col = color_with_alpha(palette.accent, p_norm * 0.20 * shade);
        let ch_quad = [
            head_roof_center - n_scr * half_bore,
            head_roof_center + n_scr * half_bore,
            crown_center + n_scr * half_bore,
            crown_center - n_scr * half_bore,
        ];
        draw_flat_quad(painter, ch_quad, p_col);
    }

    // Intake air charge cooling mist when intake valve opens
    let in_lift_norm = (cyl.intake_lift_mm / 10.0).clamp(0.0, 1.0);
    if in_lift_norm > 0.03 && effective_glow <= 0.04 {
        let cool_alpha = in_lift_norm * 0.24 * shade;
        let cool_depth = chamber_depth_px.min(bore_px * 0.58);
        let cool_bot = head_roof_center - u_scr * cool_depth;
        let cool_quad = [
            head_roof_center - n_scr * half_bore,
            head_roof_center + n_scr * half_bore,
            cool_bot + n_scr * half_bore,
            cool_bot - n_scr * half_bore,
        ];
        draw_flat_quad(painter, cool_quad, color_with_alpha(palette.accent, cool_alpha));
    }

    // Main combustion chamber flame front (stratified flat orange-red + hot yellow core + blue-white plug spark)
    if effective_glow > 0.04 {
        let flame_top = head_roof_center + u_scr * (bore_px * 0.006).min(1.0);
        let crown_clamped_dist = crown_dist_px.min(head_roof_dist - 1.5);
        let flame_bot = bank_origin + u_scr * (crown_clamped_dist - (bore_px * 0.012).min(2.0));
        let flame_span_px = (head_roof_dist - crown_clamped_dist).max(2.0);

        // Layer 1: Flat orange-red filling full bore from head deck down to piston crown
        let flame_orange_red = shade_color(
            shade_color(palette.red, palette.orange, 0.62),
            palette.bg,
            shade,
        );
        let outer_alpha = (0.42 + 0.46 * effective_glow).clamp(0.0, 0.88);
        let outer_quad = [
            flame_top - n_scr * half_bore,
            flame_top + n_scr * half_bore,
            flame_bot + n_scr * half_bore,
            flame_bot - n_scr * half_bore,
        ];
        draw_flat_quad(painter, outer_quad, color_with_alpha(flame_orange_red, outer_alpha));

        // Layer 2: Hot yellow core in middle-upper combustion chamber
        let core_reach = (flame_span_px * (0.56 + 0.28 * effective_glow))
            .clamp(2.0, flame_span_px * 0.86);
        let core_half_w = half_bore * (0.52 + 0.26 * effective_glow).min(0.84);
        let core_top = flame_top - u_scr * (flame_span_px * 0.03).min(1.5);
        let core_mid = head_roof_center - u_scr * (core_reach * 0.42);
        let core_bot = head_roof_center - u_scr * core_reach;
        let flame_pts = [
            core_top - n_scr * (core_half_w * 0.62),
            core_top + n_scr * (core_half_w * 0.62),
            core_mid + n_scr * core_half_w,
            core_bot + n_scr * (core_half_w * 0.58),
            core_bot - n_scr * (core_half_w * 0.58),
            core_mid - n_scr * core_half_w,
        ];
        let inner_yellow = shade_color(
            egui::Color32::from_rgb(0xFF, 0xDF, 0x5E),
            palette.bg,
            shade,
        );
        draw_flat_fan(
            painter,
            core_mid,
            &flame_pts,
            color_with_alpha(inner_yellow, (0.38 + 0.48 * effective_glow).clamp(0.0, 0.86)),
        );

        // Layer 3: White-blue spark ignition flash around spark plug during initial ignition
        if raw_glow > 0.55 {
            let spark_norm = ((raw_glow - 0.55) / 0.45).clamp(0.0, 1.0);
            let k_r = (half_bore * (0.34 + 0.16 * spark_norm))
                .min(flame_span_px * 0.68)
                .max(2.2);
            let core_c = head_roof_center - u_scr * (k_r * 0.55);
            let blue_pts = [
                head_roof_center - n_scr * (k_r * 0.72),
                head_roof_center + n_scr * (k_r * 0.72),
                core_c + n_scr * k_r,
                head_roof_center - u_scr * (k_r * 1.25),
                core_c - n_scr * k_r,
            ];
            let blue_col = shade_color(palette.accent, palette.bg, shade);
            draw_flat_fan(
                painter,
                core_c,
                &blue_pts,
                color_with_alpha(blue_col, (0.48 + 0.36 * spark_norm).clamp(0.0, 0.85)),
            );
            let white_pts = [
                head_roof_center - n_scr * (k_r * 0.42),
                head_roof_center + n_scr * (k_r * 0.42),
                core_c + n_scr * (k_r * 0.55),
                head_roof_center - u_scr * (k_r * 0.78),
                core_c - n_scr * (k_r * 0.55),
            ];
            draw_flat_fan(
                painter,
                core_c,
                &white_pts,
                color_with_alpha(
                    egui::Color32::WHITE,
                    (0.58 + 0.36 * spark_norm).clamp(0.0, 0.94) * shade,
                ),
            );
        }
    }

    // 2. Connecting Rod (procedural CAD beam + conrod_big_end sprite)
    let rod_vec = wrist_scr - pin_scr;
    let rod_len_px = rod_vec.length().max(1.0);
    let rod_dir = rod_vec / rod_len_px;
    let rod_angle = (-rod_dir.x).atan2(rod_dir.y);
    let rod_tint = shade_color(
        egui::Color32::from_rgb(0xCF, 0xD5, 0xDF),
        palette.bg,
        shade,
    );
    let cad_stroke = shade_color(
        egui::Color32::from_rgb(0x74, 0x78, 0x7E),
        palette.bg,
        shade,
    );

    let beam_half_big = (bore_px * 0.085).clamp(1.6, 7.0);
    let beam_half_small = (bore_px * 0.062).clamp(1.2, 5.2);
    draw_tapered_beam(
        painter,
        pin_scr,
        wrist_scr,
        beam_half_big,
        beam_half_small,
        rod_tint,
        Some(cad_stroke),
    );
    // Small-end wrist eye
    painter.circle_filled(wrist_scr, beam_half_small * 1.35, rod_tint);

    let big_end_size = if is_radial_slave {
        bore_px * 0.42
    } else {
        bore_px * 0.64
    };
    if let Some(sp) = atlas.get(SpriteKind::ConrodBigEnd) {
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            pin_scr,
            egui::vec2(big_end_size, big_end_size),
            rod_angle,
            sp.pivot_norm,
            rod_tint,
        );
    } else {
        painter.circle(
            pin_scr,
            big_end_size * 0.30,
            rod_tint,
            egui::Stroke::new(1.0, cad_stroke),
        );
    }
    // Crankpin / link-pin journal center cap
    let pin_journal_r = (big_end_size * 0.14).clamp(1.6, 8.5);
    painter.circle(
        pin_scr,
        pin_journal_r,
        shade_color(
            egui::Color32::from_rgb(0x4E, 0x56, 0x64),
            palette.bg,
            shade,
        ),
        egui::Stroke::new(1.0, cad_stroke),
    );

    // 3. Piston sprite + wrist pin bore (rendered AFTER flame so silhouette masks chamber bottom)
    let piston_tint = shade_color(palette.fg, palette.bg, shade);
    if let Some(sp) = atlas.get(SpriteKind::Piston) {
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            wrist_scr,
            egui::vec2(piston_size, piston_size),
            beta,
            sp.pivot_norm,
            piston_tint,
        );
    } else {
        let p_quad = [
            crown_center - n_scr * (half_bore * 0.94),
            crown_center + n_scr * (half_bore * 0.94),
            wrist_scr - u_scr * skirt_below_wrist_px + n_scr * (half_bore * 0.94),
            wrist_scr - u_scr * skirt_below_wrist_px - n_scr * (half_bore * 0.94),
        ];
        draw_flat_quad(painter, p_quad, piston_tint);
    }
    let wrist_pin_r = (bore_px * 0.068).clamp(1.4, 5.5);
    painter.circle_filled(wrist_scr, wrist_pin_r, palette.bg);

    // 4. Cylinder sleeve walls & deck flanges (rendered ON TOP of flame & piston)

    let left_wall = [
        head_roof_center - n_scr * (half_bore + wall_t),
        head_roof_center - n_scr * half_bore,
        bank_origin + u_scr * cyl_bot_dist - n_scr * half_bore,
        bank_origin + u_scr * cyl_bot_dist - n_scr * (half_bore + wall_t),
    ];
    let right_wall = [
        head_roof_center + n_scr * half_bore,
        head_roof_center + n_scr * (half_bore + wall_t),
        bank_origin + u_scr * cyl_bot_dist + n_scr * (half_bore + wall_t),
        bank_origin + u_scr * cyl_bot_dist + n_scr * half_bore,
    ];
    let flange_w = wall_t * 1.5;
    let flange_h = (wall_t * 1.4).clamp(2.0, 9.0);
    let left_flange = [
        head_roof_center + u_scr * (flange_h * 0.5) - n_scr * (half_bore + wall_t + flange_w * 0.4),
        head_roof_center + u_scr * (flange_h * 0.5) - n_scr * (half_bore - wall_t * 0.2),
        head_roof_center - u_scr * (flange_h * 0.5) - n_scr * (half_bore - wall_t * 0.2),
        head_roof_center - u_scr * (flange_h * 0.5) - n_scr * (half_bore + wall_t + flange_w * 0.4),
    ];
    let right_flange = [
        head_roof_center + u_scr * (flange_h * 0.5) + n_scr * (half_bore - wall_t * 0.2),
        head_roof_center + u_scr * (flange_h * 0.5) + n_scr * (half_bore + wall_t + flange_w * 0.4),
        head_roof_center - u_scr * (flange_h * 0.5) + n_scr * (half_bore + wall_t + flange_w * 0.4),
        head_roof_center - u_scr * (flange_h * 0.5) + n_scr * (half_bore - wall_t * 0.2),
    ];
    draw_flat_quads(
        painter,
        &[left_wall, right_wall, left_flange, right_flange],
        block_col,
    );

    // 5. Cylinder head, ports, valves, spark plug & SOHC/DOHC valvetrain
    if detailed_head {
        draw_cylinder_head_and_valvetrain(
            painter,
            atlas,
            snap,
            info,
            cyl_idx,
            bank_origin,
            u_scr,
            n_scr,
            head_roof_dist,
            bore_px,
            wall_t,
            scale,
            view_rotation_rad,
            shade,
            palette,
        );
    } else {
        // Simplified deck cap on dense multi-cylinder (>16) background slices to preserve clarity.
        let cap_h = (bore_px * 0.16).clamp(2.0, 8.0);
        let cap_quad = [
            head_roof_center + u_scr * cap_h - n_scr * (half_bore + wall_t),
            head_roof_center + u_scr * cap_h + n_scr * (half_bore + wall_t),
            head_roof_center + n_scr * (half_bore + wall_t),
            head_roof_center - n_scr * (half_bore + wall_t),
        ];
        draw_flat_quad(painter, cap_quad, block_col);
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_cylinder_head_and_valvetrain(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    snap: &TelemetrySnapshot,
    info: &EngineGeomInfo,
    cyl_idx: usize,
    bank_origin: egui::Pos2,
    u_scr: egui::Vec2,
    n_scr: egui::Vec2,
    head_roof_dist: f32,
    bore_px: f32,
    wall_t: f32,
    scale: f32,
    view_rotation_rad: f32,
    shade: f32,
    palette: &RendererPalette,
) {
    let cyl = &snap.cyls[cyl_idx];
    let beta_raw = cyl.bank_angle_rad;
    let beta = beta_raw + view_rotation_rad;
    let head_roof_center = bank_origin + u_scr * head_roof_dist;
    let block_col = shade_color(palette.pink, palette.bg, shade);
    let cad_stroke = shade_color(
        egui::Color32::from_rgb(0x74, 0x78, 0x7E),
        palette.bg,
        shade,
    );

    // Intake sits inside the V on left banks (beta_raw < -0.05), on left side for upright/right banks.
    let in_sign: f32 = if beta_raw < -0.05 { 1.0 } else { -1.0 };
    let ex_sign: f32 = -in_sign;
    let valve_offset = bore_px * 0.235;
    let in_x = in_sign * valve_offset;
    let ex_x = ex_sign * valve_offset;

    let in_lift_px = (cyl.intake_lift_mm.max(0.0) * 1e-3) * scale;
    let ex_lift_px = (cyl.exhaust_lift_mm.max(0.0) * 1e-3) * scale;

    // Port flow visualization behind head pockets (intake charge & exhaust blowdown)
    let port_y_low = head_roof_dist + bore_px * 0.16;
    let port_y_high = head_roof_dist + bore_px * 0.40;
    let in_lift_norm = (cyl.intake_lift_mm / 10.0).clamp(0.0, 1.0);
    if in_lift_norm > 0.03 {
        let p_in = [
            bank_origin + u_scr * port_y_high + n_scr * (in_sign * bore_px * 0.54),
            bank_origin + u_scr * port_y_high + n_scr * (in_sign * bore_px * 0.12),
            bank_origin + u_scr * port_y_low + n_scr * (in_sign * bore_px * 0.12),
            bank_origin + u_scr * port_y_low + n_scr * (in_sign * bore_px * 0.54),
        ];
        draw_flat_quad(
            painter,
            p_in,
            color_with_alpha(palette.accent, (0.14 + 0.34 * in_lift_norm) * shade),
        );
        // Flow chevron arrows entering past intake seat
        let flow_start = bank_origin + u_scr * ((port_y_low + port_y_high) * 0.5)
            + n_scr * (in_sign * bore_px * 0.48);
        let flow_end = head_roof_center - u_scr * (bore_px * 0.09) + n_scr * (in_x * 0.85);
        painter.line_segment(
            [flow_start, flow_end],
            egui::Stroke::new(
                (bore_px * 0.03).clamp(1.0, 2.6),
                color_with_alpha(palette.accent, 0.72 * in_lift_norm * shade),
            ),
        );
    }

    let ex_lift_norm = (cyl.exhaust_lift_mm / 10.0).clamp(0.0, 1.0);
    let pulse_norm = (cyl.exhaust_pulse_pa.abs() / 65_000.0).clamp(0.0, 1.0);
    if ex_lift_norm > 0.03 || pulse_norm > 0.12 {
        let glow_strength = (ex_lift_norm * 0.85 + pulse_norm * 0.45).clamp(0.0, 1.0);
        let ex_col = shade_color(
            if pulse_norm > 0.45 {
                palette.red
            } else {
                palette.orange
            },
            palette.orange,
            0.5,
        );
        let p_ex = [
            bank_origin + u_scr * port_y_high + n_scr * (ex_sign * bore_px * 0.54),
            bank_origin + u_scr * port_y_high + n_scr * (ex_sign * bore_px * 0.12),
            bank_origin + u_scr * port_y_low + n_scr * (ex_sign * bore_px * 0.12),
            bank_origin + u_scr * port_y_low + n_scr * (ex_sign * bore_px * 0.54),
        ];
        draw_flat_quad(
            painter,
            p_ex,
            color_with_alpha(ex_col, (0.14 + 0.42 * glow_strength) * shade),
        );
        if ex_lift_norm > 0.05 {
            let flow_start = head_roof_center - u_scr * (bore_px * 0.08) + n_scr * (ex_x * 0.85);
            let flow_end = bank_origin + u_scr * ((port_y_low + port_y_high) * 0.5)
                + n_scr * (ex_sign * bore_px * 0.50);
            painter.line_segment(
                [flow_start, flow_end],
                egui::Stroke::new(
                    (bore_px * 0.03).clamp(1.0, 2.8),
                    color_with_alpha(ex_col, 0.78 * glow_strength * shade),
                ),
            );
        }
    }

    // Cylinder head casting sprite
    let head_outer_w = bore_px + 2.0 * wall_t;
    let head_size = head_outer_w * (512.0 / 466.0);
    if let Some(sp) = atlas.get(SpriteKind::CylinderHead) {
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            head_roof_center,
            egui::vec2(head_size, head_size),
            beta,
            sp.pivot_norm,
            block_col,
        );
    } else {
        let head_h = bore_px * 0.50;
        let hw = head_outer_w * 0.5;
        let h_quad = [
            head_roof_center + u_scr * head_h - n_scr * hw,
            head_roof_center + u_scr * head_h + n_scr * hw,
            head_roof_center + n_scr * hw,
            head_roof_center - n_scr * hw,
        ];
        draw_flat_quad(painter, h_quad, block_col);
    }

    // Spark plug centered in head roof
    let plug_h = bore_px * 0.70;
    let plug_w = plug_h * 0.5; // 256x512 aspect ratio
    let plug_pos = head_roof_center - u_scr * 1.5;
    let plug_col = shade_color(
        egui::Color32::from_rgb(0xD8, 0xDF, 0xE8),
        palette.bg,
        shade,
    );
    if let Some(sp) = atlas.get(SpriteKind::SparkPlug) {
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            plug_pos,
            egui::vec2(plug_w, plug_h),
            beta,
            sp.pivot_norm,
            plug_col,
        );
    } else {
        painter.line_segment(
            [head_roof_center, head_roof_center + u_scr * (plug_h * 0.8)],
            egui::Stroke::new((bore_px * 0.06).clamp(1.5, 4.0), plug_col),
        );
    }

    // Crisp white-cyan electric spark arc at spark gap near combustion TDC
    if snap.ignition_on && cyl.combustion_glow > 0.74 {
        let gap_c = head_roof_center - u_scr * (bore_px * 0.035);
        let arc_w = (bore_px * 0.055).clamp(1.5, 5.0);
        let arc_h = (bore_px * 0.065).clamp(1.8, 6.0);
        let p0 = gap_c - n_scr * arc_w;
        let p1 = gap_c - u_scr * (arc_h * 0.55) - n_scr * (arc_w * 0.2);
        let p2 = gap_c - u_scr * (arc_h * 0.25) + n_scr * (arc_w * 0.35);
        let p3 = gap_c - u_scr * arc_h + n_scr * arc_w;
        let arc_stroke_outer = egui::Stroke::new(2.2, palette.accent);
        let arc_stroke_core = egui::Stroke::new(1.2, egui::Color32::WHITE);
        painter.line_segment([p0, p1], arc_stroke_outer);
        painter.line_segment([p1, p2], arc_stroke_outer);
        painter.line_segment([p2, p3], arc_stroke_outer);
        painter.line_segment([p0, p1], arc_stroke_core);
        painter.line_segment([p1, p2], arc_stroke_core);
        painter.line_segment([p2, p3], arc_stroke_core);
    }

    // Valves (Intake + Exhaust) displaced inward along -u by lift_px
    let is_sohc_2v = snap.valvetrain_type == ValvetrainType::Sohc2V;
    let valve_head_w = if is_sohc_2v {
        bore_px * 0.39
    } else {
        bore_px * 0.34
    };
    let valve_size = valve_head_w * (512.0 / 176.0);
    let stem_len_px = ((471.0 - 23.0) / 512.0) * valve_size;

    let in_col = shade_color(palette.accent, palette.bg, shade);
    let ex_col = shade_color(palette.orange, palette.bg, shade);

    let in_seat_pos = head_roof_center - u_scr * in_lift_px + n_scr * in_x;
    let ex_seat_pos = head_roof_center - u_scr * ex_lift_px + n_scr * ex_x;

    draw_valve_with_spring(
        painter,
        atlas,
        SpriteKind::IntakeValve,
        in_seat_pos,
        head_roof_center + n_scr * in_x,
        u_scr,
        n_scr,
        beta,
        valve_size,
        stem_len_px,
        bore_px,
        in_col,
        cad_stroke,
    );
    draw_valve_with_spring(
        painter,
        atlas,
        SpriteKind::ExhaustValve,
        ex_seat_pos,
        head_roof_center + n_scr * ex_x,
        u_scr,
        n_scr,
        beta,
        valve_size,
        stem_len_px,
        bore_px,
        ex_col,
        cad_stroke,
    );

    // SOHC vs DOHC Overhead Cam & Rocker Geometry
    let in_stem_tip = in_seat_pos + u_scr * stem_len_px;
    let ex_stem_tip = ex_seat_pos + u_scr * stem_len_px;
    let rest_stem_tip_dist = head_roof_dist + stem_len_px;

    match snap.valvetrain_type {
        ValvetrainType::Sohc2V | ValvetrainType::Sohc4V => {
            draw_sohc_valvetrain(
                painter,
                atlas,
                snap,
                info,
                cyl_idx,
                bank_origin,
                u_scr,
                n_scr,
                rest_stem_tip_dist,
                in_x,
                ex_x,
                in_lift_px,
                ex_lift_px,
                bore_px,
                view_rotation_rad,
                shade,
                in_col,
                ex_col,
                cad_stroke,
                palette,
            );
        }
        ValvetrainType::Dohc4V | ValvetrainType::RotaryPort => {
            draw_dohc_valvetrain(
                painter,
                atlas,
                snap,
                info,
                cyl_idx,
                bank_origin,
                u_scr,
                n_scr,
                rest_stem_tip_dist,
                in_x,
                ex_x,
                in_stem_tip,
                ex_stem_tip,
                bore_px,
                view_rotation_rad,
                shade,
                in_col,
                ex_col,
                cad_stroke,
                palette,
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_valve_with_spring(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    kind: SpriteKind,
    seat_pos: egui::Pos2,
    head_seat_base: egui::Pos2,
    u_scr: egui::Vec2,
    n_scr: egui::Vec2,
    beta: f32,
    valve_size: f32,
    stem_len_px: f32,
    bore_px: f32,
    color: egui::Color32,
    cad_stroke: egui::Color32,
) {
    // Valve spring coils sitting above head guide around stem
    let spring_bot = head_seat_base + u_scr * (stem_len_px * 0.56);
    let spring_top = seat_pos + u_scr * (stem_len_px * 0.94);
    let coil_half_w = (bore_px * 0.068).clamp(1.6, 5.5);
    let spring_stroke = egui::Stroke::new((bore_px * 0.018).clamp(0.8, 1.6), cad_stroke);
    let coils = 4usize;
    for c in 0..coils {
        let t0 = (c as f32) / (coils as f32);
        let t1 = ((c + 1) as f32) / (coils as f32);
        let side0 = if c % 2 == 0 { -1.0 } else { 1.0 };
        let side1 = -side0;
        let p0 = spring_bot + (spring_top - spring_bot) * t0 + n_scr * (coil_half_w * side0);
        let p1 = spring_bot + (spring_top - spring_bot) * t1 + n_scr * (coil_half_w * side1);
        painter.line_segment([p0, p1], spring_stroke);
    }

    if let Some(sp) = atlas.get(kind) {
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            seat_pos,
            egui::vec2(valve_size, valve_size),
            beta,
            sp.pivot_norm,
            color,
        );
    } else {
        // Fallback CAD valve stem + head
        let stem_top = seat_pos + u_scr * stem_len_px;
        painter.line_segment(
            [seat_pos, stem_top],
            egui::Stroke::new((bore_px * 0.036).clamp(1.2, 3.0), color),
        );
        let half_h = valve_size * 0.16;
        let pts = [
            seat_pos - n_scr * half_h,
            seat_pos + n_scr * half_h,
            seat_pos + u_scr * (half_h * 0.55) + n_scr * (half_h * 0.25),
            seat_pos + u_scr * (half_h * 0.55) - n_scr * (half_h * 0.25),
        ];
        draw_flat_quad(painter, pts, color);
    }

    // Retainer collar at stem tip
    let retainer_pos = seat_pos + u_scr * (stem_len_px * 0.96);
    painter.line_segment(
        [
            retainer_pos - n_scr * (coil_half_w * 1.1),
            retainer_pos + n_scr * (coil_half_w * 1.1),
        ],
        egui::Stroke::new((bore_px * 0.032).clamp(1.2, 3.0), color),
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_sohc_valvetrain(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    snap: &TelemetrySnapshot,
    info: &EngineGeomInfo,
    cyl_idx: usize,
    bank_origin: egui::Pos2,
    u_scr: egui::Vec2,
    n_scr: egui::Vec2,
    rest_stem_tip_dist: f32,
    in_x: f32,
    ex_x: f32,
    in_lift_px: f32,
    ex_lift_px: f32,
    bore_px: f32,
    view_rotation_rad: f32,
    shade: f32,
    in_col: egui::Color32,
    ex_col: egui::Color32,
    cad_stroke: egui::Color32,
    palette: &RendererPalette,
) {
    let cyl = &snap.cyls[cyl_idx];
    let beta = cyl.bank_angle_rad + view_rotation_rad;

    // Single central camshaft sits just beneath the inner rocker arms above the spark plug tower:
    // cam lobes point upward at peak lift to raise the inner rocker end and press the valve down.
    let fulcrum_dist = rest_stem_tip_dist + bore_px * 0.056;
    let cam_dist = fulcrum_dist - bore_px * 0.072;
    let cam_center = bank_origin + u_scr * cam_dist;
    let rocker_size = bore_px * 0.44;
    let lever_arm = (bore_px * 0.135).max(3.0);

    let rocker_base_col = if snap.vtec_engaged && info.vtec_capable {
        shade_color(
            egui::Color32::from_rgb(0xEA, 0xF1, 0xF8),
            palette.bg,
            shade,
        )
    } else {
        shade_color(
            egui::Color32::from_rgb(0xC6, 0xCE, 0xD9),
            palette.bg,
            shade,
        )
    };

    // Coaxial SOHC cam lobes rotating on the shared single central camshaft (drawn behind rockers)
    let cam_size = bore_px * 0.36;
    let in_peak_cam = ((360.0 + info.lsa_deg) * 0.5).to_radians();
    let ex_peak_cam = ((360.0 - info.lsa_deg) * 0.5).to_radians();
    let in_aim = if in_x < 0.0 { -0.22 } else { 0.22 };
    let ex_aim = if ex_x < 0.0 { -0.22 } else { 0.22 };
    let in_cam_rot = beta + (cyl.cam_angle_rad - in_peak_cam) + in_aim;
    let ex_cam_rot = beta + (cyl.cam_angle_rad - ex_peak_cam) + ex_aim;

    if let Some(sp) = atlas.get(SpriteKind::CamLobe) {
        // Rear exhaust lobe + front intake lobe on shared SOHC cam journal
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            cam_center,
            egui::vec2(cam_size * 0.96, cam_size * 0.96),
            ex_cam_rot,
            sp.pivot_norm,
            color_with_alpha(ex_col, 0.90),
        );
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            cam_center,
            egui::vec2(cam_size, cam_size),
            in_cam_rot,
            sp.pivot_norm,
            in_col,
        );
    } else {
        draw_cam_lobe_fallback(
            painter,
            cam_center,
            bore_px * 0.086,
            ex_cam_rot,
            color_with_alpha(ex_col, 0.90),
            palette.bg,
        );
        draw_cam_lobe_fallback(painter, cam_center, bore_px * 0.09, in_cam_rot, in_col, palette.bg);
    }

    // Draw Intake & Exhaust rocker arms pivoting onto each valve stem tip
    for (vx, lift_px, side_col) in [(in_x, in_lift_px, in_col), (ex_x, ex_lift_px, ex_col)] {
        let on_left = vx < 0.0;
        let fulcrum_x = vx * 0.44;
        let fulcrum_pos = bank_origin + u_scr * fulcrum_dist + n_scr * fulcrum_x;
        let tilt = (lift_px / lever_arm).atan();
        let rocker_angle = if on_left { beta - tilt } else { beta + tilt };

        if let Some(sp) = atlas.get(SpriteKind::RockerArm) {
            draw_rotated_sprite_flipped(
                painter,
                sp.texture_id,
                fulcrum_pos,
                egui::vec2(rocker_size, rocker_size),
                rocker_angle,
                sp.pivot_norm,
                on_left,
                rocker_base_col,
            );
        } else {
            let inner_dir = if on_left { 1.0 } else { -1.0 };
            let cam_follower_pos = fulcrum_pos
                + n_scr * (inner_dir * lever_arm * tilt.cos())
                + u_scr * (lever_arm * tilt.sin());
            let tip_pos = bank_origin + u_scr * (rest_stem_tip_dist - lift_px) + n_scr * vx;
            let arm_stroke = egui::Stroke::new((bore_px * 0.052).clamp(1.6, 4.5), rocker_base_col);
            painter.line_segment([cam_follower_pos, fulcrum_pos], arm_stroke);
            painter.line_segment([fulcrum_pos, tip_pos], arm_stroke);
        }

        // Rocker fulcrum pin & VTEC lock pin highlight
        let pin_r = (bore_px * 0.040).clamp(1.3, 3.6);
        let pin_col = if snap.vtec_engaged && info.vtec_capable {
            shade_color(palette.green, palette.bg, shade)
        } else {
            shade_color(side_col, palette.bg, shade * 0.85)
        };
        painter.circle(fulcrum_pos, pin_r, pin_col, egui::Stroke::new(1.0, cad_stroke));
    }

    // Central camshaft bore journal + VVA/VTEC active lock indicator ring
    let shaft_r = (bore_px * 0.052).clamp(1.6, 4.4);
    painter.circle(
        cam_center,
        shaft_r,
        palette.bg,
        egui::Stroke::new(1.3, cad_stroke),
    );
    if snap.vtec_engaged && info.vtec_capable {
        painter.circle_stroke(
            cam_center,
            shaft_r * 1.9,
            egui::Stroke::new(1.6, shade_color(palette.green, palette.bg, shade)),
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_dohc_valvetrain(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    snap: &TelemetrySnapshot,
    info: &EngineGeomInfo,
    cyl_idx: usize,
    bank_origin: egui::Pos2,
    u_scr: egui::Vec2,
    n_scr: egui::Vec2,
    rest_stem_tip_dist: f32,
    in_x: f32,
    ex_x: f32,
    in_stem_tip: egui::Pos2,
    ex_stem_tip: egui::Pos2,
    bore_px: f32,
    view_rotation_rad: f32,
    shade: f32,
    in_col: egui::Color32,
    ex_col: egui::Color32,
    cad_stroke: egui::Color32,
    palette: &RendererPalette,
) {
    let cyl = &snap.cyls[cyl_idx];
    let beta = cyl.bank_angle_rad + view_rotation_rad;

    // Cam base circle rests directly on bucket tappet at rest_stem_tip_dist
    let cam_base_r = bore_px * 0.102;
    let cam_size = cam_base_r / 0.248; // Matches cam_lobe.png base circle (127/512 = 0.248)
    let cam_dist = rest_stem_tip_dist + cam_base_r;

    let in_cam_pos = bank_origin + u_scr * cam_dist + n_scr * in_x;
    let ex_cam_pos = bank_origin + u_scr * cam_dist + n_scr * ex_x;

    // Tappet buckets riding directly on each valve stem tip
    let bucket_half_w = (bore_px * 0.072).clamp(1.6, 5.5);
    let bucket_h = (bore_px * 0.055).clamp(1.4, 4.5);
    let bucket_col = shade_color(
        egui::Color32::from_rgb(0xB8, 0xC0, 0xCA),
        palette.bg,
        shade,
    );
    let bucket_quads = [
        [
            in_stem_tip + u_scr * bucket_h - n_scr * bucket_half_w,
            in_stem_tip + u_scr * bucket_h + n_scr * bucket_half_w,
            in_stem_tip + n_scr * bucket_half_w,
            in_stem_tip - n_scr * bucket_half_w,
        ],
        [
            ex_stem_tip + u_scr * bucket_h - n_scr * bucket_half_w,
            ex_stem_tip + u_scr * bucket_h + n_scr * bucket_half_w,
            ex_stem_tip + n_scr * bucket_half_w,
            ex_stem_tip - n_scr * bucket_half_w,
        ],
    ];
    draw_flat_quads(painter, &bucket_quads, bucket_col);

    // Twin overhead cams: rotate independently using intake_cam_angle_rad & exhaust_cam_angle_rad
    let in_peak_cam = ((360.0 + info.lsa_deg - 2.0 * info.in_adv_deg) * 0.5)
        .rem_euclid(360.0)
        .to_radians();
    let ex_peak_cam = ((360.0 - info.lsa_deg + 2.0 * info.ex_ret_deg) * 0.5)
        .rem_euclid(360.0)
        .to_radians();

    let in_draw_angle = beta + (cyl.intake_cam_angle_rad - in_peak_cam) + PI;
    let ex_draw_angle = beta + (cyl.exhaust_cam_angle_rad - ex_peak_cam) + PI;

    for (pos, ang, col) in [
        (in_cam_pos, in_draw_angle, in_col),
        (ex_cam_pos, ex_draw_angle, ex_col),
    ] {
        if let Some(sp) = atlas.get(SpriteKind::CamLobe) {
            draw_rotated_sprite(
                painter,
                sp.texture_id,
                pos,
                egui::vec2(cam_size, cam_size),
                ang,
                sp.pivot_norm,
                col,
            );
        } else {
            draw_cam_lobe_fallback(painter, pos, cam_base_r, ang, col, palette.bg);
        }

        let journal_r = (cam_base_r * 0.42).clamp(1.4, 4.0);
        painter.circle(
            pos,
            journal_r,
            palette.bg,
            egui::Stroke::new(1.1, cad_stroke),
        );
        if snap.vtec_engaged && info.vtec_capable {
            painter.circle_stroke(
                pos,
                journal_r * 1.75,
                egui::Stroke::new(1.4, shade_color(palette.green, palette.bg, shade)),
            );
        }
    }
}

fn draw_cam_lobe_fallback(
    painter: &egui::Painter,
    center: egui::Pos2,
    r_base: f32,
    angle_rad: f32,
    color: egui::Color32,
    bg: egui::Color32,
) {
    let nose = r_base * 1.85;
    let (sa, ca) = angle_rad.sin_cos();
    let rot = |lx: f32, ly: f32| -> egui::Pos2 {
        egui::pos2(center.x + lx * ca - ly * sa, center.y + lx * sa + ly * ca)
    };
    let mut pts = [egui::Pos2::ZERO; 12];
    for (idx, slot) in pts.iter_mut().enumerate() {
        let a = (idx as f32 / 12.0) * std::f32::consts::TAU;
        // Lobe nose points UP (-Y) at angle_rad == 0
        let up_align = (-a.sin()).max(0.0).powi(3);
        let rad = r_base + (nose - r_base) * up_align;
        *slot = rot(a.cos() * rad, a.sin() * rad);
    }
    draw_flat_fan(painter, center, &pts, color);
    painter.circle_filled(center, r_base * 0.34, bg);
}

fn draw_counterweight(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    crank_pos: egui::Pos2,
    crank_r_px: f32,
    pin_angle_rad: f32,
    tint: egui::Color32,
) {
    let size = crank_r_px * 2.56;
    let draw_angle = pin_angle_rad - FRAC_PI_2;
    if let Some(sp) = atlas.get(SpriteKind::CrankCounterweight) {
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            crank_pos,
            egui::vec2(size, size),
            draw_angle,
            sp.pivot_norm,
            tint,
        );
    } else {
        // Fallback CAD counterweight sector opposite crank pin
        let opp_ang = pin_angle_rad + PI;
        let mut pts = [egui::Pos2::ZERO; 10];
        let arc_r = crank_r_px * 1.24;
        for (i, slot) in pts.iter_mut().enumerate() {
            let frac = (i as f32 / 9.0) - 0.5;
            let a = opp_ang + frac * 1.9;
            *slot = egui::pos2(crank_pos.x + a.sin() * arc_r, crank_pos.y - a.cos() * arc_r);
        }
        draw_flat_fan(painter, crank_pos, &pts, tint);
    }
}

fn draw_trigger_wheel(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    crank_pos: egui::Pos2,
    crank_r_px: f32,
    crank_angle_rad: f32,
    tint: egui::Color32,
) {
    let size = crank_r_px * 2.15;
    if let Some(sp) = atlas.get(SpriteKind::CrankTriggerWheel) {
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            crank_pos,
            egui::vec2(size, size),
            crank_angle_rad,
            sp.pivot_norm,
            tint,
        );
    } else {
        painter.circle_stroke(
            crank_pos,
            size * 0.45,
            egui::Stroke::new(1.5, tint),
        );
    }
}

fn draw_crank_hub(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    crank_pos: egui::Pos2,
    crank_r_px: f32,
    avg_bore_px: f32,
    crank_angle_rad: f32,
    palette: &RendererPalette,
) {
    let hub_size = (crank_r_px * 0.78).max(avg_bore_px * 0.34);
    let hub_tint = egui::Color32::from_rgb(0xE2, 0xE6, 0xEC);
    if let Some(sp) = atlas.get(SpriteKind::CrankHub) {
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            crank_pos,
            egui::vec2(hub_size, hub_size),
            crank_angle_rad,
            sp.pivot_norm,
            hub_tint,
        );
    } else {
        painter.circle_filled(crank_pos, hub_size * 0.44, hub_tint);
    }

    let journal_r = (hub_size * 0.23).clamp(2.2, 10.0);
    let journal_col = egui::Color32::from_rgb(0x4E, 0x56, 0x64);
    let outline = egui::Stroke::new(1.0, egui::Color32::from_rgb(0x74, 0x78, 0x7E));
    painter.circle(crank_pos, journal_r, journal_col, outline);

    // Subtle keyway notch on hub so crank shaft rotation reads clearly at low RPM
    let (sa, ca) = crank_angle_rad.sin_cos();
    let p_in = crank_pos;
    let p_out = egui::pos2(
        crank_pos.x + sa * (hub_size * 0.42),
        crank_pos.y - ca * (hub_size * 0.42),
    );
    painter.line_segment([p_in, p_out], egui::Stroke::new(1.4, palette.bg));
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn assets_root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .and_then(|p| p.parent())
            .map(|p| p.join("assets"))
            .unwrap_or_else(|| PathBuf::from("assets"))
    }

    fn drain_deltas(ctx: &egui::Context, out: &mut egui::FullOutput) {
        out.textures_delta.clear();
        ctx.tex_manager().write().take_delta().clear();
    }

    #[test]
    fn combustion_intensity_handles_cold_stop_initial_ignition_and_hot_expansion() {
        let mut snap = TelemetrySnapshot::default();
        let mut cyl = sim_core::CylinderTelemetry::default();

        // Cold stopped engine: strictly zero even if temperature were elevated
        snap.rpm = 0.0;
        cyl.combustion_glow = 0.0;
        cyl.chamber_temp_k = 1400.0;
        cyl.chamber_pressure_bar = 10.0;
        assert_eq!(compute_combustion_glow_intensity(&snap, &cyl), (0.0, 0.0));

        // Active running power stroke after Wiebe burn glow decayed (hot expansion gas)
        snap.rpm = 2800.0;
        cyl.combustion_glow = 0.0;
        cyl.chamber_temp_k = 1650.0;
        cyl.chamber_pressure_bar = 12.0;
        cyl.exhaust_lift_mm = 0.0;
        let (eff, raw) = compute_combustion_glow_intensity(&snap, &cyl);
        assert_eq!(raw, 0.0);
        assert!(eff > 0.45, "hot expansion gas must sustain chamber glow: {eff}");

        // Exhaust valve opening clears post-combustion expansion glow
        cyl.exhaust_lift_mm = 3.2;
        assert_eq!(compute_combustion_glow_intensity(&snap, &cyl), (0.0, 0.0));

        // Initial spark ignition peak
        cyl.exhaust_lift_mm = 0.0;
        cyl.combustion_glow = 0.92;
        let (eff_ign, raw_ign) = compute_combustion_glow_intensity(&snap, &cyl);
        assert!((raw_ign - 0.92).abs() < 1e-5);
        assert!(eff_ign >= 0.92);
    }

    #[test]
    fn combustion_flame_fills_chamber_after_bore_and_block_frame_before_piston_and_walls() {
        let assets = assets_root();
        let cfg = EngineConfig::from_json_str(
            &std::fs::read_to_string(assets.join("engines/moto_250_single_dohc.json"))
                .expect("single preset readable"),
        )
        .expect("single preset valid");

        // Build a temp sprite folder including a synthetic opaque BlockFrame PNG to prove Z-order
        let pid = std::process::id();
        let tmp_dir = std::env::temp_dir().join(format!("engine_sim_zorder_{pid}"));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let tmp_engine = tmp_dir.join("sprites").join("engine");
        std::fs::create_dir_all(&tmp_engine).expect("create tmp sprite dir");
        let src_dir = assets.join("sprites").join("engine");
        for entry in std::fs::read_dir(&src_dir).expect("read engine sprites").flatten() {
            let p = entry.path();
            if p.is_file() {
                let _ = std::fs::copy(&p, tmp_engine.join(entry.file_name()));
            }
        }
        let bf_img = image::RgbaImage::from_pixel(32, 32, image::Rgba([20, 20, 24, 255]));
        let mut bf_file =
            std::fs::File::create(tmp_engine.join("block_frame.png")).expect("create block_frame");
        bf_img
            .write_to(&mut bf_file, image::ImageFormat::Png)
            .expect("write block_frame");

        let ctx = egui::Context::default();
        let mut atlas = SpriteAtlas::new(tmp_dir.clone());
        atlas.ensure_textures(&ctx);
        let block_tex = atlas.get(SpriteKind::BlockFrame).expect("block frame").texture_id;
        let piston_tex = atlas.get(SpriteKind::Piston).expect("piston").texture_id;

        let palette = RendererPalette::default();
        let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(640.0, 480.0));

        let color_near = |c: egui::Color32, target: egui::Color32| -> bool {
            let [r, g, b, a] = c.to_srgba_unmultiplied();
            a > 40
                && r.abs_diff(target.r()) <= 8
                && g.abs_diff(target.g()) <= 8
                && b.abs_diff(target.b()) <= 8
        };

        // 1. Cold stopped: must emit NO orange-red/yellow chamber flame
        let sim = sim_core::SimulationEngine::new(cfg.clone());
        let mut cold_snap = TelemetrySnapshot::default();
        sim.build_snapshot(&mut cold_snap);
        cold_snap.rpm = 0.0;
        cold_snap.cyls[0].combustion_glow = 0.0;

        let mut out_cold = ctx.run_ui(egui::RawInput::default(), |ui| {
            let painter = ui.painter_at(rect);
            render_piston_or_radial(&painter, rect, &atlas, &cold_snap, Some(&cfg), &palette, 1.0);
        });
        let yellow = egui::Color32::from_rgb(0xFF, 0xDF, 0x5E);
        let orange_red = shade_color(palette.red, palette.orange, 0.62);
        let has_cold_flame = out_cold.shapes.iter().any(|c| {
            if let egui::Shape::Mesh(m) = &c.shape {
                m.texture_id == egui::TextureId::default()
                    && m.vertices
                        .iter()
                        .any(|v| color_near(v.color, yellow) || color_near(v.color, orange_red))
            } else {
                false
            }
        });
        drain_deltas(&ctx, &mut out_cold);
        assert!(!has_cold_flame, "cold stopped engine must not render combustion flame");

        // 2. Active power-stroke expansion (post-spark, piston mid-stroke, hot high-pressure gas)
        let mut hot_snap = cold_snap.clone();
        hot_snap.rpm = 3200.0;
        hot_snap.ignition_on = true;
        hot_snap.cyls[0].combustion_glow = 0.0;
        hot_snap.cyls[0].chamber_temp_k = 1750.0;
        hot_snap.cyls[0].chamber_pressure_bar = 14.0;
        hot_snap.cyls[0].exhaust_lift_mm = 0.0;
        hot_snap.cyls[0].wrist_y -= 0.025; // piston partway down power stroke

        let mut out_hot = ctx.run_ui(egui::RawInput::default(), |ui| {
            let painter = ui.painter_at(rect);
            render_piston_or_radial(&painter, rect, &atlas, &hot_snap, Some(&cfg), &palette, 1.0);
        });

        let mut block_frame_idx = None;
        let mut orange_flame_idx = None;
        let mut orange_flame_bounds: Option<(f32, f32)> = None;
        let mut yellow_flame_idx = None;
        let mut piston_idx = None;
        let mut pink_wall_idx = None;

        for (idx, c) in out_hot.shapes.iter().enumerate() {
            if let egui::Shape::Mesh(m) = &c.shape {
                if m.texture_id == block_tex {
                    block_frame_idx = Some(idx);
                } else if m.texture_id == piston_tex {
                    piston_idx = Some(idx);
                } else if m.texture_id == egui::TextureId::default()
                    && let Some(v) = m.vertices.first()
                {
                    if color_near(v.color, orange_red) {
                        orange_flame_idx = Some(idx);
                        let min_y = m.vertices.iter().map(|pt| pt.pos.y).fold(f32::INFINITY, f32::min);
                        let max_y = m.vertices.iter().map(|pt| pt.pos.y).fold(f32::NEG_INFINITY, f32::max);
                        orange_flame_bounds = Some((min_y, max_y));
                    } else if color_near(v.color, yellow) {
                        yellow_flame_idx = Some(idx);
                    } else if color_near(v.color, palette.pink) {
                        pink_wall_idx = Some(idx);
                    }
                }
            }
        }
        drain_deltas(&ctx, &mut out_hot);
        let _ = std::fs::remove_dir_all(&tmp_dir);

        let bf_i = block_frame_idx.expect("block frame sprite emitted");
        let or_i = orange_flame_idx.expect("orange-red combustion chamber quad emitted");
        let yl_i = yellow_flame_idx.expect("hot yellow core fan emitted");
        let ps_i = piston_idx.expect("piston sprite emitted");
        let wl_i = pink_wall_idx.expect("sleeve walls emitted");
        let (f_top, f_bot) = orange_flame_bounds.expect("flame bounds recorded");
        assert!(
            f_bot - f_top > 25.0,
            "mid-stroke combustion chamber flame must span substantial vertical height: {f_top}..{f_bot}"
        );

        assert!(bf_i < or_i, "BlockFrame ({bf_i}) must be drawn BEFORE combustion flame ({or_i})");
        assert!(or_i < yl_i, "Orange-red base ({or_i}) must precede yellow core ({yl_i})");
        assert!(yl_i < ps_i, "Combustion flame ({yl_i}) must sit behind piston ({ps_i})");
        assert!(ps_i < wl_i, "Sleeve walls ({wl_i}) must frame piston/chamber cleanly");
    }
}
