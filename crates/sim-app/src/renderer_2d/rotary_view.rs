use std::f32::consts::{FRAC_PI_2, PI, TAU};

use sim_core::{EngineConfig, MAX_CYLS, RotaryPorting, TelemetrySnapshot};

use super::{DEPTH_OFFSET, RendererPalette, compute_depth_shade, rotate_scr_vec};
use super::sprites::{
    SpriteAtlas, SpriteKind, color_with_alpha, draw_closed_outline, draw_flat_fan, draw_flat_quad,
    draw_flat_quads, draw_rotated_sprite, shade_color,
};

const HOUSING_CURVE_PTS: usize = 72;
const CHAMBER_ARC_PTS: usize = 16;

struct RotaryGeomInfo {
    rotor_count: usize,
    ecc_m: f32,
    gen_r_m: f32,
    porting: RotaryPorting,
}

/// Returns the number of rotor layers for rotary configurations.
pub(crate) fn layer_count(snap: &TelemetrySnapshot, cfg: Option<&EngineConfig>) -> usize {
    extract_rotary_geom(snap, cfg).rotor_count
}

/// Returns `(housing_center, rotor_center)` in screen space for each rotor slice.
#[cfg(test)]
pub(crate) fn rotor_housing_centers(
    rect: egui::Rect,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    zoom: f32,
    view_rotation_rad: f32,
) -> Vec<(egui::Pos2, egui::Pos2)> {
    let info = extract_rotary_geom(snap, cfg);
    let (origin, scale) = compute_rotary_projection(rect, &info, zoom, view_rotation_rad);
    let e_px = info.ecc_m * scale;

    (0..info.rotor_count)
        .map(|r_idx| {
            let cyl = &snap.cyls[r_idx.min(MAX_CYLS - 1)];
            let housing_center = origin + DEPTH_OFFSET;
            let rotor_center = compute_rotor_center(
                housing_center,
                cyl,
                snap.crank_angle_rad as f32,
                r_idx,
                info.rotor_count,
                scale,
                e_px,
                view_rotation_rad,
            );
            (housing_center, rotor_center)
        })
        .collect()
}

/// Renders Wankel 2:3 epitrochoid housings, orbiting triangular rotors, ports, spark plugs, and chamber flashes.
pub fn render_rotary(
    painter: &egui::Painter,
    rect: egui::Rect,
    atlas: &SpriteAtlas,
    snap: &TelemetrySnapshot,
    cfg: Option<&EngineConfig>,
    palette: &RendererPalette,
    zoom: f32,
) {
    render_rotary_with_options(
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

/// Renders Wankel rotary housings and rotors with explicit camera rotation and optional layer limit.
#[allow(clippy::too_many_arguments)]
pub fn render_rotary_with_options(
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
    if render_layer_limit == Some(0) {
        return;
    }

    let info = extract_rotary_geom(snap, cfg);
    let (origin, scale) = compute_rotary_projection(rect, &info, zoom, view_rotation_rad);
    if scale <= 1.0 || !scale.is_finite() {
        return;
    }

    let r_px = info.gen_r_m * scale;
    let e_px = info.ecc_m * scale;

    let max_slice = info.rotor_count.saturating_sub(1);
    let effective_max_slice = render_layer_limit
        .map(|limit| limit.saturating_sub(1).min(max_slice))
        .unwrap_or(max_slice);

    for r_idx in (0..=effective_max_slice).rev() {
        let shade = compute_depth_shade(r_idx, max_slice);
        // Strict z=0 cutaway matching ange-yaghi/engine-sim: zero (x, y) offset for rear rotors.
        let housing_center = origin + DEPTH_OFFSET;
        draw_single_rotor_unit(
            painter,
            atlas,
            snap,
            &info,
            r_idx,
            housing_center,
            scale,
            e_px,
            r_px,
            view_rotation_rad,
            shade,
            r_idx == 0 || info.rotor_count <= 2,
            r_idx == effective_max_slice,
            palette,
        );
    }
}

fn extract_rotary_geom(snap: &TelemetrySnapshot, cfg: Option<&EngineConfig>) -> RotaryGeomInfo {
    let mut rotor_count = snap.cyl_count.clamp(1, MAX_CYLS);
    let mut ecc_m = 0.015_f32;
    let mut gen_r_m = 0.105_f32;
    let mut porting = RotaryPorting::PeripheralPort;

    if let Some(c) = cfg {
        if let Some(ref rot) = c.rotary {
            rotor_count = rot.rotor_count.clamp(1, MAX_CYLS);
            ecc_m = (rot.eccentricity_mm as f32 * 1e-3).clamp(0.004, 0.060);
            gen_r_m = (rot.generating_radius_mm as f32 * 1e-3).max(ecc_m * 4.2);
            porting = rot.porting;
        }
    } else {
        let p0 = snap.cyls[0];
        let e_est = p0.crank_pin_x.hypot(p0.crank_pin_y);
        if e_est.is_finite() && e_est > 0.003 && e_est < 0.08 {
            ecc_m = e_est;
        }
        if p0.wrist_y.is_finite() && p0.wrist_y > ecc_m * 3.0 && p0.wrist_y < 0.40 {
            gen_r_m = p0.wrist_y;
        }
    }

    RotaryGeomInfo {
        rotor_count,
        ecc_m,
        gen_r_m,
        porting,
    }
}

fn compute_rotary_projection(
    rect: egui::Rect,
    info: &RotaryGeomInfo,
    zoom: f32,
    view_rotation_rad: f32,
) -> (egui::Pos2, f32) {
    // Vertical major epitrochoid: half_w = R - e, half_h = R + e, plus housing shell + plugs/ports.
    let half_w = (info.gen_r_m - info.ecc_m) + info.gen_r_m * 0.56;
    let half_h = (info.gen_r_m + info.ecc_m) + info.gen_r_m * 0.34;

    let (sv, cv) = view_rotation_rad.sin_cos();
    let rot_half_w = half_w * cv.abs() + half_h * sv.abs();
    let rot_half_h = half_w * sv.abs() + half_h * cv.abs();
    let world_w = rot_half_w * 2.0;
    let world_h = rot_half_h * 2.0;

    let avail_w = (rect.width() * 0.86).max(32.0);
    let avail_h = (rect.height() * 0.86).max(32.0);
    let safe_zoom = if zoom.is_finite() {
        zoom.clamp(0.25, 4.0)
    } else {
        1.0
    };
    let scale = (avail_w / world_w.max(0.05)).min(avail_h / world_h.max(0.05)) * safe_zoom;
    // Strict z=0 alignment: all rotors share the exact same housing center at rect.center().
    (rect.center(), scale)
}

#[inline]
fn epitrochoid_scr(
    center: egui::Pos2,
    e_px: f32,
    r_px: f32,
    alpha_rad: f32,
    view_rotation_rad: f32,
) -> egui::Pos2 {
    let (s1, c1) = alpha_rad.sin_cos();
    let (s3, c3) = (3.0 * alpha_rad).sin_cos();
    // World Y-up -> Screen Y-down
    let wx = e_px * s3 + r_px * s1;
    let wy = e_px * c3 + r_px * c1;
    center + rotate_scr_vec(egui::vec2(wx, -wy), view_rotation_rad)
}

#[allow(clippy::too_many_arguments)]
fn compute_rotor_center(
    housing_center: egui::Pos2,
    cyl: &sim_core::CylinderTelemetry,
    crank_angle_rad: f32,
    r_idx: usize,
    rotor_count: usize,
    scale: f32,
    e_px: f32,
    view_rotation_rad: f32,
) -> egui::Pos2 {
    let j_offset_rad = (TAU * r_idx as f32) / (rotor_count as f32);
    let pin_len = cyl.crank_pin_x.hypot(cyl.crank_pin_y);
    let ecc_offset = if pin_len.is_finite() && pin_len > 1e-5 {
        egui::vec2(cyl.crank_pin_x * scale, -cyl.crank_pin_y * scale)
    } else {
        let ecc_ang = crank_angle_rad + j_offset_rad;
        egui::vec2(e_px * ecc_ang.sin(), -e_px * ecc_ang.cos())
    };
    housing_center + rotate_scr_vec(ecc_offset, view_rotation_rad)
}

#[allow(clippy::too_many_arguments)]
fn draw_single_rotor_unit(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    snap: &TelemetrySnapshot,
    info: &RotaryGeomInfo,
    r_idx: usize,
    housing_center: egui::Pos2,
    scale: f32,
    e_px: f32,
    r_px: f32,
    view_rotation_rad: f32,
    shade: f32,
    draw_plugs_and_ports: bool,
    is_backmost_rotor: bool,
    palette: &RendererPalette,
) {
    let cyl = &snap.cyls[r_idx.min(MAX_CYLS - 1)];
    let j_offset_rad = (TAU * r_idx as f32) / (info.rotor_count as f32);
    let rotor_angle = (snap.rotary_rotor_angle_rad as f32) + j_offset_rad / 3.0;

    // Rotor eccentric center from simulation kinematics (or eccentric crank angle fallback)
    let rotor_center = compute_rotor_center(
        housing_center,
        cyl,
        snap.crank_angle_rad as f32,
        r_idx,
        info.rotor_count,
        scale,
        e_px,
        view_rotation_rad,
    );

    // 1. Dark rotor cavity background inside epitrochoid
    let mut housing_inner = [egui::Pos2::ZERO; HOUSING_CURVE_PTS];
    for (i, slot) in housing_inner.iter_mut().enumerate() {
        let a = (TAU * i as f32) / (HOUSING_CURVE_PTS as f32);
        *slot = epitrochoid_scr(housing_center, e_px, r_px, a, view_rotation_rad);
    }
    let cavity_col = shade_color(palette.surface, palette.bg, 0.35 * shade);
    let cavity_alpha = if is_backmost_rotor { 0.55 } else { 0.10 };
    draw_flat_fan(
        painter,
        housing_center,
        &housing_inner,
        color_with_alpha(cavity_col, cavity_alpha),
    );

    // 2. Chamber thermodynamic fills (Intake / Compression / Combustion Flash / Exhaust)
    draw_rotary_chambers(
        painter,
        housing_center,
        rotor_center,
        e_px,
        r_px,
        rotor_angle,
        view_rotation_rad,
        snap.rpm,
        snap.ignition_on,
        cyl,
        shade,
        palette,
    );

    // 3. Side vs Peripheral intake & exhaust ports
    if draw_plugs_and_ports {
        draw_rotary_ports(
            painter,
            housing_center,
            e_px,
            r_px,
            view_rotation_rad,
            info.porting,
            cyl,
            shade,
            palette,
        );
    }

    // 4. Rotary housing sprite (rotated +90 deg so major axis is vertical, matching sim-core) + CAD epitrochoid wall
    let housing_col = shade_color(palette.pink, palette.bg, shade);
    let housing_sprite_size = r_px * (512.0 / 147.5);
    if let Some(sp) = atlas.get(SpriteKind::RotaryHousing) {
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            housing_center,
            egui::vec2(housing_sprite_size, housing_sprite_size),
            FRAC_PI_2 + view_rotation_rad,
            sp.pivot_norm,
            housing_col,
        );
    } else {
        let mut housing_outer = [egui::Pos2::ZERO; HOUSING_CURVE_PTS];
        for (p_in, slot) in housing_inner.iter().zip(housing_outer.iter_mut()) {
            let dir = (*p_in - housing_center).normalized();
            *slot = *p_in + dir * (r_px * 0.22);
        }
        draw_closed_outline(
            painter,
            &housing_outer,
            egui::Stroke::new((r_px * 0.04).clamp(1.5, 4.0), housing_col),
        );
    }
    // Crisp mathematical inner epitrochoid seal track so apex seals contact dead-on
    draw_closed_outline(
        painter,
        &housing_inner,
        egui::Stroke::new((r_px * 0.028).clamp(1.2, 3.0), housing_col),
    );

    // 5. Orbiting triangular Wankel rotor sprite + apex seals + internal eccentric bearing
    let rotor_col = shade_color(palette.fg, palette.bg, shade);
    let rotor_sprite_size = r_px * (512.0 / 205.7);
    if let Some(sp) = atlas.get(SpriteKind::RotaryRotor) {
        draw_rotated_sprite(
            painter,
            sp.texture_id,
            rotor_center,
            egui::vec2(rotor_sprite_size, rotor_sprite_size),
            rotor_angle + view_rotation_rad,
            sp.pivot_norm,
            rotor_col,
        );
    } else {
        draw_rotor_fallback(
            painter,
            rotor_center,
            r_px,
            rotor_angle + view_rotation_rad,
            rotor_col,
        );
    }

    // Apex seals at the 3 rotor tips kissing the epitrochoid wall
    let apex_col = shade_color(
        egui::Color32::from_rgb(0x4E, 0x56, 0x64),
        palette.bg,
        shade,
    );
    let seal_r = (r_px * 0.036).clamp(1.6, 4.2);
    for k in 0..3 {
        let alpha_k = rotor_angle + view_rotation_rad + (TAU * k as f32) / 3.0;
        let (sk, ck) = alpha_k.sin_cos();
        let apex_pos = egui::pos2(rotor_center.x + r_px * sk, rotor_center.y - r_px * ck);
        let tip_dir = egui::vec2(sk, -ck);
        painter.circle(
            apex_pos,
            seal_r,
            apex_col,
            egui::Stroke::new(1.0, rotor_col),
        );
        painter.line_segment(
            [apex_pos - tip_dir * (seal_r * 1.4), apex_pos + tip_dir * (seal_r * 0.7)],
            egui::Stroke::new((seal_r * 0.85).max(1.2), palette.bg),
        );
    }

    // Stationary timing gear ring at housing center & eccentric journal carrier
    let gear_r = (r_px * 0.24).clamp(6.0, 28.0);
    let cad_stroke = shade_color(
        egui::Color32::from_rgb(0x74, 0x78, 0x7E),
        palette.bg,
        shade,
    );
    painter.circle(
        rotor_center,
        r_px * 0.31,
        egui::Color32::TRANSPARENT,
        egui::Stroke::new(1.2, cad_stroke),
    );
    painter.circle(
        housing_center,
        gear_r * 0.82,
        shade_color(
            egui::Color32::from_rgb(0x9A, 0xA3, 0xB2),
            palette.bg,
            shade,
        ),
        egui::Stroke::new(1.2, cad_stroke),
    );
    // Eccentric cam lobe linking shaft center to rotor center
    painter.line_segment(
        [housing_center, rotor_center],
        egui::Stroke::new((e_px * 0.85).clamp(2.5, 9.0), shade_color(egui::Color32::from_rgb(0xCF, 0xD5, 0xDF), palette.bg, shade)),
    );
    painter.circle(
        housing_center,
        (gear_r * 0.42).clamp(2.5, 9.0),
        shade_color(
            egui::Color32::from_rgb(0x4E, 0x56, 0x64),
            palette.bg,
            shade,
        ),
        egui::Stroke::new(1.0, cad_stroke),
    );

    // 6. Leading & Trailing Spark Plugs on the RIGHT waist (+X)
    if draw_plugs_and_ports {
        draw_rotary_spark_plugs(
            painter,
            atlas,
            housing_center,
            e_px,
            r_px,
            view_rotation_rad,
            snap.ignition_on,
            cyl.combustion_glow,
            shade,
            palette,
        );
    }
}

#[inline]
fn compute_rotary_chamber_combustion_strength(
    rpm: f64,
    ignition_on: bool,
    cyl: &sim_core::CylinderTelemetry,
    face: usize,
    comb_focus: f32,
) -> (f32, f32) {
    let raw_glow = if cyl.combustion_glow.is_finite() {
        cyl.combustion_glow.clamp(0.0, 1.0)
    } else {
        0.0
    };
    if rpm < 5.0 && raw_glow <= 0.02 {
        return (0.0, 0.0);
    }

    // Face 0 fluid state is directly reported in `cyl`; faces 1 & 2 track active expansion while running.
    let face0_thermal = if rpm >= 5.0
        && cyl.chamber_temp_k > 880.0
        && cyl.chamber_pressure_bar > 1.8
        && (face != 0 || cyl.exhaust_lift_mm < 1.5)
    {
        let t_norm = ((cyl.chamber_temp_k - 880.0) / 1400.0).clamp(0.0, 1.0);
        let p_norm = ((cyl.chamber_pressure_bar - 1.8) / 18.0).clamp(0.0, 1.0);
        ((0.42 + 0.58 * t_norm).min(1.0) * (0.58 + 0.42 * p_norm.sqrt())).clamp(0.0, 0.92)
    } else {
        0.0
    };

    let running_expansion = if rpm >= 80.0 && ignition_on && cyl.afr < 24.0 {
        0.46 + 0.44 * comb_focus
    } else {
        0.0
    };

    (raw_glow.max(face0_thermal).max(running_expansion).clamp(0.0, 1.0), raw_glow)
}

#[allow(clippy::too_many_arguments)]
fn draw_rotary_chambers(
    painter: &egui::Painter,
    housing_center: egui::Pos2,
    rotor_center: egui::Pos2,
    e_px: f32,
    r_px: f32,
    rotor_angle: f32,
    view_rotation_rad: f32,
    rpm: f64,
    ignition_on: bool,
    cyl: &sim_core::CylinderTelemetry,
    shade: f32,
    palette: &RendererPalette,
) {
    let in_norm = (cyl.intake_lift_mm / 12.0).clamp(0.0, 1.0);
    let ex_norm = (cyl.exhaust_lift_mm / 12.0).clamp(0.0, 1.0);
    let raw_glow_any = if cyl.combustion_glow.is_finite() {
        cyl.combustion_glow.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let stopped_cold = rpm < 5.0 && raw_glow_any <= 0.02;

    for face in 0..3 {
        let a_start = rotor_angle + (TAU * face as f32) / 3.0;
        let a_end = a_start + TAU / 3.0;
        let a_mid = (a_start + PI / 3.0).rem_euclid(TAU);

        // Tessellate exact crescent between epitrochoid housing wall and rotor flank using quads
        // so the chamber never self-intersects or collapses inside-out near minimum TDC volume.
        let mut epi_pts = [egui::Pos2::ZERO; CHAMBER_ARC_PTS];
        let mut flank_pts = [egui::Pos2::ZERO; CHAMBER_ARC_PTS];
        for step in 0..CHAMBER_ARC_PTS {
            let t = (step as f32) / ((CHAMBER_ARC_PTS - 1) as f32);
            let a = a_start + (a_end - a_start) * t;
            epi_pts[step] = epitrochoid_scr(housing_center, e_px, r_px, a, view_rotation_rad);
            let a_scr = a + view_rotation_rad;
            // Matches `rotary_rotor.png` flank profile (~0.66*R at mid) recessed slightly inside
            // so the rotor silhouette cleanly frames the chamber with zero black seam.
            let flank_r = r_px * (1.0 - 0.40 * (PI * t).sin().max(0.0).powf(0.85));
            flank_pts[step] = egui::pos2(
                rotor_center.x + flank_r * a_scr.sin(),
                rotor_center.y - flank_r * a_scr.cos(),
            );
        }
        let mut quads = [[egui::Pos2::ZERO; 4]; CHAMBER_ARC_PTS - 1];
        for k in 0..(CHAMBER_ARC_PTS - 1) {
            quads[k] = [epi_pts[k], epi_pts[k + 1], flank_pts[k + 1], flank_pts[k]];
        }

        // Determine thermodynamic phase from chamber midpoint angle around housing:
        // 0..65 deg = compression, 65..178 deg = combustion/power, 178..255 deg = exhaust, 255..350 deg = intake
        let deg = a_mid.to_degrees();
        if (65.0..=178.0).contains(&deg) {
            let comb_focus = (1.0 - ((deg - 102.0).abs() / 76.0)).clamp(0.0, 1.0);
            let (strength, raw_glow) =
                compute_rotary_chamber_combustion_strength(rpm, ignition_on, cyl, face, comb_focus);
            if strength > 0.04 {
                // Layer 1: Full-crescent flat orange-red combustion fill
                let flame_orange_red = shade_color(
                    shade_color(palette.red, palette.orange, 0.62),
                    palette.bg,
                    shade,
                );
                let outer_alpha = (0.42 + 0.46 * strength).clamp(0.0, 0.88);
                draw_flat_quads(painter, &quads, color_with_alpha(flame_orange_red, outer_alpha));

                // Layer 2: Hot yellow inner flame core along middle combustion waist
                let yellow = shade_color(
                    egui::Color32::from_rgb(0xFF, 0xDF, 0x5E),
                    palette.bg,
                    shade,
                );
                let core_start = 2usize;
                let core_end = CHAMBER_ARC_PTS - 3;
                let mut core_quads = [[egui::Pos2::ZERO; 4]; CHAMBER_ARC_PTS - 5];
                for (q_idx, k) in (core_start..core_end).enumerate() {
                    let o0 = flank_pts[k] + (epi_pts[k] - flank_pts[k]) * 0.90;
                    let o1 = flank_pts[k + 1] + (epi_pts[k + 1] - flank_pts[k + 1]) * 0.90;
                    let i1 = flank_pts[k + 1] + (epi_pts[k + 1] - flank_pts[k + 1]) * 0.28;
                    let i0 = flank_pts[k] + (epi_pts[k] - flank_pts[k]) * 0.28;
                    core_quads[q_idx] = [o0, o1, i1, i0];
                }
                draw_flat_quads(
                    painter,
                    &core_quads,
                    color_with_alpha(yellow, (0.38 + 0.48 * strength).clamp(0.0, 0.86) * shade),
                );

                // Layer 3: White-blue initial spark ignition flash at leading/trailing spark plugs
                if raw_glow > 0.55 {
                    let spark_norm = ((raw_glow - 0.55) / 0.45).clamp(0.0, 1.0);
                    let blue_col = shade_color(palette.accent, palette.bg, shade);
                    for plug_alpha in [72.0_f32.to_radians(), 108.0_f32.to_radians()] {
                        let rel = (plug_alpha - a_start).rem_euclid(TAU);
                        if rel > 0.14 && rel < (TAU / 3.0 - 0.14) {
                            let wall_p = epitrochoid_scr(
                                housing_center,
                                e_px,
                                r_px,
                                plug_alpha,
                                view_rotation_rad,
                            );
                            let in_dir = (housing_center - wall_p).normalized();
                            let tang = egui::vec2(-in_dir.y, in_dir.x);
                            let k_r = (r_px * (0.08 + 0.05 * spark_norm)).max(2.5);
                            let center_p = wall_p + in_dir * (k_r * 0.75);
                            let blue_pts = [
                                wall_p - tang * (k_r * 0.95),
                                wall_p + tang * (k_r * 0.95),
                                center_p + tang * (k_r * 1.1),
                                wall_p + in_dir * (k_r * 1.55),
                                center_p - tang * (k_r * 1.1),
                            ];
                            draw_flat_fan(
                                painter,
                                center_p,
                                &blue_pts,
                                color_with_alpha(
                                    blue_col,
                                    (0.48 + 0.36 * spark_norm).clamp(0.0, 0.85),
                                ),
                            );
                            let white_pts = [
                                wall_p - tang * (k_r * 0.52),
                                wall_p + tang * (k_r * 0.52),
                                center_p + tang * (k_r * 0.62),
                                wall_p + in_dir * (k_r * 0.95),
                                center_p - tang * (k_r * 0.62),
                            ];
                            draw_flat_fan(
                                painter,
                                center_p,
                                &white_pts,
                                color_with_alpha(
                                    egui::Color32::WHITE,
                                    (0.58 + 0.36 * spark_norm).clamp(0.0, 0.94) * shade,
                                ),
                            );
                        }
                    }
                }
            }
        } else if (255.0..=350.0).contains(&deg) && in_norm > 0.03 {
            // Intake air/fuel fresh charge fill
            draw_flat_quads(
                painter,
                &quads,
                color_with_alpha(palette.accent, 0.20 * in_norm * shade),
            );
        } else if (178.0..=255.0).contains(&deg) && ex_norm > 0.03 {
            // Exhaust blowdown gas fill
            draw_flat_quads(
                painter,
                &quads,
                color_with_alpha(palette.orange, 0.22 * ex_norm * shade),
            );
        } else if (deg < 65.0 || deg > 350.0) && !stopped_cold && cyl.chamber_pressure_bar > 1.2 {
            // Compression stroke subtle charge pressure tint
            let comp_frac = if deg < 65.0 {
                (deg / 65.0).clamp(0.0, 1.0)
            } else {
                0.15
            };
            let p_scale = (cyl.chamber_pressure_bar / 30.0).clamp(0.15, 1.0);
            draw_flat_quads(
                painter,
                &quads,
                color_with_alpha(palette.accent, 0.14 * comp_frac * p_scale * shade),
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_rotary_ports(
    painter: &egui::Painter,
    housing_center: egui::Pos2,
    e_px: f32,
    r_px: f32,
    view_rotation_rad: f32,
    porting: RotaryPorting,
    cyl: &sim_core::CylinderTelemetry,
    shade: f32,
    palette: &RendererPalette,
) {
    let in_norm = (cyl.intake_lift_mm / 12.0).clamp(0.0, 1.0);
    let ex_norm = (cyl.exhaust_lift_mm / 12.0).clamp(0.0, 1.0);
    let pulse_norm = (cyl.exhaust_pulse_pa.abs() / 65_000.0).clamp(0.0, 1.0);

    let in_col = shade_color(palette.accent, palette.bg, shade);
    let ex_col = shade_color(
        if pulse_norm > 0.45 {
            palette.red
        } else {
            palette.orange
        },
        palette.bg,
        shade,
    );

    match porting {
        RotaryPorting::PeripheralPort => {
            // Wide peripheral port channels cutting straight through the epitrochoid housing wall
            draw_peripheral_port_stub(
                painter,
                housing_center,
                e_px,
                r_px,
                304.0_f32.to_radians(),
                view_rotation_rad,
                in_col,
                0.24 + 0.52 * in_norm,
                true,
            );
            draw_peripheral_port_stub(
                painter,
                housing_center,
                e_px,
                r_px,
                232.0_f32.to_radians(),
                view_rotation_rad,
                ex_col,
                0.24 + 0.56 * ex_norm.max(pulse_norm * 0.7),
                false,
            );
        }
        RotaryPorting::SidePort => {
            // Distinctive side-plate kidney port windows tucked inside the epitrochoid contour
            let port_border = shade_color(palette.pink, palette.bg, shade);
            draw_side_port_window(
                painter,
                housing_center,
                r_px,
                298.0_f32.to_radians() + view_rotation_rad,
                in_col,
                0.28 + 0.56 * in_norm,
                port_border,
            );
            draw_side_port_window(
                painter,
                housing_center,
                r_px,
                238.0_f32.to_radians() + view_rotation_rad,
                ex_col,
                0.28 + 0.56 * ex_norm.max(pulse_norm * 0.7),
                port_border,
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_peripheral_port_stub(
    painter: &egui::Painter,
    center: egui::Pos2,
    e_px: f32,
    r_px: f32,
    alpha_rad: f32,
    view_rotation_rad: f32,
    color: egui::Color32,
    fill_alpha: f32,
    is_intake: bool,
) {
    let wall_pt = epitrochoid_scr(center, e_px, r_px, alpha_rad, view_rotation_rad);
    let out_dir = (wall_pt - center).normalized();
    let tang = egui::vec2(-out_dir.y, out_dir.x);
    let half_w = (r_px * 0.11).clamp(3.0, 12.0);
    let outer_pt = wall_pt + out_dir * (r_px * 0.34);
    let inner_pt = wall_pt - out_dir * (r_px * 0.04);

    let quad = [
        inner_pt - tang * half_w,
        outer_pt - tang * half_w,
        outer_pt + tang * half_w,
        inner_pt + tang * half_w,
    ];
    draw_flat_quad(painter, quad, color_with_alpha(color, fill_alpha));
    painter.line_segment([quad[0], quad[1]], egui::Stroke::new(1.5, color));
    painter.line_segment([quad[2], quad[3]], egui::Stroke::new(1.5, color));

    // Crisp flow arrow along peripheral port runner
    let (a_start, a_end) = if is_intake {
        (outer_pt, inner_pt)
    } else {
        (inner_pt, outer_pt)
    };
    painter.line_segment(
        [a_start, a_end],
        egui::Stroke::new(1.6, color_with_alpha(color, (fill_alpha + 0.2).min(0.95))),
    );
}

fn draw_side_port_window(
    painter: &egui::Painter,
    center: egui::Pos2,
    r_px: f32,
    alpha_rad: f32,
    color: egui::Color32,
    fill_alpha: f32,
    border_col: egui::Color32,
) {
    let span = 0.24_f32;
    let r_in = r_px * 0.56;
    let r_out = r_px * 0.78;
    let mut pts = [egui::Pos2::ZERO; 10];
    for (i, slot) in pts.iter_mut().enumerate().take(5) {
        let t = (i as f32) / 4.0;
        let a = alpha_rad - span + 2.0 * span * t;
        *slot = egui::pos2(center.x + r_out * a.sin(), center.y - r_out * a.cos());
    }
    for (i, slot) in pts.iter_mut().skip(5).take(5).enumerate() {
        let t = (i as f32) / 4.0;
        let a = alpha_rad + span - 2.0 * span * t;
        *slot = egui::pos2(center.x + r_in * a.sin(), center.y - r_in * a.cos());
    }
    let port_mid = egui::pos2(
        center.x + (0.5 * (r_in + r_out)) * alpha_rad.sin(),
        center.y - (0.5 * (r_in + r_out)) * alpha_rad.cos(),
    );
    draw_flat_fan(painter, port_mid, &pts, color_with_alpha(color, fill_alpha));
    draw_closed_outline(painter, &pts, egui::Stroke::new(1.3, border_col));
}

#[allow(clippy::too_many_arguments)]
fn draw_rotary_spark_plugs(
    painter: &egui::Painter,
    atlas: &SpriteAtlas,
    housing_center: egui::Pos2,
    e_px: f32,
    r_px: f32,
    view_rotation_rad: f32,
    ignition_on: bool,
    combustion_glow: f32,
    shade: f32,
    palette: &RendererPalette,
) {
    let plug_col = shade_color(
        egui::Color32::from_rgb(0xD8, 0xDF, 0xE8),
        palette.bg,
        shade,
    );
    let plug_h = (r_px * 0.44).clamp(14.0, 56.0);
    let plug_w = plug_h * 0.5;

    // Leading (lower-right waist ~108 deg) and Trailing (upper-right waist ~72 deg)
    let plug_angles = [
        (108.0_f32.to_radians(), 0.70_f32), // Leading plug
        (72.0_f32.to_radians(), 0.78_f32),  // Trailing plug
    ];

    for (alpha, arc_thresh) in plug_angles {
        let wall_pt = epitrochoid_scr(housing_center, e_px, r_px, alpha, view_rotation_rad);
        let out_vec = (wall_pt - housing_center).normalized();
        // In spark_plug.png, electrode tip points DOWN (+Y) at 0 rad, ceramic points UP (-Y).
        // So rotating by (-out_vec) pointing into housing aligns electrode tip onto `wall_pt`!
        let plug_angle = out_vec.x.atan2(-out_vec.y);
        let tip_pos = wall_pt + out_vec * (r_px * 0.02);

        if let Some(sp) = atlas.get(SpriteKind::SparkPlug) {
            draw_rotated_sprite(
                painter,
                sp.texture_id,
                tip_pos,
                egui::vec2(plug_w, plug_h),
                plug_angle,
                sp.pivot_norm,
                plug_col,
            );
        } else {
            painter.line_segment(
                [tip_pos, tip_pos + out_vec * (plug_h * 0.8)],
                egui::Stroke::new(3.0, plug_col),
            );
        }

        if ignition_on && combustion_glow > arc_thresh {
            let tang = egui::vec2(-out_vec.y, out_vec.x);
            let gap = wall_pt - out_vec * (r_px * 0.03);
            let aw = (r_px * 0.042).clamp(1.6, 4.5);
            let ah = (r_px * 0.052).clamp(2.0, 5.5);
            let p0 = gap - tang * aw;
            let p1 = gap - out_vec * (ah * 0.4) + tang * (aw * 0.35);
            let p2 = gap - out_vec * ah - tang * (aw * 0.25);
            let p3 = gap - out_vec * (ah * 1.3) + tang * aw;
            painter.line_segment([p0, p1], egui::Stroke::new(2.0, palette.accent));
            painter.line_segment([p1, p2], egui::Stroke::new(2.0, palette.accent));
            painter.line_segment([p2, p3], egui::Stroke::new(2.0, palette.accent));
            painter.line_segment([p0, p1], egui::Stroke::new(1.1, egui::Color32::WHITE));
            painter.line_segment([p1, p2], egui::Stroke::new(1.1, egui::Color32::WHITE));
            painter.line_segment([p2, p3], egui::Stroke::new(1.1, egui::Color32::WHITE));
        }
    }
}

fn draw_rotor_fallback(
    painter: &egui::Painter,
    rotor_center: egui::Pos2,
    r_px: f32,
    rotor_angle: f32,
    color: egui::Color32,
) {
    let mut pts = [egui::Pos2::ZERO; 15];
    for (i, slot) in pts.iter_mut().enumerate() {
        let t = (i as f32) / 15.0;
        let sector = (t * 3.0).floor();
        let local_t = t * 3.0 - sector;
        let a = rotor_angle + (TAU / 3.0) * (sector + local_t);
        let rad = r_px * (1.0 - 0.34 * (PI * local_t).sin().max(0.0).powf(0.85));
        *slot = egui::pos2(rotor_center.x + rad * a.sin(), rotor_center.y - rad * a.cos());
    }
    draw_flat_fan(painter, rotor_center, &pts, color);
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
    fn rotary_combustion_strength_and_z_order_cover_power_phase() {
        let mut cyl = sim_core::CylinderTelemetry::default();
        assert_eq!(
            compute_rotary_chamber_combustion_strength(0.0, false, &cyl, 0, 0.8),
            (0.0, 0.0)
        );

        // Active running expansion even after Wiebe glow decays
        cyl.chamber_temp_k = 1650.0;
        cyl.chamber_pressure_bar = 10.0;
        cyl.afr = 14.2;
        let (s_run, _) = compute_rotary_chamber_combustion_strength(3200.0, true, &cyl, 1, 0.85);
        assert!(s_run > 0.70, "running rotary expansion must glow brightly: {s_run}");

        let assets = assets_root();
        let cfg = EngineConfig::from_json_str(
            &std::fs::read_to_string(assets.join("engines/car_rotary_2rotor.json"))
                .expect("rotary preset readable"),
        )
        .expect("rotary preset valid");
        let sim = sim_core::SimulationEngine::new(cfg.clone());
        let mut snap = TelemetrySnapshot::default();
        sim.build_snapshot(&mut snap);
        snap.rpm = 3800.0;
        snap.ignition_on = true;
        snap.crank_angle_rad = std::f64::consts::FRAC_PI_2;
        snap.rotary_rotor_angle_rad = std::f64::consts::FRAC_PI_6;
        snap.cyls[0].combustion_glow = 0.88;
        snap.cyls[0].chamber_temp_k = 1800.0;
        snap.cyls[0].chamber_pressure_bar = 15.0;

        let ctx = egui::Context::default();
        let mut atlas = SpriteAtlas::new(assets);
        atlas.ensure_textures(&ctx);
        let rotor_tex = atlas.get(SpriteKind::RotaryRotor).expect("rotor sprite").texture_id;
        let palette = RendererPalette::default();
        let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(640.0, 480.0));

        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            let painter = ui.painter_at(rect);
            render_rotary(&painter, rect, &atlas, &snap, Some(&cfg), &palette, 1.0);
        });

        let color_near = |c: egui::Color32, target: egui::Color32| -> bool {
            let [r, g, b, a] = c.to_srgba_unmultiplied();
            a > 40
                && r.abs_diff(target.r()) <= 8
                && g.abs_diff(target.g()) <= 8
                && b.abs_diff(target.b()) <= 8
        };
        let orange_red = shade_color(palette.red, palette.orange, 0.62);
        let yellow = egui::Color32::from_rgb(0xFF, 0xDF, 0x5E);
        let mut orange_idx = None;
        let mut yellow_idx = None;
        let mut front_rotor_idx = None;

        for (idx, c) in out.shapes.iter().enumerate() {
            if let egui::Shape::Mesh(m) = &c.shape {
                if m.texture_id == rotor_tex {
                    front_rotor_idx = Some(idx);
                } else if m.texture_id == egui::TextureId::default()
                    && let Some(v) = m.vertices.first()
                {
                    if color_near(v.color, orange_red) {
                        orange_idx = Some(idx);
                    } else if color_near(v.color, yellow) {
                        yellow_idx = Some(idx);
                    }
                }
            }
        }
        drain_deltas(&ctx, &mut out);

        let or_i = orange_idx.expect("rotary orange-red crescent flame emitted");
        let yl_i = yellow_idx.expect("rotary yellow flame core emitted");
        let rt_i = front_rotor_idx.expect("rotary rotor sprite emitted");
        assert!(or_i < yl_i, "orange-red base must precede yellow core");
        assert!(yl_i < rt_i, "rotary flame must draw behind front rotor silhouette");
    }
}
