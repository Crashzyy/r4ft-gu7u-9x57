use egui::epaint::{PathShape, PathStroke};
use egui::{Align2, Color32, CornerRadius, Pos2, Rect, Response, Sense, Shape, Stroke, StrokeKind, Ui, Vec2};

use crate::theme::{UiTheme, lerp_color};
use sim_core::TelemetrySnapshot;

use super::{dial_scroll_notches, fmt_f32, fmt_f64, sanitize_zero_f32};

const DIAL_START_DEG: f32 = 135.0;
const DIAL_END_DEG: f32 = 405.0;

/// Colored arc segment along the outer perimeter of an analog dial (`0.0..=1.0` sweep ratio).
#[derive(Debug, Clone, Copy)]
pub struct DialArcZone {
    pub from_ratio: f32,
    pub to_ratio: f32,
    pub color: Color32,
}

/// Configuration for a crisp vector analog dial rendered via `egui::Painter`.
pub struct DialSpec<'a> {
    pub id_salt: &'a str,
    pub title: &'a str,
    pub value: f32,
    pub min: f32,
    pub max: f32,
    pub readout: String,
    pub unit: &'a str,
    pub sub_readout: Option<String>,
    pub major_ticks: usize,
    pub minor_per_major: usize,
    pub tick_label_scale: Option<f32>,
    pub zones: &'a [DialArcZone],
    pub active_track_color: Option<Color32>,
    pub muted: bool,
    pub highlight_border: Option<Color32>,
    pub badge_text: Option<(&'a str, Color32)>,
    pub tooltip: Option<&'a str>,
    pub interactive: bool,
}

impl<'a> DialSpec<'a> {
    pub fn new(id_salt: &'a str, title: &'a str, value: f32, min: f32, max: f32) -> Self {
        Self {
            id_salt,
            title,
            value,
            min,
            max,
            readout: fmt_f32(value, 0),
            unit: "",
            sub_readout: None,
            major_ticks: 6,
            minor_per_major: 2,
            tick_label_scale: None,
            zones: &[],
            active_track_color: None,
            muted: false,
            highlight_border: None,
            badge_text: None,
            tooltip: None,
            interactive: false,
        }
    }
}

/// Draws a flat vector analog dial (`135° -> 405°` sweep) with sharp ticks, tapered needle,
/// digital tabular readout pill, and optional dual-unit sub-readout.
pub fn draw_analog_dial(ui: &mut Ui, rect: Rect, spec: &DialSpec<'_>, theme: &UiTheme) -> Response {
    let sense = if spec.interactive {
        Sense::click()
    } else {
        Sense::hover()
    };
    let response = ui.interact(rect, ui.scope_id().with(spec.id_salt), sense);
    if let Some(tip) = spec.tooltip {
        response.clone().on_hover_text(tip);
    }

    let painter = ui.painter_at(rect);
    let is_hovered = spec.interactive && response.hovered();
    let bg = if is_hovered {
        theme.surface_hover_color()
    } else {
        theme.bg_color()
    };
    painter.rect_filled(rect, CornerRadius::ZERO, bg);

    if let Some(hl) = spec.highlight_border {
        painter.rect_stroke(rect.shrink(0.5), CornerRadius::ZERO, Stroke::new(1.0, hl), StrokeKind::Inside);
    } else if is_hovered {
        let hover_hl = lerp_color(theme.border_soft_color(), theme.accent_color(), 0.75);
        painter.rect_stroke(rect.shrink(0.5), CornerRadius::ZERO, Stroke::new(1.0, hover_hl), StrokeKind::Inside);
    }

    let w = rect.width();
    let h = rect.height();
    if w < 24.0 || h < 24.0 {
        return response;
    }

    let fg = if spec.muted {
        theme.fg_dim_color()
    } else {
        theme.fg_color()
    };
    let fg_dim = theme.fg_dim_color();
    let pill_fg_dim = theme.dim_on_surface2_color();
    let surface = theme.surface_color();
    let surface2 = theme.surface2_color();
    let border_col = spec.highlight_border.unwrap_or_else(|| theme.border_color());
    let border_soft = theme.border_soft_color();
    let pill_round = theme.pill_rounding();

    // Compute optional warning/status badge layout first so title never collides with it
    let badge_layout = spec.badge_text.map(|(badge, b_col)| {
        let mut b_sz = (w * 0.068).clamp(7.0, 8.8);
        let max_b_w = (w * 0.48).max(34.0);
        let mut galley = painter.layout_no_wrap(badge.to_owned(), UiTheme::font_mono_bold(b_sz), b_col);
        if galley.size().x + 8.0 > max_b_w && galley.size().x > 1.0 {
            b_sz = (b_sz * (max_b_w - 8.0) / galley.size().x).clamp(6.5, b_sz);
            galley = painter.layout_no_wrap(badge.to_owned(), UiTheme::font_mono_bold(b_sz), b_col);
        }
        let b_w = (galley.size().x + 8.0).min(max_b_w);
        let b_h = (b_sz + 4.0).clamp(11.0, 14.0);
        let b_rect = Rect::from_min_size(
            Pos2::new(rect.right() - b_w - 4.0, rect.top() + 3.0),
            Vec2::new(b_w, b_h),
        );
        (b_rect, b_sz, b_col, badge)
    });

    // Title row at top (auto-fit width & split left when badge is active)
    let mut title_size = (h * 0.105).clamp(7.8, 11.5);
    let max_title_w = if let Some((b_rect, _, _, _)) = badge_layout {
        (b_rect.left() - rect.left() - 10.0).max(20.0)
    } else {
        (w - 8.0).max(20.0)
    };
    let title_col = if spec.muted { fg_dim } else { fg };
    let title_galley = painter.layout_no_wrap(spec.title.to_owned(), UiTheme::font_display(title_size), title_col);
    if title_galley.size().x > max_title_w && title_galley.size().x > 1.0 {
        title_size = (title_size * (max_title_w / title_galley.size().x)).clamp(6.8, title_size);
    }

    let title_y = rect.top() + 3.0 + title_size * 0.5;
    if badge_layout.is_some() {
        painter.text(
            Pos2::new(rect.left() + 5.0, title_y),
            Align2::LEFT_CENTER,
            spec.title,
            UiTheme::font_display(title_size),
            title_col,
        );
    } else {
        painter.text(
            Pos2::new(rect.center().x, title_y),
            Align2::CENTER_CENTER,
            spec.title,
            UiTheme::font_display(title_size),
            title_col,
        );
    }

    let has_sub = spec.sub_readout.is_some() && h >= 86.0;
    let compact = h < 104.0;
    let top_reserve = title_size + if compact { 5.5 } else { 7.0 };
    let bottom_reserve = if has_sub {
        if compact { 24.5 } else { 28.0 }
    } else if compact {
        16.5
    } else {
        18.0
    };
    let avail_h = (h - top_reserve - bottom_reserve).max(16.0);
    let avail_w = (w - 8.0).max(16.0);
    let radius = (avail_w.min(avail_h) * 0.47).max(11.0);
    let center = Pos2::new(
        rect.center().x,
        rect.top() + top_reserve + avail_h * 0.48,
    );

    // Flat circular dial housing + 1px ring border
    painter.circle_filled(center, radius, surface);
    painter.circle_stroke(center, radius, Stroke::new(1.0, border_soft));

    let span = (spec.max - spec.min).abs().max(1e-5);
    let ratio = ((spec.value - spec.min) / span).clamp(0.0, 1.0);
    let needle_deg = DIAL_START_DEG + ratio * (DIAL_END_DEG - DIAL_START_DEG);

    let has_zones = !spec.zones.is_empty();
    let track_r = if has_zones {
        (radius - 5.2).max(5.0)
    } else {
        (radius - 3.0).max(5.0)
    };
    let track_w = (radius * 0.062).clamp(1.5, 2.6);
    paint_arc(
        &painter,
        center,
        track_r,
        DIAL_START_DEG,
        DIAL_END_DEG,
        Stroke::new(track_w, border_soft),
    );

    // Active sweep track
    if let Some(active_col) = spec.active_track_color
        && !spec.muted
        && ratio > 0.005
    {
        paint_arc(
            &painter,
            center,
            track_r,
            DIAL_START_DEG,
            needle_deg,
            Stroke::new(track_w, active_col),
        );
    }

    // Colored threshold zone arcs cleanly positioned between housing border and tick tips
    let zone_r = (radius - 2.6).max(5.0);
    let red_col = theme.red_color();
    let orange_col = theme.orange_color();
    for z in spec.zones {
        let f = z.from_ratio.clamp(0.0, 1.0);
        let t = z.to_ratio.clamp(0.0, 1.0);
        if t > f {
            let a0 = DIAL_START_DEG + f * (DIAL_END_DEG - DIAL_START_DEG);
            let a1 = DIAL_START_DEG + t * (DIAL_END_DEG - DIAL_START_DEG);
            let col = if spec.muted { fg_dim } else { z.color };
            let zw = if z.color == red_col {
                (track_w + 0.6).clamp(2.2, 3.2)
            } else {
                track_w.clamp(1.8, 2.8)
            };
            paint_arc(&painter, center, zone_r, a0, a1, Stroke::new(zw, col));

            // Sharp radial redline threshold marker at start of redline zone
            if z.color == red_col && !spec.muted && f > 0.05 && f < 0.99 {
                let r_rad = a0.to_radians();
                let r_dir = Vec2::new(r_rad.cos(), r_rad.sin());
                let p_out = center + r_dir * (radius - 1.2).max(4.0);
                let p_in = center + r_dir * (radius - (radius * 0.25).clamp(4.0, 10.0)).max(2.0);
                painter.line_segment([p_in, p_out], Stroke::new(1.8, red_col));
            }
        }
    }

    // Tick marks & crisp numeric tick labels
    let majors = spec.major_ticks.max(2);
    let minors = spec.minor_per_major.max(1);
    let total_ticks = majors * minors;
    let show_labels = radius >= 33.0 && spec.tick_label_scale.is_some();

    for i in 0..=total_ticks {
        let t = i as f32 / total_ticks as f32;
        let deg = DIAL_START_DEG + t * (DIAL_END_DEG - DIAL_START_DEG);
        let rad = deg.to_radians();
        let dir = Vec2::new(rad.cos(), rad.sin());
        let is_major = i % minors == 0;

        let tick_outer = if has_zones {
            (radius - 4.4).max(4.0)
        } else {
            (radius - 2.5).max(4.0)
        };
        let tick_len = if is_major {
            (radius * 0.20).clamp(3.2, 8.0)
        } else {
            (radius * 0.105).clamp(1.8, 4.2)
        };
        let tick_inner = (tick_outer - tick_len).max(2.0);
        let mut tick_col = if is_major { fg } else { fg_dim };
        if !spec.muted {
            for z in spec.zones {
                if t >= z.from_ratio && t <= z.to_ratio {
                    if z.color == red_col {
                        tick_col = red_col;
                    } else if z.color == orange_col && is_major {
                        tick_col = orange_col;
                    }
                }
            }
        }

        painter.line_segment(
            [center + dir * tick_inner, center + dir * tick_outer],
            Stroke::new(if is_major { 1.4 } else { 0.9 }, tick_col),
        );

        if show_labels && is_major {
            let scale = spec.tick_label_scale.unwrap_or(1.0);
            let val_at_tick = sanitize_zero_f32((spec.min + t * (spec.max - spec.min)) * scale, 1);
            let lbl = if val_at_tick.abs() >= 10.0 || (val_at_tick - val_at_tick.round()).abs() < 0.05 {
                fmt_f32(val_at_tick, 0)
            } else {
                fmt_f32(val_at_tick, 1)
            };
            let lbl_r = (tick_inner - (radius * 0.15).clamp(6.0, 10.5)).max(8.0);
            let lbl_pos = center + dir * lbl_r;
            painter.text(
                lbl_pos,
                Align2::CENTER_CENTER,
                lbl,
                UiTheme::font_mono((radius * 0.175).clamp(7.0, 8.8)),
                tick_col,
            );
        }
    }

    // Tapered vector needle polygon + center hub cap
    let n_rad = needle_deg.to_radians();
    let dir = Vec2::new(n_rad.cos(), n_rad.sin());
    let perp = Vec2::new(-dir.y, dir.x);
    let needle_len = (radius * 0.77).max(8.0);
    let hub_r = (radius * 0.11).clamp(2.6, 5.2);
    let half_w = (radius * 0.045).clamp(1.1, 2.2);
    let needle_col = if spec.muted { fg_dim } else { theme.needle_color() };

    let tip = center + dir * needle_len;
    let tail = center - dir * (hub_r * 1.45);
    let base_l = center - dir * (hub_r * 0.35) + perp * half_w;
    let base_r = center - dir * (hub_r * 0.35) - perp * half_w;

    painter.add(Shape::Path(PathShape::convex_polygon(
        vec![tail, base_r, tip, base_l],
        needle_col,
        PathStroke::NONE,
    )));
    painter.circle_filled(center, hub_r, surface2);
    painter.circle_stroke(center, hub_r, Stroke::new(1.0, border_col));

    // Digital readout pill at bottom opening (measured via text galley so it never overflows)
    let readout_text = if spec.unit.is_empty() {
        spec.readout.clone()
    } else {
        format!("{} {}", spec.readout, spec.unit)
    };
    let mut pill_font_sz = (h * 0.112).clamp(8.2, 11.5);
    let pill_text_col = if spec.muted { pill_fg_dim } else { fg };
    let max_pill_text_w = (w - 16.0).max(20.0);
    let mut pill_galley = painter.layout_no_wrap(
        readout_text.clone(),
        UiTheme::font_mono_bold(pill_font_sz),
        pill_text_col,
    );
    if pill_galley.size().x > max_pill_text_w && pill_galley.size().x > 1.0 {
        pill_font_sz = (pill_font_sz * (max_pill_text_w / pill_galley.size().x)).clamp(7.0, pill_font_sz);
        pill_galley = painter.layout_no_wrap(
            readout_text.clone(),
            UiTheme::font_mono_bold(pill_font_sz),
            pill_text_col,
        );
    }

    let pill_y = if has_sub {
        if compact { rect.bottom() - 16.5 } else { rect.bottom() - 18.5 }
    } else if compact {
        rect.bottom() - 8.0
    } else {
        rect.bottom() - 9.0
    };
    let pill_w = (pill_galley.size().x + 10.0).clamp(32.0, (w - 6.0).max(32.0));
    let pill_h = if compact && has_sub {
        (pill_font_sz + 3.5).clamp(11.5, 13.5)
    } else {
        (pill_font_sz + 4.5).clamp(13.0, 17.0)
    };
    let pill_rect = Rect::from_center_size(Pos2::new(rect.center().x, pill_y), Vec2::new(pill_w, pill_h));

    painter.rect(
        pill_rect,
        pill_round,
        surface2,
        Stroke::new(1.0, border_soft),
        StrokeKind::Inside,
    );
    painter.text(
        pill_rect.center(),
        Align2::CENTER_CENTER,
        readout_text,
        UiTheme::font_mono_bold(pill_font_sz),
        pill_text_col,
    );

    if has_sub && let Some(sub) = &spec.sub_readout {
        let mut sub_sz = if compact { 7.5 } else { 8.5 };
        let sub_galley = painter.layout_no_wrap(sub.clone(), UiTheme::font_mono(sub_sz), fg_dim);
        if sub_galley.size().x > (w - 8.0).max(20.0) && sub_galley.size().x > 1.0 {
            sub_sz = (sub_sz * ((w - 8.0).max(20.0) / sub_galley.size().x)).clamp(6.8, sub_sz);
        }
        painter.text(
            Pos2::new(rect.center().x, rect.bottom() - if compact { 5.0 } else { 6.0 }),
            Align2::CENTER_CENTER,
            sub,
            UiTheme::font_mono(sub_sz),
            fg_dim,
        );
    }

    // Optional warning/status badge placed cleanly in upper-right corner
    if let Some((b_rect, b_sz, b_col, badge)) = badge_layout {
        painter.rect(
            b_rect,
            pill_round,
            surface,
            Stroke::new(1.0, b_col),
            StrokeKind::Inside,
        );
        painter.text(
            b_rect.center(),
            Align2::CENTER_CENTER,
            badge,
            UiTheme::font_mono_bold(b_sz),
            b_col,
        );
    }

    response
}

/// Interactive Butterfly Throttle Valve dial (`0% -> 100%`, `hover -> click -> scroll`).
/// Scrolling updates throttle smoothly (`Space` = 0.1x fine); clicking cycles presets; double-click resets to 0%.
pub fn draw_throttle_butterfly(
    ui: &mut Ui,
    rect: Rect,
    throttle_pct: f32,
    theme: &UiTheme,
) -> Option<f32> {
    const THROTTLE_CYCLE: [f32; 5] = [0.0, 15.0, 35.0, 65.0, 100.0];
    let pct = sanitize_zero_f32(throttle_pct.clamp(0.0, 100.0), 1);
    let response = ui
        .interact(rect, ui.scope_id().with("throttle_butterfly"), Sense::click())
        .on_hover_text("Hover + scroll atur katup gas (±4%, tahan [Space]: ±0.4%) | Klik: siklus | Klik ganda: 0% | [Q/W/E/R]");

    let mut next_pct = None;
    if response.double_clicked() {
        next_pct = Some(0.0);
    } else if response.clicked() {
        let mut best_idx = 0usize;
        let mut best_diff = f32::MAX;
        for (idx, &v) in THROTTLE_CYCLE.iter().enumerate() {
            let d = (v - pct).abs();
            if d < best_diff {
                best_diff = d;
                best_idx = idx;
            }
        }
        next_pct = Some(THROTTLE_CYCLE[(best_idx + 1) % THROTTLE_CYCLE.len()]);
    }
    if response.hovered() {
        let (notches, fine) = dial_scroll_notches(ui);
        if notches.abs() > 0.01 {
            let step = if fine { 0.4 } else { 4.0 };
            next_pct = Some(sanitize_zero_f32((pct + notches * step).clamp(0.0, 100.0), 1));
        }
    }

    let display_pct = sanitize_zero_f32(next_pct.unwrap_or(pct), 1);
    let painter = ui.painter_at(rect);
    let bg = if response.hovered() {
        theme.surface_hover_color()
    } else {
        theme.bg_color()
    };
    painter.rect_filled(rect, CornerRadius::ZERO, bg);
    if response.hovered() {
        let hover_hl = lerp_color(theme.border_soft_color(), theme.accent_color(), 0.75);
        painter.rect_stroke(rect.shrink(0.5), CornerRadius::ZERO, Stroke::new(1.0, hover_hl), StrokeKind::Inside);
    }

    let w = rect.width();
    let h = rect.height();
    let fg = theme.fg_color();
    let fg_dim = theme.fg_dim_color();
    let surface = theme.surface_color();
    let surface2 = theme.surface2_color();
    let border_soft = theme.border_soft_color();
    let accent = theme.accent_color();
    let plate_col = if display_pct > 80.0 {
        theme.red_color()
    } else if display_pct > 40.0 {
        theme.orange_color()
    } else {
        fg
    };

    // Header
    let title_sz = (h * 0.105).clamp(8.5, 11.5);
    painter.text(
        Pos2::new(rect.center().x, rect.top() + 4.0 + title_sz * 0.5),
        Align2::CENTER_CENTER,
        "THROTTLE",
        UiTheme::font_display(title_sz),
        fg,
    );

    // Bore geometry cleanly bounded inside the circular throttle housing
    let top_res = title_sz + 8.0;
    let bot_res = 26.0;
    let bore_area_h = (h - top_res - bot_res).max(24.0);
    let bore_r = ((w - 14.0).min(bore_area_h) * 0.44).max(12.0);
    let center = Pos2::new(rect.center().x, rect.top() + top_res + bore_area_h * 0.48);

    // Outer circular throttle body housing + 0°/90° calibration ticks
    painter.circle_filled(center, bore_r, surface);
    painter.circle_stroke(center, bore_r, Stroke::new(1.2, border_soft));
    for dir in [Vec2::X, -Vec2::X, Vec2::Y, -Vec2::Y] {
        painter.line_segment(
            [center + dir * (bore_r - 3.0), center + dir * bore_r],
            Stroke::new(1.0, fg_dim),
        );
    }

    // Parallel venturi bore walls flush with outer housing perimeter (`x^2 + y^2 = r^2`)
    let wall_x = bore_r * 0.62;
    let wall_h = (bore_r * bore_r - wall_x * wall_x).max(1.0).sqrt();
    for sign in [-1.0_f32, 1.0_f32] {
        let wx = center.x + sign * wall_x;
        painter.line_segment(
            [Pos2::new(wx, center.y - wall_h), Pos2::new(wx, center.y + wall_h)],
            Stroke::new(2.0, fg_dim),
        );
    }

    // Intake airflow stream guides proportional to butterfly opening
    if display_pct > 5.0 {
        let gap = wall_x * 0.48;
        let flow_col = accent.linear_multiply((display_pct / 100.0).clamp(0.28, 0.9));
        for sign in [-1.0_f32, 1.0_f32] {
            let x = center.x + sign * gap;
            painter.line_segment(
                [Pos2::new(x, center.y - wall_h * 0.82), Pos2::new(x, center.y - bore_r * 0.28)],
                Stroke::new(1.1, flow_col),
            );
            painter.line_segment(
                [Pos2::new(x, center.y + bore_r * 0.28), Pos2::new(x, center.y + wall_h * 0.82)],
                Stroke::new(1.1, flow_col),
            );
        }
    }

    // Rotating butterfly plate: 0% -> ~4 deg (idle crack), 100% -> ~88 deg (vertical WOT)
    let plate_deg = 4.0 + (display_pct / 100.0) * 84.0;
    let plate_rad = plate_deg.to_radians();
    let plate_dir = Vec2::new(plate_rad.cos(), plate_rad.sin());
    let plate_half = wall_x * 0.90;
    painter.line_segment(
        [center - plate_dir * plate_half, center + plate_dir * plate_half],
        Stroke::new(3.2, plate_col),
    );

    // Center throttle shaft pin
    let pin_r = (bore_r * 0.14).clamp(2.5, 4.5);
    painter.circle_filled(center, pin_r, surface2);
    painter.circle_stroke(center, pin_r, Stroke::new(1.2, fg));

    // TPS pill readout + flat progress bar at bottom
    let tps_str = format!("{:>3}", fmt_f32(display_pct, 0));
    let deg_str = fmt_f32(plate_deg, 0);
    let tps_txt = if w >= 152.0 {
        format!("TPS {tps_str}% · {deg_str}°")
    } else {
        format!("TPS {tps_str}%")
    };
    let tps_y = rect.bottom() - 16.5;
    let tps_galley = painter.layout_no_wrap(tps_txt.clone(), UiTheme::font_mono_bold(9.5), fg);
    let pill_w = (tps_galley.size().x + 10.0).clamp(52.0, (w - 8.0).max(52.0));
    let pill_rect = Rect::from_center_size(Pos2::new(rect.center().x, tps_y), Vec2::new(pill_w, 13.5));
    painter.rect(
        pill_rect,
        theme.pill_rounding(),
        surface2,
        Stroke::new(1.0, border_soft),
        StrokeKind::Inside,
    );
    painter.text(
        pill_rect.center(),
        Align2::CENTER_CENTER,
        tps_txt,
        UiTheme::font_mono_bold(9.5),
        fg,
    );

    let bar_w = (w * 0.66).max(28.0);
    let bar_rect = Rect::from_center_size(
        Pos2::new(rect.center().x, rect.bottom() - 5.5),
        Vec2::new(bar_w, 4.0),
    );
    painter.rect(
        bar_rect,
        CornerRadius::ZERO,
        surface2,
        Stroke::new(1.0, border_soft),
        StrokeKind::Inside,
    );
    let fill_w = (bar_w * (display_pct / 100.0)).max(0.0);
    if fill_w > 0.5 {
        let fill_rect = Rect::from_min_size(bar_rect.min, Vec2::new(fill_w, bar_rect.height()));
        painter.rect_filled(
            fill_rect,
            CornerRadius::ZERO,
            if display_pct > 75.0 { theme.red_color() } else { accent },
        );
    }

    next_pct
}

/// Renders the multi-line `FUEL` / economy telemetry KPI cell matching Classic 3-View.
pub fn draw_fuel_kpi_tile(ui: &mut Ui, rect: Rect, snap: &TelemetrySnapshot, theme: &UiTheme) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.bg_color());

    let pad = 6.0;
    let x = rect.left() + pad;
    let avail_w = (rect.width() - pad * 2.0).max(24.0);
    let mut y = rect.top() + 5.0;
    let fg = theme.fg_color();
    let fg_dim = theme.fg_dim_color();
    let accent = theme.accent_color();
    let green = theme.green_color();

    painter.text(
        Pos2::new(x, y),
        Align2::LEFT_TOP,
        "FUEL",
        UiTheme::font_display(10.0),
        fg_dim,
    );
    y += 14.0;

    let liters = snap.fuel_liters.max(0.0);
    let gal = liters * 0.264_172;
    let usd = gal * 3.85;
    let liters_txt = format!("{} L", fmt_f64(liters, 3));
    let gal_txt = format!("{} GAL", fmt_f64(gal, 3));
    let (primary_vol_txt, secondary_vol_txt) = if theme.use_metric {
        (liters_txt, gal_txt)
    } else {
        (gal_txt, liters_txt)
    };

    let mut big_sz = (rect.width() * 0.13).clamp(10.5, 15.0);
    let big_g = painter.layout_no_wrap(primary_vol_txt.clone(), UiTheme::font_mono_bold(big_sz), fg);
    if big_g.size().x > avail_w && big_g.size().x > 1.0 {
        big_sz = (big_sz * (avail_w / big_g.size().x)).clamp(8.5, big_sz);
    }
    painter.text(
        Pos2::new(x, y),
        Align2::LEFT_TOP,
        primary_vol_txt,
        UiTheme::font_mono_bold(big_sz),
        fg,
    );
    y += big_sz + 5.0;

    let line_h = ((rect.bottom() - y) / 4.3).clamp(10.5, 14.0);
    let mut font_sz = (line_h * 0.78).min(rect.width() * 0.105).clamp(7.5, 10.5);
    let l100_txt = format!("{} L/100KM", fmt_f32(snap.fuel_l_per_100km.max(0.0), 1));
    let mpg_txt = format!("{} MPG", fmt_f32(snap.fuel_mpg.max(0.0), 1));
    let (primary_econ_txt, secondary_econ_txt) = if theme.use_metric {
        (l100_txt.clone(), mpg_txt)
    } else {
        (mpg_txt, l100_txt.clone())
    };
    let sample_g = painter.layout_no_wrap(l100_txt, UiTheme::font_mono(font_sz), green);
    if sample_g.size().x > avail_w && sample_g.size().x > 1.0 {
        font_sz = (font_sz * (avail_w / sample_g.size().x)).clamp(6.8, font_sz);
    }

    painter.text(
        Pos2::new(x, y),
        Align2::LEFT_TOP,
        secondary_vol_txt,
        UiTheme::font_mono(font_sz),
        fg_dim,
    );
    y += line_h;

    painter.text(
        Pos2::new(x, y),
        Align2::LEFT_TOP,
        format!("${} USD", fmt_f64(usd, 2)),
        UiTheme::font_mono(font_sz),
        fg_dim,
    );
    y += line_h + 3.0;

    painter.line_segment(
        [Pos2::new(x, y - 1.5), Pos2::new(rect.right() - pad, y - 1.5)],
        Stroke::new(1.0, theme.border_soft_color()),
    );

    painter.text(
        Pos2::new(x, y),
        Align2::LEFT_TOP,
        primary_econ_txt,
        UiTheme::font_mono(font_sz),
        accent,
    );
    y += line_h;

    if y + font_sz <= rect.bottom() {
        painter.text(
            Pos2::new(x, y),
            Align2::LEFT_TOP,
            secondary_econ_txt,
            UiTheme::font_mono(font_sz),
            green,
        );
    }
}

/// Compact flat tri-readout KPI tile used in Split view and summary bars.
pub fn draw_compact_kpi_card(
    ui: &mut Ui,
    rect: Rect,
    title: &str,
    primary: &str,
    secondary: Option<&str>,
    accent_color: Color32,
    theme: &UiTheme,
) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.surface_color());
    painter.line_segment(
        [Pos2::new(rect.left(), rect.top() + 0.5), Pos2::new(rect.right(), rect.top() + 0.5)],
        Stroke::new(1.0, accent_color),
    );
    let cx = rect.center().x;
    painter.text(
        Pos2::new(cx, rect.top() + 5.0),
        Align2::CENTER_TOP,
        title,
        UiTheme::font_display(9.0),
        theme.fg_dim_color(),
    );
    let mut pri_sz = (rect.height() * 0.28).clamp(10.5, 15.0);
    let max_w = (rect.width() - 10.0).max(20.0);
    let pri_g = painter.layout_no_wrap(primary.to_owned(), UiTheme::font_mono_bold(pri_sz), accent_color);
    if pri_g.size().x > max_w && pri_g.size().x > 1.0 {
        pri_sz = (pri_sz * (max_w / pri_g.size().x)).clamp(8.5, pri_sz);
    }
    painter.text(
        Pos2::new(cx, rect.center().y + 1.0),
        Align2::CENTER_CENTER,
        primary,
        UiTheme::font_mono_bold(pri_sz),
        accent_color,
    );
    if let Some(sub) = secondary {
        painter.text(
            Pos2::new(cx, rect.bottom() - 4.0),
            Align2::CENTER_BOTTOM,
            sub,
            UiTheme::font_mono(8.2),
            theme.fg_dim_color(),
        );
    }
}

fn paint_arc(
    painter: &egui::Painter,
    center: Pos2,
    radius: f32,
    start_deg: f32,
    end_deg: f32,
    stroke: Stroke,
) {
    let span = end_deg - start_deg;
    if span.abs() < 0.25 || radius <= 1.0 {
        return;
    }
    let steps = ((span.abs() / 6.0).ceil() as usize).clamp(4, 48);
    let mut points = Vec::with_capacity(steps + 1);
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let rad = (start_deg + span * t).to_radians();
        points.push(Pos2::new(
            center.x + radius * rad.cos(),
            center.y + radius * rad.sin(),
        ));
    }
    painter.add(Shape::Path(PathShape::line(points, stroke)));
}
