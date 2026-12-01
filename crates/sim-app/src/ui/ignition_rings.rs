use egui::{Align2, Color32, CornerRadius, Pos2, Rect, Stroke, Ui};

use crate::theme::{UiTheme, lerp_color};
use sim_core::schema::EngineConfig;
use sim_core::{MAX_CYLS, TelemetrySnapshot};

/// Renders the plain-white `IGNITION` ring array supporting 1 to 60+ cylinders
/// with zero extra text and zero non-neutral colors, matching `ange-yaghi/engine-sim`.
pub fn draw_ignition_rings(
    ui: &mut Ui,
    rect: Rect,
    snap: &TelemetrySnapshot,
    _cfg: Option<&EngineConfig>,
    theme: &UiTheme,
) {
    let painter = ui.painter_at(rect);
    let bg = theme.bg_color();
    painter.rect_filled(rect, CornerRadius::ZERO, bg);

    if rect.width() < 24.0 || rect.height() < 24.0 {
        return;
    }

    let n = snap.cyl_count.clamp(1, MAX_CYLS);

    // Header row: only neutral white/gray "IGNITION" label at top-left
    let header_h = 20.0;
    painter.text(
        Pos2::new(rect.left() + 8.0, rect.top() + header_h * 0.55),
        Align2::LEFT_CENTER,
        "IGNITION",
        UiTheme::font_display(10.5),
        Color32::from_gray(232),
    );

    let body = Rect::from_min_max(
        Pos2::new(rect.left() + 6.0, rect.top() + header_h + 2.0),
        Pos2::new(rect.right() - 6.0, rect.bottom() - 6.0),
    );
    if body.width() < 16.0 || body.height() < 16.0 {
        return;
    }

    let grid = compute_ring_grid(body, n);
    let pointer_pos = ui.input(|i| i.pointer.hover_pos());

    let block_w = grid.cols as f32 * grid.pitch_x;
    let block_h = grid.rows as f32 * grid.pitch_y;
    let x_origin = body.center().x - block_w * 0.5;
    let y_origin = body.center().y - block_h * 0.5;

    for (i, cyl) in snap.cyls.iter().enumerate().take(n) {
        let r = i / grid.cols;
        let c = i % grid.cols;
        let row_items = if r + 1 == grid.rows {
            n - r * grid.cols
        } else {
            grid.cols
        };
        let row_offset_x = (grid.cols - row_items) as f32 * grid.pitch_x * 0.5;
        let cx = x_origin + row_offset_x + (c as f32 + 0.5) * grid.pitch_x;
        let cy = y_origin + (r as f32 + 0.5) * grid.pitch_y;
        let center = Pos2::new(cx, cy);

        let is_hover = pointer_pos.is_some_and(|p| p.distance(center) <= grid.ring_r + 2.5);
        paint_ring_node(&painter, center, grid.ring_r, cyl, is_hover, bg);
    }
}

#[derive(Debug, Clone, Copy)]
struct RingGridLayout {
    cols: usize,
    rows: usize,
    ring_r: f32,
    pitch_x: f32,
    pitch_y: f32,
}

fn compute_ring_grid(body: Rect, n: usize) -> RingGridLayout {
    let w = body.width().max(1.0);
    let h = body.height().max(1.0);

    // Tier radius limits across 1..=6, 7..=12, and 13..=60+ cylinders.
    let (max_r, min_r) = if n <= 6 {
        (28.0_f32, 6.0_f32)
    } else if n <= 12 {
        (18.0_f32, 4.5_f32)
    } else {
        (12.5_f32, 2.5_f32)
    };

    let mut best_cols = 1usize;
    let mut best_rows = n;
    let mut best_r = 0.0_f32;
    let mut best_waste = usize::MAX;
    let mut best_aspect_err = f32::MAX;
    let wide_panel = w >= h * 1.8;

    for cols in 1..=n {
        let rows = n.div_ceil(cols);
        let cell_w = w / cols as f32;
        let cell_h = h / rows as f32;
        let cell_min = cell_w.min(cell_h);
        let candidate_r = (cell_min * 0.37).min(max_r).min(cell_min * 0.44);
        let waste = cols * rows - n;
        let block_ratio = (cols as f32) / (rows as f32);
        let target_ratio = (w / h).clamp(0.4, 3.0);
        let aspect_err = (block_ratio - target_ratio).abs();

        let significantly_larger = candidate_r > best_r + 0.45;
        let comparable_r = (candidate_r - best_r).abs() <= 0.45;
        let better_tie = if comparable_r {
            if waste != best_waste {
                waste < best_waste
            } else if wide_panel && rows != best_rows {
                rows < best_rows
            } else {
                aspect_err < best_aspect_err
            }
        } else {
            false
        };

        if significantly_larger || better_tie {
            best_cols = cols;
            best_rows = rows;
            best_r = candidate_r;
            best_waste = waste;
            best_aspect_err = aspect_err;
        }
    }

    let cell_w = w / best_cols as f32;
    let cell_h = h / best_rows as f32;
    let cell_min = cell_w.min(cell_h);
    let ring_r = best_r.max(min_r.min(cell_min * 0.44)).max(1.2);
    let pitch_x = cell_w.min((ring_r * 3.0).max(ring_r * 2.3));
    let pitch_y = cell_h.min((ring_r * 3.0).max(ring_r * 2.3));

    RingGridLayout {
        cols: best_cols,
        rows: best_rows,
        ring_r,
        pitch_x,
        pitch_y,
    }
}

fn paint_ring_node(
    painter: &egui::Painter,
    center: Pos2,
    radius: f32,
    cyl: &sim_core::CylinderTelemetry,
    hovered: bool,
    bg: Color32,
) {
    let glow = cyl.combustion_glow.clamp(0.0, 1.0);
    let idle_stroke = Color32::from_gray(72);

    let fill_col = if cyl.firing_active {
        Some(Color32::WHITE)
    } else if glow > 0.03 {
        Some(lerp_color(bg, Color32::WHITE, (glow * 0.85).clamp(0.06, 0.92)))
    } else {
        None
    };

    let stroke_col = if cyl.firing_active {
        Color32::WHITE
    } else if glow > 0.03 {
        lerp_color(idle_stroke, Color32::WHITE, glow.clamp(0.0, 1.0))
    } else if hovered {
        Color32::from_gray(180)
    } else {
        idle_stroke
    };

    let base_w = (radius * 0.14).clamp(0.9, 1.7);
    let stroke_w = if cyl.firing_active || hovered {
        (base_w + 0.3).min(2.0)
    } else {
        base_w
    };

    if let Some(fill) = fill_col {
        painter.circle_filled(center, radius, fill);
    }
    painter.circle_stroke(center, radius, Stroke::new(stroke_w, stroke_col));
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::Vec2;
    use sim_core::schema::EngineLayout;

    #[test]
    fn ignition_panel_renders_only_header_text_and_pure_white_firing_across_all_tiers() {
        let ctx = egui::Context::default();
        let themes = UiTheme::builtin_themes();

        for theme in &themes {
            theme.apply_to_egui(&ctx);
            let accent = theme.accent_color();
            let orange = theme.orange_color();

            for &(w, h) in &[(170.0_f32, 280.0_f32), (240.0, 400.0), (460.0, 180.0)] {
                let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(w, h));
                for &n in &[1usize, 2, 4, 6, 8, 12, 16, 24, 40, 60, 64] {
                    let mut snap = TelemetrySnapshot {
                        cyl_count: n,
                        engine_layout: if n == 2 {
                            EngineLayout::Rotary
                        } else {
                            EngineLayout::Piston
                        },
                        rpm: 3200.0,
                        ..Default::default()
                    };
                    snap.cyls[0].firing_active = true;
                    snap.cyls[0].combustion_glow = 0.95;
                    snap.cyls[0].chamber_pressure_bar = 42.0;
                    snap.cyls[0].chamber_temp_k = 1950.0;
                    if n > 1 {
                        // Intake valve open on cyl 1 must NEVER turn the ring blue
                        snap.cyls[1].intake_lift_mm = 9.0;
                    }
                    if n > 2 {
                        // Post-combustion fade on cyl 2
                        snap.cyls[2].firing_active = false;
                        snap.cyls[2].combustion_glow = 0.35;
                    }

                    let full = ctx.run_ui(
                        egui::RawInput {
                            screen_rect: Some(rect),
                            ..Default::default()
                        },
                        |ui| {
                            draw_ignition_rings(ui, rect, &snap, None, theme);
                        },
                    );

                    let mut texts = Vec::new();
                    let mut has_pure_white_circle = false;
                    let mut has_blue_or_orange = false;
                    let mut circle_centers = Vec::new();

                    for clipped in &full.shapes {
                        match &clipped.shape {
                            egui::epaint::Shape::Text(t) => {
                                texts.push(t.galley.text().to_owned());
                            }
                            egui::epaint::Shape::Circle(c) => {
                                if c.fill == Color32::WHITE {
                                    has_pure_white_circle = true;
                                }
                                if (c.fill != Color32::TRANSPARENT
                                    && (c.fill == accent || c.fill == orange))
                                    || c.stroke.color == accent
                                    || c.stroke.color == orange
                                {
                                    has_blue_or_orange = true;
                                }
                                if c.fill == Color32::TRANSPARENT || c.fill == Color32::WHITE {
                                    circle_centers.push((c.center, c.radius));
                                }
                            }
                            _ => {}
                        }
                    }
                    full.drop_without_applying_deltas();

                    assert_eq!(
                        texts,
                        vec!["IGNITION".to_owned()],
                        "panel must contain ONLY 'IGNITION' header text for n={n} ({w}x{h})"
                    );
                    assert!(
                        has_pure_white_circle,
                        "firing cylinder must emit pure Color32::WHITE circle for n={n}"
                    );
                    assert!(
                        !has_blue_or_orange,
                        "ignition panel must emit zero blue/orange colors for n={n} in theme {}",
                        theme.name
                    );
                    assert!(
                        !circle_centers.is_empty(),
                        "rings must be rendered for n={n}"
                    );
                }
            }
        }
    }

    #[test]
    fn grid_layout_prevents_overlap_across_1_to_64_cylinders() {
        for &(w, h) in &[(160.0_f32, 260.0_f32), (240.0, 380.0), (450.0, 175.0), (80.0, 80.0)] {
            let body = Rect::from_min_size(Pos2::ZERO, Vec2::new(w, h));
            for n in 1..=MAX_CYLS {
                let grid = compute_ring_grid(body, n);
                let block_w = grid.cols as f32 * grid.pitch_x;
                let block_h = grid.rows as f32 * grid.pitch_y;
                let x0 = body.center().x - block_w * 0.5;
                let y0 = body.center().y - block_h * 0.5;

                let mut centers = Vec::with_capacity(n);
                for i in 0..n {
                    let r = i / grid.cols;
                    let c = i % grid.cols;
                    let row_items = if r + 1 == grid.rows {
                        n - r * grid.cols
                    } else {
                        grid.cols
                    };
                    let row_offset_x = (grid.cols - row_items) as f32 * grid.pitch_x * 0.5;
                    let pos = Pos2::new(
                        x0 + row_offset_x + (c as f32 + 0.5) * grid.pitch_x,
                        y0 + (r as f32 + 0.5) * grid.pitch_y,
                    );
                    assert!(
                        pos.x - grid.ring_r >= body.left() - 0.01
                            && pos.x + grid.ring_r <= body.right() + 0.01
                            && pos.y - grid.ring_r >= body.top() - 0.01
                            && pos.y + grid.ring_r <= body.bottom() + 0.01,
                        "circle {i}/{n} out of bounds for {w}x{h}: {pos:?} r={}",
                        grid.ring_r
                    );
                    centers.push(pos);
                }

                for a in 0..n {
                    for b in (a + 1)..n {
                        let dist = centers[a].distance(centers[b]);
                        assert!(
                            dist > grid.ring_r * 2.05,
                            "circles {a} & {b} overlap for n={n} in {w}x{h}: dist={dist}, 2r={}",
                            grid.ring_r * 2.0
                        );
                    }
                }
            }
        }
    }
}
