use egui::epaint::{PathShape, PathStroke};
use egui::{Align2, Color32, CornerRadius, Id, Pos2, Rect, Sense, Shape, Stroke, Ui, Vec2};

use crate::theme::UiTheme;
use sim_core::{SUB_WAVE_LEN, TelemetrySnapshot, WAVEFORM_LEN};

use super::{fmt_f32, fmt_signed_f32, sanitize_zero_f32};

/// Selectable channel focus mode toggled by clicking the `WAVEFORM` oscilloscope header.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ScopeFocusChannel {
    #[default]
    All,
    Main,
    Exhaust,
    Intake,
    Press,
}

impl ScopeFocusChannel {
    #[inline]
    pub fn next(self) -> Self {
        match self {
            Self::All => Self::Main,
            Self::Main => Self::Exhaust,
            Self::Exhaust => Self::Intake,
            Self::Intake => Self::Press,
            Self::Press => Self::All,
        }
    }

    #[inline]
    pub fn label(self) -> &'static str {
        match self {
            Self::All => "ALL",
            Self::Main => "MAIN",
            Self::Exhaust => "EXHAUST",
            Self::Intake => "INTAKE",
            Self::Press => "PRESS",
        }
    }
}

const SUB_SCOPE_META: [(&str, f32, &str); 6] = [
    ("EXHAUST FLOW", 0.35, "Gelombang suara aliran gas buang (knalpot)"),
    ("INTAKE FLOW", 0.35, "Gelombang akustik hisapan udara masuk (intake)"),
    ("PRESS CYL 1", 0.50, "Tekanan ruang bakar Silinder 1 (relatif atmosfer)"),
    ("EXH. PULSE", 0.30, "Pulsa tekanan pembuangan primer Silinder 1"),
    ("SPARK / IGN.", 1.00, "Sinyal pulsa pembakaran / pengapian aktif"),
    ("VAC / TORQUE", 0.65, "Vakum manifold, torsi terindikasi & resonansi mekanis"),
];

/// Renders the entire `WAVEFORM` telemetry stack:
/// clickable header bar (`ALL` / `MAIN` / `EXHAUST` / `INTAKE` / `PRESS`) + oscilloscope body.
pub fn draw_waveform_panel(
    ui: &mut Ui,
    rect: Rect,
    snap: &TelemetrySnapshot,
    theme: &UiTheme,
) {
    let ch_id = Id::unique("waveform_focus_channel");
    let mut channel = ui.ctx().data(|d| d.get_temp::<ScopeFocusChannel>(ch_id).unwrap_or_default());
    draw_waveform_panel_with_channel(ui, rect, snap, theme, &mut channel);
    ui.ctx().data_mut(|d| d.insert_temp(ch_id, channel));
}

/// Renders the `WAVEFORM` panel using an explicit [`ScopeFocusChannel`] state reference.
pub fn draw_waveform_panel_with_channel(
    ui: &mut Ui,
    rect: Rect,
    snap: &TelemetrySnapshot,
    theme: &UiTheme,
    channel: &mut ScopeFocusChannel,
) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.bg_color());

    let border = theme.border_color();
    let header_h = 26.0_f32.min(rect.height() * 0.14).max(20.0);
    let header_rect = Rect::from_min_max(rect.min, Pos2::new(rect.right(), rect.top() + header_h));

    let hdr_resp = ui
        .interact(header_rect, ui.scope_id().with("waveform_hdr_click"), Sense::click())
        .on_hover_text("Klik header untuk pilih fokus saluran: ALL -> MAIN -> EXHAUST -> INTAKE -> PRESS");
    if hdr_resp.clicked() {
        *channel = channel.next();
    }
    if hdr_resp.hovered() {
        painter.rect_filled(header_rect, CornerRadius::ZERO, theme.surface_hover_color());
    }

    // Title bar
    painter.line_segment(
        [
            Pos2::new(header_rect.left(), header_rect.bottom()),
            Pos2::new(header_rect.right(), header_rect.bottom()),
        ],
        Stroke::new(1.0, border),
    );
    let title_txt = format!("WAVEFORM [{}]", channel.label());
    painter.text(
        Pos2::new(header_rect.left() + 8.0, header_rect.center().y),
        Align2::LEFT_CENTER,
        title_txt,
        UiTheme::font_display((header_h * 0.44).clamp(9.5, 11.5)),
        if hdr_resp.hovered() { theme.accent_color() } else { theme.fg_color() },
    );
    let khz = fmt_f32(snap.sim_freq_hz / 1000.0, 1);
    let info_txt = if header_rect.width() < 320.0 {
        format!("{khz} KHZ // MONOPOL")
    } else {
        format!("{khz} KHZ 1D FVM // MONOPOL")
    };
    painter.text(
        Pos2::new(header_rect.right() - 8.0, header_rect.center().y),
        Align2::RIGHT_CENTER,
        info_txt,
        UiTheme::font_mono((header_h * 0.38).clamp(8.5, 9.5)),
        theme.fg_dim_color(),
    );

    let body_rect = Rect::from_min_max(Pos2::new(rect.left(), header_rect.bottom()), rect.max);
    if body_rect.height() < 24.0 {
        return;
    }

    match *channel {
        ScopeFocusChannel::All => {
            // 42% main oscilloscope, 58% 3x2 sub-oscilloscopes (matches Classic 3-View reference)
            let main_h = (body_rect.height() * 0.42).max(28.0);
            let main_rect = Rect::from_min_max(body_rect.min, Pos2::new(body_rect.right(), body_rect.top() + main_h));
            let sub_rect = Rect::from_min_max(Pos2::new(body_rect.left(), main_rect.bottom()), body_rect.max);

            draw_main_oscilloscope(ui, main_rect, &snap.main_waveform, theme);

            painter.line_segment(
                [
                    Pos2::new(main_rect.left(), main_rect.bottom()),
                    Pos2::new(main_rect.right(), main_rect.bottom()),
                ],
                Stroke::new(1.0, border),
            );

            draw_sub_oscilloscope_grid(ui, sub_rect, &snap.sub_waveforms, theme);
        }
        ScopeFocusChannel::Main => {
            draw_main_oscilloscope(ui, body_rect, &snap.main_waveform, theme);
        }
        ScopeFocusChannel::Exhaust => {
            draw_focused_trace(
                ui,
                body_rect,
                &snap.sub_waveforms[0],
                "EXHAUST FLOW",
                "main_focus_exhaust",
                0.35,
                theme.accent_color(),
                theme,
            );
        }
        ScopeFocusChannel::Intake => {
            draw_focused_trace(
                ui,
                body_rect,
                &snap.sub_waveforms[1],
                "INTAKE FLOW",
                "main_focus_intake",
                0.35,
                theme.accent_color(),
                theme,
            );
        }
        ScopeFocusChannel::Press => {
            draw_focused_trace(
                ui,
                body_rect,
                &snap.sub_waveforms[2],
                "PRESS CYL 1",
                "main_focus_press",
                0.50,
                theme.orange_color(),
                theme,
            );
        }
    }
}

/// Renders the primary 256-sample `WAVEFORM` oscilloscope with peak-hold scale & razor-flat zero baseline.
pub fn draw_main_oscilloscope(
    ui: &mut Ui,
    rect: Rect,
    samples: &[f32; WAVEFORM_LEN],
    theme: &UiTheme,
) {
    draw_focused_trace(
        ui,
        rect,
        samples,
        "SINYAL UTAMA",
        "main_waveform_peak_hold",
        0.18,
        theme.accent_color(),
        theme,
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_focused_trace(
    ui: &mut Ui,
    rect: Rect,
    samples: &[f32],
    title: &str,
    peak_salt: &str,
    floor_scale: f32,
    trace_color: Color32,
    theme: &UiTheme,
) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.bg_color());

    let w = rect.width();
    let h = rect.height();
    if w < 12.0 || h < 12.0 || samples.is_empty() {
        return;
    }

    let mut inst_peak = 0.0_f32;
    for &s in samples {
        if s.is_finite() {
            inst_peak = inst_peak.max(s.abs());
        }
    }
    let is_flat_zero = inst_peak <= 1e-6;

    let peak_id = Id::unique(peak_salt);
    let prev_peak = ui.ctx().data(|d| d.get_temp::<f32>(peak_id).unwrap_or(floor_scale.max(0.18)));
    let peak_hold = if is_flat_zero {
        floor_scale.max(0.18)
    } else if inst_peak > prev_peak {
        inst_peak
    } else {
        (prev_peak * 0.985).max(inst_peak).max(floor_scale.max(0.18))
    };
    ui.ctx().data_mut(|d| d.insert_temp(peak_id, peak_hold));

    let scale_max = peak_hold.clamp(0.18, 1.5);
    let top_strip = 16.0_f32.min(h * 0.22);
    let plot_top = rect.top() + top_strip;
    let plot_bot = (rect.bottom() - 3.0).max(plot_top + 6.0);
    let mid_y = (plot_top + plot_bot) * 0.5;
    let half_h = ((plot_bot - plot_top) * 0.46).max(3.0);
    let grid_col = theme.border_soft_color();

    // Subtle quarter horizontal & vertical oscilloscope graticule + center zero line
    for frac in [0.25_f32, 0.50, 0.75] {
        let gx = rect.left() + w * frac;
        painter.line_segment(
            [Pos2::new(gx, plot_top), Pos2::new(gx, plot_bot)],
            Stroke::new(1.0, grid_col.linear_multiply(0.32)),
        );
    }
    painter.line_segment(
        [Pos2::new(rect.left(), mid_y - half_h * 0.5), Pos2::new(rect.right(), mid_y - half_h * 0.5)],
        Stroke::new(1.0, grid_col.linear_multiply(0.42)),
    );
    painter.line_segment(
        [Pos2::new(rect.left(), mid_y + half_h * 0.5), Pos2::new(rect.right(), mid_y + half_h * 0.5)],
        Stroke::new(1.0, grid_col.linear_multiply(0.42)),
    );
    painter.line_segment(
        [Pos2::new(rect.left(), mid_y), Pos2::new(rect.right(), mid_y)],
        Stroke::new(1.0, grid_col),
    );

    if is_flat_zero {
        painter.line_segment(
            [Pos2::new(rect.left(), mid_y), Pos2::new(rect.right(), mid_y)],
            Stroke::new(1.7, trace_color),
        );
    } else {
        let mut pts = Vec::with_capacity(samples.len());
        let denom = (samples.len().saturating_sub(1)).max(1) as f32;
        for (i, &s) in samples.iter().enumerate() {
            let x = rect.left() + (i as f32 / denom) * w;
            let norm = if s.is_finite() {
                (s / scale_max).clamp(-1.0, 1.0)
            } else {
                0.0
            };
            let y = mid_y - norm * half_h;
            pts.push(Pos2::new(x, y));
        }

        painter.add(Shape::Path(PathShape::line(
            pts,
            PathStroke::new(1.7, trace_color),
        )));
    }

    // Peak hold reference tick & top telemetry strip
    let peak_disp = if is_flat_zero { 0.0 } else { sanitize_zero_f32(inst_peak, 2) };
    let peak_ratio = (peak_disp / scale_max).clamp(0.0, 1.0);
    let peak_y = mid_y - peak_ratio * half_h;
    painter.line_segment(
        [Pos2::new(rect.right() - 10.0, peak_y), Pos2::new(rect.right(), peak_y)],
        Stroke::new(1.4, theme.orange_color()),
    );
    painter.text(
        Pos2::new(rect.left() + 6.0, rect.top() + 3.5),
        Align2::LEFT_TOP,
        title,
        UiTheme::font_display(8.5),
        theme.fg_dim_color(),
    );
    painter.text(
        Pos2::new(rect.right() - 6.0, rect.top() + 3.5),
        Align2::RIGHT_TOP,
        format!("PEAK {}  SKALA ±{}", fmt_f32(peak_disp, 2), fmt_f32(scale_max, 2)),
        UiTheme::font_mono(8.5),
        theme.fg_dim_color(),
    );
}

/// Renders the 3x2 sub-oscilloscope grid (`snap.sub_waveforms`) with labels and real-time traces.
pub fn draw_sub_oscilloscope_grid(
    ui: &mut Ui,
    rect: Rect,
    sub_waveforms: &[[f32; SUB_WAVE_LEN]; 6],
    theme: &UiTheme,
) {
    let painter = ui.painter_at(rect);
    let border = theme.border_color();
    let cols = 3usize;
    let rows = 2usize;
    let cw = rect.width() / cols as f32;
    let ch = rect.height() / rows as f32;

    for idx in 0..6 {
        let r = idx / cols;
        let c = idx % cols;
        let cell_rect = Rect::from_min_size(
            Pos2::new(rect.left() + c as f32 * cw, rect.top() + r as f32 * ch),
            Vec2::new(cw, ch),
        );

        let (title, floor_scale, desc) = SUB_SCOPE_META[idx];
        let trace_color = if idx < 3 {
            theme.accent_color()
        } else {
            theme.orange_color()
        };

        draw_single_sub_scope(
            ui,
            idx,
            cell_rect,
            title,
            desc,
            &sub_waveforms[idx],
            floor_scale,
            trace_color,
            theme,
        );

        // Internal crisp 1px grid borders
        if c + 1 < cols {
            painter.line_segment(
                [Pos2::new(cell_rect.right(), cell_rect.top()), Pos2::new(cell_rect.right(), cell_rect.bottom())],
                Stroke::new(1.0, border),
            );
        }
        if r + 1 < rows {
            painter.line_segment(
                [Pos2::new(cell_rect.left(), cell_rect.bottom()), Pos2::new(cell_rect.right(), cell_rect.bottom())],
                Stroke::new(1.0, border),
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_single_sub_scope(
    ui: &mut Ui,
    idx: usize,
    rect: Rect,
    title: &str,
    desc: &str,
    samples: &[f32; SUB_WAVE_LEN],
    floor_scale: f32,
    trace_color: Color32,
    theme: &UiTheme,
) {
    ui.interact(rect, ui.scope_id().with(("sub_scope_tip", idx)), Sense::hover())
        .on_hover_text(format!("{title}: {desc}"));

    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::ZERO, theme.bg_color());

    let w = rect.width();
    let h = rect.height();
    if w < 10.0 || h < 10.0 {
        return;
    }

    let mut max_abs = floor_scale.max(0.1);
    let mut inst_peak = 0.0_f32;
    let mut latest = 0.0_f32;
    for &s in samples {
        if s.is_finite() {
            inst_peak = inst_peak.max(s.abs());
            max_abs = max_abs.max(s.abs());
            latest = s;
        }
    }
    let is_flat_zero = inst_peak <= 1e-6;

    let header_off = 14.0;
    let plot_top = rect.top() + header_off;
    let plot_h = (rect.bottom() - plot_top - 3.0).max(6.0);
    let mid_y = plot_top + plot_h * 0.5;
    let half_h = plot_h * 0.44;

    painter.line_segment(
        [Pos2::new(rect.center().x, plot_top), Pos2::new(rect.center().x, rect.bottom() - 2.0)],
        Stroke::new(1.0, theme.border_soft_color().linear_multiply(0.32)),
    );
    painter.line_segment(
        [Pos2::new(rect.left(), mid_y), Pos2::new(rect.right(), mid_y)],
        Stroke::new(1.0, theme.border_soft_color().linear_multiply(0.7)),
    );

    if is_flat_zero {
        painter.line_segment(
            [Pos2::new(rect.left(), mid_y), Pos2::new(rect.right(), mid_y)],
            Stroke::new(1.3, trace_color),
        );
    } else {
        let mut pts = Vec::with_capacity(SUB_WAVE_LEN);
        let denom = (SUB_WAVE_LEN.saturating_sub(1)).max(1) as f32;
        for (i, &s) in samples.iter().enumerate() {
            let x = rect.left() + (i as f32 / denom) * w;
            let norm = if s.is_finite() {
                (s / max_abs).clamp(-1.0, 1.0)
            } else {
                0.0
            };
            pts.push(Pos2::new(x, mid_y - norm * half_h));
        }

        painter.add(Shape::Path(PathShape::line(
            pts,
            PathStroke::new(1.3, trace_color),
        )));
    }

    let val_txt = fmt_signed_f32(if is_flat_zero { 0.0 } else { latest }, 2);
    let val_sz = (w * 0.064).clamp(7.0, 8.0);
    let val_galley = painter.layout_no_wrap(val_txt.clone(), UiTheme::font_mono(val_sz), trace_color);

    let mut title_sz = (w * 0.064).clamp(7.0, 8.8);
    let max_title_w = (w - val_galley.size().x - 14.0).max(20.0);
    let title_col = theme.fg_dim_color();
    let title_galley = painter.layout_no_wrap(title.to_owned(), UiTheme::font_display(title_sz), title_col);
    if title_galley.size().x > max_title_w && title_galley.size().x > 1.0 {
        title_sz = (title_sz * (max_title_w / title_galley.size().x)).clamp(6.2, title_sz);
    }

    painter.text(
        Pos2::new(rect.left() + 4.0, rect.top() + 2.5),
        Align2::LEFT_TOP,
        title,
        UiTheme::font_display(title_sz),
        title_col,
    );
    painter.text(
        Pos2::new(rect.right() - 4.0, rect.top() + 2.5),
        Align2::RIGHT_TOP,
        val_txt,
        UiTheme::font_mono(val_sz),
        trace_color,
    );
}
