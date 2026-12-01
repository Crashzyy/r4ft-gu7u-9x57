use egui::{Align2, Color32, CornerRadius, FontId, Pos2, Rect, Stroke, StrokeKind};
use glam::Vec3;
use sim_core::{EngineConfig, ExhaustTopology, InductionType, PipeNode3D, PlenumShape};

use super::camera::Camera3D;
use super::mesh::lerp_color;
use super::{CameraPreset, PipeEditTarget, Studio3DPalette, Studio3DState};

const FLOOR_Y: f32 = -0.85;
const LABEL_PADDING_PX: f32 = 4.0;
const AXIS_GIZMO_ARM_WORLD: f32 = 0.55;

/// Projected interactive 3D pipe node sphere.
#[derive(Debug, Clone)]
pub struct NodeHit {
    pub target: PipeEditTarget,
    pub idx: usize,
    pub world_pos: Vec3,
    pub screen_pos: Pos2,
    pub depth: f32,
    pub radius: f32,
    pub label: String,
    pub color: Color32,
    pub diameter_mm: f64,
    pub is_selected: bool,
    pub is_hovered: bool,
}

/// Interactive `X/Y/Z` axis arrow handle attached to the currently selected node.
#[derive(Debug, Clone, Copy)]
pub struct AxisHandleHit {
    pub axis_idx: u8,
    pub axis_dir: Vec3,
    pub screen_pos: Pos2,
    pub target: PipeEditTarget,
    pub node_idx: usize,
}

/// Interactive camera preset button inside the top-right `X/Y/Z` orientation gizmo.
#[derive(Debug, Clone, Copy)]
pub struct OrientationAxisHit {
    pub preset: CameraPreset,
    pub screen_pos: Pos2,
    pub radius: f32,
    pub label: &'static str,
}

/// Screen-space pill label participating in non-overlapping iterative relaxation.
#[derive(Debug, Clone)]
pub struct LabelItem {
    pub target: PipeEditTarget,
    pub node_idx: usize,
    pub anchor: Pos2,
    pub rect: Rect,
    pub text: String,
    pub color: Color32,
    pub is_selected: bool,
    pub is_hovered: bool,
}

/// Clickable resolved pill label hit box.
#[derive(Debug, Clone, Copy)]
pub struct LabelHit {
    pub target: PipeEditTarget,
    pub node_idx: usize,
    pub rect: Rect,
}

#[inline]
fn node_world(n: &PipeNode3D) -> Vec3 {
    Vec3::new(
        if n.x.is_finite() { n.x as f32 } else { 0.0 },
        if n.y.is_finite() { n.y as f32 } else { 0.0 },
        if n.z.is_finite() { n.z as f32 } else { 0.0 },
    )
}

/// Draws a crisp solid dashed line segment without dynamic allocations.
pub fn draw_dashed_segment(
    painter: &egui::Painter,
    a: Pos2,
    b: Pos2,
    dash_len: f32,
    gap_len: f32,
    stroke: Stroke,
) {
    if !a.is_finite() || !b.is_finite() {
        return;
    }
    let diff = b - a;
    let total = diff.length();
    if !total.is_finite() || total < 1.0 {
        return;
    }
    let dir = diff / total;
    let step = (dash_len + gap_len).max(2.0);
    let mut t = 0.0_f32;
    while t < total {
        let t_end = (t + dash_len).min(total);
        painter.line_segment([a + dir * t, a + dir * t_end], stroke);
        t += step;
    }
}

/// Collects projected screen hit positions for all visible intake and exhaust pipe nodes.
pub fn collect_pipe_node_hits(
    cam: &Camera3D,
    rect: Rect,
    config: &EngineConfig,
    state: &Studio3DState,
    palette: &Studio3DPalette,
) -> Vec<NodeHit> {
    let mut hits = Vec::with_capacity(config.intake_nodes.len() + config.exhaust_nodes.len());

    let push_list = |target: PipeEditTarget,
                     nodes: &[PipeNode3D],
                     skip_first: bool,
                     max_count: usize,
                     out: &mut Vec<NodeHit>| {
        let base_col = match target {
            PipeEditTarget::Intake => palette.accent,
            PipeEditTarget::Exhaust => palette.orange,
        };
        let active_target = state.target == target;

        for (idx, node) in nodes.iter().enumerate().take(max_count) {
            if skip_first && idx == 0 {
                continue;
            }
            let world_pos = node_world(node);
            let Some((screen_pos, depth, _)) = cam.project_3d(world_pos, rect) else {
                continue;
            };
            let is_selected = active_target && state.selected_node_idx == Some(idx);
            let is_hovered = active_target && state.hovered_node_idx == Some(idx);
            let radius = if is_selected {
                7.5
            } else if is_hovered {
                6.5
            } else if active_target {
                5.6
            } else {
                4.6
            };
            let text_label = if node.label.trim().is_empty() {
                format!("#{}", idx + 1)
            } else {
                node.label.clone()
            };

            out.push(NodeHit {
                target,
                idx,
                world_pos,
                screen_pos,
                depth,
                radius,
                label: text_label,
                color: base_col,
                diameter_mm: node.diameter_mm,
                is_selected,
                is_hovered,
            });
        }
    };

    if config.induction.plenum_shape != PlenumShape::Itb {
        push_list(
            PipeEditTarget::Intake,
            &config.intake_nodes,
            false,
            usize::MAX,
            &mut hits,
        );
    }
    let has_turbo = matches!(
        config.induction.induction_type,
        InductionType::Turbo | InductionType::TwinTurbo | InductionType::Twincharged
    );
    match config.exhaust_topology {
        ExhaustTopology::None | ExhaustTopology::Zoomies => {}
        ExhaustTopology::OpenDownpipe => {
            if !has_turbo {
                push_list(PipeEditTarget::Exhaust, &config.exhaust_nodes, false, 1, &mut hits);
            }
        }
        ExhaustTopology::SingleMerge
        | ExhaustTopology::TrueDual
        | ExhaustTopology::HPipe
        | ExhaustTopology::XPipe => {
            let skip_collector = has_turbo && config.exhaust_nodes.len() > 1;
            push_list(
                PipeEditTarget::Exhaust,
                &config.exhaust_nodes,
                skip_collector,
                usize::MAX,
                &mut hits,
            );
        }
    }

    // Back-to-front order so foreground nodes paint over occluded background nodes.
    hits.sort_by(|a, b| b.depth.total_cmp(&a.depth));
    hits
}

/// Computes the 3-axis handle positions for the currently selected node (if any).
pub fn collect_selected_axis_handles(
    cam: &Camera3D,
    rect: Rect,
    hits: &[NodeHit],
) -> Vec<AxisHandleHit> {
    let Some(sel) = hits.iter().find(|h| h.is_selected) else {
        return Vec::new();
    };

    let axes = [
        (0_u8, Vec3::X),
        (1_u8, Vec3::Y),
        (2_u8, Vec3::Z),
    ];

    let mut out = Vec::with_capacity(3);
    for (axis_idx, axis_dir) in axes {
        let tip_world = sel.world_pos + axis_dir * AXIS_GIZMO_ARM_WORLD;
        if let Some((screen_pos, _, _)) = cam.project_3d(tip_world, rect) {
            out.push(AxisHandleHit {
                axis_idx,
                axis_dir,
                screen_pos,
                target: sel.target,
                node_idx: sel.idx,
            });
        }
    }
    out
}

/// Renders node floor drop-lines, 3D pipe node spheres, and the selected node's X/Y/Z axis gizmo.
pub fn draw_node_handles_and_axis_gizmo(
    painter: &egui::Painter,
    cam: &Camera3D,
    rect: Rect,
    hits: &[NodeHit],
    axis_handles: &[AxisHandleHit],
    hovered_axis: Option<u8>,
    palette: &Studio3DPalette,
) {
    // 1. Floor reference drop-lines + node spheres (already sorted back-to-front)
    for hit in hits {
        let floor_world = Vec3::new(hit.world_pos.x, FLOOR_Y, hit.world_pos.z);
        if let Some((floor_px, _, _)) = cam.project_3d(floor_world, rect) {
            let line_col = if hit.is_selected {
                lerp_color(palette.border_soft, hit.color, 0.55)
            } else {
                palette.border_soft
            };
            draw_dashed_segment(
                painter,
                hit.screen_pos,
                floor_px,
                3.0,
                3.0,
                Stroke::new(1.0, line_col),
            );
            painter.circle_filled(floor_px, 2.0, line_col);
        }

        let fill = if hit.is_selected {
            hit.color
        } else if hit.is_hovered {
            lerp_color(palette.surface, hit.color, 0.35)
        } else {
            palette.surface
        };
        let border = if hit.is_selected || hit.is_hovered {
            palette.fg
        } else {
            hit.color
        };
        let border_w = if hit.is_selected {
            2.2
        } else if hit.is_hovered {
            1.8
        } else {
            1.5
        };

        painter.circle(
            hit.screen_pos,
            hit.radius,
            fill,
            Stroke::new(border_w, border),
        );
        let core_col = if hit.is_selected {
            palette.bg
        } else {
            hit.color
        };
        painter.circle_filled(hit.screen_pos, 2.2, core_col);
    }

    // 2. Selected node 3-axis translation gizmo on top of spheres
    if let Some(sel) = hits.iter().find(|h| h.is_selected) {
        let axis_specs = [
            (0_u8, palette.red, "X"),
            (1_u8, palette.green, "Y"),
            (2_u8, palette.accent, "Z"),
        ];

        for h in axis_handles {
            let (_, col, lbl) = axis_specs
                .iter()
                .find(|(idx, _, _)| *idx == h.axis_idx)
                .copied()
                .unwrap_or((0, palette.red, "X"));
            let is_hot = hovered_axis == Some(h.axis_idx);
            let line_w = if is_hot { 2.8 } else { 2.1 };
            let tip_r = if is_hot { 8.0 } else { 6.8 };

            painter.line_segment([sel.screen_pos, h.screen_pos], Stroke::new(line_w, col));
            painter.circle(
                h.screen_pos,
                tip_r,
                col,
                Stroke::new(if is_hot { 1.5 } else { 1.0 }, palette.fg),
            );
            painter.text(
                h.screen_pos,
                Align2::CENTER_CENTER,
                lbl,
                FontId::monospace(9.5),
                palette.bg,
            );
        }
    }
}

/// Iterative overlap-resolution solver pushing colliding pill labels gently apart
/// while keeping every pill clamped inside `bounds`.
pub fn resolve_label_layout(items: &mut [LabelItem], bounds: Rect) {
    if items.is_empty()
        || !bounds.min.is_finite()
        || !bounds.max.is_finite()
        || bounds.width() < 20.0
        || bounds.height() < 20.0
    {
        return;
    }

    // Sort highest priority first so selected/hovered labels stay closest to their anchors.
    items.sort_by(|a, b| {
        b.is_selected
            .cmp(&a.is_selected)
            .then_with(|| b.is_hovered.cmp(&a.is_hovered))
            .then_with(|| a.anchor.y.total_cmp(&b.anchor.y))
            .then_with(|| a.anchor.x.total_cmp(&b.anchor.x))
    });

    for item in items.iter_mut() {
        clamp_rect_inside(&mut item.rect, bounds);
    }

    let n = items.len();
    for _iter in 0..42 {
        let mut moved = false;
        for i in 0..n {
            for j in (i + 1)..n {
                let a = items[i].rect;
                let b = items[j].rect;

                let ox = a.right().min(b.right()) - a.left().max(b.left()) + LABEL_PADDING_PX;
                let oy = a.bottom().min(b.bottom()) - a.top().max(b.top()) + LABEL_PADDING_PX;
                if ox <= 0.0 || oy <= 0.0 {
                    continue;
                }

                moved = true;
                let ca = a.center();
                let cb = b.center();
                let dx_c = cb.x - ca.x;
                let dy_c = cb.y - ca.y;

                // Prefer vertical stacking unless horizontal gap is clearly smaller.
                let (push_x, push_y) = if oy <= ox * 1.35 {
                    let sign = if dy_c.abs() > 0.25 {
                        dy_c.signum()
                    } else {
                        1.0
                    };
                    (0.0, sign * oy)
                } else {
                    let sign = if dx_c.abs() > 0.25 {
                        dx_c.signum()
                    } else {
                        1.0
                    };
                    (sign * ox, 0.0)
                };

                let wi = if items[i].is_selected && !items[j].is_selected {
                    0.15
                } else if items[i].is_hovered && !items[j].is_hovered {
                    0.25
                } else {
                    0.50
                };
                let wj = 1.0 - wi;

                items[i].rect = items[i]
                    .rect
                    .translate(egui::vec2(-push_x * wi, -push_y * wi));
                items[j].rect = items[j]
                    .rect
                    .translate(egui::vec2(push_x * wj, push_y * wj));

                clamp_rect_inside(&mut items[i].rect, bounds);
                clamp_rect_inside(&mut items[j].rect, bounds);

                // If boundary clamping pinned both rects together, push the lower-priority one away.
                let a2 = items[i].rect;
                let b2 = items[j].rect;
                let ox2 = a2.right().min(b2.right()) - a2.left().max(b2.left()) + LABEL_PADDING_PX;
                let oy2 = a2.bottom().min(b2.bottom()) - a2.top().max(b2.top()) + LABEL_PADDING_PX;
                if ox2 > 0.0 && oy2 > 0.0 {
                    let alt_y = if a2.center().y - bounds.top() > bounds.bottom() - a2.center().y {
                        -oy2
                    } else {
                        oy2
                    };
                    items[j].rect = items[j].rect.translate(egui::vec2(0.0, alt_y));
                    clamp_rect_inside(&mut items[j].rect, bounds);
                }
            }
        }
        if !moved {
            break;
        }
    }

    // Final deterministic collision-free slot fallback for dense stacks.
    for i in 1..n {
        let overlaps_prior = |cand: Rect, placed: &[LabelItem]| -> bool {
            placed.iter().any(|p| {
                cand.expand(LABEL_PADDING_PX * 0.5)
                    .intersects(p.rect.expand(LABEL_PADDING_PX * 0.5))
            })
        };
        if !overlaps_prior(items[i].rect, &items[..i]) {
            continue;
        }
        let base = items[i].rect;
        let step_y = base.height() + LABEL_PADDING_PX;
        let step_x = base.width() + LABEL_PADDING_PX;
        'search: for ring in 1..=16 {
            let r_f = ring as f32;
            let offsets = [
                (0.0, r_f * step_y),
                (0.0, -r_f * step_y),
                (r_f * step_x, 0.0),
                (-r_f * step_x, 0.0),
                (r_f * step_x, r_f * step_y),
                (r_f * step_x, -r_f * step_y),
                (-r_f * step_x, r_f * step_y),
                (-r_f * step_x, -r_f * step_y),
            ];
            for (dx, dy) in offsets {
                let mut cand = base.translate(egui::vec2(dx, dy));
                clamp_rect_inside(&mut cand, bounds);
                if !overlaps_prior(cand, &items[..i]) {
                    items[i].rect = cand;
                    break 'search;
                }
            }
        }
    }
}

#[inline]
fn clamp_rect_inside(r: &mut Rect, bounds: Rect) {
    let w = r.width();
    let h = r.height();
    let min_x = bounds.left();
    let max_x = (bounds.right() - w).max(min_x);
    let min_y = bounds.top();
    let max_y = (bounds.bottom() - h).max(min_y);
    let nx = r.left().clamp(min_x, max_x);
    let ny = r.top().clamp(min_y, max_y);
    *r = Rect::from_min_size(egui::pos2(nx, ny), egui::vec2(w, h));
}

#[inline]
fn closest_point_on_rect(rect: Rect, p: Pos2) -> Pos2 {
    egui::pos2(
        p.x.clamp(rect.left(), rect.right()),
        p.y.clamp(rect.top(), rect.bottom()),
    )
}

/// Builds, resolves, and paints non-overlapping flat pill labels with leader lines back to 3D spheres.
pub fn draw_resolved_labels(
    painter: &egui::Painter,
    rect: Rect,
    hits: &[NodeHit],
    active_target: PipeEditTarget,
    palette: &Studio3DPalette,
) -> Vec<LabelHit> {
    if rect.width() < 120.0 || rect.height() < 90.0 {
        return Vec::new();
    }

    // Reserve top-right corner for orientation gizmo and bottom strip for dimensions.
    let label_bounds = Rect::from_min_max(
        egui::pos2(rect.left() + 6.0, rect.top() + 28.0),
        egui::pos2(rect.right() - 8.0, rect.bottom() - 28.0),
    );
    let gizmo_exclusion = Rect::from_min_size(
        egui::pos2(rect.right() - 96.0, rect.top()),
        egui::vec2(96.0, 96.0),
    );

    let font = FontId::monospace(10.0);
    let mut items = Vec::with_capacity(hits.len());

    for hit in hits {
        let is_active = hit.target == active_target;
        if !is_active && !hit.is_selected && !hit.is_hovered {
            continue;
        }
        let text = if hit.is_selected {
            format!("{} · Ø{:.0}", hit.label, hit.diameter_mm.max(1.0))
        } else {
            hit.label.clone()
        };

        let est_w = (text.chars().count() as f32 * 6.3 + 12.0).clamp(42.0, 190.0);
        let pill_h = 17.0;
        let mut center = egui::pos2(hit.screen_pos.x, hit.screen_pos.y - hit.radius - 15.0);
        let mut pill_rect = Rect::from_center_size(center, egui::vec2(est_w, pill_h));

        if pill_rect.intersects(gizmo_exclusion) {
            center.x = gizmo_exclusion.left() - est_w * 0.5 - 6.0;
            pill_rect = Rect::from_center_size(center, egui::vec2(est_w, pill_h));
        }

        items.push(LabelItem {
            target: hit.target,
            node_idx: hit.idx,
            anchor: hit.screen_pos,
            rect: pill_rect,
            text,
            color: if hit.is_selected {
                palette.fg
            } else {
                hit.color
            },
            is_selected: hit.is_selected,
            is_hovered: hit.is_hovered,
        });
    }

    resolve_label_layout(&mut items, label_bounds);

    let mut label_hits = Vec::with_capacity(items.len());
    for item in &items {
        let edge_pt = closest_point_on_rect(item.rect, item.anchor);
        let leader_col = if item.is_selected {
            item.color
        } else {
            palette.border_soft
        };
        painter.line_segment([item.anchor, edge_pt], Stroke::new(1.0, leader_col));

        let bg_fill = if item.is_selected {
            lerp_color(palette.surface, item.color, 0.20)
        } else {
            palette.surface
        };
        let border_col = if item.is_selected || item.is_hovered {
            item.color
        } else {
            palette.border_soft
        };

        painter.rect(
            item.rect,
            CornerRadius::same(2),
            bg_fill,
            Stroke::new(1.0, border_col),
            StrokeKind::Inside,
        );
        painter.text(
            item.rect.center(),
            Align2::CENTER_CENTER,
            &item.text,
            font.clone(),
            item.color,
        );

        label_hits.push(LabelHit {
            target: item.target,
            node_idx: item.node_idx,
            rect: item.rect,
        });
    }

    label_hits
}

/// Computes clickable hit regions for the top-right `X/Y/Z` orientation gizmo sorted back-to-front.
pub fn collect_orientation_gizmo_hits(rect: Rect, cam: &Camera3D) -> Vec<OrientationAxisHit> {
    if rect.width() < 120.0 || rect.height() < 120.0 {
        return Vec::new();
    }
    let center = egui::pos2(rect.right() - 48.0, rect.top() + 48.0);
    let arm_len = 23.0;
    let basis = cam.basis();

    let raw = [
        (Vec3::X, true, "X", CameraPreset::Front),
        (Vec3::Y, true, "Y", CameraPreset::Top),
        (Vec3::Z, true, "Z", CameraPreset::Side),
        (-Vec3::X, false, "-X", CameraPreset::Front),
        (-Vec3::Y, false, "-Y", CameraPreset::Top),
        (-Vec3::Z, false, "-Z", CameraPreset::Side),
    ];

    let mut entries: Vec<(f32, OrientationAxisHit)> = raw
        .iter()
        .map(|&(dir, positive, label, preset)| {
            let sx = dir.dot(basis.right) * arm_len;
            let sy = -dir.dot(basis.up) * arm_len;
            (
                dir.dot(basis.forward),
                OrientationAxisHit {
                    preset,
                    screen_pos: egui::pos2(center.x + sx, center.y + sy),
                    radius: if positive { 10.5 } else { 8.5 },
                    label,
                },
            )
        })
        .collect();
    entries.push((
        0.0,
        OrientationAxisHit {
            preset: CameraPreset::Iso,
            screen_pos: center,
            radius: 8.0,
            label: "ISO",
        },
    ));
    entries.sort_by(|a, b| b.0.total_cmp(&a.0));

    entries.into_iter().map(|(_, h)| h).collect()
}

/// Draws the always-on-top `X/Y/Z` 3D orientation gizmo in the top-right corner of `rect`.
///
/// - `+X`: Red (`palette.red`), snaps to `Front`
/// - `+Y`: Green (`palette.green`), snaps to `Top`
/// - `+Z`: Blue/Accent (`palette.accent`), snaps to `Side`
/// - Negative tails (`-X`, `-Y`, `-Z`): dashed tails
/// - Center hub: snaps to `Iso`
pub fn draw_orientation_gizmo(
    painter: &egui::Painter,
    rect: Rect,
    cam: &Camera3D,
    palette: &Studio3DPalette,
    hovered_preset: Option<CameraPreset>,
) -> Vec<OrientationAxisHit> {
    if rect.width() < 120.0 || rect.height() < 120.0 {
        return Vec::new();
    }

    let center = egui::pos2(rect.right() - 48.0, rect.top() + 48.0);
    let badge_r = 35.0;

    painter.circle(
        center,
        badge_r,
        palette.surface,
        Stroke::new(1.0, palette.border_soft),
    );

    let hits = collect_orientation_gizmo_hits(rect, cam);
    for h in &hits {
        match h.label {
            "X" | "Y" | "Z" => {
                let color = match h.label {
                    "X" => palette.red,
                    "Y" => palette.green,
                    _ => palette.accent,
                };
                let is_hot = hovered_preset == Some(h.preset);
                painter.line_segment(
                    [center, h.screen_pos],
                    Stroke::new(if is_hot { 2.6 } else { 2.0 }, color),
                );
                let r = if is_hot { 8.0 } else { 7.0 };
                painter.circle(
                    h.screen_pos,
                    r,
                    color,
                    Stroke::new(1.0, if is_hot { palette.fg } else { palette.bg }),
                );
                painter.text(
                    h.screen_pos,
                    Align2::CENTER_CENTER,
                    h.label,
                    FontId::monospace(9.5),
                    palette.bg,
                );
            }
            "-X" | "-Y" | "-Z" => {
                let color = match h.label {
                    "-X" => palette.red,
                    "-Y" => palette.green,
                    _ => palette.accent,
                };
                let tail_col = lerp_color(palette.border_soft, color, 0.45);
                draw_dashed_segment(
                    painter,
                    center,
                    h.screen_pos,
                    3.0,
                    2.5,
                    Stroke::new(1.2, tail_col),
                );
                painter.circle(
                    h.screen_pos,
                    4.2,
                    palette.bg,
                    Stroke::new(1.2, tail_col),
                );
            }
            _ => {
                let iso_hot = hovered_preset == Some(CameraPreset::Iso);
                painter.circle(
                    center,
                    if iso_hot { 5.2 } else { 4.2 },
                    palette.bg,
                    Stroke::new(1.2, if iso_hot { palette.fg } else { palette.fg_dim }),
                );
            }
        }
    }

    hits
}
