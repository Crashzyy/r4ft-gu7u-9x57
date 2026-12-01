pub mod camera;
pub mod gizmo;
pub mod mesh;

use egui::{Align2, Color32, CornerRadius, CursorIcon, FontId, Pos2, Rect, Stroke, StrokeKind};
use glam::Vec3;
use sim_core::fluid::pipe_mesh::PipeMesh3DTo1D;
use sim_core::{EngineConfig, ExhaustTopology, InductionType, PipeNode3D, PlenumShape};

use camera::Camera3D;

/// Active pipe path selected for editing in the 3D viewport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PipeEditTarget {
    Intake,
    Exhaust,
}

/// Canonical 3D studio camera presets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraPreset {
    Iso,
    Front,
    Side,
    Top,
}

/// Flat CAD color palette passed from the active UI theme (`DESIGN.md`: zero gradients).
#[derive(Debug, Clone, Copy)]
pub struct Studio3DPalette {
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

impl Default for Studio3DPalette {
    /// Defaults to `FLAT DARK` tokens from `DESIGN.md`.
    fn default() -> Self {
        Self {
            bg: Color32::from_rgb(0x0B, 0x0C, 0x0F),
            surface: Color32::from_rgb(0x12, 0x14, 0x19),
            border: Color32::from_rgb(0x23, 0x27, 0x30),
            border_soft: Color32::from_rgb(0x32, 0x38, 0x46),
            fg: Color32::from_rgb(0xF1, 0xF3, 0xF5),
            fg_dim: Color32::from_rgb(0x8A, 0x91, 0x9E),
            accent: Color32::from_rgb(0x4C, 0xC2, 0xFF),
            orange: Color32::from_rgb(0xE8, 0x9B, 0x3C),
            green: Color32::from_rgb(0x30, 0xB8, 0x78),
            red: Color32::from_rgb(0xE5, 0x48, 0x4D),
            pink: Color32::from_rgb(0xE8, 0x7E, 0xB0),
        }
    }
}

/// Persistent 3D viewport camera and node-selection state.
#[derive(Debug, Clone)]
pub struct Studio3DState {
    pub yaw: f32,
    pub pitch: f32,
    pub zoom: f32,
    pub pan_x: f32,
    pub pan_y: f32,
    pub target: PipeEditTarget,
    pub selected_node_idx: Option<usize>,
    pub hovered_node_idx: Option<usize>,
    pub camera_preset: CameraPreset,
    pub drag_active: bool,
}

impl Default for Studio3DState {
    fn default() -> Self {
        let (yaw, pitch) = Camera3D::preset_angles(CameraPreset::Iso);
        Self {
            yaw,
            pitch,
            zoom: 1.0,
            pan_x: 0.0,
            pan_y: 0.0,
            target: PipeEditTarget::Exhaust,
            selected_node_idx: None,
            hovered_node_idx: None,
            camera_preset: CameraPreset::Iso,
            drag_active: false,
        }
    }
}

impl Studio3DState {
    /// Snaps camera orientation to one of the 4 canonical CAD presets (`Iso`, `Front`, `Side`, `Top`).
    pub fn apply_preset(&mut self, preset: CameraPreset) {
        let (yaw, pitch) = Camera3D::preset_angles(preset);
        self.yaw = yaw;
        self.pitch = pitch;
        self.pan_x = 0.0;
        self.pan_y = 0.0;
        self.camera_preset = preset;
    }

    /// Resets camera angle, zoom, pan, and transient drag/hover state to `Iso` defaults.
    pub fn reset(&mut self) {
        self.apply_preset(CameraPreset::Iso);
        self.zoom = 1.0;
        self.hovered_node_idx = None;
        self.drag_active = false;
    }
}

/// Frame interaction summary returned by `draw_studio_3d_viewport`.
#[derive(Debug, Clone, Copy, Default)]
pub struct Studio3DOutput {
    pub modified: bool,
    pub drag_finished: bool,
    pub selected_changed: Option<(PipeEditTarget, usize)>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum DragMode {
    Idle,
    NodeFree {
        target: PipeEditTarget,
        idx: usize,
    },
    NodeAxis {
        target: PipeEditTarget,
        idx: usize,
        axis_dir: Vec3,
    },
    Orbit,
    Pan,
}

#[derive(Debug, Clone)]
struct Studio3DSession {
    mode: DragMode,
    last_label_hits: Vec<gizmo::LabelHit>,
}

impl Default for Studio3DSession {
    fn default() -> Self {
        Self {
            mode: DragMode::Idle,
            last_label_hits: Vec::new(),
        }
    }
}

/// Renders the interactive lightweight 3D CAD engine & pipe studio inside `rect`.
pub fn draw_studio_3d_viewport(
    ui: &mut egui::Ui,
    rect: egui::Rect,
    state: &mut Studio3DState,
    config: &mut EngineConfig,
    palette: &Studio3DPalette,
) -> Studio3DOutput {
    let mut output = Studio3DOutput::default();
    if !rect.min.is_finite() || !rect.max.is_finite() || rect.width() < 8.0 || rect.height() < 8.0 {
        state.drag_active = false;
        state.hovered_node_idx = None;
        return output;
    }

    sanitize_state(state);

    let vp_id = ui.scope_id().with("studio_3d_viewport");
    let response = ui.interact(rect, vp_id, egui::Sense::click_and_drag());
    let session_id = ui.scope_id().with("studio_3d_session_v1");
    let mut session = ui
        .ctx()
        .data(|d| d.get_temp::<Studio3DSession>(session_id))
        .unwrap_or_default();

    // Hit-test geometry from the pre-interaction camera state so clicks match what was visible.
    let pre_cam = Camera3D::from_state(state);
    let pre_hits = gizmo::collect_pipe_node_hits(&pre_cam, rect, config, state, palette);
    let pre_axis_handles = gizmo::collect_selected_axis_handles(&pre_cam, rect, &pre_hits);
    let pre_orient_hits = gizmo::collect_orientation_gizmo_hits(rect, &pre_cam);

    let (
        pointer_pos,
        primary_pressed,
        primary_down,
        secondary_pressed,
        secondary_down,
        middle_pressed,
        middle_down,
        delta,
        shift_held,
        scroll_y,
    ) = ui.input(|i| {
        (
            i.pointer.interact_pos().or(i.pointer.hover_pos()),
            i.pointer.primary_pressed(),
            i.pointer.primary_down(),
            i.pointer.secondary_pressed(),
            i.pointer.secondary_down(),
            i.pointer.button_pressed(egui::PointerButton::Middle),
            i.pointer.button_down(egui::PointerButton::Middle),
            i.pointer.delta(),
            i.modifiers.shift,
            i.smooth_scroll_delta.y,
        )
    });

    if response.hovered() && scroll_y.abs() > 0.01 {
        Camera3D::apply_zoom_scroll(state, scroll_y);
    }

    let can_start_in_vp = response.hovered() || response.is_pointer_button_down_on();
    let mut started_this_frame = false;
    if primary_pressed
        && can_start_in_vp
        && let Some(pos) = pointer_pos
        && rect.contains(pos)
    {
        started_this_frame = true;
        if let Some(oh) = hit_test_orientation_gizmo(pos, &pre_orient_hits) {
            state.apply_preset(oh.preset);
            session.mode = DragMode::Idle;
            state.drag_active = false;
        } else if let Some(ax) = hit_test_axis_handles(pos, &pre_axis_handles) {
            session.mode = DragMode::NodeAxis {
                target: ax.target,
                idx: ax.node_idx,
                axis_dir: ax.axis_dir,
            };
            state.drag_active = true;
        } else if let Some(nh) = hit_test_node(pos, &pre_hits) {
            if state.target != nh.target || state.selected_node_idx != Some(nh.idx) {
                state.target = nh.target;
                state.selected_node_idx = Some(nh.idx);
                output.selected_changed = Some((nh.target, nh.idx));
            }
            session.mode = DragMode::NodeFree {
                target: nh.target,
                idx: nh.idx,
            };
            state.drag_active = true;
        } else if let Some(lh) = hit_test_labels(pos, &session.last_label_hits) {
            if state.target != lh.target || state.selected_node_idx != Some(lh.node_idx) {
                state.target = lh.target;
                state.selected_node_idx = Some(lh.node_idx);
                output.selected_changed = Some((lh.target, lh.node_idx));
            }
            session.mode = DragMode::NodeFree {
                target: lh.target,
                idx: lh.node_idx,
            };
            state.drag_active = true;
        } else {
            session.mode = if shift_held {
                DragMode::Pan
            } else {
                DragMode::Orbit
            };
            state.drag_active = false;
        }
    } else if (secondary_pressed || middle_pressed) && can_start_in_vp {
        started_this_frame = true;
        session.mode = if middle_pressed && shift_held {
            DragMode::Pan
        } else {
            DragMode::Orbit
        };
        state.drag_active = false;
    }

    if !started_this_frame && delta != egui::Vec2::ZERO {
        match session.mode {
            DragMode::NodeFree { target, idx } => {
                if let Some(node) = node_mut(config, target, idx) {
                    let world = Vec3::new(node.x as f32, node.y as f32, node.z as f32);
                    let d_world = pre_cam.drag_node_delta(world, delta.x, delta.y, rect);
                    if apply_world_delta_to_node(node, d_world) {
                        output.modified = true;
                    }
                }
                state.drag_active = true;
            }
            DragMode::NodeAxis {
                target,
                idx,
                axis_dir,
            } => {
                if let Some(node) = node_mut(config, target, idx) {
                    let world = Vec3::new(node.x as f32, node.y as f32, node.z as f32);
                    let t = pre_cam.drag_node_axis_delta(world, axis_dir, delta.x, delta.y, rect);
                    if apply_world_delta_to_node(node, axis_dir * t) {
                        output.modified = true;
                    }
                }
                state.drag_active = true;
            }
            DragMode::Orbit => {
                Camera3D::apply_orbit_delta(state, delta.x, delta.y);
            }
            DragMode::Pan => {
                Camera3D::apply_pan_delta(state, delta.x, delta.y, rect);
            }
            DragMode::Idle => {}
        }
    }

    let any_button_down = primary_down || secondary_down || middle_down;
    if !any_button_down {
        if matches!(
            session.mode,
            DragMode::NodeFree { .. } | DragMode::NodeAxis { .. }
        ) {
            output.drag_finished = true;
        }
        session.mode = DragMode::Idle;
        state.drag_active = false;
    }

    // Hover state & cursor feedback
    let mut hovered_axis: Option<u8> = None;
    let mut hovered_orient: Option<CameraPreset> = None;
    if session.mode == DragMode::Idle && response.hovered() {
        if let Some(pos) = pointer_pos
            && rect.contains(pos)
        {
            if let Some(oh) = hit_test_orientation_gizmo(pos, &pre_orient_hits) {
                hovered_orient = Some(oh.preset);
                state.hovered_node_idx = None;
                ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
            } else if let Some(ax) = hit_test_axis_handles(pos, &pre_axis_handles) {
                hovered_axis = Some(ax.axis_idx);
                state.hovered_node_idx = None;
                ui.ctx().set_cursor_icon(CursorIcon::Grab);
            } else if let Some(nh) = hit_test_node(pos, &pre_hits) {
                state.hovered_node_idx = (nh.target == state.target).then_some(nh.idx);
                ui.ctx().set_cursor_icon(CursorIcon::Grab);
            } else if let Some(lh) = hit_test_labels(pos, &session.last_label_hits) {
                state.hovered_node_idx = (lh.target == state.target).then_some(lh.node_idx);
                ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
            } else {
                state.hovered_node_idx = None;
            }
        } else {
            state.hovered_node_idx = None;
        }
    } else if matches!(
        session.mode,
        DragMode::NodeFree { .. } | DragMode::NodeAxis { .. }
    ) {
        ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
        if let DragMode::NodeAxis { axis_dir, .. } = session.mode {
            hovered_axis = if axis_dir.x > 0.5 {
                Some(0)
            } else if axis_dir.y > 0.5 {
                Some(1)
            } else {
                Some(2)
            };
        }
    } else if matches!(session.mode, DragMode::Orbit | DragMode::Pan) {
        ui.ctx().set_cursor_icon(CursorIcon::AllScroll);
        state.hovered_node_idx = None;
    } else {
        state.hovered_node_idx = None;
    }

    // Clamp selected_node_idx if nodes were deleted externally
    let active_len = match state.target {
        PipeEditTarget::Intake => config.intake_nodes.len(),
        PipeEditTarget::Exhaust => config.exhaust_nodes.len(),
    };
    if let Some(sel) = state.selected_node_idx
        && sel >= active_len
    {
        state.selected_node_idx = None;
    }

    // Build & render 3D scene using post-interaction state (zero lag)
    let cam = Camera3D::from_state(state);
    let painter = ui.painter_at(rect);

    // Strict No-Gradient Rule: solid matte background + crisp 1px border
    painter.rect_filled(rect, CornerRadius::ZERO, palette.bg);
    painter.rect_stroke(
        rect,
        CornerRadius::ZERO,
        Stroke::new(1.0, palette.border),
        StrokeKind::Inside,
    );

    let mut scene_items = Vec::with_capacity(512);
    mesh::build_scene_mesh(&mut scene_items, &cam, rect, config, palette);
    mesh::sort_render_items_back_to_front(&mut scene_items);
    mesh::emit_render_items(&painter, &scene_items);

    let hits = gizmo::collect_pipe_node_hits(&cam, rect, config, state, palette);
    let axis_handles = gizmo::collect_selected_axis_handles(&cam, rect, &hits);
    gizmo::draw_node_handles_and_axis_gizmo(
        &painter,
        &cam,
        rect,
        &hits,
        &axis_handles,
        hovered_axis,
        palette,
    );

    let label_hits = gizmo::draw_resolved_labels(&painter, rect, &hits, state.target, palette);
    session.last_label_hits = label_hits;

    draw_hud_overlay(&painter, rect, state, config, palette);

    // Always-on-top X/Y/Z orientation gizmo drawn last
    let _ = gizmo::draw_orientation_gizmo(&painter, rect, &cam, palette, hovered_orient);

    ui.ctx().data_mut(|d| d.insert_temp(session_id, session));
    output
}

fn sanitize_state(state: &mut Studio3DState) {
    if !state.yaw.is_finite() || !state.pitch.is_finite() {
        let (yaw, pitch) = Camera3D::preset_angles(state.camera_preset);
        state.yaw = yaw;
        state.pitch = pitch;
    }
    if !state.zoom.is_finite() {
        state.zoom = 1.0;
    } else {
        state.zoom = state.zoom.clamp(camera::MIN_ZOOM, camera::MAX_ZOOM);
    }
    if !state.pan_x.is_finite() {
        state.pan_x = 0.0;
    }
    if !state.pan_y.is_finite() {
        state.pan_y = 0.0;
    }
}

#[inline]
fn node_mut(
    config: &mut EngineConfig,
    target: PipeEditTarget,
    idx: usize,
) -> Option<&mut PipeNode3D> {
    match target {
        PipeEditTarget::Intake => config.intake_nodes.get_mut(idx),
        PipeEditTarget::Exhaust => config.exhaust_nodes.get_mut(idx),
    }
}

fn apply_world_delta_to_node(node: &mut PipeNode3D, delta: Vec3) -> bool {
    if !delta.is_finite() || delta.length_squared() <= 1e-10 {
        return false;
    }
    let nx = (node.x + delta.x as f64).clamp(-3.8, 4.2);
    let ny = (node.y + delta.y as f64).clamp(-1.5, 2.5);
    let nz = (node.z + delta.z as f64).clamp(-2.8, 2.8);
    if !nx.is_finite() || !ny.is_finite() || !nz.is_finite() {
        return false;
    }
    let changed = (nx - node.x).abs() > 1e-7
        || (ny - node.y).abs() > 1e-7
        || (nz - node.z).abs() > 1e-7;
    node.x = nx;
    node.y = ny;
    node.z = nz;
    changed
}

fn hit_test_node(pos: Pos2, hits: &[gizmo::NodeHit]) -> Option<&gizmo::NodeHit> {
    // Hits are sorted back-to-front; iterate in reverse so foreground nodes win.
    let mut best: Option<(&gizmo::NodeHit, f32)> = None;
    for h in hits.iter().rev() {
        let d = (pos - h.screen_pos).length();
        let max_r = (h.radius + 9.0).max(15.0);
        if d <= max_r && best.is_none_or(|(_, bd)| d < bd) {
            best = Some((h, d));
        }
    }
    best.map(|(h, _)| h)
}

fn hit_test_axis_handles(pos: Pos2, handles: &[gizmo::AxisHandleHit]) -> Option<gizmo::AxisHandleHit> {
    let mut best: Option<(gizmo::AxisHandleHit, f32)> = None;
    for &h in handles {
        let d = (pos - h.screen_pos).length();
        if d <= 14.0 && best.is_none_or(|(_, bd)| d < bd) {
            best = Some((h, d));
        }
    }
    best.map(|(h, _)| h)
}

fn hit_test_labels(pos: Pos2, labels: &[gizmo::LabelHit]) -> Option<gizmo::LabelHit> {
    labels
        .iter()
        .find(|l| l.rect.expand(2.0).contains(pos))
        .copied()
}

fn hit_test_orientation_gizmo(
    pos: Pos2,
    hits: &[gizmo::OrientationAxisHit],
) -> Option<gizmo::OrientationAxisHit> {
    // Check closer axes (tail of back-to-front list) first, then center hub
    let mut best: Option<(gizmo::OrientationAxisHit, f32)> = None;
    for &h in hits.iter().rev() {
        let d = (pos - h.screen_pos).length();
        if d <= h.radius && best.is_none_or(|(_, bd)| d < bd) {
            best = Some((h, d));
        }
    }
    best.map(|(h, _)| h)
}

fn draw_hud_overlay(
    painter: &egui::Painter,
    rect: Rect,
    state: &Studio3DState,
    config: &EngineConfig,
    palette: &Studio3DPalette,
) {
    if rect.width() < 260.0 || rect.height() < 150.0 {
        return;
    }

    let preset_lbl = match state.camera_preset {
        CameraPreset::Iso => "ISO",
        CameraPreset::Front => "FRONT",
        CameraPreset::Side => "SIDE",
        CameraPreset::Top => "TOP",
    };
    let (target_lbl, target_col) = match state.target {
        PipeEditTarget::Intake => ("INTAKE", palette.accent),
        PipeEditTarget::Exhaust => ("EXHAUST", palette.orange),
    };

    let top_text = format!(
        "3D CAD · {} · {} · {:.0}%",
        target_lbl,
        preset_lbl,
        state.zoom * 100.0
    );
    let top_w = (top_text.chars().count() as f32 * 6.5 + 16.0).min(rect.width() - 120.0);
    let top_rect = Rect::from_min_size(
        egui::pos2(rect.left() + 8.0, rect.top() + 8.0),
        egui::vec2(top_w.max(90.0), 20.0),
    );
    painter.rect(
        top_rect,
        CornerRadius::same(2),
        palette.surface,
        Stroke::new(1.0, palette.border_soft),
        StrokeKind::Inside,
    );
    painter.circle_filled(
        egui::pos2(top_rect.left() + 9.0, top_rect.center().y),
        3.2,
        target_col,
    );
    painter.text(
        egui::pos2(top_rect.left() + 17.0, top_rect.center().y),
        Align2::LEFT_CENTER,
        top_text,
        FontId::monospace(10.0),
        palette.fg,
    );

    // Forced-induction exhaust warning pill when Turbo has no exhaust flow
    let has_turbo = matches!(
        config.induction.induction_type,
        InductionType::Turbo | InductionType::TwinTurbo | InductionType::Twincharged
    );
    if has_turbo
        && matches!(
            config.exhaust_topology,
            ExhaustTopology::None | ExhaustTopology::Zoomies
        )
    {
        let warn_rect = Rect::from_min_size(
            egui::pos2(rect.left() + 8.0, top_rect.bottom() + 6.0),
            egui::vec2((rect.width() - 120.0).min(245.0), 20.0),
        );
        painter.rect(
            warn_rect,
            CornerRadius::same(2),
            palette.surface,
            Stroke::new(1.0, palette.red),
            StrokeKind::Inside,
        );
        painter.text(
            egui::pos2(warn_rect.left() + 8.0, warn_rect.center().y),
            Align2::LEFT_CENTER,
            "TURBO 0 PSI: NO EXHAUST FLOW",
            FontId::monospace(10.0),
            palette.red,
        );
    }

    // Bottom 3D -> 1D FVM dimension readout strip
    let parallel_ex = if matches!(
        config.exhaust_topology,
        ExhaustTopology::TrueDual | ExhaustTopology::HPipe | ExhaustTopology::XPipe
    ) {
        2
    } else {
        1
    };
    let parallel_in = if config.induction.plenum_shape == PlenumShape::DualPlane {
        2
    } else {
        1
    };
    let ex_metrics = PipeMesh3DTo1D::analyze(&config.exhaust_nodes, 400.0, parallel_ex);
    let in_metrics = PipeMesh3DTo1D::analyze(&config.intake_nodes, 360.0, parallel_in);

    let bot_rect = Rect::from_min_max(
        egui::pos2(rect.left() + 8.0, rect.bottom() - 26.0),
        egui::pos2(rect.right() - 8.0, rect.bottom() - 6.0),
    );
    painter.rect(
        bot_rect,
        CornerRadius::same(2),
        palette.surface,
        Stroke::new(1.0, palette.border),
        StrokeKind::Inside,
    );
    let bot_txt = if bot_rect.width() >= 580.0 {
        format!(
            "EXH: {:.0}mm · {:.1}L · {} CELLS   |   IN: {:.0}mm · RAM {:.0} RPM   |   DRAG NODE / RMB ORBIT / SCROLL ZOOM",
            ex_metrics.total_length_mm,
            ex_metrics.internal_volume_liters,
            ex_metrics.cell_count_1d,
            in_metrics.total_length_mm + config.induction.runner_len_mm,
            in_metrics.helmholtz_ram_rpm,
        )
    } else {
        format!(
            "EXH: {:.0}mm · {:.1}L · {}C  |  IN: {:.0}mm · RAM {:.0}",
            ex_metrics.total_length_mm,
            ex_metrics.internal_volume_liters,
            ex_metrics.cell_count_1d,
            in_metrics.total_length_mm + config.induction.runner_len_mm,
            in_metrics.helmholtz_ram_rpm,
        )
    };
    painter.text(
        egui::pos2(bot_rect.left() + 8.0, bot_rect.center().y),
        Align2::LEFT_CENTER,
        bot_txt,
        FontId::monospace(9.5),
        palette.fg_dim,
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn test_rect() -> Rect {
        Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(960.0, 640.0))
    }

    fn drain_textures(ctx: &egui::Context, out: &mut egui::FullOutput) {
        out.textures_delta.clear();
        ctx.tex_manager().write().take_delta().clear();
    }

    fn assert_shape_finite(shape: &egui::Shape) {
        match shape {
            egui::Shape::Noop => {}
            egui::Shape::Vec(list) => {
                for s in list {
                    assert_shape_finite(s);
                }
            }
            egui::Shape::Circle(c) => {
                assert!(c.center.x.is_finite() && c.center.y.is_finite());
                assert!(c.radius.is_finite());
            }
            egui::Shape::LineSegment { points, .. } => {
                assert!(points[0].x.is_finite() && points[0].y.is_finite());
                assert!(points[1].x.is_finite() && points[1].y.is_finite());
            }
            egui::Shape::Path(p) => {
                for pt in &p.points {
                    assert!(pt.x.is_finite() && pt.y.is_finite());
                }
            }
            egui::Shape::Rect(r) => {
                assert!(r.rect.min.is_finite() && r.rect.max.is_finite());
            }
            egui::Shape::Text(t) => {
                assert!(t.pos.x.is_finite() && t.pos.y.is_finite());
            }
            egui::Shape::Mesh(m) => {
                for v in &m.vertices {
                    assert!(v.pos.x.is_finite() && v.pos.y.is_finite());
                }
            }
            _ => {}
        }
    }

    fn assert_output_finite(out: &egui::FullOutput) {
        assert!(!out.shapes.is_empty(), "3D viewport must emit paint shapes");
        for clipped in &out.shapes {
            assert!(clipped.clip_rect.min.is_finite() && clipped.clip_rect.max.is_finite());
            assert_shape_finite(&clipped.shape);
        }
    }

    fn assets_engines_dir() -> PathBuf {
        let candidates = [
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/engines"),
            PathBuf::from("/home/yudhaa_/engine-sim/assets/engines"),
        ];
        candidates
            .into_iter()
            .find(|p| p.exists())
            .expect("assets/engines directory must exist")
    }

    #[test]
    fn camera_basis_is_orthonormal_and_right_handed() {
        for preset in [
            CameraPreset::Iso,
            CameraPreset::Front,
            CameraPreset::Side,
            CameraPreset::Top,
        ] {
            let mut st = Studio3DState::default();
            st.apply_preset(preset);
            let cam = Camera3D::from_state(&st);
            let b = cam.basis();

            assert!((b.right.length() - 1.0).abs() < 1e-5);
            assert!((b.up.length() - 1.0).abs() < 1e-5);
            assert!((b.forward.length() - 1.0).abs() < 1e-5);
            assert!(b.right.dot(b.up).abs() < 1e-5);
            assert!(b.right.dot(b.forward).abs() < 1e-5);
            assert!(b.up.dot(b.forward).abs() < 1e-5);
            assert!((b.right.cross(b.up) - b.forward).length() < 1e-5);
        }
    }

    #[test]
    fn project_3d_clips_behind_camera_without_nan_or_inf() {
        let rect = test_rect();
        let st = Studio3DState::default();
        let cam = Camera3D::from_state(&st);
        let b = cam.basis();

        // Point directly behind the near plane (denom <= 0.05) must clip to None
        let behind = cam.target - b.forward * (cam.cam_dist + 0.25);
        assert!(cam.project_3d(behind, rect).is_none());

        let exact_cutoff = cam.target - b.forward * (cam.cam_dist - 0.04);
        assert!(cam.project_3d(exact_cutoff, rect).is_none());

        let nan_pt = Vec3::new(f32::NAN, 0.0, 0.0);
        assert!(cam.project_3d(nan_pt, rect).is_none());
        assert_eq!(cam.drag_node_delta(behind, 10.0, -5.0, rect), Vec3::ZERO);
        assert_eq!(cam.drag_node_delta(Vec3::ZERO, f32::NAN, 5.0, rect), Vec3::ZERO);
    }

    #[test]
    fn drag_node_delta_has_zero_pointer_drift_across_all_angles_and_zooms() {
        let rect = test_rect();
        let angles = [
            Camera3D::preset_angles(CameraPreset::Iso),
            Camera3D::preset_angles(CameraPreset::Front),
            Camera3D::preset_angles(CameraPreset::Side),
            Camera3D::preset_angles(CameraPreset::Top),
            (-1.23, 0.72),
            (2.41, -0.44),
            (0.85, 1.15),
        ];
        let zooms = [0.35_f32, 1.0, 2.35, 4.0];
        let test_nodes = [
            Vec3::new(0.86, -0.42, 0.0),
            Vec3::new(-1.25, 0.68, 0.58),
            Vec3::new(2.52, -0.32, -0.35),
        ];

        for &(yaw, pitch) in &angles {
            for &zoom in &zooms {
                let st = Studio3DState {
                    yaw,
                    pitch,
                    zoom,
                    pan_x: 37.5,
                    pan_y: -22.0,
                    ..Default::default()
                };
                let cam = Camera3D::from_state(&st);
                let b = cam.basis();

                for &node in &test_nodes {
                    let (p0, z0, scale0) = cam
                        .project_3d(node, rect)
                        .expect("node must project cleanly");
                    let dx = 43.25_f32;
                    let dy = -29.75_f32;

                    let d_world = cam.drag_node_delta(node, dx, dy, rect);
                    assert!(d_world.is_finite());
                    // Strictly orthogonal to camera forward axis -> depth invariant
                    assert!(d_world.dot(b.forward).abs() < 1e-5);

                    let moved = node + d_world;
                    let (p1, z1, scale1) = cam
                        .project_3d(moved, rect)
                        .expect("moved node must project cleanly");

                    assert!(
                        (p1.x - (p0.x + dx)).abs() < 1e-3,
                        "X drift at yaw={yaw} pitch={pitch} zoom={zoom}: got {}, expected {}",
                        p1.x,
                        p0.x + dx
                    );
                    assert!(
                        (p1.y - (p0.y + dy)).abs() < 1e-3,
                        "Y drift at yaw={yaw} pitch={pitch} zoom={zoom}: got {}, expected {}",
                        p1.y,
                        p0.y + dy
                    );
                    assert!((z1 - z0).abs() < 1e-4);
                    assert!((scale1 - scale0).abs() < 1e-4);
                }
            }
        }
    }

    #[test]
    fn backface_culling_and_painters_sort_are_strict() {
        let rect = test_rect();
        for preset in [
            CameraPreset::Iso,
            CameraPreset::Front,
            CameraPreset::Side,
            CameraPreset::Top,
        ] {
            let mut st = Studio3DState::default();
            st.apply_preset(preset);
            let cam = Camera3D::from_state(&st);

            let mut items = Vec::new();
            mesh::push_oriented_box(
                &mut items,
                &cam,
                rect,
                Vec3::new(0.2, 0.1, -0.1),
                Vec3::new(1.0, 0.8, 1.2),
                0.0,
                Color32::GRAY,
                Color32::WHITE,
            );
            // A convex cube viewed from outside always exposes between 1 and 3 front faces.
            assert!(
                (1..=3).contains(&items.len()),
                "expected 1..=3 culled faces for {preset:?}, got {}",
                items.len()
            );

            // Verify every surviving face has positive screen-space signed area
            for item in &items {
                if let mesh::RenderGeom::Poly { pts, .. } = item.geom {
                    assert!(mesh::signed_screen_area_2d(pts[0], pts[1], pts[2]) > 0.0);
                }
            }

            // Add a distant box and verify back-to-front ordering
            mesh::push_oriented_box(
                &mut items,
                &cam,
                rect,
                Vec3::new(2.0, -0.4, 0.9),
                Vec3::new(0.5, 0.5, 0.5),
                0.3,
                Color32::RED,
                Color32::WHITE,
            );
            mesh::sort_render_items_back_to_front(&mut items);
            for w in items.windows(2) {
                assert!(w[0].depth >= w[1].depth);
            }
        }
    }

    #[test]
    fn resolve_label_layout_removes_all_overlaps_inside_bounds() {
        let bounds = Rect::from_min_size(egui::pos2(10.0, 30.0), egui::vec2(780.0, 520.0));
        let mut labels: Vec<gizmo::LabelItem> = (0..10)
            .map(|i| gizmo::LabelItem {
                target: PipeEditTarget::Exhaust,
                node_idx: i,
                anchor: egui::pos2(220.0, 200.0),
                rect: Rect::from_center_size(egui::pos2(220.0, 180.0), egui::vec2(96.0, 18.0)),
                text: format!("Node {i}"),
                color: Color32::WHITE,
                is_selected: i == 0,
                is_hovered: i == 1,
            })
            .collect();

        gizmo::resolve_label_layout(&mut labels, bounds);

        for (i, a) in labels.iter().enumerate() {
            assert!(
                bounds.contains_rect(a.rect),
                "label {i} escaped bounds: {:?}",
                a.rect
            );
            for (j, b) in labels.iter().enumerate().skip(i + 1) {
                assert!(
                    !a.rect.intersects(b.rect),
                    "labels {i} and {j} still overlap: {:?} vs {:?}",
                    a.rect,
                    b.rect
                );
            }
        }
    }

    #[test]
    fn headless_viewport_renders_required_presets_and_interactions() {
        let dir = assets_engines_dir();
        let presets = [
            "moto_155_sohc_vva.json",
            "moto_250_single_dohc.json",
            "car_v8_twinturbo_dct.json",
            "car_v8_xpipe.json",
            "car_rotary_2rotor.json",
            "car_60cyl_stress.json",
            "car_boxer_ej25_turbo.json",
            "moto_1000_i4_superbike.json",
        ];

        let ctx = egui::Context::default();
        let rect = test_rect();
        let palette = Studio3DPalette::default();

        for file in presets {
            let raw = std::fs::read_to_string(dir.join(file))
                .unwrap_or_else(|e| panic!("failed reading {file}: {e}"));
            let mut cfg = EngineConfig::from_json_str(&raw)
                .unwrap_or_else(|e| panic!("failed parsing {file}: {e}"));

            let mut state = Studio3DState {
                selected_node_idx: Some(0),
                ..Default::default()
            };

            for cam_preset in [
                CameraPreset::Iso,
                CameraPreset::Front,
                CameraPreset::Side,
                CameraPreset::Top,
            ] {
                state.apply_preset(cam_preset);
                let mut out_shapes = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(rect),
                        ..Default::default()
                    },
                    |ui| {
                        let res = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                        assert!(!res.modified);
                    },
                );
                assert_output_finite(&out_shapes);
                drain_textures(&ctx, &mut out_shapes);
            }

            // Also verify Radial layout + Turbo blocked warning path
            if file == "car_v8_twinturbo_dct.json" {
                cfg.layout = sim_core::EngineLayout::Radial;
                cfg.exhaust_topology = ExhaustTopology::Zoomies;
                let mut out_shapes = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(rect),
                        ..Default::default()
                    },
                    |ui| {
                        let _ = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                    },
                );
                assert_output_finite(&out_shapes);
                drain_textures(&ctx, &mut out_shapes);
            }
        }

        // Verify simulated pointer drag on an exhaust node + release fires modified & drag_finished
        let raw_v8 = std::fs::read_to_string(dir.join("car_v8_twinturbo_dct.json")).unwrap();
        let mut cfg = EngineConfig::from_json_str(&raw_v8).unwrap();
        let mut state = Studio3DState {
            selected_node_idx: Some(1),
            ..Default::default()
        };
        let cam = Camera3D::from_state(&state);
        let target_node_world = Vec3::new(
            cfg.exhaust_nodes[1].x as f32,
            cfg.exhaust_nodes[1].y as f32,
            cfg.exhaust_nodes[1].z as f32,
        );
        let (node_px, _, _) = cam.project_3d(target_node_world, rect).unwrap();
        let orig_x = cfg.exhaust_nodes[1].x;

        // Frame 1: pointer press on node
        let mut out1 = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events: vec![
                    egui::Event::PointerMoved(node_px),
                    egui::Event::PointerButton {
                        pos: node_px,
                        button: egui::PointerButton::Primary,
                        pressed: true,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
                ..Default::default()
            },
            |ui| {
                let res = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                assert!(!res.drag_finished);
            },
        );
        drain_textures(&ctx, &mut out1);
        assert!(state.drag_active);

        // Frame 2: pointer move while pressed
        let moved_px = node_px + egui::vec2(28.0, -14.0);
        let mut out2 = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events: vec![egui::Event::PointerMoved(moved_px)],
                ..Default::default()
            },
            |ui| {
                let res = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                assert!(res.modified);
                assert!(!res.drag_finished);
            },
        );
        drain_textures(&ctx, &mut out2);
        assert!((cfg.exhaust_nodes[1].x - orig_x).abs() > 1e-4);

        // Frame 3: pointer release triggers drag_finished
        let mut out3 = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events: vec![egui::Event::PointerButton {
                    pos: moved_px,
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::NONE,
                }],
                ..Default::default()
            },
            |ui| {
                let res = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                assert!(res.drag_finished);
            },
        );
        drain_textures(&ctx, &mut out3);
        assert!(!state.drag_active);

        // Test clicking an intake node switches state.target -> PipeEditTarget::Intake
        let in_world = Vec3::new(
            cfg.intake_nodes[0].x as f32,
            cfg.intake_nodes[0].y as f32,
            cfg.intake_nodes[0].z as f32,
        );
        let (in_px, _, _) = Camera3D::from_state(&state)
            .project_3d(in_world, rect)
            .unwrap();
        let mut out_in_click = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events: vec![
                    egui::Event::PointerMoved(in_px),
                    egui::Event::PointerButton {
                        pos: in_px,
                        button: egui::PointerButton::Primary,
                        pressed: true,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
                ..Default::default()
            },
            |ui| {
                let res = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                assert_eq!(res.selected_changed, Some((PipeEditTarget::Intake, 0)));
            },
        );
        drain_textures(&ctx, &mut out_in_click);
        assert_eq!(state.target, PipeEditTarget::Intake);
        assert_eq!(state.selected_node_idx, Some(0));

        // Release intake click cleanly
        let mut out_rel = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events: vec![egui::Event::PointerButton {
                    pos: in_px,
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::NONE,
                }],
                ..Default::default()
            },
            |ui| {
                let res = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                assert!(res.drag_finished);
            },
        );
        drain_textures(&ctx, &mut out_rel);

        // Test right-mouse orbit changes yaw/pitch WITHOUT modifying any pipe node
        let orig_in_pos = (cfg.intake_nodes[0].x, cfg.intake_nodes[0].y, cfg.intake_nodes[0].z);
        let prev_yaw = state.yaw;
        let bg_px = egui::pos2(120.0, 120.0);
        let mut out_orb1 = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events: vec![
                    egui::Event::PointerMoved(bg_px),
                    egui::Event::PointerButton {
                        pos: bg_px,
                        button: egui::PointerButton::Secondary,
                        pressed: true,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
                ..Default::default()
            },
            |ui| {
                let _ = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
            },
        );
        drain_textures(&ctx, &mut out_orb1);
        let mut out_orb2 = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events: vec![
                    egui::Event::PointerMoved(bg_px + egui::vec2(50.0, 20.0)),
                    egui::Event::PointerButton {
                        pos: bg_px + egui::vec2(50.0, 20.0),
                        button: egui::PointerButton::Secondary,
                        pressed: false,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
                ..Default::default()
            },
            |ui| {
                let res = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                assert!(!res.modified);
                assert!(!res.drag_finished);
            },
        );
        drain_textures(&ctx, &mut out_orb2);
        assert!((state.yaw - prev_yaw).abs() > 0.05);
        assert_eq!(
            (cfg.intake_nodes[0].x, cfg.intake_nodes[0].y, cfg.intake_nodes[0].z),
            orig_in_pos
        );

        // Test Twincharged + Supercharger + SFlow muffler + Silencer + HPipe + OpenDownpipe + None
        cfg.induction.induction_type = InductionType::Twincharged;
        cfg.induction.sc_type = sim_core::SuperchargerType::Roots;
        cfg.induction.plenum_shape = PlenumShape::DualPlane;
        cfg.exhaust_topology = ExhaustTopology::HPipe;
        if let Some(muf) = cfg.exhaust_nodes.get_mut(2) {
            muf.muffler_style = Some(sim_core::MufflerStyle::SFlow);
        }
        let mut out_tc = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            },
            |ui| {
                let _ = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
            },
        );
        assert_output_finite(&out_tc);
        drain_textures(&ctx, &mut out_tc);

        for topo in [ExhaustTopology::OpenDownpipe, ExhaustTopology::None] {
            cfg.exhaust_topology = topo;
            let mut out_t = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(rect),
                    ..Default::default()
                },
                |ui| {
                    let _ = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                },
            );
            assert_output_finite(&out_t);
            drain_textures(&ctx, &mut out_t);
        }

        // Test orientation gizmo click (+Y -> CameraPreset::Top) and scroll zoom bounds
        let gizmo_hits = gizmo::collect_orientation_gizmo_hits(rect, &Camera3D::from_state(&state));
        let top_hit = gizmo_hits
            .iter()
            .find(|h| h.label == "Y")
            .expect("+Y orientation hit must exist");
        let mut out_giz = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events: vec![
                    egui::Event::PointerMoved(top_hit.screen_pos),
                    egui::Event::PointerButton {
                        pos: top_hit.screen_pos,
                        button: egui::PointerButton::Primary,
                        pressed: true,
                        modifiers: egui::Modifiers::NONE,
                    },
                    egui::Event::PointerButton {
                        pos: top_hit.screen_pos,
                        button: egui::PointerButton::Primary,
                        pressed: false,
                        modifiers: egui::Modifiers::NONE,
                    },
                    egui::Event::MouseWheel {
                        unit: egui::MouseWheelUnit::Point,
                        delta: egui::vec2(0.0, 200.0),
                        phase: egui::TouchPhase::Move,
                        modifiers: egui::Modifiers::NONE,
                        source: egui::MouseWheelSource::Unknown,
                    },
                ],
                ..Default::default()
            },
            |ui| {
                let res = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                assert!(!res.modified);
            },
        );
        drain_textures(&ctx, &mut out_giz);
        assert_eq!(state.camera_preset, CameraPreset::Top);
        assert!(state.zoom > 1.0 && state.zoom <= camera::MAX_ZOOM);

        // Test state.reset()
        state.zoom = 2.8;
        state.yaw = 1.9;
        state.reset();
        assert_eq!(state.camera_preset, CameraPreset::Iso);
        assert!((state.zoom - 1.0).abs() < 1e-6);
        assert!((state.pan_x).abs() < 1e-6);
        assert!((state.pan_y).abs() < 1e-6);
    }

    #[test]
    fn drag_node_axis_delta_moves_strictly_along_selected_axis() {
        let rect = test_rect();
        let mut st = Studio3DState::default();
        st.apply_preset(CameraPreset::Iso);
        let cam = Camera3D::from_state(&st);
        let node = Vec3::new(1.2, -0.3, 0.4);

        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            let (p0, _, _) = cam.project_3d(node, rect).unwrap();
            let (p_tip, _, _) = cam.project_3d(node + axis * 0.55, rect).unwrap();
            let drag_px = p_tip - p0;
            let t = cam.drag_node_axis_delta(node, axis, drag_px.x, drag_px.y, rect);
            assert!(t > 0.3 && t < 0.8, "axis {axis:?} t={t} out of range");

            let moved = node + axis * t;
            let (p1, _, _) = cam.project_3d(moved, rect).unwrap();
            let actual_dir = (p1 - p0).normalized();
            let expected_dir = drag_px.normalized();
            assert!(actual_dir.dot(expected_dir) > 0.999);
        }

        // Verify full viewport X-axis handle drag only modifies X
        let raw_v8 = std::fs::read_to_string(assets_engines_dir().join("car_v8_xpipe.json")).unwrap();
        let mut cfg = EngineConfig::from_json_str(&raw_v8).unwrap();
        let mut state = Studio3DState {
            target: PipeEditTarget::Exhaust,
            selected_node_idx: Some(1),
            ..Default::default()
        };
        let cam = Camera3D::from_state(&state);
        let hits = gizmo::collect_pipe_node_hits(&cam, rect, &cfg, &state, &Studio3DPalette::default());
        let axis_handles = gizmo::collect_selected_axis_handles(&cam, rect, &hits);
        let x_handle = axis_handles
            .iter()
            .find(|h| h.axis_idx == 0)
            .expect("X axis handle must exist");

        let orig = (
            cfg.exhaust_nodes[1].x,
            cfg.exhaust_nodes[1].y,
            cfg.exhaust_nodes[1].z,
        );
        let ctx = egui::Context::default();
        let palette = Studio3DPalette::default();

        // Warmup frame so egui registers the viewport interaction rect before clicking.
        let mut o0 = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                ..Default::default()
            },
            |ui| {
                let _ = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
            },
        );
        drain_textures(&ctx, &mut o0);

        let mut o1 = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events: vec![
                    egui::Event::PointerMoved(x_handle.screen_pos),
                    egui::Event::PointerButton {
                        pos: x_handle.screen_pos,
                        button: egui::PointerButton::Primary,
                        pressed: true,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
                ..Default::default()
            },
            |ui| {
                let res = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                assert!(!res.modified, "initial press must not teleport node");
            },
        );
        drain_textures(&ctx, &mut o1);

        let moved_pt = x_handle.screen_pos + egui::vec2(32.0, -8.0);
        let mut o2 = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(rect),
                events: vec![egui::Event::PointerMoved(moved_pt)],
                ..Default::default()
            },
            |ui| {
                let res = draw_studio_3d_viewport(ui, rect, &mut state, &mut cfg, &palette);
                assert!(res.modified);
            },
        );
        drain_textures(&ctx, &mut o2);
        assert!((cfg.exhaust_nodes[1].x - orig.0).abs() > 1e-4);
        assert!((cfg.exhaust_nodes[1].y - orig.1).abs() < 1e-12);
        assert!((cfg.exhaust_nodes[1].z - orig.2).abs() < 1e-12);
    }

    #[test]
    fn camera_orbit_pan_zoom_and_nan_sanitization() {
        let rect = test_rect();
        let mut st = Studio3DState {
            yaw: f32::NAN,
            pitch: f32::INFINITY,
            zoom: f32::NEG_INFINITY,
            pan_x: f32::NAN,
            pan_y: f32::INFINITY,
            ..Default::default()
        };

        let cam = Camera3D::from_state(&st);
        assert!(cam.yaw.is_finite() && cam.pitch.is_finite());
        assert!((cam.zoom - 1.0).abs() < 1e-6);
        assert_eq!((cam.pan_x, cam.pan_y), (0.0, 0.0));

        Camera3D::apply_orbit_delta(&mut st, 120.0, -5000.0);
        assert!(st.yaw.is_finite());
        assert!((st.pitch - camera::MIN_PITCH_RAD).abs() < 1e-6);

        Camera3D::apply_pan_delta(&mut st, 10_000.0, -10_000.0, rect);
        assert!((st.pan_x - rect.width()).abs() < 1e-6);
        assert!((st.pan_y + rect.height()).abs() < 1e-6);

        Camera3D::apply_zoom_scroll(&mut st, 50_000.0);
        assert!((st.zoom - 1.5).abs() < 1e-6);
        for _ in 0..10 {
            Camera3D::apply_zoom_scroll(&mut st, 50_000.0);
        }
        assert!((st.zoom - camera::MAX_ZOOM).abs() < 1e-6);
        for _ in 0..20 {
            Camera3D::apply_zoom_scroll(&mut st, -500.0);
        }
        assert!((st.zoom - camera::MIN_ZOOM).abs() < 1e-6);
    }

    #[test]
    fn rotary_radial_60cyl_and_itb_node_hit_rules() {
        let dir = assets_engines_dir();
        let ctx = egui::Context::default();
        let rect = test_rect();
        let palette = Studio3DPalette::default();

        // 1. Rotary ITB preset skips intake_nodes hits (open velocity stacks rendered instead)
        let raw_rot = std::fs::read_to_string(dir.join("car_rotary_2rotor.json")).unwrap();
        let mut cfg_rot = EngineConfig::from_json_str(&raw_rot).unwrap();
        assert_eq!(cfg_rot.induction.plenum_shape, PlenumShape::Itb);
        let st_rot = Studio3DState::default();
        let hits_rot = gizmo::collect_pipe_node_hits(
            &Camera3D::from_state(&st_rot),
            rect,
            &cfg_rot,
            &st_rot,
            &palette,
        );
        assert!(hits_rot.iter().all(|h| h.target != PipeEditTarget::Intake));

        // Check 1..=6 rotors + SidePort rendering emits finite shapes
        for rotors in [1usize, 3, 6] {
            if let Some(ref mut r) = cfg_rot.rotary {
                r.rotor_count = rotors;
                r.porting = sim_core::RotaryPorting::SidePort;
            }
            let mut st = st_rot.clone();
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(rect),
                    ..Default::default()
                },
                |ui| {
                    let _ = draw_studio_3d_viewport(ui, rect, &mut st, &mut cfg_rot, &palette);
                },
            );
            assert_output_finite(&out);
            drain_textures(&ctx, &mut out);
        }

        // 2. 60-cylinder Radial engine renders cleanly across all camera presets
        let raw_60 = std::fs::read_to_string(dir.join("car_60cyl_stress.json")).unwrap();
        let mut cfg_rad60 = EngineConfig::from_json_str(&raw_60).unwrap();
        cfg_rad60.layout = sim_core::EngineLayout::Radial;
        let mut st_rad = Studio3DState::default();
        for preset in [
            CameraPreset::Iso,
            CameraPreset::Front,
            CameraPreset::Side,
            CameraPreset::Top,
        ] {
            st_rad.apply_preset(preset);
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(rect),
                    ..Default::default()
                },
                |ui| {
                    let _ = draw_studio_3d_viewport(ui, rect, &mut st_rad, &mut cfg_rad60, &palette);
                },
            );
            assert_output_finite(&out);
            drain_textures(&ctx, &mut out);
        }

        // 3. Orientation gizmo presets: +X -> Front, +Z -> Side, +Y -> Top, ISO -> Iso
        for (lbl, expected) in [
            ("X", CameraPreset::Front),
            ("Z", CameraPreset::Side),
            ("Y", CameraPreset::Top),
            ("ISO", CameraPreset::Iso),
        ] {
            let giz_hits =
                gizmo::collect_orientation_gizmo_hits(rect, &Camera3D::from_state(&st_rad));
            let target_hit = giz_hits
                .iter()
                .find(|h| h.label == lbl)
                .unwrap_or_else(|| panic!("missing orientation hit {lbl}"));
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(rect),
                    events: vec![
                        egui::Event::PointerMoved(target_hit.screen_pos),
                        egui::Event::PointerButton {
                            pos: target_hit.screen_pos,
                            button: egui::PointerButton::Primary,
                            pressed: true,
                            modifiers: egui::Modifiers::NONE,
                        },
                        egui::Event::PointerButton {
                            pos: target_hit.screen_pos,
                            button: egui::PointerButton::Primary,
                            pressed: false,
                            modifiers: egui::Modifiers::NONE,
                        },
                    ],
                    ..Default::default()
                },
                |ui| {
                    let _ = draw_studio_3d_viewport(ui, rect, &mut st_rad, &mut cfg_rad60, &palette);
                },
            );
            drain_textures(&ctx, &mut out);
            assert_eq!(st_rad.camera_preset, expected);
        }
    }
}
