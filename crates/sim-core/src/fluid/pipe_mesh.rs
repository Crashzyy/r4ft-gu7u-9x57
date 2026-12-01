use crate::schema::{PipeMeshMetrics, PipeNode3D};
use glam::DVec3;
use std::f64::consts::PI;

pub const TARGET_CELL_DX_MM: f64 = 30.0;

/// Converts 3D polyline pipe geometry (`PipeNode3D` nodes) into exact 1D finite-volume metrics.
pub struct PipeMesh3DTo1D;

impl PipeMesh3DTo1D {
    pub fn analyze(
        nodes: &[PipeNode3D],
        unit_mm: f64,
        parallel_pipes: usize,
    ) -> PipeMeshMetrics {
        if nodes.len() < 2 {
            return PipeMeshMetrics::default();
        }
        let safe_unit = if unit_mm.is_finite() && unit_mm > 0.0 {
            unit_mm
        } else {
            400.0
        };
        let pipes = parallel_pipes.max(1) as f64;

        let mut total_length_mm = 0.0;
        let mut internal_volume_liters = 0.0;
        let mut max_bend_angle_deg = 0.0_f64;
        let mut total_bend_angle_deg = 0.0_f64;
        let mut bend_loss_k = 0.0_f64;

        for i in 0..(nodes.len() - 1) {
            let a = DVec3::new(nodes[i].x, nodes[i].y, nodes[i].z);
            let b = DVec3::new(nodes[i + 1].x, nodes[i + 1].y, nodes[i + 1].z);
            let seg_mm = (b - a).length() * safe_unit;
            if seg_mm.is_finite() && seg_mm > 0.0 {
                let d0 = nodes[i].diameter_mm.max(4.0);
                let d1 = nodes[i + 1].diameter_mm.max(4.0);
                let avg_dia_mm = 0.5 * (d0 + d1);
                let radius_mm = 0.5 * avg_dia_mm;
                total_length_mm += seg_mm;
                internal_volume_liters += (PI * radius_mm * radius_mm * seg_mm) / 1_000_000.0;
            }
        }
        internal_volume_liters *= pipes;

        for i in 1..(nodes.len() - 1) {
            let p_prev = DVec3::new(nodes[i - 1].x, nodes[i - 1].y, nodes[i - 1].z);
            let p_curr = DVec3::new(nodes[i].x, nodes[i].y, nodes[i].z);
            let p_next = DVec3::new(nodes[i + 1].x, nodes[i + 1].y, nodes[i + 1].z);
            let va = p_curr - p_prev;
            let vb = p_next - p_curr;
            let mag = va.length() * vb.length();
            if mag > 1e-12 {
                let cos_theta = (va.dot(vb) / mag).clamp(-1.0, 1.0);
                let theta_rad = cos_theta.acos();
                let theta_deg = theta_rad.to_degrees();
                total_bend_angle_deg += theta_deg;
                max_bend_angle_deg = max_bend_angle_deg.max(theta_deg);
                // Smooth mandrel bend minor loss coefficient K_bend
                let k_i = 0.25 * (1.0 - cos_theta) + 0.15 * (theta_rad / (0.5 * PI)).powi(2);
                bend_loss_k += k_i;
            }
        }

        let cell_count_1d = if total_length_mm > 1e-6 {
            (total_length_mm / TARGET_CELL_DX_MM).round().max(1.0) as usize
        } else {
            0
        };

        let helmholtz_ram_rpm = if total_length_mm > 1.0 {
            (1_550_000.0 / total_length_mm).clamp(1000.0, 20_000.0)
        } else {
            0.0
        };

        PipeMeshMetrics {
            total_length_mm,
            internal_volume_liters,
            max_bend_angle_deg,
            total_bend_angle_deg,
            bend_loss_k,
            cell_count_1d,
            helmholtz_ram_rpm,
        }
    }
}
