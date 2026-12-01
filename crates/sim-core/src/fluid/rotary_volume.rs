use crate::schema::RotaryConfig;
use std::f64::consts::PI;

const N_EPI_PTS: usize = 16;
const N_FLANK_PTS: usize = 8;
const MAX_POLY_PTS: usize = N_EPI_PTS + N_FLANK_PTS + 2;

/// Computes exact closed-polygon area using the Shoelace Algorithm (`0.5 * |sum(x_i y_{i+1} - x_{i+1} y_i)|`).
/// Zero heap allocation.
#[inline]
pub fn shoelace_area_m2(pts: &[[f64; 2]]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let j = if i + 1 < n { i + 1 } else { 0 };
        sum += pts[i][0] * pts[j][1] - pts[j][0] * pts[i][1];
    }
    0.5 * sum.abs()
}

/// Computes the instantaneous volumes (in m^3) of all 3 combustion chambers of a Wankel rotary rotor
/// at eccentric shaft angle `eccentric_angle_rad` using the Shoelace Algorithm on epitrochoid housing
/// and curved rotor flank vertices (zero heap allocation).
///
/// Phase convention: `eccentric_angle_rad == 0` places Chamber 0 at Combustion TDC (minor waist).
pub fn rotary_chamber_volumes_shoelace(
    eccentric_angle_rad: f64,
    config: &RotaryConfig,
    chamber_cc: f64,
) -> [f64; 3] {
    let e = (config.eccentricity_mm.max(4.0)) * 1e-3;
    let r = (config.generating_radius_mm.max(config.eccentricity_mm * 4.2)) * 1e-3;
    let width = (config.rotor_width_mm.max(10.0)) * 1e-3;
    let clearance_m3 = (chamber_cc.max(5.0)) * 1e-6;

    // Offset rotor angle by +pi/6 so theta_ecc = 0 aligns chamber 0 midpoint with housing minor waist (phi = pi/2).
    let safe_ecc = if eccentric_angle_rad.is_finite() {
        eccentric_angle_rad
    } else {
        0.0
    };
    let alpha = PI / 6.0 + safe_ecc / 3.0;
    // Rotor flank bulge height: leaves exact mechanical flank clearance at TDC waist
    let flank_bulge = (0.5 * r - 2.0 * e).max(0.002) * 0.86;

    let mut volumes = [clearance_m3; 3];
    let mut poly = [[0.0_f64; 2]; MAX_POLY_PTS];

    for (k, vol_slot) in volumes.iter_mut().enumerate() {
        let phi_start = alpha + (k as f64) * (2.0 * PI / 3.0);
        let phi_end = phi_start + (2.0 * PI / 3.0);

        let mut count = 0usize;
        // Outer epitrochoid arc from apex k to apex k+1
        for i in 0..=N_EPI_PTS {
            let t = i as f64 / N_EPI_PTS as f64;
            let phi = phi_start + t * (phi_end - phi_start);
            let x = e * (3.0 * phi).cos() + r * phi.cos();
            let y = e * (3.0 * phi).sin() + r * phi.sin();
            poly[count] = [x, y];
            count += 1;
        }

        let ax0 = poly[0][0];
        let ay0 = poly[0][1];
        let ax1 = poly[count - 1][0];
        let ay1 = poly[count - 1][1];

        // Outward normal of chord A0 -> A1 pointing toward housing
        let phi_mid = 0.5 * (phi_start + phi_end);
        let nx = phi_mid.cos();
        let ny = phi_mid.sin();

        // Curved rotor flank returning from apex k+1 to apex k
        for i in 1..N_FLANK_PTS {
            let t = i as f64 / N_FLANK_PTS as f64; // 0 (A1) -> 1 (A0)
            let bx = ax1 + t * (ax0 - ax1);
            let by = ay1 + t * (ay0 - ay1);
            let bulge = flank_bulge * (PI * t).sin();
            poly[count] = [bx + nx * bulge, by + ny * bulge];
            count += 1;
        }

        let area_m2 = shoelace_area_m2(&poly[..count]);
        *vol_slot = (area_m2 * width + clearance_m3).max(clearance_m3);
    }

    volumes
}

/// Computes both chamber volumes (m^3) and central-difference volume rate `dV/dt` (m^3/s)
/// for all 3 chambers of a Wankel rotor.
pub fn rotary_chamber_volumes_and_dv_dt(
    eccentric_angle_rad: f64,
    omega_ecc_rad_s: f64,
    config: &RotaryConfig,
    chamber_cc: f64,
) -> ([f64; 3], [f64; 3]) {
    let v_curr = rotary_chamber_volumes_shoelace(eccentric_angle_rad, config, chamber_cc);
    let d_theta = 1e-4;
    let v_plus = rotary_chamber_volumes_shoelace(eccentric_angle_rad + d_theta, config, chamber_cc);
    let v_minus = rotary_chamber_volumes_shoelace(eccentric_angle_rad - d_theta, config, chamber_cc);
    let safe_omega = if omega_ecc_rad_s.is_finite() {
        omega_ecc_rad_s
    } else {
        0.0
    };
    let mut dv_dt = [0.0; 3];
    for k in 0..3 {
        let dv_dtheta = (v_plus[k] - v_minus[k]) / (2.0 * d_theta);
        dv_dt[k] = dv_dtheta * safe_omega;
    }
    (v_curr, dv_dt)
}
