use std::f64::consts::PI;

use glam::DVec2;

use crate::schema::RotaryConfig;

/// Number of points along a single rotor flank (from apex k to apex k+1, inclusive).
pub const CNC_FLANK_POINTS: usize = 49;

/// Number of segments along the epitrochoid housing arc per chamber.
pub const HOUSING_ARC_SEGMENTS: usize = 48;

/// Maximum polygon vertices for one chamber (housing arc + inner flank points).
pub const CHAMBER_POLY_MAX: usize = (HOUSING_ARC_SEGMENTS + 1) + (CNC_FLANK_POINTS - 2);

/// Computes a point on the 2:3 Wankel epitrochoid housing in world coordinates (CW from +Y).
///
/// - `e_m`: eccentricity `e` in meters
/// - `r_m`: generating radius `R` in meters
/// - `alpha_rad`: housing generating angle `alpha` (`0..2*PI`)
#[inline]
pub fn epitrochoid_point(e_m: f64, r_m: f64, alpha_rad: f64) -> DVec2 {
    let (s1, c1) = alpha_rad.sin_cos();
    let (s3, c3) = (3.0 * alpha_rad).sin_cos();
    DVec2::new(e_m * s3 + r_m * s1, e_m * c3 + r_m * c1)
}

/// Computes the exact signed area magnitude of a closed 2D polygon using the Shoelace formula.
#[inline]
pub fn shoelace_area(pts: &[DVec2]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    let mut prev = pts[n - 1];
    for &curr in pts {
        sum += prev.x * curr.y - curr.x * prev.y;
        prev = curr;
    }
    0.5 * sum.abs()
}

/// Exact analytical area enclosed by a 2:3 epitrochoid curve `pi * (R^2 + 3 * e^2)`.
/// Note: in `x = e sin(3a) + R sin(a)`, `y = e cos(3a) + R cos(a)`,
/// `(1/2) int_0^{2pi} (x' y - y' x) da = pi * (R^2 + 3 e^2)`.
#[inline]
pub fn analytical_epitrochoid_area(e_m: f64, r_m: f64) -> f64 {
    PI * (r_m * r_m + 3.0 * e_m * e_m)
}

/// Analytical Wankel single-chamber swept volume `3 * sqrt(3) * e * R * width`.
#[inline]
pub fn analytical_wankel_swept_volume_m3(e_m: f64, r_m: f64, width_m: f64) -> f64 {
    3.0 * 3.0_f64.sqrt() * e_m * r_m * width_m
}

/// Precomputed Wankel 2:3 epitrochoid and Virtual CNC rotor flank geometry.
#[derive(Debug, Clone)]
pub struct RotaryGeometry {
    pub eccentricity_m: f64,
    pub generating_radius_m: f64,
    pub rotor_width_m: f64,
    pub rotor_mass_kg: f64,
    pub rotor_inertia_kg_m2: f64,
    /// Precomputed CNC-machined flank points in rotor-local space for flank 0
    /// (from apex 0 at angle `0` to apex 1 at angle `2*PI/3`).
    pub cnc_flank_local: [DVec2; CNC_FLANK_POINTS],
    pub rotor_area_m2: f64,
    pub housing_area_m2: f64,
}

impl RotaryGeometry {
    /// Builds `RotaryGeometry` and runs the virtual CNC inner-envelope milling pass once on rebuild.
    pub fn new(cfg: &RotaryConfig, target_chamber_cc: f64) -> Self {
        let e_m = (cfg.eccentricity_mm * 1e-3).clamp(0.004, 0.060);
        let r_m = (cfg.generating_radius_mm * 1e-3).max(e_m * 4.2);
        let width_m = (cfg.rotor_width_mm * 1e-3).clamp(0.015, 0.250);

        // Step 1: Virtual CNC milling of rotor flank 0 across a full rotor revolution.
        let mut flank_radii = [r_m; CNC_FLANK_POINTS];
        const N_THETA: usize = 360;
        const N_HOUSING: usize = 360;

        // Precompute housing polygon samples on stack (small array: 360 * 16B = 5.7 KB).
        let mut housing_pts = [DVec2::ZERO; N_HOUSING];
        for (i, pt) in housing_pts.iter_mut().enumerate() {
            let alpha = (2.0 * PI * i as f64) / N_HOUSING as f64;
            *pt = epitrochoid_point(e_m, r_m, alpha);
        }

        // For every rotor rotation angle theta_r, transform housing into rotor-local space
        // and carve away any radius outside the housing inner envelope.
        let mut local_housing = [DVec2::ZERO; N_HOUSING];
        for t_idx in 0..N_THETA {
            let theta_r = (2.0 * PI * t_idx as f64) / N_THETA as f64;
            let theta_e = 3.0 * theta_r;
            let rotor_center = DVec2::new(e_m * theta_e.sin(), e_m * theta_e.cos());
            let (sr, cr) = theta_r.sin_cos();

            for h_idx in 0..N_HOUSING {
                let d = housing_pts[h_idx] - rotor_center;
                // Rotate world vector CW-by-(-theta_r) into rotor frame (+Y = apex 0, +X = 90 deg CW).
                let lx = d.x * cr - d.y * sr;
                let ly = d.x * sr + d.y * cr;
                local_housing[h_idx] = DVec2::new(lx, ly);
            }

            // Check every housing edge against flank ray angles psi in (0, 2*PI/3).
            for h_idx in 0..N_HOUSING {
                let h_next = (h_idx + 1) % N_HOUSING;
                let p0 = local_housing[h_idx];
                let p1 = local_housing[h_next];

                for (j, r_slot) in flank_radii
                    .iter_mut()
                    .enumerate()
                    .take(CNC_FLANK_POINTS - 1)
                    .skip(1)
                {
                    let psi = (2.0 * PI / 3.0) * (j as f64 / (CNC_FLANK_POINTS - 1) as f64);
                    if let Some(r_hit) = ray_segment_intersection_cw_from_y(psi, p0, p1)
                        && r_hit > 0.2 * r_m
                        && r_hit < *r_slot
                    {
                        *r_slot = r_hit;
                    }
                }
            }
        }

        // Enforce exact symmetry about flank midpoint psi = PI/3 and endpoint lock at R.
        flank_radii[0] = r_m;
        flank_radii[CNC_FLANK_POINTS - 1] = r_m;
        for j in 1..(CNC_FLANK_POINTS / 2) {
            let sym = CNC_FLANK_POINTS - 1 - j;
            let avg = 0.5 * (flank_radii[j] + flank_radii[sym]);
            flank_radii[j] = avg;
            flank_radii[sym] = avg;
        }

        // Build initial flank Cartesian points.
        let mut cnc_flank_local = [DVec2::ZERO; CNC_FLANK_POINTS];
        for (j, pt) in cnc_flank_local.iter_mut().enumerate() {
            let psi = (2.0 * PI / 3.0) * (j as f64 / (CNC_FLANK_POINTS - 1) as f64);
            let rad = flank_radii[j];
            *pt = DVec2::new(rad * psi.sin(), rad * psi.cos());
        }

        // Estimate base clearance area at TDC (theta_e = 90 deg -> theta_r = 30 deg -> chamber 0 at minor axis waist).
        let housing_area_m2 = analytical_epitrochoid_area(e_m, r_m);
        let base_min_area = Self::compute_chamber_area_static(
            e_m,
            r_m,
            &cnc_flank_local,
            0.5 * PI, // theta_e = pi/2 -> theta_r = pi/6 -> chamber 0 mid at alpha = pi/2
            0,
        );
        let target_min_area = (target_chamber_cc.max(1.0) * 1e-6) / width_m;

        // If configured chamber_cc requires a deeper rotor combustion recess pocket, carve smoothly
        // inside the flank midpoint without touching the apex seals.
        let mut final_flank = cnc_flank_local;
        if target_min_area > base_min_area + 1e-6 {
            let chord_len = (2.0 * PI / 3.0) * r_m * 0.65;
            let max_safe_depth = (r_m - 2.0 * e_m) - 0.42 * r_m;
            let est_depth = ((target_min_area - base_min_area) / (0.5 * chord_len))
                .clamp(0.0, max_safe_depth.max(0.0));
            for (j, pt) in final_flank.iter_mut().enumerate() {
                let frac = j as f64 / (CNC_FLANK_POINTS - 1) as f64;
                let dish = (PI * frac).sin().powi(2) * est_depth;
                let psi = (2.0 * PI / 3.0) * frac;
                let rad = (flank_radii[j] - dish).max(0.40 * r_m);
                *pt = DVec2::new(rad * psi.sin(), rad * psi.cos());
            }
        }
        let rotor_area_m2 = Self::compute_rotor_area_from_flank(&final_flank);

        // Realistic cast-iron/steel rotor mass & inertia (~4 kg for 13B).
        let rotor_mass_kg = (0.45 * 7800.0 * rotor_area_m2 * width_m).clamp(1.0, 25.0);
        let rotor_inertia_kg_m2 = (0.35 * rotor_mass_kg * r_m * r_m).max(0.002);

        Self {
            eccentricity_m: e_m,
            generating_radius_m: r_m,
            rotor_width_m: width_m,
            rotor_mass_kg,
            rotor_inertia_kg_m2,
            cnc_flank_local: final_flank,
            rotor_area_m2,
            housing_area_m2,
        }
    }

    /// Computes exact Shoelace areas (m^2) and volumes (m^3) for all 3 chambers of one rotor
    /// at eccentric shaft phase `eccentric_angle_rad` (CW from +Y).
    ///
    /// Zero heap allocations: operates solely on fixed-size stack buffers.
    pub fn compute_chambers(&self, eccentric_angle_rad: f64) -> ([f64; 3], [f64; 3]) {
        let mut areas = [0.0_f64; 3];
        let mut vols = [0.0_f64; 3];
        for ch in 0..3 {
            let area = Self::compute_chamber_area_static(
                self.eccentricity_m,
                self.generating_radius_m,
                &self.cnc_flank_local,
                eccentric_angle_rad,
                ch,
            );
            areas[ch] = area;
            vols[ch] = area * self.rotor_width_m;
        }
        (areas, vols)
    }

    /// Returns world-space positions of the 3 rotor apexes at `eccentric_angle_rad`.
    #[inline]
    pub fn apex_world_positions(&self, eccentric_angle_rad: f64) -> [DVec2; 3] {
        let theta_r = eccentric_angle_rad / 3.0;
        let center = DVec2::new(
            self.eccentricity_m * eccentric_angle_rad.sin(),
            self.eccentricity_m * eccentric_angle_rad.cos(),
        );
        let mut out = [DVec2::ZERO; 3];
        for (k, slot) in out.iter_mut().enumerate() {
            let alpha = theta_r + (2.0 * PI * k as f64) / 3.0;
            *slot = center
                + DVec2::new(
                    self.generating_radius_m * alpha.sin(),
                    self.generating_radius_m * alpha.cos(),
                );
        }
        out
    }

    fn compute_rotor_area_from_flank(flank: &[DVec2; CNC_FLANK_POINTS]) -> f64 {
        let mut poly = [DVec2::ZERO; 3 * (CNC_FLANK_POINTS - 1)];
        let mut idx = 0usize;
        for sector in 0..3 {
            let rot = (2.0 * PI * sector as f64) / 3.0;
            let (sr, cr) = rot.sin_cos();
            for pt in flank.iter().take(CNC_FLANK_POINTS - 1) {
                // CW rotation by `rot` in CW-from-+Y coordinates.
                poly[idx] = DVec2::new(pt.x * cr + pt.y * sr, -pt.x * sr + pt.y * cr);
                idx += 1;
            }
        }
        shoelace_area(&poly[..idx])
    }

    fn compute_chamber_area_static(
        e_m: f64,
        r_m: f64,
        flank: &[DVec2; CNC_FLANK_POINTS],
        eccentric_angle_rad: f64,
        chamber_idx: usize,
    ) -> f64 {
        let mut poly = [DVec2::ZERO; CHAMBER_POLY_MAX];
        let mut count = 0usize;

        let theta_r = eccentric_angle_rad / 3.0;
        let alpha_start = theta_r + (2.0 * PI * chamber_idx as f64) / 3.0;
        let alpha_span = (2.0 * PI) / 3.0;

        // 1. Walk forward along the epitrochoid housing arc from apex k to apex k+1.
        for i in 0..=HOUSING_ARC_SEGMENTS {
            let t = i as f64 / HOUSING_ARC_SEGMENTS as f64;
            let alpha = alpha_start + alpha_span * t;
            poly[count] = epitrochoid_point(e_m, r_m, alpha);
            count += 1;
        }

        // 2. Walk backward along the CNC rotor flank k from apex k+1 back to apex k.
        let rotor_center = DVec2::new(
            e_m * eccentric_angle_rad.sin(),
            e_m * eccentric_angle_rad.cos(),
        );
        let (sr, cr) = alpha_start.sin_cos();
        for j in (1..(CNC_FLANK_POINTS - 1)).rev() {
            let p = flank[j];
            // Rotate flank 0 by alpha_start (CW from +Y) and translate by rotor_center.
            let world = rotor_center + DVec2::new(p.x * cr + p.y * sr, -p.x * sr + p.y * cr);
            poly[count] = world;
            count += 1;
        }

        shoelace_area(&poly[..count])
    }
}

/// Intersects a ray at CW-from-+Y angle `psi` from origin with segment `p0 -> p1`.
fn ray_segment_intersection_cw_from_y(psi: f64, p0: DVec2, p1: DVec2) -> Option<f64> {
    let dir = DVec2::new(psi.sin(), psi.cos());
    let seg = p1 - p0;
    // Solve t * dir = p0 + u * seg  <=>  [dir, -seg] [t, u]^T = p0
    let det = dir.x * (-seg.y) - dir.y * (-seg.x);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let t = (p0.x * (-seg.y) - p0.y * (-seg.x)) * inv_det;
    let u = (dir.x * p0.y - dir.y * p0.x) * inv_det;
    if t > 0.0 && (-1e-9..=1.0 + 1e-9).contains(&u) {
        Some(t)
    } else {
        None
    }
}
