use crate::schema::{CrankPlane, EngineConfig, EngineLayout};
use crate::types::MAX_CYLS;
use std::f64::consts::PI;

/// Tracks crankshaft / eccentric-shaft rotation and pre-computes cylinder cycle phasing
/// without heap allocation during simulation steps.
#[derive(Debug, Clone)]
pub struct RotationSensor {
    pub crank_angle_rad: f64,
    pub omega_rad_s: f64,
    pub rpm: f64,
    pub layout: EngineLayout,
    pub crank_plane: CrankPlane,
    pub cyl_count: usize,
    pub cycle_deg: f64,
    pub firing_order_0idx: [usize; MAX_CYLS],
    pub cyl_phase_offset_deg: [f64; MAX_CYLS],
    pub cyl_bank_idx: [u16; MAX_CYLS],
    pub cyl_bank_angle_rad: [f32; MAX_CYLS],
}

impl RotationSensor {
    pub fn from_config(config: &EngineConfig) -> Self {
        let layout = config.layout;
        let crank_plane = config.crank_plane;
        let cyl_count = config.total_cylinders().clamp(1, MAX_CYLS);
        let cycle_deg = if layout == EngineLayout::Rotary {
            1080.0
        } else {
            720.0
        };

        let mut cyl_bank_idx = [0_u16; MAX_CYLS];
        let mut cyl_bank_angle_rad = [0.0_f32; MAX_CYLS];

        if layout == EngineLayout::Rotary {
            for r in 0..cyl_count {
                cyl_bank_idx[r] = r as u16;
                cyl_bank_angle_rad[r] = 0.0;
            }
        } else {
            let mut idx = 0usize;
            for (b_idx, bank) in config.banks.iter().enumerate() {
                let angle_rad = bank.angle_deg.to_radians() as f32;
                for _ in 0..bank.cyls.max(1) {
                    if idx >= cyl_count {
                        break;
                    }
                    cyl_bank_idx[idx] = b_idx as u16;
                    cyl_bank_angle_rad[idx] = angle_rad;
                    idx += 1;
                }
            }
        }

        let firing_order_0idx = resolve_firing_order(config, cyl_count);
        let mut cyl_phase_offset_deg = [0.0_f64; MAX_CYLS];

        if layout == EngineLayout::Rotary {
            // Each rotor's eccentric journal is phased evenly around 360 deg eccentric shaft,
            // and its 3 chambers are separated by 360 deg within the 1080 deg rotor cycle.
            let step_deg = 360.0 / cyl_count as f64;
            for (slot, &rotor_idx) in firing_order_0idx[..cyl_count].iter().enumerate() {
                cyl_phase_offset_deg[rotor_idx] = (slot as f64 * step_deg).rem_euclid(cycle_deg);
            }
        } else {
            let step_deg = cycle_deg / cyl_count as f64;
            for (slot, &cyl_idx) in firing_order_0idx[..cyl_count].iter().enumerate() {
                let mut offset = slot as f64 * step_deg;
                let bank_i = cyl_bank_idx[cyl_idx] as usize;
                if let Some(bank) = config.banks.get(bank_i)
                    && let Some(journal_off) = bank.rod_journal_offset_deg
                    && crank_plane != CrankPlane::EvenFire
                    && config.banks.len() > 1
                {
                    offset = (offset + journal_off * 0.25).rem_euclid(cycle_deg);
                }
                cyl_phase_offset_deg[cyl_idx] = offset.rem_euclid(cycle_deg);
            }
        }

        Self {
            crank_angle_rad: 0.0,
            omega_rad_s: 0.0,
            rpm: 0.0,
            layout,
            crank_plane,
            cyl_count,
            cycle_deg,
            firing_order_0idx,
            cyl_phase_offset_deg,
            cyl_bank_idx,
            cyl_bank_angle_rad,
        }
    }

    /// Updates sensor state from crankshaft angle (rad) and angular velocity (rad/s).
    #[inline]
    pub fn update(&mut self, crank_angle_rad: f64, omega_rad_s: f64) {
        let safe_angle = if crank_angle_rad.is_finite() {
            crank_angle_rad
        } else {
            0.0
        };
        let safe_omega = if omega_rad_s.is_finite() {
            omega_rad_s.max(0.0)
        } else {
            0.0
        };
        let cycle_rad = self.cycle_deg.to_radians();
        self.crank_angle_rad = safe_angle.rem_euclid(cycle_rad);
        self.omega_rad_s = safe_omega;
        self.rpm = safe_omega * 60.0 / (2.0 * PI);
    }

    /// Advances sensor by `dt` seconds at given `omega_rad_s` (helpful for standalone tests).
    #[inline]
    pub fn advance(&mut self, omega_rad_s: f64, dt: f64) {
        let safe_dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        let safe_omega = if omega_rad_s.is_finite() {
            omega_rad_s.max(0.0)
        } else {
            0.0
        };
        let next_angle = self.crank_angle_rad + safe_omega * safe_dt;
        self.update(next_angle, safe_omega);
    }

    /// Returns crank angle in degrees `[0, cycle_deg)`.
    #[inline]
    pub fn crank_angle_deg(&self) -> f64 {
        self.crank_angle_rad.to_degrees().rem_euclid(self.cycle_deg)
    }

    /// Returns rotary rotor angle in radians (1:3 eccentric shaft ratio).
    #[inline]
    pub fn rotary_rotor_angle_rad(&self) -> f64 {
        (self.crank_angle_rad / 3.0).rem_euclid(2.0 * PI)
    }

    /// Local cycle angle in degrees `[0, cycle_deg)` for cylinder `cyl_idx`
    /// where `0 deg` corresponds to Combustion TDC.
    #[inline]
    pub fn cylinder_cycle_deg(&self, cyl_idx: usize) -> f64 {
        let global_deg = self.crank_angle_deg();
        let off = self.cyl_phase_offset_deg[cyl_idx.min(MAX_CYLS - 1)];
        (global_deg - off).rem_euclid(self.cycle_deg)
    }

    /// Local cycle angle in degrees `[0, 1080)` for rotary rotor `rotor_idx` and chamber `face` (0..3).
    #[inline]
    pub fn rotary_chamber_cycle_deg(&self, rotor_idx: usize, face: usize) -> f64 {
        let base = self.cylinder_cycle_deg(rotor_idx);
        (base + (face as f64) * 360.0).rem_euclid(1080.0)
    }

    /// Camshaft angle in radians (0.5x crankshaft for 4-stroke piston/radial; 1:3 rotor for rotary).
    #[inline]
    pub fn cam_angle_rad(&self, cyl_idx: usize) -> f64 {
        if self.layout == EngineLayout::Rotary {
            self.rotary_rotor_angle_rad()
        } else {
            (self.cylinder_cycle_deg(cyl_idx) * 0.5).to_radians()
        }
    }
}

fn resolve_firing_order(config: &EngineConfig, cyl_count: usize) -> [usize; MAX_CYLS] {
    let mut out = [0usize; MAX_CYLS];
    for (i, slot) in out.iter_mut().enumerate().take(cyl_count) {
        *slot = i;
    }

    if let Some(ref raw) = config.firing_order
        && raw.len() == cyl_count
        && !raw.is_empty()
    {
            let has_zero = raw.contains(&0);
            let all_1_based = !has_zero && raw.iter().all(|&c| c >= 1 && c <= cyl_count);
            let all_0_based = has_zero && raw.iter().all(|&c| c < cyl_count);

            if all_1_based || all_0_based {
                let mut seen = [false; MAX_CYLS];
                let mut valid = true;
                let mut tmp = [0usize; MAX_CYLS];
                for (i, &c) in raw.iter().enumerate() {
                    let norm = if all_1_based { c - 1 } else { c };
                    if seen[norm] {
                        valid = false;
                        break;
                    }
                    seen[norm] = true;
                    tmp[i] = norm;
                }
                if valid {
                    out[..cyl_count].copy_from_slice(&tmp[..cyl_count]);
                    return out;
                }
            }
    }

    // Default bank-interleaved firing order for multi-bank layouts when JSON omits firing_order.
    if config.layout != EngineLayout::Rotary && config.banks.len() > 1 {
        let mut bank_starts = [0usize; MAX_CYLS];
        let mut bank_lens = [0usize; MAX_CYLS];
        let mut cursor = 0usize;
        let bank_n = config.banks.len().min(MAX_CYLS);
        let mut max_bank_cyls = 0usize;
        for (b_i, bank) in config.banks.iter().take(bank_n).enumerate() {
            let len = bank.cyls.max(1).min(cyl_count.saturating_sub(cursor));
            bank_starts[b_i] = cursor;
            bank_lens[b_i] = len;
            max_bank_cyls = max_bank_cyls.max(len);
            cursor += len;
        }
        let mut write = 0usize;
        for local_c in 0..max_bank_cyls {
            for b_i in 0..bank_n {
                if local_c < bank_lens[b_i] && write < cyl_count {
                    out[write] = bank_starts[b_i] + local_c;
                    write += 1;
                }
            }
        }
    }

    out
}
