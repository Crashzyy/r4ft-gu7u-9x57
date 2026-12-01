use crate::schema::{DriveType, EngineConfig, TransmissionType, VehicleType};
use crate::types::ShiftSfxKind;

/// Maximum forward gears stored in pre-allocated array (zero heap allocation in step).
pub const MAX_GEARS: usize = 12;

/// Transmission, final drive, wheel geometry, and shift state machine for Car and Motorcycle.
#[derive(Debug, Clone)]
pub struct TransmissionState {
    pub vehicle_type: VehicleType,
    pub drive_type: DriveType,
    pub trans_type: TransmissionType,
    pub gears: [f64; MAX_GEARS],
    pub num_gears: usize,
    pub reverse_ratio: f64,
    pub final_drive_ratio: f64,
    pub wheel_radius_m: f64,
    pub wheel_diameter_in: f64,
    pub trans_efficiency: f64,
    pub final_drive_efficiency: f64,
    pub total_efficiency: f64,
    pub gear_index: i8, // -1 = R, 0 = N, 1..=num_gears
    pub cvt_ratio: f64,
    pub cvt_min_ratio: f64,
    pub cvt_max_ratio: f64,
    pub idle_rpm: f64,
    pub redline_rpm: f64,

    // Shift state machine
    pub shift_in_progress: bool,
    pub shift_from_gear: i8,
    pub shift_target_gear: i8,
    pub shift_elapsed_s: f64,
    pub shift_duration_s: f64,
    pub shift_clunk_emitted: bool,
    pub shift_sfx_seq: u64,
    pub last_shift_kind: ShiftSfxKind,
    pub shift_clutch_override: f64,
    pub ignition_cut_active: bool,
    pub active_ratio_blend: f64,
    pub gear_whine_level: f32,
}

impl TransmissionState {
    pub fn new(config: &EngineConfig, final_drive_override: f64) -> Self {
        let v = &config.vehicle;
        let mut gears = [1.0_f64; MAX_GEARS];
        let num_gears = v.gears.len().clamp(1, MAX_GEARS);
        for (i, &g) in v.gears.iter().take(num_gears).enumerate() {
            gears[i] = if g.is_finite() && g > 0.1 { g } else { 1.0 };
        }
        let reverse_ratio = -gears[0] * 1.05;

        let final_drive_ratio = if v.vehicle_type == VehicleType::Motor {
            (v.rear_sprocket.max(1) as f64) / (v.front_sprocket.max(1) as f64)
        } else {
            final_drive_override.max(0.5)
        };

        let wheel_diameter_in = match v.vehicle_type {
            VehicleType::Motor => v.wheel_in.clamp(10.0, 21.0),
            VehicleType::Mobil => v.wheel_in.clamp(12.0, 36.0),
        };
        let wheel_radius_m = (wheel_diameter_in * 0.0254) * 0.5;

        let (trans_efficiency, shift_duration_s): (f64, f64) = match (v.vehicle_type, v.trans_type) {
            (VehicleType::Mobil, TransmissionType::Manual) => (0.92, 0.300),
            (VehicleType::Mobil, TransmissionType::Dct) => (0.94, 0.040),
            (VehicleType::Mobil, TransmissionType::Auto) => (0.86, 0.180),
            (VehicleType::Mobil, TransmissionType::Cvt) => (0.85, 0.020),
            (VehicleType::Mobil, TransmissionType::Sequential) => (0.95, 0.055),
            (VehicleType::Mobil, TransmissionType::Quickshifter) => (0.94, 0.035),
            (VehicleType::Motor, TransmissionType::Manual) => (0.94, 0.220),
            (VehicleType::Motor, TransmissionType::Quickshifter) => (0.95, 0.035),
            (VehicleType::Motor, TransmissionType::Cvt) => (0.86, 0.020),
            (VehicleType::Motor, TransmissionType::Dct) => (0.94, 0.040),
            (VehicleType::Motor, TransmissionType::Sequential) => (0.95, 0.055),
            (VehicleType::Motor, TransmissionType::Auto) => (0.86, 0.180),
        };

        let final_drive_efficiency: f64 = match v.vehicle_type {
            VehicleType::Motor => match v.drive {
                DriveType::Chain => 0.96,
                DriveType::Belt => 0.94,
                DriveType::Shaft => 0.91,
                DriveType::Cvt => 0.86,
                _ => 0.96,
            },
            VehicleType::Mobil => match v.drive {
                DriveType::Fwd => 0.97,
                DriveType::Rwd => 0.95,
                DriveType::Awd => 0.91,
                DriveType::Chain => 0.96,
                DriveType::Belt => 0.94,
                DriveType::Shaft => 0.91,
                DriveType::Cvt => 0.85,
            },
        };

        // Avoid double-penalizing CVT when both trans_type and drive_type specify Cvt.
        let total_efficiency = if v.trans_type == TransmissionType::Cvt {
            if v.vehicle_type == VehicleType::Motor {
                0.86
            } else {
                0.85
            }
        } else {
            (trans_efficiency * final_drive_efficiency).clamp(0.50, 0.99)
        };

        let cvt_max_ratio = gears[0].max(2.2);
        let cvt_min_ratio = gears[num_gears - 1].clamp(0.35, 0.65);

        Self {
            vehicle_type: v.vehicle_type,
            drive_type: v.drive,
            trans_type: v.trans_type,
            gears,
            num_gears,
            reverse_ratio,
            final_drive_ratio,
            wheel_radius_m,
            wheel_diameter_in,
            trans_efficiency,
            final_drive_efficiency,
            total_efficiency,
            gear_index: 0,
            cvt_ratio: cvt_max_ratio,
            cvt_min_ratio,
            cvt_max_ratio,
            idle_rpm: config.idle_rpm.max(400.0),
            redline_rpm: config.redline_rpm.max(1500.0),
            shift_in_progress: false,
            shift_from_gear: 0,
            shift_target_gear: 0,
            shift_elapsed_s: 0.0,
            shift_duration_s,
            shift_clunk_emitted: false,
            shift_sfx_seq: 0,
            last_shift_kind: ShiftSfxKind::None,
            shift_clutch_override: 1.0,
            ignition_cut_active: false,
            active_ratio_blend: 0.0,
            gear_whine_level: 0.0,
        }
    }

    pub fn gear_ratio_for_index(&self, gear: i8) -> f64 {
        match gear {
            -1 => self.reverse_ratio,
            0 => 0.0,
            g if g >= 1 => {
                if self.trans_type == TransmissionType::Cvt {
                    self.cvt_ratio
                } else {
                    let idx = ((g as usize) - 1).min(self.num_gears - 1);
                    self.gears[idx]
                }
            }
            _ => 0.0,
        }
    }

    pub fn current_gear_ratio(&self) -> f64 {
        if self.shift_in_progress
            && matches!(self.trans_type, TransmissionType::Dct | TransmissionType::Auto)
        {
            return self.active_ratio_blend;
        }
        self.gear_ratio_for_index(self.gear_index)
    }

    #[inline]
    pub fn total_ratio(&self) -> f64 {
        self.current_gear_ratio() * self.final_drive_ratio
    }

    pub fn request_shift_up(&mut self) {
        let current = if self.shift_in_progress {
            self.shift_target_gear
        } else {
            self.gear_index
        };
        let max_g = if self.trans_type == TransmissionType::Cvt {
            1
        } else {
            self.num_gears as i8
        };
        let next = (current + 1).min(max_g);
        self.begin_shift(next);
    }

    pub fn request_shift_down(&mut self) {
        let current = if self.shift_in_progress {
            self.shift_target_gear
        } else {
            self.gear_index
        };
        let min_g = if self.vehicle_type == VehicleType::Motor {
            0
        } else {
            -1
        };
        let next = (current - 1).max(min_g);
        self.begin_shift(next);
    }

    pub fn set_gear(&mut self, target: i8) {
        let max_g = if self.trans_type == TransmissionType::Cvt {
            1
        } else {
            self.num_gears as i8
        };
        let clamped = target.clamp(-1, max_g);
        self.begin_shift(clamped);
    }

    fn begin_shift(&mut self, target: i8) {
        if target == self.gear_index && !self.shift_in_progress {
            return;
        }
        self.shift_from_gear = self.gear_index;
        self.shift_target_gear = target;
        self.shift_elapsed_s = 0.0;
        self.shift_clunk_emitted = false;
        self.shift_in_progress = true;
        self.active_ratio_blend = self.gear_ratio_for_index(self.gear_index);

        // Emit immediate pop/cut SFX for DCT and Quickshifter upshifts.
        if matches!(self.trans_type, TransmissionType::Dct) && target > 0 {
            self.last_shift_kind = ShiftSfxKind::DctPop;
            self.shift_sfx_seq = self.shift_sfx_seq.wrapping_add(1);
            self.shift_clunk_emitted = true;
        } else if matches!(self.trans_type, TransmissionType::Quickshifter)
            && target > self.shift_from_gear
            && self.shift_from_gear >= 1
        {
            self.last_shift_kind = ShiftSfxKind::QuickshifterCut;
            self.shift_sfx_seq = self.shift_sfx_seq.wrapping_add(1);
            self.shift_clunk_emitted = true;
        }
    }

    /// Advances shift timing, CVT ratio targeting, and straight-cut gear whine telemetry.
    pub fn step(
        &mut self,
        dt: f64,
        wheel_omega_rad_s: f64,
        throttle_norm: f64,
    ) {
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }

        // CVT continuous optimal-RPM targeting when in forward drive (`gear >= 1`).
        if self.trans_type == TransmissionType::Cvt && self.gear_index >= 1 {
            let thr = throttle_norm.clamp(0.0, 1.0);
            let target_rpm =
                self.idle_rpm + (self.redline_rpm * 0.88 - self.idle_rpm) * thr.powf(0.75);
            let target_omega = target_rpm * (2.0 * std::f64::consts::PI / 60.0);
            let eff_wheel_omega = (wheel_omega_rad_s.abs() * self.final_drive_ratio).max(12.0);
            let desired_ratio =
                (target_omega / eff_wheel_omega).clamp(self.cvt_min_ratio, self.cvt_max_ratio);
            let max_slew = 2.8 * dt;
            let delta = (desired_ratio - self.cvt_ratio).clamp(-max_slew, max_slew);
            self.cvt_ratio = (self.cvt_ratio + delta).clamp(self.cvt_min_ratio, self.cvt_max_ratio);
        }

        if !self.shift_in_progress {
            self.shift_clutch_override = 1.0;
            self.ignition_cut_active = false;
            self.active_ratio_blend = self.gear_ratio_for_index(self.gear_index);
            self.update_gear_whine(wheel_omega_rad_s);
            return;
        }

        self.shift_elapsed_s += dt;
        let u = (self.shift_elapsed_s / self.shift_duration_s.max(0.005)).clamp(0.0, 1.0);

        match self.trans_type {
            TransmissionType::Manual => {
                if u < 0.30 {
                    self.shift_clutch_override = 1.0 - (u / 0.30);
                } else if u < 0.70 {
                    self.shift_clutch_override = 0.0;
                    if u >= 0.50 && !self.shift_clunk_emitted {
                        self.gear_index = self.shift_target_gear;
                        self.last_shift_kind = ShiftSfxKind::ManualClunk;
                        self.shift_sfx_seq = self.shift_sfx_seq.wrapping_add(1);
                        self.shift_clunk_emitted = true;
                    }
                } else {
                    self.gear_index = self.shift_target_gear;
                    self.shift_clutch_override = (u - 0.70) / 0.30;
                }
                self.ignition_cut_active = false;
            }
            TransmissionType::Dct => {
                // Fast pre-selected dual-clutch crossfade (~40 ms) with brief torque cut.
                let r0 = self.gear_ratio_for_index(self.shift_from_gear);
                let r1 = self.gear_ratio_for_index(self.shift_target_gear);
                self.active_ratio_blend = r0 + (r1 - r0) * u;
                self.shift_clutch_override = 0.90;
                self.ignition_cut_active = u < 0.60 && self.shift_target_gear > self.shift_from_gear;
                if u >= 0.50 {
                    self.gear_index = self.shift_target_gear;
                }
            }
            TransmissionType::Sequential => {
                if u < 0.45 {
                    self.shift_clutch_override = 0.15;
                    self.ignition_cut_active = self.shift_target_gear > self.shift_from_gear;
                } else {
                    if !self.shift_clunk_emitted {
                        self.gear_index = self.shift_target_gear;
                        self.last_shift_kind = ShiftSfxKind::SequentialClunk;
                        self.shift_sfx_seq = self.shift_sfx_seq.wrapping_add(1);
                        self.shift_clunk_emitted = true;
                    }
                    self.ignition_cut_active = false;
                    self.shift_clutch_override = 0.15 + 0.85 * ((u - 0.45) / 0.55);
                }
            }
            TransmissionType::Quickshifter => {
                self.shift_clutch_override = 1.0;
                self.ignition_cut_active = u < 0.85 && self.shift_target_gear > self.shift_from_gear;
                if u >= 0.50 {
                    self.gear_index = self.shift_target_gear;
                }
            }
            TransmissionType::Auto | TransmissionType::Cvt => {
                let r0 = self.gear_ratio_for_index(self.shift_from_gear);
                let r1 = self.gear_ratio_for_index(self.shift_target_gear);
                self.active_ratio_blend = r0 + (r1 - r0) * u;
                self.shift_clutch_override = 1.0;
                self.ignition_cut_active = false;
                if u >= 0.50 {
                    self.gear_index = self.shift_target_gear;
                }
            }
        }

        if u >= 1.0 {
            self.gear_index = self.shift_target_gear;
            self.shift_in_progress = false;
            self.shift_clutch_override = 1.0;
            self.ignition_cut_active = false;
            self.active_ratio_blend = self.gear_ratio_for_index(self.gear_index);
        }

        self.update_gear_whine(wheel_omega_rad_s);
    }

    fn update_gear_whine(&mut self, wheel_omega_rad_s: f64) {
        if self.trans_type == TransmissionType::Sequential && self.gear_index != 0 {
            let speed_factor = (wheel_omega_rad_s.abs() / 120.0).clamp(0.0, 1.0);
            self.gear_whine_level = (0.25 + 0.75 * speed_factor) as f32;
        } else {
            self.gear_whine_level = 0.0;
        }
    }
}
