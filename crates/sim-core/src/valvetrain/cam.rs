use crate::schema::{
    CamMode, EngineConfig, EngineLayout, HeadFlowCurve, RotaryPorting, ValvetrainType,
};
use std::f64::consts::PI;

const CFM_TO_M3_S_PER_28INH2O: f64 = 0.000_471_947_45;
const STD_TEST_DELTA_P_PA: f64 = 6_967.0; // 28 inH2O standard flowbench depression
const STD_AIR_RHO: f64 = 1.204;

#[inline(always)]
fn wrap_deg(d: f64, period: f64) -> f64 {
    if d >= 0.0 && d < period {
        d
    } else if d >= period && d < 2.0 * period {
        d - period
    } else if d < 0.0 && d >= -period {
        d + period
    } else {
        d.rem_euclid(period)
    }
}

/// Precomputed per-step invariants for `EngineController::evaluate_with_cache`.
#[derive(Debug, Clone, Copy)]
pub struct CamStepCache {
    is_rotary: bool,
    in_dur: f64,
    ex_dur: f64,
    in_max_lift: f64,
    ex_max_lift: f64,
    in_center: f64,
    ex_center: f64,
    in_adv: f64,
    ex_ret: f64,
    exp_p: f64,
    in_vel_scale: f64,
    ex_vel_scale: f64,
    valve_float_active: bool,
    in_hang: f64,
    ex_hang: f64,
    in_closing_start: f64,
    ex_closing_start: f64,
    float_lift_scale: f64,
    rpm_vel_factor: f64,
    cd_peak: f64,
    in_curtain_scale: f64,
    ex_curtain_scale: f64,
    in_throat_area: f64,
    ex_throat_area: f64,
    in_ld_scale: f64,
    ex_ld_scale: f64,
    eff_to_cfm: f64,
    rotary_port_max_area: f64,
    flow_attenuation: f64,
    vtec_engaged: bool,
    has_custom_curve: bool,
}

/// Instantaneous valve / port kinematic evaluation for a single cylinder or rotary face.
#[derive(Debug, Clone, Copy, Default)]
pub struct ValveSample {
    pub intake_lift_mm: f64,
    pub exhaust_lift_mm: f64,
    pub intake_lift_vel_m_s: f64,
    pub exhaust_lift_vel_m_s: f64,
    pub intake_curtain_area_m2: f64,
    pub exhaust_curtain_area_m2: f64,
    pub intake_eff_area_m2: f64,
    pub exhaust_eff_area_m2: f64,
    pub intake_cfm: f64,
    pub exhaust_cfm: f64,
    pub intake_cam_angle_rad: f64,
    pub exhaust_cam_angle_rad: f64,
    pub dp_dt_sharpness: f64,
    pub valve_float_active: bool,
    pub vtec_engaged: bool,
}

/// Digital valvetrain controller handling VTEC/VVA crossover, Dual VVT phasing,
/// SOHC/DOHC/Rotary porting differences, and valve float dynamics.
#[derive(Debug, Clone)]
pub struct EngineController {
    pub architecture: ValvetrainType,
    pub layout: EngineLayout,
    pub mode: CamMode,
    pub vtec_rpm: f64,
    pub vtec_engaged: bool,
    pub vtec_blend: f64, // 0.0 = low cam, 1.0 = high cam
    pub link_intake_exhaust: bool,

    pub intake_duration_deg: f64,
    pub intake_lift_mm: f64,
    pub intake_base_radius_mm: f64,
    pub exhaust_duration_deg: f64,
    pub exhaust_lift_mm: f64,
    pub exhaust_base_radius_mm: f64,
    pub lsa_deg: f64,

    pub dual_vvt_enabled: bool,
    pub intake_cam_advance_deg: f64,
    pub exhaust_cam_retard_deg: f64,

    pub rotary_porting: RotaryPorting,
    pub rotary_port_width_m: f64,

    pub avg_bore_m: f64,
    pub in_valve_count: f64,
    pub ex_valve_count: f64,
    pub in_valve_dia_m: f64,
    pub ex_valve_dia_m: f64,
    pub valve_float_rpm: f64,
    pub low_rpm_velocity_boost: f64,
    pub pent_roof_flame_bonus: f64,
    pub dp_dt_sharpness: f64,
    pub flow_attenuation: f64,
    pub custom_flow_curve: Option<HeadFlowCurve>,
}

impl EngineController {
    pub fn from_config(config: &EngineConfig) -> Self {
        let vt = &config.valvetrain;
        let total_cyls = config.total_cylinders().max(1);
        let avg_bore_mm = if config.banks.is_empty() {
            86.0
        } else {
            let sum: f64 = config
                .banks
                .iter()
                .map(|b| b.bore_mm.max(20.0) * b.cyls.max(1) as f64)
                .sum();
            sum / total_cyls as f64
        };
        let avg_bore_m = avg_bore_mm * 1e-3;

        let effective_arch = if config.layout == EngineLayout::Rotary {
            ValvetrainType::RotaryPort
        } else {
            vt.architecture
        };

        let (in_count, ex_count, in_ratio, ex_ratio, sharpness, pent_roof_bonus, low_vel) =
            match effective_arch {
                ValvetrainType::Sohc2V => (1.0, 1.0, 0.44, 0.37, 0.72, 1.00, 1.14),
                ValvetrainType::Sohc4V => (2.0, 2.0, 0.36, 0.31, 0.96, 1.06, 1.05),
                ValvetrainType::Dohc4V => (2.0, 2.0, 0.39, 0.33, 1.35, 1.16, 1.00),
                ValvetrainType::RotaryPort => (1.0, 1.0, 0.42, 0.42, 1.15, 0.94, 1.00),
            };

        // Rocker inertia penalty: SOHC-4V triggers valve float ~2000 RPM earlier than DOHC-4V
        // for the same spring/redline design envelope; SOHC-2V ~3500 RPM earlier.
        let dohc_float_ref = (config.redline_rpm.max(3000.0) * 1.38).clamp(12_000.0, 16_800.0);
        let valve_float_rpm = match effective_arch {
            ValvetrainType::Dohc4V => dohc_float_ref,
            ValvetrainType::Sohc4V => (dohc_float_ref - 2_000.0).clamp(9_500.0, 14_800.0),
            ValvetrainType::Sohc2V => (dohc_float_ref - 3_500.0).clamp(7_800.0, 13_300.0),
            ValvetrainType::RotaryPort => 24_000.0,
        };

        let (ex_dur, ex_lift, ex_base) = if vt.link_intake_exhaust {
            (
                vt.intake_duration_deg,
                vt.intake_lift_mm,
                vt.intake_base_radius_mm,
            )
        } else {
            (
                vt.exhaust_duration_deg,
                vt.exhaust_lift_mm,
                vt.exhaust_base_radius_mm,
            )
        };

        // LSA locked on SOHC architectures (only DOHC-4V unlocks independent Dual VVT)
        let dual_vvt_allowed = effective_arch == ValvetrainType::Dohc4V && vt.dual_vvt_enabled;
        let in_adv = if dual_vvt_allowed {
            vt.intake_cam_advance_deg.clamp(-30.0, 30.0)
        } else {
            0.0
        };
        let ex_ret = if dual_vvt_allowed {
            vt.exhaust_cam_retard_deg.clamp(-30.0, 30.0)
        } else {
            0.0
        };

        let rotary_cfg = config.rotary.clone().unwrap_or_default();

        Self {
            architecture: effective_arch,
            layout: config.layout,
            mode: vt.mode,
            vtec_rpm: vt.vtec_rpm.clamp(2000.0, 18_000.0),
            vtec_engaged: false,
            vtec_blend: 0.0,
            link_intake_exhaust: vt.link_intake_exhaust,
            intake_duration_deg: vt.intake_duration_deg.clamp(120.0, 350.0),
            intake_lift_mm: vt.intake_lift_mm.clamp(2.0, 22.0),
            intake_base_radius_mm: vt.intake_base_radius_mm.clamp(8.0, 30.0),
            exhaust_duration_deg: ex_dur.clamp(120.0, 350.0),
            exhaust_lift_mm: ex_lift.clamp(2.0, 22.0),
            exhaust_base_radius_mm: ex_base.clamp(8.0, 30.0),
            lsa_deg: vt.lsa_deg.clamp(90.0, 130.0),
            dual_vvt_enabled: dual_vvt_allowed,
            intake_cam_advance_deg: in_adv,
            exhaust_cam_retard_deg: ex_ret,
            rotary_porting: rotary_cfg.porting,
            rotary_port_width_m: (rotary_cfg.rotor_width_mm.max(20.0) * 1e-3),
            avg_bore_m,
            in_valve_count: in_count,
            ex_valve_count: ex_count,
            in_valve_dia_m: avg_bore_m * in_ratio,
            ex_valve_dia_m: avg_bore_m * ex_ratio,
            valve_float_rpm,
            low_rpm_velocity_boost: low_vel,
            pent_roof_flame_bonus: pent_roof_bonus,
            dp_dt_sharpness: sharpness,
            flow_attenuation: vt.flow_attenuation.clamp(0.2, 2.5),
            custom_flow_curve: None,
        }
    }

    pub fn set_flow_attenuation(&mut self, mult: f64) {
        if mult.is_finite() {
            self.flow_attenuation = mult.clamp(0.2, 2.5);
        }
    }

    #[must_use]
    pub fn with_flow_attenuation(mut self, mult: f64) -> Self {
        self.set_flow_attenuation(mult);
        self
    }

    pub fn set_custom_flow_curve(&mut self, curve: Option<HeadFlowCurve>) {
        self.custom_flow_curve = curve;
    }

    /// Updates VTEC hydraulic pin state with hysteresis & smooth ramp so there are no discontinuities.
    pub fn update_vtec_state(&mut self, rpm: f64, dt: f64) {
        let supports_vtec = self.mode == CamMode::VtecVva
            && matches!(
                self.architecture,
                ValvetrainType::Sohc4V | ValvetrainType::Dohc4V
            );
        if !supports_vtec {
            self.vtec_engaged = false;
            self.vtec_blend = 0.0;
            return;
        }
        let safe_rpm = if rpm.is_finite() { rpm.max(0.0) } else { 0.0 };
        if !self.vtec_engaged && safe_rpm >= self.vtec_rpm {
            self.vtec_engaged = true;
        } else if self.vtec_engaged && safe_rpm < (self.vtec_rpm - 150.0).max(1200.0) {
            self.vtec_engaged = false;
        }
        let target = if self.vtec_engaged { 1.0 } else { 0.0 };
        let tau = 0.005; // 5 ms hydraulic cam phaser lock transition
        let safe_dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        let alpha = (safe_dt / (tau + safe_dt)).clamp(0.0, 1.0);
        self.vtec_blend += alpha * (target - self.vtec_blend);
    }

    /// Effective intake & exhaust cam durations & lifts factoring in VTEC/VVA blend.
    #[inline]
    pub fn effective_cam_specs(&self) -> (f64, f64, f64, f64) {
        let supports_vtec = self.mode == CamMode::VtecVva
            && matches!(
                self.architecture,
                ValvetrainType::Sohc4V | ValvetrainType::Dohc4V
            );
        if !supports_vtec {
            return (
                self.intake_duration_deg,
                self.intake_lift_mm,
                self.exhaust_duration_deg,
                self.exhaust_lift_mm,
            );
        }
        let b = self.vtec_blend.clamp(0.0, 1.0);
        let in_dur = self.intake_duration_deg * (0.86 + 0.26 * b);
        let in_lift = self.intake_lift_mm * (0.76 + 0.40 * b);
        let ex_dur = self.exhaust_duration_deg * (0.88 + 0.22 * b);
        let ex_lift = self.exhaust_lift_mm * (0.78 + 0.36 * b);
        (in_dur, in_lift, ex_dur, ex_lift)
    }

    /// Effective Dual VVT timing offsets (always 0.0 for LSA-locked SOHC architectures).
    #[inline]
    pub fn effective_vvt_offsets(&self) -> (f64, f64) {
        if self.architecture == ValvetrainType::Dohc4V && self.dual_vvt_enabled {
            (self.intake_cam_advance_deg, self.exhaust_cam_retard_deg)
        } else {
            (0.0, 0.0)
        }
    }

    /// Precomputes step-constant cam, VTEC, VVT, valve-float, and port-flow parameters
    /// once per substep across all cylinders.
    #[inline]
    pub fn prepare_step_cache(&self, rpm: f64, omega_rad_s: f64) -> CamStepCache {
        let is_rotary =
            self.architecture == ValvetrainType::RotaryPort || self.layout == EngineLayout::Rotary;
        let safe_rpm = if rpm.is_finite() { rpm.max(0.0) } else { 0.0 };
        let omega_deg_s = omega_rad_s.max(0.0).to_degrees();
        let eff_to_cfm =
            (2.0 * STD_TEST_DELTA_P_PA / STD_AIR_RHO).sqrt() / CFM_TO_M3_S_PER_28INH2O;

        if is_rotary {
            let (ex_open, ex_close, in_open, in_close, area_scale) = match self.rotary_porting {
                RotaryPorting::SidePort => (210.0, 525.0, 555.0, 855.0, 0.85),
                RotaryPorting::PeripheralPort => (185.0, 595.0, 475.0, 880.0, 1.32),
            };
            let in_dur = in_close - in_open;
            let ex_dur = ex_close - ex_open;
            return CamStepCache {
                is_rotary: true,
                in_dur,
                ex_dur,
                in_max_lift: self.intake_lift_mm,
                ex_max_lift: self.exhaust_lift_mm,
                in_center: 0.5 * (in_open + in_close),
                ex_center: 0.5 * (ex_open + ex_close),
                in_adv: 0.0,
                ex_ret: 0.0,
                exp_p: 1.25,
                in_vel_scale: (omega_deg_s / in_dur.max(1.0)) * 1e-3,
                ex_vel_scale: (omega_deg_s / ex_dur.max(1.0)) * 1e-3,
                valve_float_active: false,
                in_hang: 0.0,
                ex_hang: 0.0,
                in_closing_start: 0.0,
                ex_closing_start: 0.0,
                float_lift_scale: 1.0,
                rpm_vel_factor: 1.0,
                cd_peak: 0.80,
                in_curtain_scale: 0.0,
                ex_curtain_scale: 0.0,
                in_throat_area: 0.0,
                ex_throat_area: 0.0,
                in_ld_scale: 0.0,
                ex_ld_scale: 0.0,
                eff_to_cfm,
                rotary_port_max_area: (self.rotary_port_width_m * 0.026 * area_scale).max(2.0e-4),
                flow_attenuation: self.flow_attenuation.clamp(0.2, 2.5),
                vtec_engaged: false,
                has_custom_curve: false,
            };
        }

        let (in_dur, in_max_lift, ex_dur, ex_max_lift) = self.effective_cam_specs();
        let (in_adv, ex_ret) = self.effective_vvt_offsets();
        let in_center = wrap_deg(360.0 + self.lsa_deg - in_adv, 720.0);
        let ex_center = wrap_deg(360.0 - self.lsa_deg + ex_ret, 720.0);
        let exp_p = match self.architecture {
            ValvetrainType::Sohc2V => 1.85,
            ValvetrainType::Sohc4V => 1.45,
            ValvetrainType::Dohc4V => 1.15,
            ValvetrainType::RotaryPort => 1.25,
        };

        let valve_float_active = safe_rpm > self.valve_float_rpm;
        let (in_hang, ex_hang, float_lift_scale) = if valve_float_active {
            let sev = ((safe_rpm - self.valve_float_rpm) / 1600.0).clamp(0.0, 1.0);
            (
                sev * 0.24 * in_max_lift,
                sev * 0.22 * ex_max_lift,
                1.0 - 0.12 * sev,
            )
        } else {
            (0.0, 0.0, 1.0)
        };

        let (cd_peak, port_eff) = match self.architecture {
            ValvetrainType::Sohc2V => (0.68, 0.72),
            ValvetrainType::Sohc4V => (0.76, 0.85),
            ValvetrainType::Dohc4V => (0.83, 0.96),
            ValvetrainType::RotaryPort => (0.80, 0.92),
        };

        CamStepCache {
            is_rotary: false,
            in_dur,
            ex_dur,
            in_max_lift,
            ex_max_lift,
            in_center,
            ex_center,
            in_adv,
            ex_ret,
            exp_p,
            in_vel_scale: (omega_deg_s / in_dur.max(1.0)) * 1e-3,
            ex_vel_scale: (omega_deg_s / ex_dur.max(1.0)) * 1e-3,
            valve_float_active,
            in_hang,
            ex_hang,
            in_closing_start: in_center + in_dur * 0.5,
            ex_closing_start: ex_center + ex_dur * 0.5,
            float_lift_scale,
            rpm_vel_factor: self.low_rpm_velocity_factor(safe_rpm),
            cd_peak,
            in_curtain_scale: self.in_valve_count * PI * self.in_valve_dia_m * 1e-3,
            ex_curtain_scale: self.ex_valve_count * PI * self.ex_valve_dia_m * 1e-3,
            in_throat_area: self.in_valve_count
                * 0.25
                * PI
                * self.in_valve_dia_m
                * self.in_valve_dia_m
                * port_eff,
            ex_throat_area: self.ex_valve_count
                * 0.25
                * PI
                * self.ex_valve_dia_m
                * self.ex_valve_dia_m
                * port_eff,
            in_ld_scale: 1e-3 / self.in_valve_dia_m.max(0.005),
            ex_ld_scale: 1e-3 / self.ex_valve_dia_m.max(0.005),
            eff_to_cfm,
            rotary_port_max_area: 0.0,
            flow_attenuation: self.flow_attenuation.clamp(0.2, 2.5),
            vtec_engaged: self.vtec_engaged,
            has_custom_curve: self.custom_flow_curve.is_some(),
        }
    }

    /// Evaluates valve kinematics using precomputed `CamStepCache` (avoids redundant per-cylinder work).
    #[inline]
    pub fn evaluate_with_cache(&self, cache: &CamStepCache, local_cycle_deg: f64) -> ValveSample {
        if cache.is_rotary {
            return self.evaluate_rotary_port_cached(cache, local_cycle_deg);
        }

        let (mut in_lift, in_d_du) = lobe_eval_cycle(
            local_cycle_deg,
            cache.in_center,
            cache.in_dur,
            cache.in_max_lift,
            cache.exp_p,
            720.0,
        );
        let (mut ex_lift, ex_d_du) = lobe_eval_cycle(
            local_cycle_deg,
            cache.ex_center,
            cache.ex_dur,
            cache.ex_max_lift,
            cache.exp_p,
            720.0,
        );

        if cache.valve_float_active {
            let in_closing_dist = wrap_deg(local_cycle_deg - cache.in_closing_start, 720.0);
            if in_closing_dist < 110.0 {
                let bounce = (1.0 - in_closing_dist / 110.0)
                    * (0.65 + 0.35 * (in_closing_dist * 0.25).sin().abs());
                in_lift = in_lift.max(cache.in_hang * bounce);
            }
            let ex_closing_dist = wrap_deg(local_cycle_deg - cache.ex_closing_start, 720.0);
            if ex_closing_dist < 95.0 {
                let bounce = (1.0 - ex_closing_dist / 95.0)
                    * (0.65 + 0.35 * (ex_closing_dist * 0.25).sin().abs());
                ex_lift = ex_lift.max(cache.ex_hang * bounce);
            }
            in_lift *= cache.float_lift_scale;
            ex_lift *= cache.float_lift_scale;
        }

        let in_vel_m_s = in_d_du * cache.in_vel_scale;
        let ex_vel_m_s = ex_d_du * cache.ex_vel_scale;

        let (in_curtain, in_eff, in_cfm) = if in_lift <= 1e-6 {
            (0.0, 0.0, 0.0)
        } else if cache.has_custom_curve {
            self.valve_flow_metrics(in_lift, true, cache.rpm_vel_factor)
        } else {
            let curtain = cache.in_curtain_scale * in_lift;
            let ld = (in_lift * cache.in_ld_scale).clamp(0.0, 0.6);
            let cd = (0.58 + 0.35 * (ld / 0.14).min(1.0) - 0.38 * (ld - 0.14).max(0.0))
                .clamp(0.35, cache.cd_peak);
            let raw_eff = curtain * cd;
            let denom = (raw_eff * raw_eff + cache.in_throat_area * cache.in_throat_area)
                .sqrt()
                .max(1e-12);
            let eff = ((raw_eff * cache.in_throat_area) / denom * cache.rpm_vel_factor
                * cache.flow_attenuation)
                .max(0.0);
            (curtain, eff, eff * cache.eff_to_cfm)
        };

        let (ex_curtain, ex_eff, ex_cfm) = if ex_lift <= 1e-6 {
            (0.0, 0.0, 0.0)
        } else if cache.has_custom_curve {
            self.valve_flow_metrics(ex_lift, false, 1.0)
        } else {
            let curtain = cache.ex_curtain_scale * ex_lift;
            let ld = (ex_lift * cache.ex_ld_scale).clamp(0.0, 0.6);
            let cd = (0.58 + 0.35 * (ld / 0.14).min(1.0) - 0.38 * (ld - 0.14).max(0.0))
                .clamp(0.35, cache.cd_peak);
            let raw_eff = curtain * cd;
            let denom = (raw_eff * raw_eff + cache.ex_throat_area * cache.ex_throat_area)
                .sqrt()
                .max(1e-12);
            let eff = ((raw_eff * cache.ex_throat_area) / denom * cache.flow_attenuation).max(0.0);
            (curtain, eff, eff * cache.eff_to_cfm)
        };

        let in_cam_angle_rad = wrap_deg((local_cycle_deg - cache.in_adv) * 0.5, 360.0).to_radians();
        let ex_cam_angle_rad = wrap_deg((local_cycle_deg + cache.ex_ret) * 0.5, 360.0).to_radians();

        ValveSample {
            intake_lift_mm: in_lift,
            exhaust_lift_mm: ex_lift,
            intake_lift_vel_m_s: in_vel_m_s,
            exhaust_lift_vel_m_s: ex_vel_m_s,
            intake_curtain_area_m2: in_curtain,
            exhaust_curtain_area_m2: ex_curtain,
            intake_eff_area_m2: in_eff,
            exhaust_eff_area_m2: ex_eff,
            intake_cfm: in_cfm,
            exhaust_cfm: ex_cfm,
            intake_cam_angle_rad: in_cam_angle_rad,
            exhaust_cam_angle_rad: ex_cam_angle_rad,
            dp_dt_sharpness: self.dp_dt_sharpness,
            valve_float_active: cache.valve_float_active,
            vtec_engaged: cache.vtec_engaged,
        }
    }

    fn evaluate_rotary_port_cached(&self, cache: &CamStepCache, local_ecc_deg: f64) -> ValveSample {
        let theta = wrap_deg(local_ecc_deg, 1080.0);
        let (in_lift, in_d_du) = lobe_eval_cycle(
            theta,
            cache.in_center,
            cache.in_dur,
            cache.in_max_lift,
            1.25,
            1080.0,
        );
        let (ex_lift, ex_d_du) = lobe_eval_cycle(
            theta,
            cache.ex_center,
            cache.ex_dur,
            cache.ex_max_lift,
            1.25,
            1080.0,
        );

        let in_vel_m_s = in_d_du * cache.in_vel_scale;
        let ex_vel_m_s = ex_d_du * cache.ex_vel_scale;

        let in_frac = (in_lift / cache.in_max_lift.max(1.0)).clamp(0.0, 1.0);
        let ex_frac = (ex_lift / cache.ex_max_lift.max(1.0)).clamp(0.0, 1.0);

        let in_curtain = cache.rotary_port_max_area * in_frac;
        let ex_curtain = cache.rotary_port_max_area * ex_frac;
        let in_eff = in_curtain * 0.84 * cache.flow_attenuation;
        let ex_eff = ex_curtain * 0.86 * cache.flow_attenuation;
        let in_cfm = in_eff * cache.eff_to_cfm;
        let ex_cfm = ex_eff * cache.eff_to_cfm;

        let cam_rad = (theta / 3.0).to_radians();
        ValveSample {
            intake_lift_mm: in_lift,
            exhaust_lift_mm: ex_lift,
            intake_lift_vel_m_s: in_vel_m_s,
            exhaust_lift_vel_m_s: ex_vel_m_s,
            intake_curtain_area_m2: in_curtain,
            exhaust_curtain_area_m2: ex_curtain,
            intake_eff_area_m2: in_eff,
            exhaust_eff_area_m2: ex_eff,
            intake_cfm: in_cfm,
            exhaust_cfm: ex_cfm,
            intake_cam_angle_rad: cam_rad,
            exhaust_cam_angle_rad: cam_rad,
            dp_dt_sharpness: self.dp_dt_sharpness,
            valve_float_active: false,
            vtec_engaged: false,
        }
    }

    /// Evaluates valve lift, velocity, effective flow area, CFM, and valve-float state
    /// at a given local cylinder cycle angle (`0..720` deg for piston, `0..1080` deg for rotary).
    pub fn evaluate_at_cycle_deg(
        &self,
        local_cycle_deg: f64,
        rpm: f64,
        omega_rad_s: f64,
    ) -> ValveSample {
        let cache = self.prepare_step_cache(rpm, omega_rad_s);
        self.evaluate_with_cache(&cache, local_cycle_deg)
    }

    #[inline]
    pub fn low_rpm_velocity_factor(&self, rpm: f64) -> f64 {
        match self.architecture {
            ValvetrainType::Sohc2V => {
                // Strong low-RPM port tumble velocity boost, drops off as port chokes at high RPM
                if rpm < 3200.0 {
                    self.low_rpm_velocity_boost
                } else {
                    let drop = ((rpm - 3200.0) / 5500.0).clamp(0.0, 0.24);
                    (self.low_rpm_velocity_boost - drop).max(0.84)
                }
            }
            ValvetrainType::Sohc4V => {
                if rpm < 3500.0 {
                    1.04
                } else {
                    1.00
                }
            }
            ValvetrainType::Dohc4V => 1.00,
            ValvetrainType::RotaryPort => 1.00,
        }
    }

    /// Computes `(curtain_area_m2, effective_flow_area_m2, cfm_at_28inh2o)` for a given lift.
    pub fn valve_flow_metrics(
        &self,
        lift_mm: f64,
        is_intake: bool,
        vel_mult: f64,
    ) -> (f64, f64, f64) {
        if lift_mm <= 1e-6 {
            return (0.0, 0.0, 0.0);
        }
        let (n_valves, dia_m) = if is_intake {
            (self.in_valve_count, self.in_valve_dia_m)
        } else {
            (self.ex_valve_count, self.ex_valve_dia_m)
        };
        let lift_m = lift_mm * 1e-3;
        let curtain_area = n_valves * PI * dia_m * lift_m;

        // If a custom JSON HeadFlowCurve matches this architecture, interpolate CFM from it.
        if let Some(ref curve) = self.custom_flow_curve {
            let cfm_tbl = if is_intake {
                &curve.intake_cfm
            } else {
                &curve.exhaust_cfm
            };
            if curve.lift_mm.len() >= 2 && curve.lift_mm.len() == cfm_tbl.len() {
                let cfm = (interp_curve(&curve.lift_mm, cfm_tbl, lift_mm) * self.flow_attenuation)
                    .max(0.0);
                let eff_area = cfm_to_eff_area(cfm);
                return (curtain_area, eff_area, cfm);
            }
        }

        // Physical port throat saturation + architectural Cd curve:
        // Low lift: curtain-limited (Cd ~ 0.62..0.78)
        // High lift (L/D > 0.25): transitions smoothly toward port throat limit
        let ld = (lift_m / dia_m.max(0.005)).clamp(0.0, 0.6);
        let (cd_peak, port_eff) = match self.architecture {
            ValvetrainType::Sohc2V => (0.68, 0.72),
            ValvetrainType::Sohc4V => (0.76, 0.85),
            ValvetrainType::Dohc4V => (0.83, 0.96),
            ValvetrainType::RotaryPort => (0.80, 0.92),
        };
        let cd_curtain = (0.58 + 0.35 * (ld / 0.14).min(1.0) - 0.38 * (ld - 0.14).max(0.0))
            .clamp(0.35, cd_peak);
        let throat_area = n_valves * 0.25 * PI * dia_m * dia_m * port_eff;

        // Harmonic blend of curtain area and port throat choke limit
        let raw_curtain_eff = curtain_area * cd_curtain;
        let eff_area = (raw_curtain_eff * throat_area)
            / (raw_curtain_eff.powi(2) + throat_area.powi(2)).sqrt().max(1e-12);
        let eff_area = (eff_area * vel_mult * self.flow_attenuation.clamp(0.2, 2.5)).max(0.0);
        let cfm = eff_area_to_cfm(eff_area);
        (curtain_area, eff_area, cfm)
    }

    /// Convenience helper returning maximum theoretical head flow CFM at configured lift.
    pub fn peak_head_cfm(&self, is_intake: bool) -> f64 {
        let lift = if is_intake {
            self.intake_lift_mm
        } else {
            self.exhaust_lift_mm
        };
        self.valve_flow_metrics(lift, is_intake, 1.0).2
    }
}

#[inline]
fn lobe_eval_cycle(
    cycle_deg: f64,
    center_deg: f64,
    duration_deg: f64,
    max_lift_mm: f64,
    exp_p: f64,
    period_deg: f64,
) -> (f64, f64) {
    let dur = duration_deg.max(10.0);
    let half = 0.5 * dur;
    let half_period = 0.5 * period_deg;
    let mut delta = cycle_deg - center_deg;
    if delta.abs() > period_deg {
        delta = delta.rem_euclid(period_deg);
    }
    if delta > half_period {
        delta -= period_deg;
    } else if delta < -half_period {
        delta += period_deg;
    }
    if delta.abs() >= half {
        return (0.0, 0.0);
    }
    let u = (delta + half) / dur; // 0..1
    let (s, cos_val) = (PI * u).sin_cos();
    let sin_val = s.max(0.0);
    if sin_val > 1e-6 {
        let s_pm1 = sin_val.powf(exp_p - 1.0);
        (
            max_lift_mm * sin_val * s_pm1,
            max_lift_mm * exp_p * PI * s_pm1 * cos_val,
        )
    } else if sin_val > 0.0 {
        (max_lift_mm * sin_val.powf(exp_p), 0.0)
    } else {
        (0.0, 0.0)
    }
}

#[inline]
pub fn eff_area_to_cfm(eff_area_m2: f64) -> f64 {
    // Q = A_eff * sqrt(2 * dP / rho)
    let vel = (2.0 * STD_TEST_DELTA_P_PA / STD_AIR_RHO).sqrt();
    (eff_area_m2 * vel) / CFM_TO_M3_S_PER_28INH2O
}

#[inline]
pub fn cfm_to_eff_area(cfm: f64) -> f64 {
    let vel = (2.0 * STD_TEST_DELTA_P_PA / STD_AIR_RHO).sqrt();
    (cfm * CFM_TO_M3_S_PER_28INH2O) / vel
}

fn interp_curve(xs: &[f64], ys: &[f64], x: f64) -> f64 {
    if x <= xs[0] {
        return ys[0] * (x / xs[0].max(1e-6)).clamp(0.0, 1.0);
    }
    let last = xs.len() - 1;
    if x >= xs[last] {
        return ys[last];
    }
    for i in 0..last {
        if x >= xs[i] && x <= xs[i + 1] {
            let span = (xs[i + 1] - xs[i]).max(1e-9);
            let t = (x - xs[i]) / span;
            return ys[i] + t * (ys[i + 1] - ys[i]);
        }
    }
    ys[last]
}
