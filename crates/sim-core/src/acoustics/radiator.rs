use crate::schema::ValvetrainType;
use crate::types::AcousticSampleFrame;
use std::f64::consts::PI;

const REF_SPEED_OF_SOUND: f64 = 420.0;
const RAD_PULSE_GAIN_EXH: f64 = 3.85;
const RAD_DERIV_GAIN_EXH: f64 = 0.00100;
const RAD_PULSE_GAIN_INT: f64 = 5.6;
const RAD_DERIV_GAIN_INT: f64 = 0.0026;

/// Instantaneous physical inputs fed to `MonopoleRadiator` at each simulation step.
#[derive(Debug, Clone, Copy, Default)]
pub struct AcousticRadiatorInput {
    pub exh_mass_flux_kg_s: f64,
    pub int_mass_flux_kg_s: f64,
    pub exh_exit_vel_m_s: f64,
    pub int_exit_vel_m_s: f64,
    pub exh_valve_vel_m_s: f64,
    pub int_valve_vel_m_s: f64,
    pub total_valve_lift_vel_m_s: f64,
    pub dp_dt_sharpness: f64,
    pub engine_rpm: f64,
    pub crank_angle_rad: f64,
    pub valvetrain_type: ValvetrainType,
    pub cyl_count: usize,
    pub is_itb: bool,
    pub muffler_cutoff_hz: f64,
    pub chamber_damping: f64,
    pub dt: f64,
}

/// Aeroacoustic monopole & turbulence radiator synthesizing raw procedural pressure waveforms
/// from 1D FVM exhaust exits, intake mouths, and valvetrain mechanics with zero heap allocation.
#[derive(Debug, Clone)]
pub struct MonopoleRadiator {
    initialized: bool,
    prev_exh_mass_flux: f64,
    prev_int_mass_flux: f64,
    prev_d_exh_dt: f64,
    prev_d_int_dt: f64,
    exh_deriv_lp: f64,
    exh_flux_lp: f64,
    int_flux_lp: f64,
    exh_svf_ic1: f64,
    exh_svf_ic2: f64,
    exh_post_lp: f64,
    int_svf_ic1: f64,
    int_svf_ic2: f64,
    int_post_lp: f64,
    prev_exh_raw: f64,
    prev_exh_dc: f64,
    prev_int_raw: f64,
    prev_int_dc: f64,
    exh_noise_lp: f64,
    int_noise_lp: f64,
    exh_env_lp: f64,
    int_env_lp: f64,
    mech_phase: f64,
    rng_state: u64,
}

impl Default for MonopoleRadiator {
    fn default() -> Self {
        Self::new()
    }
}

impl MonopoleRadiator {
    pub fn new() -> Self {
        Self {
            initialized: false,
            prev_exh_mass_flux: 0.0,
            prev_int_mass_flux: 0.0,
            prev_d_exh_dt: 0.0,
            prev_d_int_dt: 0.0,
            exh_deriv_lp: 0.0,
            exh_flux_lp: 0.0,
            int_flux_lp: 0.0,
            exh_svf_ic1: 0.0,
            exh_svf_ic2: 0.0,
            exh_post_lp: 0.0,
            int_svf_ic1: 0.0,
            int_svf_ic2: 0.0,
            int_post_lp: 0.0,
            prev_exh_raw: 0.0,
            prev_exh_dc: 0.0,
            prev_int_raw: 0.0,
            prev_int_dc: 0.0,
            exh_noise_lp: 0.0,
            int_noise_lp: 0.0,
            exh_env_lp: 0.0,
            int_env_lp: 0.0,
            mech_phase: 0.0,
            rng_state: 0x9E37_79B9_7F4A_7C15,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    #[inline]
    fn next_white_noise(&mut self) -> f64 {
        // Fast zero-allocation xorshift64* returning [-1.0, 1.0]
        let mut x = self.rng_state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.rng_state = if x == 0 { 0x9E37_79B9_7F4A_7C15 } else { x };
        let val = self.rng_state.wrapping_mul(0x2545_F491_4F6C_DD1D);
        let norm = (val >> 11) as f64 / ((1_u64 << 53) as f64);
        norm * 2.0 - 1.0
    }

    /// Synthesizes one strictly finite `AcousticSampleFrame` for the current simulation step.
    /// Zero heap allocation.
    pub fn process_step(&mut self, input: &AcousticRadiatorInput) -> AcousticSampleFrame {
        let dt = if input.dt.is_finite() && input.dt > 1e-8 {
            input.dt.clamp(1e-8, 0.05)
        } else {
            return AcousticSampleFrame::default();
        };

        let rpm = sanitize_val(input.engine_rpm, 0.0, 0.0, 30_000.0);
        let exh_flux = sanitize_val(input.exh_mass_flux_kg_s, 0.0, -50.0, 50.0);
        let int_flux = sanitize_val(input.int_mass_flux_kg_s, 0.0, -50.0, 50.0);

        if rpm < 1.0 && exh_flux.abs() < 1e-5 && int_flux.abs() < 1e-5 {
            self.initialized = true;
            self.prev_exh_mass_flux = exh_flux;
            self.prev_int_mass_flux = int_flux;
            self.prev_d_exh_dt = 0.0;
            self.prev_d_int_dt = 0.0;
            self.exh_deriv_lp = 0.0;
            self.exh_flux_lp = exh_flux;
            self.int_flux_lp = int_flux;
            self.exh_svf_ic1 = 0.0;
            self.exh_svf_ic2 = 0.0;
            self.exh_post_lp = 0.0;
            self.int_svf_ic1 = 0.0;
            self.int_svf_ic2 = 0.0;
            self.int_post_lp = 0.0;
            self.prev_exh_raw = 0.0;
            self.prev_exh_dc = 0.0;
            self.prev_int_raw = 0.0;
            self.prev_int_dc = 0.0;
            self.exh_noise_lp = 0.0;
            self.int_noise_lp = 0.0;
            self.exh_env_lp = 0.0;
            self.int_env_lp = 0.0;
            return AcousticSampleFrame::default();
        }

        if !self.initialized {
            self.prev_exh_mass_flux = exh_flux;
            self.prev_int_mass_flux = int_flux;
            self.prev_d_exh_dt = 0.0;
            self.prev_d_int_dt = 0.0;
            self.exh_deriv_lp = 0.0;
            self.exh_flux_lp = exh_flux;
            self.int_flux_lp = int_flux;
            self.initialized = true;
        }

        // 1. Acoustic Monopole & Unsteady Exit Pulse Radiation:
        // Separate steady mean flow & sub-audible <36 Hz ramp/DC drift so 30-250 Hz firing fundamental
        // stays intact without sub-30 Hz step-throttle surge, combined with dF/dt + d2F/dt2 crack.
        let flux_dc_r = (-2.0 * PI * 36.0 * dt).exp().clamp(0.80, 0.9999);
        self.exh_flux_lp += (1.0 - flux_dc_r) * (exh_flux - self.exh_flux_lp);
        self.int_flux_lp += (1.0 - flux_dc_r) * (int_flux - self.int_flux_lp);
        let exh_flux_ac = exh_flux - self.exh_flux_lp;
        let int_flux_ac = int_flux - self.int_flux_lp;

        let d_exh_dt = soft_clamp((exh_flux - self.prev_exh_mass_flux) / dt, 650.0);
        let d_int_dt = soft_clamp((int_flux - self.prev_int_mass_flux) / dt, 650.0);
        // Discrete blowdown shock-edge acceleration emphasizing sharp 1.5-6 kHz valve crackle
        let dt_ref = 1.0 / 18_000.0;
        let dd_exh = soft_clamp((d_exh_dt - self.prev_d_exh_dt) * (dt_ref / dt).sqrt(), 650.0);
        let dd_int = soft_clamp((d_int_dt - self.prev_d_int_dt) * (dt_ref / dt).sqrt(), 650.0);
        self.prev_exh_mass_flux = exh_flux;
        self.prev_int_mass_flux = int_flux;
        self.prev_d_exh_dt = d_exh_dt;
        self.prev_d_int_dt = d_int_dt;

        let sharpness = sanitize_val(input.dp_dt_sharpness, 1.0, 0.4, 2.0);
        let cyl_norm = (input.cyl_count.max(1) as f64).sqrt().recip();
        let itb_gain = if input.is_itb { 1.35 } else { 1.0 };

        let damp = if input.chamber_damping.is_finite() && input.chamber_damping > 0.0 {
            input.chamber_damping.clamp(0.05, 1.5)
        } else {
            0.65
        };
        let damp_loud = (1.10 - 0.22 * damp).clamp(0.72, 1.12);
        let damp_hf = (1.24 - 0.28 * damp).clamp(0.78, 1.30);

        // Band-limited monopole derivative plateau (~540 Hz): +6 dB/oct radiation slope across 100-540 Hz
        // without over-peaking 700+ Hz on high-RPM single-cylinder engines.
        let deriv_lp_a = (1.0 - (-2.0 * PI * 540.0 * dt).exp()).clamp(0.02, 0.90);
        self.exh_deriv_lp += deriv_lp_a * (d_exh_dt - self.exh_deriv_lp);

        let raw_mono_exh = (exh_flux_ac * RAD_PULSE_GAIN_EXH
            + (self.exh_deriv_lp * 0.00280 + d_exh_dt * RAD_DERIV_GAIN_EXH + dd_exh * 0.00033)
                * sharpness
                * damp_hf)
            * cyl_norm
            * damp_loud;
        let raw_mono_int = (int_flux_ac * RAD_PULSE_GAIN_INT
            + (d_int_dt * RAD_DERIV_GAIN_INT + dd_int * 0.0006) * damp_hf)
            * itb_gain
            * cyl_norm;

        // 2. Proportional true-RMS aerodynamic shear & valve curtain turbulence (crest-factor fair for 1-cyl and 4-cyl alike)
        let u_exh_exit = sanitize_val(input.exh_exit_vel_m_s.abs(), 0.0, 0.0, 800.0) / REF_SPEED_OF_SOUND;
        let u_exh_valve = sanitize_val(input.exh_valve_vel_m_s.abs(), 0.0, 0.0, 800.0) / REF_SPEED_OF_SOUND;
        let u_int_exit = sanitize_val(input.int_exit_vel_m_s.abs(), 0.0, 0.0, 800.0) / REF_SPEED_OF_SOUND;
        let u_int_valve = sanitize_val(input.int_valve_vel_m_s.abs(), 0.0, 0.0, 800.0) / REF_SPEED_OF_SOUND;

        let mono_exh = nonlinear_blowdown_steepen(raw_mono_exh, 0.82, 0.42);
        let mono_int = nonlinear_blowdown_steepen(raw_mono_int, 0.36, 0.18);

        let env_alpha = (1.0 - (-dt / 0.055).exp()).clamp(0.0005, 0.25);
        let inst_exh_e =
            (mono_exh.abs() + (u_exh_exit + 0.65 * u_exh_valve) * 0.12 * cyl_norm).clamp(0.0, 1.5);
        let inst_int_e =
            (mono_int.abs() + (u_int_exit + 0.65 * u_int_valve) * 0.16 * cyl_norm).clamp(0.0, 1.5);
        self.exh_env_lp += env_alpha * (inst_exh_e * inst_exh_e - self.exh_env_lp);
        self.int_env_lp += env_alpha * (inst_int_e * inst_int_e - self.int_env_lp);
        let exh_rms_env = self.exh_env_lp.max(0.0).sqrt();
        let int_rms_env = self.int_env_lp.max(0.0).sqrt();

        let rpm_flow_scale = if rpm > 10.0 {
            (0.98 + 2.15 * (rpm / 6500.0)).clamp(0.98, 3.50)
        } else {
            0.0
        };
        let exh_turb_amp = (exh_rms_env * 0.78 * rpm_flow_scale * damp_hf).min(1.55);
        let int_turb_amp = (int_rms_env * 0.34 * rpm_flow_scale * itb_gain).min(0.65);

        let w1 = self.next_white_noise();
        let w2 = self.next_white_noise();
        let lp_alpha = (dt / (0.000_020 + dt)).clamp(0.15, 0.92);
        self.exh_noise_lp += lp_alpha * (w1 - self.exh_noise_lp);
        self.int_noise_lp += lp_alpha * (w2 - self.int_noise_lp);
        let exh_turb_bp = (w1 - 0.78 * self.exh_noise_lp) * exh_turb_amp;
        let int_turb_bp = (w2 - 0.86 * self.int_noise_lp) * int_turb_amp;

        let exh_in = mono_exh + exh_turb_bp;
        let int_in = mono_int + int_turb_bp;

        // 2b. Physical 2nd-order TPT SVF Muffler Acoustic Chamber & Intake Airbox Low-Pass (6.5-8.5 kHz)
        let exh_fc = if input.muffler_cutoff_hz.is_finite() && input.muffler_cutoff_hz > 100.0 {
            input.muffler_cutoff_hz.clamp(6_500.0, 8_500.0)
        } else {
            7_400.0
        };
        let exh_zeta = (0.55 + 0.45 * damp).clamp(0.45, 1.15);
        let svf_exh = step_svf_lp(
            exh_in,
            exh_fc,
            exh_zeta,
            dt,
            &mut self.exh_svf_ic1,
            &mut self.exh_svf_ic2,
        );
        // Gentle tailpipe Helmholtz radiation rolloff above primary audio cutoff (~1.35 * fc)
        let exh_post_a = (1.0 - (-2.0 * PI * (exh_fc * 1.35) * dt).exp()).clamp(0.05, 0.95);
        self.exh_post_lp += exh_post_a * (svf_exh - self.exh_post_lp);
        let raw_exh = self.exh_post_lp;

        let int_fc = if input.is_itb { 8_200.0 } else { 6_900.0 };
        let svf_int = step_svf_lp(
            int_in,
            int_fc,
            0.80,
            dt,
            &mut self.int_svf_ic1,
            &mut self.int_svf_ic2,
        );
        let int_post_a = (1.0 - (-2.0 * PI * (int_fc * 1.35) * dt).exp()).clamp(0.05, 0.95);
        self.int_post_lp += int_post_a * (svf_int - self.int_post_lp);
        let raw_int = self.int_post_lp;

        // 3. First-order ~36 Hz subsonic DC blocker on monopole channels (removes sub-30Hz mud while keeping >= 38 Hz bass strong)
        let dc_r = (-2.0 * PI * 36.0 * dt).exp().clamp(0.85, 0.9999);
        let dc_exh = raw_exh - self.prev_exh_raw + dc_r * self.prev_exh_dc;
        self.prev_exh_raw = raw_exh;
        self.prev_exh_dc = sanitize_val(dc_exh, 0.0, -4.0, 4.0);

        let dc_int = raw_int - self.prev_int_raw + dc_r * self.prev_int_dc;
        self.prev_int_raw = raw_int;
        self.prev_int_dc = sanitize_val(dc_int, 0.0, -4.0, 4.0);

        // 4. Subtle mechanical valvetrain bed: SOHC rocker tick vs DOHC dual-cam whirr
        let cam_freq_hz = (rpm / 120.0).max(0.0);
        self.mech_phase = (self.mech_phase + 2.0 * PI * cam_freq_hz * dt).rem_euclid(2.0 * PI);
        let lift_vel = sanitize_val(input.total_valve_lift_vel_m_s.abs(), 0.0, 0.0, 80.0);
        let rpm_bed_amp = (rpm / 8000.0).clamp(0.0, 1.4);

        let mech = match input.valvetrain_type {
            ValvetrainType::Sohc2V | ValvetrainType::Sohc4V => {
                // Rocker arm tick: sharper transient from valve seating velocity + subtle cam harmonics
                let tick = (lift_vel * 0.014).min(0.048) * (self.mech_phase * 4.0).sin()
                    + (lift_vel * 0.008).min(0.025) * (self.mech_phase * 28.0).sin();
                let rocker_harmonic = 0.012 * rpm_bed_amp * (self.mech_phase * 2.0).sin();
                tick + rocker_harmonic
            }
            ValvetrainType::Dohc4V => {
                // Dual-cam high-frequency whirr + subtle bucket follower texture
                let dual_cam_whirr = 0.011 * rpm_bed_amp * (self.mech_phase * 12.0).sin()
                    + 0.005 * rpm_bed_amp * (self.mech_phase * 24.0).sin();
                let follower = (lift_vel * 0.004).min(0.016) * (self.mech_phase * 6.0).cos();
                dual_cam_whirr + follower
            }
            ValvetrainType::RotaryPort => {
                // Smooth rotor gear & apex seal glide bed
                0.008 * rpm_bed_amp * (self.mech_phase * 3.0).sin()
            }
        };

        let exhaust_sample = soft_limit(self.prev_exh_dc * 0.62) as f32;
        let intake_sample = soft_limit(self.prev_int_dc * 0.62) as f32;
        let mechanical_sample = soft_limit(mech) as f32;
        let mixed_raw = 0.72 * exhaust_sample as f64 + 0.25 * intake_sample as f64 + 0.16 * mechanical_sample as f64;
        let mixed_sample = soft_limit(mixed_raw) as f32;

        AcousticSampleFrame {
            exhaust_sample: ensure_finite_f32(exhaust_sample),
            intake_sample: ensure_finite_f32(intake_sample),
            mechanical_sample: ensure_finite_f32(mechanical_sample),
            mixed_sample: ensure_finite_f32(mixed_sample),
        }
    }
}

#[inline]
fn soft_clamp(v: f64, limit: f64) -> f64 {
    if !v.is_finite() || limit <= 0.0 {
        0.0
    } else {
        limit * (v / limit).tanh()
    }
}

#[inline]
fn nonlinear_blowdown_steepen(x: f64, asym_k: f64, odd_k: f64) -> f64 {
    if !x.is_finite() || x.abs() < 1e-12 {
        0.0
    } else {
        let norm_asym = x / (0.011 + x.abs());
        let steep = x * (1.0 + asym_k * norm_asym);
        let s = (steep * 2.1).tanh();
        steep * 0.90 + odd_k * 0.08 * s * (1.0 - s * s * 0.35)
    }
}

#[inline]
fn step_svf_lp(
    x: f64,
    cutoff_hz: f64,
    zeta: f64,
    dt: f64,
    ic1: &mut f64,
    ic2: &mut f64,
) -> f64 {
    let safe_x = sanitize_val(x, 0.0, -16.0, 16.0);
    let nyquist_safe_fc = cutoff_hz.min(0.45 / dt.max(1e-8));
    let g = (PI * nyquist_safe_fc * dt).tan().clamp(1e-4, 6.0);
    let k = 2.0 * zeta;
    let a1 = 1.0 / (1.0 + g * (g + k));
    let a2 = g * a1;
    let a3 = g * a2;
    let v3 = safe_x - *ic2;
    let v1 = a1 * *ic1 + a2 * v3;
    let v2 = *ic2 + a2 * *ic1 + a3 * v3;
    *ic1 = 2.0 * v1 - *ic1;
    *ic2 = 2.0 * v2 - *ic2;
    if !ic1.is_finite() || !ic2.is_finite() {
        *ic1 = 0.0;
        *ic2 = 0.0;
        return 0.0;
    }
    v2
}

#[inline]
fn sanitize_val(v: f64, fallback: f64, min: f64, max: f64) -> f64 {
    if v.is_finite() {
        v.clamp(min, max)
    } else {
        fallback
    }
}

#[inline]
fn soft_limit(v: f64) -> f64 {
    if !v.is_finite() {
        0.0
    } else {
        // Smooth tanh soft ceiling at +-0.86 (~ -1.3 dBFS) so dynamic range stays strictly < -0.5 dBFS without clipping
        0.86 * (v / 0.86).tanh()
    }
}

#[inline]
fn ensure_finite_f32(v: f32) -> f32 {
    if v.is_finite() {
        v
    } else {
        0.0
    }
}
