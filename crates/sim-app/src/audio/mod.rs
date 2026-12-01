pub mod convolver;
pub mod dc_resampler;
pub mod limiter;
pub mod sfx_sampler;

pub use convolver::EnvIrPreset;

use convolver::{IrBank, PartitionedConvolver};
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{BufferSize, FromSample, Sample, SampleFormat, SizedSample, Stream, StreamConfig};
use dc_resampler::DcResampler;
use limiter::CrossfadeLimiter;
use rtrb::{Consumer, Producer, RingBuffer};
use sfx_sampler::{SfxBank, SfxMixParams, SfxSampler};
use sim_core::{AcousticSampleFrame, ShiftSfxKind, TelemetrySnapshot};
use std::f32::consts::PI;
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicU64, Ordering};

const DSP_CHUNK_FRAMES: usize = 512;
const RING_CAPACITY: usize = 32_768;
const STARTUP_PREFILL_FRAMES: usize = 2048;
const DEFAULT_SAMPLE_RATE_HZ: u32 = 48_000;
const DEFAULT_SIM_FREQ_HZ: f32 = 18_000.0;

#[inline]
fn shift_kind_to_u8(kind: ShiftSfxKind) -> u8 {
    match kind {
        ShiftSfxKind::None => 0,
        ShiftSfxKind::ManualClunk => 1,
        ShiftSfxKind::DctPop => 2,
        ShiftSfxKind::QuickshifterCut => 3,
        ShiftSfxKind::SequentialClunk => 4,
    }
}

#[inline]
fn shift_kind_from_u8(v: u8) -> ShiftSfxKind {
    match v {
        1 => ShiftSfxKind::ManualClunk,
        2 => ShiftSfxKind::DctPop,
        3 => ShiftSfxKind::QuickshifterCut,
        4 => ShiftSfxKind::SequentialClunk,
        _ => ShiftSfxKind::None,
    }
}

#[inline]
fn store_f32(atom: &AtomicU32, val: f32, fallback: f32) {
    let clean = if val.is_finite() { val } else { fallback };
    atom.store(clean.to_bits(), Ordering::Relaxed);
}

#[inline]
fn load_f32(atom: &AtomicU32, fallback: f32) -> f32 {
    let v = f32::from_bits(atom.load(Ordering::Relaxed));
    if v.is_finite() { v } else { fallback }
}

/// Strictly lock-free atomic control & telemetry state shared between the simulation/UI
/// threads and the real-time `cpal` audio callback. Contains zero mutexes or allocations.
pub struct AudioControlState {
    master_volume_bits: AtomicU32,
    muted: AtomicBool,
    env_ir_preset: AtomicU8,
    convolution_mix_bits: AtomicU32,
    hf_boost_gain_bits: AtomicU32,
    lf_noise_level_bits: AtomicU32,
    hf_noise_level_bits: AtomicU32,
    leveler_enabled: AtomicBool,
    audio_paused: AtomicBool,
    suppress_underrun: AtomicBool,
    crossfade_seq: AtomicU64,

    sim_freq_hz_bits: AtomicU32,
    time_warp_bits: AtomicU32,
    rpm_bits: AtomicU32,
    throttle_norm_bits: AtomicU32,
    engine_load_norm_bits: AtomicU32,
    gear_whine_level_bits: AtomicU32,

    starter_on: AtomicBool,
    ignition_on: AtomicBool,
    has_turbo: AtomicBool,
    turbo_can_spool: AtomicBool,
    turbo_rpm_bits: AtomicU32,
    max_turbo_rpm_bits: AtomicU32,
    boost_psi_bits: AtomicU32,
    has_supercharger: AtomicBool,
    sc_boost_psi_bits: AtomicU32,

    ignition_click_seq: AtomicU64,
    shift_clunk_seq: AtomicU64,
    bov_flutter_seq: AtomicU64,
    last_shift_kind: AtomicU8,
}

impl Default for AudioControlState {
    fn default() -> Self {
        Self::new()
    }
}

impl AudioControlState {
    pub fn new() -> Self {
        Self {
            master_volume_bits: AtomicU32::new(0.90_f32.to_bits()),
            muted: AtomicBool::new(false),
            env_ir_preset: AtomicU8::new(EnvIrPreset::DynoRoom as u8),
            convolution_mix_bits: AtomicU32::new(0.45_f32.to_bits()),
            hf_boost_gain_bits: AtomicU32::new(0.40_f32.to_bits()),
            lf_noise_level_bits: AtomicU32::new(0.08_f32.to_bits()),
            hf_noise_level_bits: AtomicU32::new(0.05_f32.to_bits()),
            leveler_enabled: AtomicBool::new(true),
            audio_paused: AtomicBool::new(false),
            suppress_underrun: AtomicBool::new(false),
            crossfade_seq: AtomicU64::new(0),
            sim_freq_hz_bits: AtomicU32::new(DEFAULT_SIM_FREQ_HZ.to_bits()),
            time_warp_bits: AtomicU32::new(1.0_f32.to_bits()),
            rpm_bits: AtomicU32::new(0.0_f32.to_bits()),
            throttle_norm_bits: AtomicU32::new(0.0_f32.to_bits()),
            engine_load_norm_bits: AtomicU32::new(0.0_f32.to_bits()),
            gear_whine_level_bits: AtomicU32::new(0.0_f32.to_bits()),
            starter_on: AtomicBool::new(false),
            ignition_on: AtomicBool::new(false),
            has_turbo: AtomicBool::new(false),
            turbo_can_spool: AtomicBool::new(false),
            turbo_rpm_bits: AtomicU32::new(0.0_f32.to_bits()),
            max_turbo_rpm_bits: AtomicU32::new(160_000.0_f32.to_bits()),
            boost_psi_bits: AtomicU32::new(0.0_f32.to_bits()),
            has_supercharger: AtomicBool::new(false),
            sc_boost_psi_bits: AtomicU32::new(0.0_f32.to_bits()),
            ignition_click_seq: AtomicU64::new(0),
            shift_clunk_seq: AtomicU64::new(0),
            bov_flutter_seq: AtomicU64::new(0),
            last_shift_kind: AtomicU8::new(0),
        }
    }

    pub fn update_from_snapshot(&self, snap: &TelemetrySnapshot, gear_whine_level: f32) {
        let sim_freq = if snap.sim_freq_hz.is_finite() {
            snap.sim_freq_hz.clamp(400.0, 400_000.0)
        } else {
            DEFAULT_SIM_FREQ_HZ
        };
        let warp = if snap.time_warp.is_finite() {
            snap.time_warp.clamp(0.05, 1.0)
        } else {
            1.0
        };
        let rpm = if snap.rpm.is_finite() {
            (snap.rpm as f32).clamp(0.0, 35_000.0)
        } else {
            0.0
        };
        let throttle_norm = if snap.throttle_pct.is_finite() {
            (snap.throttle_pct * 0.01).clamp(0.0, 1.0)
        } else {
            0.0
        };

        store_f32(&self.sim_freq_hz_bits, sim_freq, DEFAULT_SIM_FREQ_HZ);
        store_f32(&self.time_warp_bits, warp, 1.0);
        store_f32(&self.rpm_bits, rpm, 0.0);
        store_f32(&self.throttle_norm_bits, throttle_norm, 0.0);
        store_f32(&self.engine_load_norm_bits, snap.engine_load_norm, 0.0);
        store_f32(&self.gear_whine_level_bits, gear_whine_level, 0.0);

        self.starter_on.store(snap.starter_on, Ordering::Relaxed);
        self.ignition_on.store(snap.ignition_on, Ordering::Relaxed);
        self.has_turbo.store(snap.has_turbo, Ordering::Relaxed);
        self.turbo_can_spool
            .store(snap.turbo_can_spool, Ordering::Relaxed);
        store_f32(&self.turbo_rpm_bits, snap.turbo_rpm, 0.0);
        store_f32(&self.max_turbo_rpm_bits, snap.max_turbo_rpm, 160_000.0);
        store_f32(&self.boost_psi_bits, snap.boost_psi, 0.0);
        self.has_supercharger
            .store(snap.has_supercharger, Ordering::Relaxed);
        store_f32(&self.sc_boost_psi_bits, snap.sc_boost_psi, 0.0);

        self.last_shift_kind
            .store(shift_kind_to_u8(snap.sfx.last_shift_kind), Ordering::Relaxed);
        self.ignition_click_seq
            .store(snap.sfx.ignition_click_seq, Ordering::Release);
        self.shift_clunk_seq
            .store(snap.sfx.shift_clunk_seq, Ordering::Release);
        self.bov_flutter_seq
            .store(snap.sfx.bov_flutter_seq, Ordering::Release);
    }

    pub fn set_sim_freq_hz(&self, freq_hz: f32) {
        let clamped = if freq_hz.is_finite() {
            freq_hz.clamp(400.0, 400_000.0)
        } else {
            DEFAULT_SIM_FREQ_HZ
        };
        store_f32(&self.sim_freq_hz_bits, clamped, DEFAULT_SIM_FREQ_HZ);
    }

    pub fn set_master_volume(&self, vol: f32) {
        let clamped = if vol.is_finite() {
            vol.clamp(0.0, 1.5)
        } else {
            0.9
        };
        store_f32(&self.master_volume_bits, clamped, 0.9);
    }

    pub fn set_muted(&self, muted: bool) {
        self.muted.store(muted, Ordering::Relaxed);
    }

    pub fn set_env_ir(&self, preset: EnvIrPreset) {
        self.env_ir_preset.store(preset as u8, Ordering::Release);
    }

    pub fn set_convolution_mix(&self, mix: f32) {
        let clamped = if mix.is_finite() {
            mix.clamp(0.0, 1.0)
        } else {
            0.45
        };
        store_f32(&self.convolution_mix_bits, clamped, 0.45);
    }

    pub fn set_hf_boost_gain(&self, gain: f32) {
        let clamped = if gain.is_finite() {
            gain.clamp(0.0, 2.0)
        } else {
            0.40
        };
        store_f32(&self.hf_boost_gain_bits, clamped, 0.40);
    }

    pub fn set_lf_noise_level(&self, level: f32) {
        let clamped = if level.is_finite() {
            level.clamp(0.0, 1.0)
        } else {
            0.08
        };
        store_f32(&self.lf_noise_level_bits, clamped, 0.08);
    }

    pub fn set_hf_noise_level(&self, level: f32) {
        let clamped = if level.is_finite() {
            level.clamp(0.0, 1.0)
        } else {
            0.05
        };
        store_f32(&self.hf_noise_level_bits, clamped, 0.05);
    }

    pub fn set_leveler_enabled(&self, enabled: bool) {
        self.leveler_enabled.store(enabled, Ordering::Relaxed);
    }

    pub fn set_audio_paused(&self, paused: bool) {
        self.audio_paused.store(paused, Ordering::Release);
    }

    pub fn set_suppress_underrun(&self, suppress: bool) {
        self.suppress_underrun.store(suppress, Ordering::Release);
    }

    pub fn trigger_crossfade(&self) {
        self.crossfade_seq.fetch_add(1, Ordering::Release);
    }

    #[inline]
    pub fn sim_freq_hz(&self) -> f32 {
        load_f32(&self.sim_freq_hz_bits, DEFAULT_SIM_FREQ_HZ).clamp(400.0, 400_000.0)
    }

    #[inline]
    pub fn master_volume(&self) -> f32 {
        load_f32(&self.master_volume_bits, 0.9).clamp(0.0, 1.5)
    }

    #[inline]
    pub fn is_muted(&self) -> bool {
        self.muted.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn env_ir(&self) -> EnvIrPreset {
        EnvIrPreset::from_u8(self.env_ir_preset.load(Ordering::Acquire))
    }

    #[inline]
    pub fn convolution_mix(&self) -> f32 {
        load_f32(&self.convolution_mix_bits, 0.45).clamp(0.0, 1.0)
    }

    #[inline]
    pub fn hf_boost_gain(&self) -> f32 {
        load_f32(&self.hf_boost_gain_bits, 0.40).clamp(0.0, 2.0)
    }

    #[inline]
    pub fn lf_noise_level(&self) -> f32 {
        load_f32(&self.lf_noise_level_bits, 0.08).clamp(0.0, 1.0)
    }

    #[inline]
    pub fn hf_noise_level(&self) -> f32 {
        load_f32(&self.hf_noise_level_bits, 0.05).clamp(0.0, 1.0)
    }

    #[inline]
    pub fn is_leveler_enabled(&self) -> bool {
        self.leveler_enabled.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn is_audio_paused(&self) -> bool {
        self.audio_paused.load(Ordering::Acquire)
    }

    #[inline]
    pub fn is_underrun_suppressed(&self) -> bool {
        self.suppress_underrun.load(Ordering::Acquire)
    }

    #[inline]
    pub fn crossfade_seq(&self) -> u64 {
        self.crossfade_seq.load(Ordering::Acquire)
    }

    #[inline]
    fn read_sfx_params(&self) -> SfxMixParams {
        let bov_seq = self.bov_flutter_seq.load(Ordering::Acquire);
        let shift_seq = self.shift_clunk_seq.load(Ordering::Acquire);
        let ign_seq = self.ignition_click_seq.load(Ordering::Acquire);
        SfxMixParams {
            rpm: load_f32(&self.rpm_bits, 0.0),
            starter_on: self.starter_on.load(Ordering::Relaxed),
            gear_whine_level: load_f32(&self.gear_whine_level_bits, 0.0),
            has_turbo: self.has_turbo.load(Ordering::Relaxed),
            turbo_can_spool: self.turbo_can_spool.load(Ordering::Relaxed),
            turbo_rpm: load_f32(&self.turbo_rpm_bits, 0.0),
            max_turbo_rpm: load_f32(&self.max_turbo_rpm_bits, 160_000.0),
            boost_psi: load_f32(&self.boost_psi_bits, 0.0),
            has_supercharger: self.has_supercharger.load(Ordering::Relaxed),
            sc_boost_psi: load_f32(&self.sc_boost_psi_bits, 0.0),
            time_warp: load_f32(&self.time_warp_bits, 1.0),
            ignition_click_seq: ign_seq,
            shift_clunk_seq: shift_seq,
            bov_flutter_seq: bov_seq,
            last_shift_kind: shift_kind_from_u8(self.last_shift_kind.load(Ordering::Relaxed)),
        }
    }
}

/// Real-time audio telemetry exposed lock-free to UI diagnostics.
#[derive(Debug, Clone)]
pub struct AudioDiagnostics {
    pub callback_frames: u64,
    pub underruns: u64,
    pub peak_dbfs: f32,
    pub active_device: String,
    pub sample_rate_hz: u32,
    pub is_live_device: bool,
    pub input_buffer_fill: f32,
    pub latency_ms: f32,
}

#[derive(Default)]
struct SharedDiagnosticsCounters {
    callback_frames: AtomicU64,
    underruns: AtomicU64,
    peak_linear_bits: AtomicU32,
    input_buffer_fill_bits: AtomicU32,
    latency_ms_bits: AtomicU32,
    stream_errors: AtomicU64,
}

impl SharedDiagnosticsCounters {
    fn record(
        &self,
        frames: u64,
        underrun: bool,
        block_peak: f32,
        input_buffer_fill: f32,
        latency_ms: f32,
    ) {
        self.callback_frames.fetch_add(frames, Ordering::Relaxed);
        if underrun {
            self.underruns.fetch_add(1, Ordering::Relaxed);
        }
        let prev = f32::from_bits(self.peak_linear_bits.load(Ordering::Relaxed));
        let clean_peak = if block_peak.is_finite() {
            block_peak.max(0.0)
        } else {
            0.0
        };
        // Smooth decay for UI peak meter without losing transients
        let smoothed = if clean_peak > prev {
            clean_peak
        } else {
            prev * 0.88 + clean_peak * 0.12
        };
        self.peak_linear_bits
            .store(smoothed.to_bits(), Ordering::Relaxed);
        let clean_fill = if input_buffer_fill.is_finite() {
            input_buffer_fill.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let clean_lat = if latency_ms.is_finite() {
            latency_ms.clamp(0.0, 5_000.0)
        } else {
            0.0
        };
        self.input_buffer_fill_bits
            .store(clean_fill.to_bits(), Ordering::Relaxed);
        self.latency_ms_bits
            .store(clean_lat.to_bits(), Ordering::Relaxed);
    }
}

/// Per-block metrics returned by `AudioDspProcessor::process_interleaved_stereo`.
#[derive(Debug, Clone, Copy, Default)]
pub struct DspBlockStats {
    pub frames_processed: u64,
    pub underrun_occurred: bool,
    pub peak_linear: f32,
    pub input_buffer_fill: f32,
    pub latency_ms: f32,
}

#[inline]
fn soft_clamp_deriv(v: f32, limit: f32) -> f32 {
    if !v.is_finite() || limit <= 0.0 {
        return 0.0;
    }
    limit * (v / limit).tanh()
}

/// First-order high-shelf EQ + bandwidth-limited, soft-clamped proportional derivative
/// filter (`+HF ∝ dF/dt`) for blowdown edge crispness and IC combustion rasp.
/// Strictly zero heap allocations.
#[derive(Debug, Clone)]
struct HighShelfEq {
    lp_state: f32,
    lp_alpha: f32,
    smoothed_boost: f32,
    param_alpha: f32,
    prev_x: f32,
    deriv_lp1: f32,
    deriv_lp2: f32,
    deriv_bw_alpha: f32,
    deriv_rate_scale: f32,
    base_deriv_gain: f32,
    boost_deriv_scale: f32,
    deriv_soft_limit: f32,
}

impl HighShelfEq {
    fn new(
        cutoff_hz: f32,
        initial_boost: f32,
        base_deriv_gain: f32,
        boost_deriv_scale: f32,
        deriv_ref_hz: f32,
        deriv_bw_hz: f32,
        sample_rate_hz: u32,
    ) -> Self {
        let sr = (sample_rate_hz as f32).clamp(8_000.0, 192_000.0);
        let lp_alpha = 1.0 - (-2.0 * PI * cutoff_hz.clamp(200.0, 0.45 * sr) / sr).exp();
        let param_alpha = 1.0 - (-1.0 / (0.012 * sr)).exp();
        let bw_hz = deriv_bw_hz.clamp(500.0, 0.42 * sr);
        let deriv_bw_alpha = 1.0 - (-2.0 * PI * bw_hz / sr).exp();
        let deriv_rate_scale = sr / (2.0 * PI * deriv_ref_hz.max(200.0));
        Self {
            lp_state: 0.0,
            lp_alpha,
            smoothed_boost: initial_boost,
            param_alpha,
            prev_x: 0.0,
            deriv_lp1: 0.0,
            deriv_lp2: 0.0,
            deriv_bw_alpha,
            deriv_rate_scale,
            base_deriv_gain: base_deriv_gain.max(0.0),
            boost_deriv_scale: boost_deriv_scale.max(0.0),
            deriv_soft_limit: 0.70,
        }
    }

    #[inline]
    fn process(&mut self, x: f32, target_boost: f32) -> f32 {
        let safe_x = if x.is_finite() { x } else { 0.0 };
        let safe_b = if target_boost.is_finite() {
            target_boost.clamp(0.0, 2.5)
        } else {
            self.smoothed_boost
        };
        self.smoothed_boost += self.param_alpha * (safe_b - self.smoothed_boost);
        self.lp_state += self.lp_alpha * (safe_x - self.lp_state);
        if !self.lp_state.is_finite() {
            self.lp_state = 0.0;
        }
        let hp = safe_x - self.lp_state;

        // Bandwidth-limited, soft-clamped derivative emphasis (+HF ∝ dF/dt):
        // Stage-1 LP suppresses Nyquist sample steps before tanh saturation, and Stage-2 LP
        // suppresses upper odd harmonics so sharp blowdown edges stay punchy without buzzer fizz.
        let raw_deriv = (safe_x - self.prev_x) * self.deriv_rate_scale;
        self.prev_x = safe_x;
        self.deriv_lp1 += self.deriv_bw_alpha * (raw_deriv - self.deriv_lp1);
        if !self.deriv_lp1.is_finite() {
            self.deriv_lp1 = 0.0;
        }
        let clamped_deriv = soft_clamp_deriv(self.deriv_lp1, self.deriv_soft_limit);
        self.deriv_lp2 += self.deriv_bw_alpha * (clamped_deriv - self.deriv_lp2);
        if !self.deriv_lp2.is_finite() {
            self.deriv_lp2 = 0.0;
        }
        let deriv_gain = self.base_deriv_gain + self.boost_deriv_scale * self.smoothed_boost;

        safe_x + self.smoothed_boost * hp + deriv_gain * self.deriv_lp2
    }
}

/// Zero-allocation broadband LF rumble + HF aerodynamic turbulence noise synthesizer.
#[derive(Debug, Clone)]
struct TurbulenceNoiseGen {
    rng_state: u64,
    lf_lp_state: f32,
    hf_lp_state: f32,
    lf_alpha: f32,
    hf_alpha: f32,
    smoothed_amp: f32,
    amp_alpha: f32,
}

impl TurbulenceNoiseGen {
    fn new(sample_rate_hz: u32) -> Self {
        let sr = (sample_rate_hz as f32).clamp(8_000.0, 192_000.0);
        Self {
            rng_state: 0x517C_C1B7_2722_0A95,
            lf_lp_state: 0.0,
            hf_lp_state: 0.0,
            lf_alpha: 1.0 - (-2.0 * PI * 115.0 / sr).exp(),
            hf_alpha: 1.0 - (-2.0 * PI * 2_800.0 / sr).exp(),
            smoothed_amp: 0.0,
            amp_alpha: 1.0 - (-1.0 / (0.025 * sr)).exp(),
        }
    }

    #[inline]
    fn next_white(&mut self) -> f32 {
        let mut x = self.rng_state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.rng_state = if x == 0 { 0x517C_C1B7_2722_0A95 } else { x };
        let val = self.rng_state.wrapping_mul(0x2545_F491_4F6C_DD1D);
        let norm = (val >> 11) as f32 / ((1_u64 << 53) as f32);
        norm * 2.0 - 1.0
    }

    #[inline]
    fn next_lf_hf(&mut self, target_amp: f32, lf_level: f32, hf_level: f32) -> (f32, f32) {
        let clean_target = if target_amp.is_finite() {
            target_amp.clamp(0.0, 0.25)
        } else {
            0.0
        };
        self.smoothed_amp += self.amp_alpha * (clean_target - self.smoothed_amp);
        if self.smoothed_amp < 1e-5 && clean_target <= 0.0 {
            self.smoothed_amp = 0.0;
            self.lf_lp_state = 0.0;
            self.hf_lp_state = 0.0;
            return (0.0, 0.0);
        }
        let lf_scale = if lf_level.is_finite() {
            lf_level.clamp(0.0, 1.0) * 12.0
        } else {
            0.08 * 12.0
        };
        let hf_scale = if hf_level.is_finite() {
            hf_level.clamp(0.0, 1.0) * 0.45
        } else {
            0.05 * 0.45
        };
        let w = self.next_white();
        self.lf_lp_state += self.lf_alpha * (w - self.lf_lp_state);
        self.hf_lp_state += self.hf_alpha * (w - self.hf_lp_state);
        let lf = self.lf_lp_state * self.smoothed_amp * lf_scale;
        let hf = (w - self.hf_lp_state) * self.smoothed_amp * hf_scale;
        (lf, hf)
    }
}

/// Complete standalone, real-time-safe audio DSP pipeline:
/// `DcResampler` -> EQ `+HF` & LF/HF turbulence -> separate `Exhaust` & `Intake`
/// partitioned FFT optional environment IR convolvers (`Conv.`) + `SfxSampler`
/// -> dynamic gain -> 3.5 ms crossfade & soft limiter.
///
/// Exhaust combustion & pipe resonance come 100% from pure 1D FVM physics.
/// Strictly zero heap allocation inside `process_interleaved_stereo`.
pub struct AudioDspProcessor {
    resampler: DcResampler,
    exhaust_convolver: PartitionedConvolver,
    intake_convolver: PartitionedConvolver,
    sfx_sampler: SfxSampler,
    limiter: CrossfadeLimiter,
    exh_hf_eq: HighShelfEq,
    int_hf_eq: HighShelfEq,
    turbulence: TurbulenceNoiseGen,
    dyn_rms_sq: f32,
    dyn_gain: f32,
    dyn_rms_alpha: f32,
    dyn_gain_alpha: f32,

    // Pre-allocated chunk scratch arrays (zero heap allocation during DSP callback).
    scratch_exh: [f32; DSP_CHUNK_FRAMES],
    scratch_int: [f32; DSP_CHUNK_FRAMES],
    scratch_mech: [f32; DSP_CHUNK_FRAMES],
    scratch_conv_exh_l: [f32; DSP_CHUNK_FRAMES],
    scratch_conv_exh_r: [f32; DSP_CHUNK_FRAMES],
    scratch_conv_int_l: [f32; DSP_CHUNK_FRAMES],
    scratch_conv_int_r: [f32; DSP_CHUNK_FRAMES],
    scratch_sfx_l: [f32; DSP_CHUNK_FRAMES],
    scratch_sfx_r: [f32; DSP_CHUNK_FRAMES],
    scratch_mix_l: [f32; DSP_CHUNK_FRAMES],
    scratch_mix_r: [f32; DSP_CHUNK_FRAMES],
}

impl AudioDspProcessor {
    /// Strict constructor verifying all audio assets (`audio_manifest.json`,
    /// 2 env IR WAVs, 7 SFX WAVs) load cleanly from `assets_dir`.
    pub fn try_new(assets_dir: &Path, sample_rate_hz: u32) -> Result<Self, String> {
        let ir_bank = Arc::new(IrBank::try_load(assets_dir, sample_rate_hz)?);
        let sfx_bank = Arc::new(SfxBank::try_load(assets_dir)?);
        Ok(Self::from_banks(ir_bank, sfx_bank, sample_rate_hz))
    }

    /// Graceful constructor used by runtime `AudioEngine::start`, falling back cleanly if assets
    /// are missing without panicking.
    pub fn new(assets_dir: &Path, sample_rate_hz: u32) -> Self {
        let ir_bank = Arc::new(IrBank::load_or_fallback(assets_dir, sample_rate_hz));
        let sfx_bank = Arc::new(SfxBank::load_or_fallback(assets_dir));
        Self::from_banks(ir_bank, sfx_bank, sample_rate_hz)
    }

    fn from_banks(ir_bank: Arc<IrBank>, sfx_bank: Arc<SfxBank>, sample_rate_hz: u32) -> Self {
        let sr = (sample_rate_hz as f32).clamp(8_000.0, 192_000.0);
        Self {
            resampler: DcResampler::new(sample_rate_hz),
            exhaust_convolver: PartitionedConvolver::new(
                Arc::clone(&ir_bank),
                sample_rate_hz,
                EnvIrPreset::DynoRoom,
                1.0,
            ),
            intake_convolver: PartitionedConvolver::new(
                ir_bank,
                sample_rate_hz,
                EnvIrPreset::DynoRoom,
                0.62,
            ),
            sfx_sampler: SfxSampler::new(sfx_bank, sample_rate_hz),
            limiter: CrossfadeLimiter::new(sample_rate_hz),
            exh_hf_eq: HighShelfEq::new(3_400.0, 0.34, 0.012, 1.08, 1_300.0, 3_800.0, sample_rate_hz),
            int_hf_eq: HighShelfEq::new(3_600.0, 0.42, 0.012, 0.90, 1_500.0, 4_200.0, sample_rate_hz),
            turbulence: TurbulenceNoiseGen::new(sample_rate_hz),
            dyn_rms_sq: 0.0,
            dyn_gain: 1.0,
            dyn_rms_alpha: 1.0 - (-1.0 / (0.080 * sr)).exp(),
            dyn_gain_alpha: 1.0 - (-1.0 / (0.320 * sr)).exp(),
            scratch_exh: [0.0; DSP_CHUNK_FRAMES],
            scratch_int: [0.0; DSP_CHUNK_FRAMES],
            scratch_mech: [0.0; DSP_CHUNK_FRAMES],
            scratch_conv_exh_l: [0.0; DSP_CHUNK_FRAMES],
            scratch_conv_exh_r: [0.0; DSP_CHUNK_FRAMES],
            scratch_conv_int_l: [0.0; DSP_CHUNK_FRAMES],
            scratch_conv_int_r: [0.0; DSP_CHUNK_FRAMES],
            scratch_sfx_l: [0.0; DSP_CHUNK_FRAMES],
            scratch_sfx_r: [0.0; DSP_CHUNK_FRAMES],
            scratch_mix_l: [0.0; DSP_CHUNK_FRAMES],
            scratch_mix_r: [0.0; DSP_CHUNK_FRAMES],
        }
    }

    #[inline]
    pub fn limiter_fade_samples(&self) -> usize {
        self.limiter.fade_len_samples()
    }

    #[inline]
    pub fn sfx_bank(&self) -> &SfxBank {
        self.sfx_sampler.bank()
    }

    /// Processes an arbitrarily sized interleaved stereo `[L0, R0, L1, R1, ...]` output buffer
    /// in fixed chunks with strictly zero heap allocation, zero locks, and zero I/O.
    pub fn process_interleaved_stereo(
        &mut self,
        consumer: &mut Consumer<AcousticSampleFrame>,
        control: &AudioControlState,
        out_interleaved_stereo: &mut [f32],
    ) -> DspBlockStats {
        let total_frames = out_interleaved_stereo.len() / 2;
        if total_frames == 0 {
            return DspBlockStats::default();
        }

        let sim_freq_hz =
            load_f32(&control.sim_freq_hz_bits, DEFAULT_SIM_FREQ_HZ).clamp(400.0, 400_000.0);
        let time_warp = load_f32(&control.time_warp_bits, 1.0).clamp(0.05, 1.0);
        let env_preset = control.env_ir();
        let conv_mix = control.convolution_mix();
        let hf_boost = control.hf_boost_gain();
        let lf_noise_lvl = control.lf_noise_level();
        let hf_noise_lvl = control.hf_noise_level();
        let leveler_on = control.is_leveler_enabled();
        let audio_paused = control.is_audio_paused();
        let suppress_underrun = control.is_underrun_suppressed();
        let master_gain = if control.is_muted() || audio_paused {
            0.0
        } else {
            control.master_volume()
        };
        let crossfade_seq = control.crossfade_seq();
        let sfx_params = control.read_sfx_params();

        let throttle_norm = load_f32(&control.throttle_norm_bits, 0.0).clamp(0.0, 1.0);
        let engine_load = load_f32(&control.engine_load_norm_bits, 0.0).clamp(0.0, 3.0);
        let boost_psi = load_f32(&control.boost_psi_bits, 0.0).clamp(0.0, 60.0);
        let turb_target = if audio_paused || (sfx_params.rpm < 1.0 && !sfx_params.starter_on) {
            0.0
        } else {
            let rpm_gate = if sfx_params.starter_on {
                1.0
            } else {
                (sfx_params.rpm / 300.0).clamp(0.0, 1.0)
            };
            let rpm_fac = (sfx_params.rpm / 9_000.0).clamp(0.0, 1.0);
            let boost_fac = if sfx_params.has_turbo && sfx_params.turbo_can_spool {
                (boost_psi / 25.0).clamp(0.0, 1.0) * 0.03
            } else {
                0.0
            };
            ((0.012 * rpm_fac + 0.025 * throttle_norm * rpm_fac + 0.010 * engine_load * rpm_fac + boost_fac)
                * rpm_gate)
                .clamp(0.0, 0.08)
        };

        let mut total_underrun = false;
        let mut max_peak = 0.0_f32;
        let mut frame_offset = 0usize;

        while frame_offset < total_frames {
            let chunk = (total_frames - frame_offset).min(DSP_CHUNK_FRAMES);

            let res_stats = self.resampler.process_block_controlled(
                consumer,
                sim_freq_hz,
                time_warp,
                audio_paused,
                suppress_underrun,
                &mut self.scratch_exh[..chunk],
                &mut self.scratch_int[..chunk],
                &mut self.scratch_mech[..chunk],
            );
            total_underrun |= res_stats.underrun_occurred;

            if audio_paused {
                self.scratch_mix_l[..chunk].fill(0.0);
                self.scratch_mix_r[..chunk].fill(0.0);
            } else {
                // Pre-convolution EQ (+HF presence + dF/dt derivative emphasis) & LF/HF aerodynamic turbulence noise.
                // Turbulence white noise is mixed after derivative filtering so dF/dt accents physical combustion
                // blowdown transients rather than amplifying synthetic broadband hiss.
                let exh_boost = hf_boost * 0.85;
                let int_boost = hf_boost * 1.05;
                for i in 0..chunk {
                    let (lf_n, hf_n) =
                        self.turbulence
                            .next_lf_hf(turb_target, lf_noise_lvl, hf_noise_lvl);
                    let exh_eq = self.exh_hf_eq.process(self.scratch_exh[i], exh_boost)
                        + lf_n
                        + 0.35 * hf_n;
                    let int_eq = self.int_hf_eq.process(self.scratch_int[i], int_boost) + hf_n;
                    self.scratch_exh[i] = exh_eq;
                    self.scratch_int[i] = int_eq;
                }

                // Optional environment room IR convolution paths (`EnvIrPreset` + `Conv.` wet mix)
                // over pure 1D FVM Exhaust and Intake audio (zero exhaust-body IR coloration).
                self.exhaust_convolver.process_block_with_mix(
                    &self.scratch_exh[..chunk],
                    env_preset,
                    conv_mix,
                    &mut self.scratch_conv_exh_l[..chunk],
                    &mut self.scratch_conv_exh_r[..chunk],
                );
                self.intake_convolver.process_block_with_mix(
                    &self.scratch_int[..chunk],
                    env_preset,
                    conv_mix,
                    &mut self.scratch_conv_int_l[..chunk],
                    &mut self.scratch_conv_int_r[..chunk],
                );

                // Mechanical & forced-induction SFX sampler.
                self.sfx_sampler.process_block(
                    &sfx_params,
                    &mut self.scratch_sfx_l[..chunk],
                    &mut self.scratch_sfx_r[..chunk],
                );

                // Dynamic gain adjustment + stereo bus summing (1D exhaust/intake dominant @ 0 dB ref).
                for i in 0..chunk {
                    let exh_l = self.scratch_conv_exh_l[i] * 0.90;
                    let exh_r = self.scratch_conv_exh_r[i] * 0.90;
                    let int_l =
                        self.scratch_conv_int_l[i] * 0.38 + self.scratch_conv_int_r[i] * 0.08;
                    let int_r =
                        self.scratch_conv_int_r[i] * 0.38 + self.scratch_conv_int_l[i] * 0.08;
                    let mech = self.scratch_mech[i] * 0.22;

                    let proc_l = exh_l + int_l + mech;
                    let proc_r = exh_r + int_r + mech;

                    let sig_sq = 0.5 * (proc_l * proc_l + proc_r * proc_r);
                    self.dyn_rms_sq += self.dyn_rms_alpha * (sig_sq - self.dyn_rms_sq);
                    if !self.dyn_rms_sq.is_finite() {
                        self.dyn_rms_sq = 0.0;
                    }
                    let rms = self.dyn_rms_sq.sqrt();
                    let target_dyn = if !leveler_on {
                        1.0
                    } else if rms > 0.34 {
                        (0.34 / rms).max(0.60)
                    } else if rms > 0.025 {
                        (0.24 / rms).clamp(0.85, 1.25)
                    } else {
                        1.0
                    };
                    self.dyn_gain += self.dyn_gain_alpha * (target_dyn - self.dyn_gain);

                    self.scratch_mix_l[i] = proc_l * self.dyn_gain + self.scratch_sfx_l[i];
                    self.scratch_mix_r[i] = proc_r * self.dyn_gain + self.scratch_sfx_r[i];
                }
            }

            let out_slice =
                &mut out_interleaved_stereo[frame_offset * 2..(frame_offset + chunk) * 2];
            let chunk_peak = self.limiter.process_interleaved(
                &self.scratch_mix_l[..chunk],
                &self.scratch_mix_r[..chunk],
                master_gain,
                crossfade_seq,
                out_slice,
            );
            if chunk_peak > max_peak {
                max_peak = chunk_peak;
            }

            frame_offset += chunk;
        }

        let slots = consumer.slots();
        let cap = consumer.buffer().capacity().max(1);
        let input_buffer_fill = (slots as f32 / cap as f32).clamp(0.0, 1.0);
        let eff_in_rate = (sim_freq_hz * time_warp).clamp(20.0, 400_000.0);
        let latency_ms = ((slots as f32) / eff_in_rate) * 1000.0;

        DspBlockStats {
            frames_processed: total_frames as u64,
            underrun_occurred: total_underrun,
            peak_linear: max_peak,
            input_buffer_fill,
            latency_ms,
        }
    }
}

/// Top-level audio output engine owning the `cpal` stream (or offline/headless fallback),
/// shared lock-free control state, and real-time diagnostics.
pub struct AudioEngine {
    control: Arc<AudioControlState>,
    diag_counters: Arc<SharedDiagnosticsCounters>,
    active_device: String,
    sample_rate_hz: u32,
    is_live_device: bool,
    _stream: Option<Stream>,
    _headless_consumer: Option<Consumer<AcousticSampleFrame>>,
    offline_processor: Option<AudioDspProcessor>,
}

impl AudioEngine {
    /// Starts the real-time `cpal` output stream at 48 kHz (when supported by hardware) and
    /// returns `(AudioEngine, rtrb::Producer<AcousticSampleFrame>)`.
    /// Pre-fills `STARTUP_PREFILL_FRAMES` (2048) zero frames into the ring before opening/playing
    /// the stream so initial callbacks never starve while `SimulationEngine::new` initializes.
    pub fn start(assets_dir: &Path) -> (Self, Producer<AcousticSampleFrame>) {
        let (mut producer, consumer) = RingBuffer::<AcousticSampleFrame>::new(RING_CAPACITY);
        for _ in 0..STARTUP_PREFILL_FRAMES {
            if producer.push(AcousticSampleFrame::default()).is_err() {
                break;
            }
        }
        let control = Arc::new(AudioControlState::new());
        let diag_counters = Arc::new(SharedDiagnosticsCounters::default());

        let ir_bank = Arc::new(IrBank::load_or_fallback(assets_dir, DEFAULT_SAMPLE_RATE_HZ));
        let sfx_bank = Arc::new(SfxBank::load_or_fallback(assets_dir));

        let host = cpal::default_host();
        let Some(device) = host.default_output_device() else {
            return (
                Self::headless(
                    control,
                    diag_counters,
                    consumer,
                    "Headless/No Output Device".to_string(),
                    DEFAULT_SAMPLE_RATE_HZ,
                ),
                producer,
            );
        };

        let active_device = device
            .description()
            .map(|d| d.name().to_string())
            .unwrap_or_else(|_| "Default Output".to_string());

        let chosen = Self::select_output_config(&device);
        let Some((stream_config, sample_format)) = chosen else {
            return (
                Self::headless(
                    control,
                    diag_counters,
                    consumer,
                    format!("{active_device} (Unsupported Config)"),
                    DEFAULT_SAMPLE_RATE_HZ,
                ),
                producer,
            );
        };

        let sample_rate_hz = stream_config.sample_rate;
        let channels = stream_config.channels as usize;

        // Rebuild IR bank if hardware sample rate differs from 48 kHz.
        let ir_bank = if sample_rate_hz != DEFAULT_SAMPLE_RATE_HZ {
            Arc::new(IrBank::load_or_fallback(assets_dir, sample_rate_hz))
        } else {
            ir_bank
        };

        let processor = AudioDspProcessor::from_banks(ir_bank, sfx_bank, sample_rate_hz);
        let mut callback_consumer = Some(consumer);

        let stream_res = match sample_format {
            SampleFormat::F32 => Self::build_typed_stream::<f32>(
                &device,
                stream_config,
                channels,
                processor,
                callback_consumer.take().expect("consumer available"),
                Arc::clone(&control),
                Arc::clone(&diag_counters),
            ),
            SampleFormat::I16 => Self::build_typed_stream::<i16>(
                &device,
                stream_config,
                channels,
                processor,
                callback_consumer.take().expect("consumer available"),
                Arc::clone(&control),
                Arc::clone(&diag_counters),
            ),
            SampleFormat::U16 => Self::build_typed_stream::<u16>(
                &device,
                stream_config,
                channels,
                processor,
                callback_consumer.take().expect("consumer available"),
                Arc::clone(&control),
                Arc::clone(&diag_counters),
            ),
            SampleFormat::I32 => Self::build_typed_stream::<i32>(
                &device,
                stream_config,
                channels,
                processor,
                callback_consumer.take().expect("consumer available"),
                Arc::clone(&control),
                Arc::clone(&diag_counters),
            ),
            SampleFormat::F64 => Self::build_typed_stream::<f64>(
                &device,
                stream_config,
                channels,
                processor,
                callback_consumer.take().expect("consumer available"),
                Arc::clone(&control),
                Arc::clone(&diag_counters),
            ),
            _ => Err(cpal::Error::with_message(
                cpal::ErrorKind::UnsupportedConfig,
                "unsupported cpal sample format",
            )),
        };

        match stream_res {
            Ok(stream) => {
                if stream.play().is_ok() {
                    (
                        Self {
                            control,
                            diag_counters,
                            active_device,
                            sample_rate_hz,
                            is_live_device: true,
                            _stream: Some(stream),
                            _headless_consumer: None,
                            offline_processor: None,
                        },
                        producer,
                    )
                } else {
                    (
                        Self::headless(
                            control,
                            diag_counters,
                            RingBuffer::<AcousticSampleFrame>::new(16).1,
                            format!("{active_device} (Play Failed)"),
                            sample_rate_hz,
                        ),
                        producer,
                    )
                }
            }
            Err(_) => {
                let fallback_consumer = callback_consumer
                    .unwrap_or_else(|| RingBuffer::<AcousticSampleFrame>::new(16).1);
                (
                    Self::headless(
                        control,
                        diag_counters,
                        fallback_consumer,
                        format!("{active_device} (Offline Fallback)"),
                        DEFAULT_SAMPLE_RATE_HZ,
                    ),
                    producer,
                )
            }
        }
    }

    /// Creates an offline deterministic audio engine + SPSC ring buffer pair for unit testing or
    /// headless rendering without opening an OS audio stream.
    pub fn new_offline(
        assets_dir: &Path,
        sample_rate_hz: u32,
    ) -> (
        Self,
        Producer<AcousticSampleFrame>,
        Option<Consumer<AcousticSampleFrame>>,
    ) {
        let (producer, consumer) = RingBuffer::<AcousticSampleFrame>::new(RING_CAPACITY * 2);
        let control = Arc::new(AudioControlState::new());
        let diag_counters = Arc::new(SharedDiagnosticsCounters::default());
        let processor = AudioDspProcessor::new(assets_dir, sample_rate_hz);
        let engine = Self {
            control,
            diag_counters,
            active_device: "Offline DSP".to_string(),
            sample_rate_hz,
            is_live_device: false,
            _stream: None,
            _headless_consumer: None,
            offline_processor: Some(processor),
        };
        (engine, producer, Some(consumer))
    }

    fn headless(
        control: Arc<AudioControlState>,
        diag_counters: Arc<SharedDiagnosticsCounters>,
        consumer: Consumer<AcousticSampleFrame>,
        active_device: String,
        sample_rate_hz: u32,
    ) -> Self {
        Self {
            control,
            diag_counters,
            active_device,
            sample_rate_hz,
            is_live_device: false,
            _stream: None,
            _headless_consumer: Some(consumer),
            offline_processor: None,
        }
    }

    fn select_output_config(device: &cpal::Device) -> Option<(StreamConfig, SampleFormat)> {
        if let Ok(ranges) = device.supported_output_configs() {
            let mut best_f32_48k: Option<cpal::SupportedStreamConfig> = None;
            let mut best_any_48k: Option<cpal::SupportedStreamConfig> = None;
            for range in ranges {
                if range.channels() == 2 && range.contains_rate(DEFAULT_SAMPLE_RATE_HZ) {
                    let cfg = range.with_sample_rate(DEFAULT_SAMPLE_RATE_HZ);
                    if cfg.sample_format() == SampleFormat::F32 {
                        best_f32_48k = Some(cfg);
                        break;
                    } else if best_any_48k.is_none() {
                        best_any_48k = Some(cfg);
                    }
                }
            }
            if let Some(cfg) = best_f32_48k.or(best_any_48k) {
                let fmt = cfg.sample_format();
                let mut sc = cfg.config();
                sc.buffer_size = BufferSize::Default;
                return Some((sc, fmt));
            }
        }

        let default_cfg = device.default_output_config().ok()?;
        let fmt = default_cfg.sample_format();
        let sc = default_cfg.config();
        Some((sc, fmt))
    }

    fn build_typed_stream<T>(
        device: &cpal::Device,
        config: StreamConfig,
        channels: usize,
        mut processor: AudioDspProcessor,
        mut consumer: Consumer<AcousticSampleFrame>,
        control: Arc<AudioControlState>,
        diag: Arc<SharedDiagnosticsCounters>,
    ) -> Result<Stream, cpal::Error>
    where
        T: SizedSample + FromSample<f32>,
    {
        let mut stereo_scratch = [0.0_f32; DSP_CHUNK_FRAMES * 2];
        let err_diag = Arc::clone(&diag);
        device.build_output_stream(
            config,
            move |output: &mut [T], _: &cpal::OutputCallbackInfo| {
                // Strictly zero heap alloc, zero locks, zero println!, zero file I/O.
                let ch = channels.max(1);
                let total_frames = output.len() / ch;
                let mut offset = 0usize;
                let mut any_underrun = false;
                let mut block_peak = 0.0_f32;
                let mut last_fill = 0.0_f32;
                let mut last_lat = 0.0_f32;

                while offset < total_frames {
                    let chunk = (total_frames - offset).min(DSP_CHUNK_FRAMES);
                    let stats = processor.process_interleaved_stereo(
                        &mut consumer,
                        &control,
                        &mut stereo_scratch[..chunk * 2],
                    );
                    any_underrun |= stats.underrun_occurred;
                    if stats.peak_linear > block_peak {
                        block_peak = stats.peak_linear;
                    }
                    last_fill = stats.input_buffer_fill;
                    last_lat = stats.latency_ms;

                    let out_base = offset * ch;
                    if ch == 2 {
                        for i in 0..chunk {
                            output[out_base + i * 2] = T::from_sample(stereo_scratch[i * 2]);
                            output[out_base + i * 2 + 1] =
                                T::from_sample(stereo_scratch[i * 2 + 1]);
                        }
                    } else if ch == 1 {
                        for i in 0..chunk {
                            let mono = 0.5 * (stereo_scratch[i * 2] + stereo_scratch[i * 2 + 1]);
                            output[out_base + i] = T::from_sample(mono);
                        }
                    } else {
                        for i in 0..chunk {
                            let frame_base = out_base + i * ch;
                            output[frame_base] = T::from_sample(stereo_scratch[i * 2]);
                            output[frame_base + 1] = T::from_sample(stereo_scratch[i * 2 + 1]);
                            for c in 2..ch {
                                output[frame_base + c] = Sample::EQUILIBRIUM;
                            }
                        }
                    }

                    offset += chunk;
                }

                diag.record(
                    total_frames as u64,
                    any_underrun,
                    block_peak,
                    last_fill,
                    last_lat,
                );
            },
            move |_err| {
                err_diag.stream_errors.fetch_add(1, Ordering::Relaxed);
            },
            None,
        )
    }

    pub fn control(&self) -> Arc<AudioControlState> {
        Arc::clone(&self.control)
    }

    pub fn diagnostics(&self) -> AudioDiagnostics {
        let peak_lin = f32::from_bits(self.diag_counters.peak_linear_bits.load(Ordering::Relaxed));
        let peak_dbfs = if peak_lin > 1e-6 && peak_lin.is_finite() {
            20.0 * peak_lin.log10()
        } else {
            -120.0
        };
        let input_buffer_fill =
            f32::from_bits(self.diag_counters.input_buffer_fill_bits.load(Ordering::Relaxed))
                .clamp(0.0, 1.0);
        let latency_ms =
            f32::from_bits(self.diag_counters.latency_ms_bits.load(Ordering::Relaxed))
                .clamp(0.0, 5_000.0);
        AudioDiagnostics {
            callback_frames: self.diag_counters.callback_frames.load(Ordering::Relaxed),
            underruns: self.diag_counters.underruns.load(Ordering::Relaxed),
            peak_dbfs,
            active_device: self.active_device.clone(),
            sample_rate_hz: self.sample_rate_hz,
            is_live_device: self.is_live_device,
            input_buffer_fill,
            latency_ms,
        }
    }

    /// Renders an interleaved stereo block through the offline processor (for `new_offline`).
    pub fn render_offline_block(
        &mut self,
        consumer: &mut Consumer<AcousticSampleFrame>,
        out_interleaved_stereo: &mut [f32],
    ) {
        if let Some(proc_dsp) = &mut self.offline_processor {
            let stats = proc_dsp.process_interleaved_stereo(
                consumer,
                &self.control,
                out_interleaved_stereo,
            );
            self.diag_counters.record(
                stats.frames_processed,
                stats.underrun_occurred,
                stats.peak_linear,
                stats.input_buffer_fill,
                stats.latency_ms,
            );
        } else {
            out_interleaved_stereo.fill(0.0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use limiter::MAX_CEILING_LINEAR;
    use sfx_sampler::VariableRateLoopVoice;
    use sim_core::{EngineConfig, SimulationEngine};
    use std::f64::consts::PI as F64_PI;
    use std::path::PathBuf;

    fn repo_assets_audio_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("assets")
            .join("audio")
    }

    #[test]
    fn test_manifest_ir_and_sfx_wavs_load_cleanly() {
        let dir = repo_assets_audio_dir();
        let proc_dsp = AudioDspProcessor::try_new(&dir, 48_000)
            .expect("manifest + 2 env IR + 7 SFX wavs should load cleanly");
        let ir_bank = IrBank::try_load(&dir, 48_000).expect("IR bank must load");
        let (dyno_parts, open_parts) = ir_bank.partition_counts();
        assert!(dyno_parts >= 200, "expected ~1.15s dyno IR partitions");
        assert!(open_parts >= 60, "expected ~0.36s open-air IR partitions");
        assert!((ir_bank.recommended_wet_mix(EnvIrPreset::DynoRoom) - 0.28).abs() < 1e-4);
        assert!((ir_bank.recommended_wet_mix(EnvIrPreset::OpenAir) - 0.18).abs() < 1e-4);

        let sfx = proc_dsp.sfx_bank();
        assert_eq!(sfx.starter_crank_loop.sample_rate_hz, 48_000);
        assert_eq!(sfx.gear_whine_loop.sample_rate_hz, 48_000);
        assert_eq!(sfx.turbo_spool_loop.sample_rate_hz, 48_000);
        assert_eq!(sfx.supercharger_whine_loop.sample_rate_hz, 48_000);
        assert_eq!(sfx.ignition_click.sample_rate_hz, 48_000);
        assert_eq!(sfx.shift_clunk_mt.sample_rate_hz, 48_000);
        assert_eq!(sfx.turbo_bov_flutter.sample_rate_hz, 48_000);
        assert!(sfx.starter_crank_loop.samples.len() >= 90_000);
        assert!(sfx.ignition_click.samples.len() >= 9_000);
    }

    #[test]
    fn test_dc_blocker_and_time_warp_resampler_pitch_continuity() {
        let mut resampler = DcResampler::new(48_000);
        let (mut prod, mut cons) = RingBuffer::<AcousticSampleFrame>::new(16_384);

        // Push 15 kHz stream with strong +0.85 DC offset + 300 Hz sine
        let sim_sr = 15_000.0_f64;
        for n in 0..8000 {
            let t = n as f64 / sim_sr;
            let s = 0.85 + 0.35 * (2.0 * F64_PI * 300.0 * t).sin();
            let _ = prod.push(AcousticSampleFrame {
                exhaust_sample: s as f32,
                intake_sample: (-0.65 + 0.25 * (2.0 * F64_PI * 220.0 * t).cos()) as f32,
                mechanical_sample: 0.40_f32,
                mixed_sample: s as f32,
            });
        }

        let mut exh = vec![0.0_f32; 4096];
        let mut int = vec![0.0_f32; 4096];
        let mut mech = vec![0.0_f32; 4096];
        // Process warmup + measurement window at time_warp = 1.0
        resampler.process_block(&mut cons, 15_000.0, 1.0, &mut exh, &mut int, &mut mech);
        resampler.process_block(&mut cons, 15_000.0, 1.0, &mut exh, &mut int, &mut mech);

        let mean_exh: f32 = exh.iter().sum::<f32>() / exh.len() as f32;
        let mean_mech: f32 = mech.iter().sum::<f32>() / mech.len() as f32;
        assert!(mean_exh.abs() < 0.04, "DC offset not blocked on exhaust: {mean_exh}");
        assert!(mean_mech.abs() < 0.04, "DC offset not blocked on mech: {mean_mech}");

        // Measure zero crossings at 1.0x vs 0.25x slow-motion time_warp
        let zc_1x = exh
            .windows(2)
            .filter(|w| w[0] <= 0.0 && w[1] > 0.0)
            .count();

        // Transition smoothly to time_warp = 0.25
        for _ in 0..4 {
            resampler.process_block(&mut cons, 15_000.0, 0.25, &mut exh, &mut int, &mut mech);
        }
        let max_step = exh.windows(2).map(|w| (w[1] - w[0]).abs()).fold(0.0_f32, f32::max);
        assert!(max_step < 0.12, "stepping artifact during time_warp: {max_step}");

        let zc_025x = exh
            .windows(2)
            .filter(|w| w[0] <= 0.0 && w[1] > 0.0)
            .count();
        assert!(
            zc_025x * 2 < zc_1x,
            "slow-motion time_warp=0.25 should drop pitch ~4x: 1x={zc_1x}, 0.25x={zc_025x}"
        );
        assert!(exh.iter().all(|x| x.is_finite()));
    }

    #[test]
    fn test_convolver_ir_stability_and_click_free_switching() {
        let dir = repo_assets_audio_dir();
        let bank = Arc::new(IrBank::try_load(&dir, 48_000).unwrap());
        let mut conv = PartitionedConvolver::new(bank, 48_000, EnvIrPreset::DynoRoom, 1.0);

        // 1. Impulse stability + reverb tail verification across multiple FFT partitions (> 1024 samples)
        let mut imp = vec![0.0_f32; 2048];
        imp[0] = 0.8;
        let mut out_l = vec![0.0_f32; 2048];
        let mut out_r = vec![0.0_f32; 2048];
        conv.process_block(&imp, EnvIrPreset::DynoRoom, &mut out_l, &mut out_r);
        assert!(out_l[0].abs() > 0.5, "direct zero-latency path missing");
        let tail_energy: f32 = out_l[512..2048].iter().map(|x| x * x).sum();
        assert!(tail_energy > 1e-4, "expected reverb tail energy from IR");
        assert!(out_l.iter().chain(out_r.iter()).all(|x| x.is_finite() && x.abs() < 2.0));

        // 2. Continuous sine wave while switching presets DynoRoom -> OpenAir -> Dry -> DynoRoom
        let mut max_jump = 0.0_f32;
        let mut prev_l = 0.0_f32;
        let presets = [
            EnvIrPreset::DynoRoom,
            EnvIrPreset::OpenAir,
            EnvIrPreset::Dry,
            EnvIrPreset::DynoRoom,
        ];
        for (blk, &preset) in presets.iter().enumerate() {
            let mut input = vec![0.0_f32; 512];
            for (i, sample) in input.iter_mut().enumerate() {
                let n = blk * 512 + i;
                *sample = 0.4 * (2.0 * std::f32::consts::PI * 140.0 * n as f32 / 48_000.0).sin();
            }
            conv.process_block(&input, preset, &mut out_l[..512], &mut out_r[..512]);
            for i in 0..512 {
                if blk > 0 || i > 0 {
                    max_jump = max_jump.max((out_l[i] - prev_l).abs());
                }
                prev_l = out_l[i];
                assert!(out_l[i].is_finite() && out_r[i].is_finite());
            }
        }
        assert!(max_jump < 0.08, "click detected on EnvIrPreset switch: {max_jump}");

        // 3. Dynamic Conv. mix = 0.0 fades smoothly to pure 100% dry passthrough
        let dry_probe = vec![0.25_f32; 4096];
        let mut dry_l = vec![0.0_f32; 4096];
        let mut dry_r = vec![0.0_f32; 4096];
        conv.process_block_with_mix(&dry_probe, EnvIrPreset::DynoRoom, 0.0, &mut dry_l, &mut dry_r);
        assert!(
            (dry_l[4095] - 0.25).abs() < 1e-3 && (dry_r[4095] - 0.25).abs() < 1e-3,
            "Conv. mix 0.0 must fade to pure dry signal: ({}, {})",
            dry_l[4095],
            dry_r[4095]
        );
    }

    #[test]
    fn test_hermite_loop_continuity_and_turbo_can_spool_gate() {
        let dir = repo_assets_audio_dir();
        let bank = Arc::new(SfxBank::try_load(&dir).unwrap());

        // 1. Loop continuity across wrap-around boundary (exact C1 Hermite wrap + full-cycle slope check)
        let mut voice = VariableRateLoopVoice::new();
        let wave = &bank.gear_whine_loop;
        let max_internal_1x = wave
            .samples
            .windows(2)
            .map(|w| (w[1] - w[0]).abs())
            .fold(0.0_f32, f32::max);
        let mut max_step = 0.0_f32;
        let mut prev = 0.0_f32;
        let rate_alpha = 1.0;
        let gain_alpha = 1.0;
        let pitch = 1.37_f64;
        // Run ~2.3 seconds to cross the 2.0s (96000-sample) loop boundary at variable pitch
        for n in 0..110_000 {
            let s = voice.next_sample(wave, pitch, 1.0, 48_000.0, rate_alpha, gain_alpha);
            assert!(s.is_finite());
            if n > 5 {
                max_step = max_step.max((s - prev).abs());
            }
            prev = s;
        }
        assert!(
            max_step <= max_internal_1x * (pitch as f32) + 0.08,
            "unexpected interpolation spike: {max_step} vs 1x={max_internal_1x}"
        );
        // Sub-sample continuity directly across the 95999 -> 0 wrap seam
        let mut wrap_prev = wave.sample_loop_hermite(wave.samples.len() as f64 - 1.5);
        for step_idx in 0..16 {
            let ph = (wave.samples.len() as f64 - 1.25) + (step_idx as f64) * 0.25;
            let val = wave.sample_loop_hermite(ph);
            let jump = (val - wrap_prev).abs();
            assert!(jump < 0.05, "loop wrap seam click at step {step_idx}: {jump}");
            wrap_prev = val;
        }

        // 2. Turbo SFX MUST be strictly silent when turbo_can_spool == false or below thresholds
        // (< 300 RPM, < 8000 turbo_rpm, < 0.3 PSI)
        let mut sampler = SfxSampler::new(Arc::clone(&bank), 48_000);
        let mut l = vec![0.0_f32; 1024];
        let mut r = vec![0.0_f32; 1024];
        let no_spool_params = SfxMixParams {
            rpm: 6500.0,
            has_turbo: true,
            turbo_can_spool: false,
            turbo_rpm: 145_000.0,
            max_turbo_rpm: 160_000.0,
            boost_psi: 12.0,
            bov_flutter_seq: 3,
            ..Default::default()
        };
        sampler.process_block(&no_spool_params, &mut l, &mut r);
        let energy_no_spool: f32 = l.iter().chain(r.iter()).map(|x| x.abs()).sum();
        assert_eq!(
            energy_no_spool, 0.0,
            "turbo SFX must be strictly silent when turbo_can_spool == false"
        );

        let low_rpm_params = SfxMixParams {
            rpm: 200.0,
            has_turbo: true,
            turbo_can_spool: true,
            turbo_rpm: 25_000.0,
            max_turbo_rpm: 160_000.0,
            boost_psi: 5.0,
            bov_flutter_seq: 4,
            ..Default::default()
        };
        sampler.process_block(&low_rpm_params, &mut l, &mut r);
        assert_eq!(
            l.iter().chain(r.iter()).map(|x| x.abs()).sum::<f32>(),
            0.0,
            "turbo SFX & BOV must be silent below 300 RPM"
        );

        let low_boost_params = SfxMixParams {
            rpm: 2500.0,
            has_turbo: true,
            turbo_can_spool: true,
            turbo_rpm: 25_000.0,
            max_turbo_rpm: 160_000.0,
            boost_psi: 0.2,
            ..Default::default()
        };
        sampler.process_block(&low_boost_params, &mut l, &mut r);
        assert_eq!(
            l.iter().chain(r.iter()).map(|x| x.abs()).sum::<f32>(),
            0.0,
            "turbo spool must be silent below 0.3 PSI"
        );

        // 3. Turbo SFX active when has_turbo && turbo_can_spool && rpm >= 300 && turbo_rpm >= 8000 && boost >= 0.3
        let spool_params = SfxMixParams {
            rpm: 6500.0,
            has_turbo: true,
            turbo_can_spool: true,
            turbo_rpm: 120_000.0,
            max_turbo_rpm: 160_000.0,
            boost_psi: 12.0,
            bov_flutter_seq: 5,
            ..Default::default()
        };
        sampler.process_block(&spool_params, &mut l, &mut r);
        let energy_spool: f32 = l.iter().chain(r.iter()).map(|x| x * x).sum();
        assert!(energy_spool > 0.05, "expected turbo spool + BOV energy");

        // 4. Supercharger & Starter & One-Shot shift clunk checks (including < 250 RPM SC gate)
        let mut sampler_sc_low = SfxSampler::new(Arc::clone(&bank), 48_000);
        sampler_sc_low.process_block(
            &SfxMixParams {
                rpm: 200.0,
                has_supercharger: true,
                sc_boost_psi: 5.0,
                ..Default::default()
            },
            &mut l,
            &mut r,
        );
        assert_eq!(
            l.iter().chain(r.iter()).map(|x| x.abs()).sum::<f32>(),
            0.0,
            "SC must be silent below 250 RPM"
        );

        let mut sampler2 = SfxSampler::new(bank, 48_000);
        let sc_params = SfxMixParams {
            rpm: 4200.0,
            starter_on: true,
            gear_whine_level: 0.75,
            has_supercharger: true,
            sc_boost_psi: 8.5,
            ignition_click_seq: 1,
            shift_clunk_seq: 1,
            last_shift_kind: ShiftSfxKind::SequentialClunk,
            ..Default::default()
        };
        sampler2.process_block(&sc_params, &mut l, &mut r);
        assert!(l.iter().all(|x| x.is_finite()));
        assert!(l.iter().map(|x| x.abs()).sum::<f32>() > 1.0);
    }

    #[test]
    fn test_limiter_strict_ceiling_and_zero_nan() {
        let mut limiter = CrossfadeLimiter::new(48_000);
        let left = [0.5, 5.0, 500.0, -999.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 1.2];
        let right = [-0.5, -6.0, -400.0, 999.0, f32::INFINITY, f32::NAN, 3.3, -1.2];
        let mut out = [0.0_f32; 16];

        let peak = limiter.process_interleaved(&left, &right, 1.5, 0, &mut out);
        assert!(peak.is_finite());
        assert!(
            peak <= MAX_CEILING_LINEAR,
            "limiter exceeded -0.5 dBFS ceiling: {peak}"
        );
        for &s in &out {
            assert!(s.is_finite() && !s.is_nan(), "non-finite limiter output: {s}");
            assert!(
                s.abs() < 0.944,
                "output sample exceeded -0.5 dBFS (0.944): {s}"
            );
        }
    }

    #[test]
    fn test_crossfade_2_to_5_ms_smooths_step_discontinuity() {
        let mut limiter = CrossfadeLimiter::new(48_000);
        let fade_len = limiter.fade_len_samples();
        // Verify fade length is strictly within 2..=5 ms at 48 kHz (96..=240 samples)
        assert!((96..=240).contains(&fade_len));

        // Establish +0.60 steady level
        let pre_l = vec![0.60_f32; 256];
        let pre_r = vec![0.60_f32; 256];
        let mut out = vec![0.0_f32; 512];
        limiter.process_interleaved(&pre_l, &pre_r, 1.0, 0, &mut out);
        let last_pre = out[510];

        // Trigger crossfade_seq = 1 while input instantaneously flips +0.60 -> -0.60
        let post_l = vec![-0.60_f32; 256];
        let post_r = vec![-0.60_f32; 256];
        limiter.process_interleaved(&post_l, &post_r, 1.0, 1, &mut out);

        let seam_jump = (out[0] - last_pre).abs();
        assert!(
            seam_jump < 0.02,
            "crossfade failed to smooth rebuild step at seam: {seam_jump}"
        );
        let left_ch: Vec<f32> = out.as_chunks::<2>().0.iter().map(|lr| lr[0]).collect();
        let max_step = left_ch
            .windows(2)
            .map(|w| (w[1] - w[0]).abs())
            .fold(0.0_f32, f32::max);
        assert!(
            max_step < 0.025,
            "crossfade derivative spike too large: {max_step}"
        );
        assert!(!limiter.is_crossfading(), "3.5ms fade should complete inside 256 samples");
    }

    #[test]
    fn test_offline_engine_ring_buffer_wraparound_and_sim_core_integration() {
        let dir = repo_assets_audio_dir();
        let (mut engine, mut producer, maybe_cons) = AudioEngine::new_offline(&dir, 48_000);
        let mut consumer = maybe_cons.expect("offline engine returns consumer");
        let ctrl = engine.control();
        ctrl.set_env_ir(EnvIrPreset::DynoRoom);
        ctrl.set_master_volume(1.0);
        ctrl.set_muted(false);

        let preset_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("assets")
            .join("engines")
            .join("car_v8_twinturbo_dct.json");
        let preset_json = std::fs::read_to_string(&preset_path)
            .expect("car_v8_twinturbo_dct.json should exist");
        let cfg = EngineConfig::from_json_str(&preset_json).expect("valid preset json");
        let mut sim = SimulationEngine::new(cfg);
        sim.apply_command(sim_core::ControlCommand::SetIgnition(true));
        sim.apply_command(sim_core::ControlCommand::SetStarter(true));
        sim.apply_command(sim_core::ControlCommand::SetThrottle(45.0));

        let mut snap = TelemetrySnapshot::default();
        let mut out_stereo = vec![0.0_f32; 1024 * 2];
        let mut total_energy = 0.0_f64;

        // Run multiple cycles wrapping well past RING_CAPACITY (16384 offline slots)
        for iter in 0..40 {
            sim.step_frame(1.0 / 60.0, |frame, _dt| {
                let _ = producer.push(frame);
            });
            sim.build_snapshot(&mut snap);
            ctrl.update_from_snapshot(&snap, 0.35);

            if iter == 15 {
                ctrl.set_env_ir(EnvIrPreset::OpenAir);
                ctrl.trigger_crossfade();
            } else if iter == 30 {
                ctrl.set_env_ir(EnvIrPreset::Dry);
            }

            engine.render_offline_block(&mut consumer, &mut out_stereo);
            for &s in &out_stereo {
                assert!(s.is_finite() && !s.is_nan());
                assert!(s.abs() < 0.944, "peak exceeded -0.5 dBFS: {s}");
                total_energy += (s * s) as f64;
            }
        }

        assert!(total_energy > 0.1, "expected audible procedural engine + SFX energy");
        let diag = engine.diagnostics();
        assert_eq!(diag.callback_frames, 40 * 1024);
        assert_eq!(diag.sample_rate_hz, 48_000);
        assert!(!diag.is_live_device);
        assert!(diag.peak_dbfs < -0.5, "peak_dbfs must be < -0.5: {}", diag.peak_dbfs);

        // Verify mute zeroes output cleanly
        ctrl.set_muted(true);
        engine.render_offline_block(&mut consumer, &mut out_stereo);
        assert!(out_stereo.iter().all(|&s| s == 0.0));
    }

    #[test]
    fn test_small_ring_buffer_wraparound_and_graceful_headless_start() {
        let dir = repo_assets_audio_dir();

        // Explicit small SPSC ring buffer wrap-around + underrun recovery test
        let mut proc_dsp = AudioDspProcessor::try_new(&dir, 48_000).unwrap();
        let ctrl = AudioControlState::new();
        let (mut prod, mut cons) = RingBuffer::<AcousticSampleFrame>::new(64);
        let mut out = vec![0.0_f32; 256 * 2];

        for cycle in 0..32 {
            for i in 0..48 {
                let v = ((cycle * 48 + i) as f32 * 0.05).sin() * 0.3;
                let _ = prod.push(AcousticSampleFrame {
                    exhaust_sample: v,
                    intake_sample: -v * 0.4,
                    mechanical_sample: 0.05,
                    mixed_sample: v,
                });
            }
            let stats = proc_dsp.process_interleaved_stereo(&mut cons, &ctrl, &mut out);
            assert_eq!(stats.frames_processed, 256);
            assert!(out.iter().all(|x| x.is_finite() && x.abs() < 0.944));
        }

        // AudioEngine::start must succeed gracefully without panicking even in headless CI/VMs
        let (engine, mut live_prod) = AudioEngine::start(&dir);
        let _ = live_prod.push(AcousticSampleFrame::default());
        let diag = engine.diagnostics();
        assert!(diag.sample_rate_hz >= 8_000);
        assert!(!diag.active_device.is_empty());
    }

    #[test]
    fn test_zero_rpm_strict_silence_and_six_mixer_controls() {
        let dir = repo_assets_audio_dir();
        let (mut engine, mut producer, maybe_cons) = AudioEngine::new_offline(&dir, 48_000);
        let mut consumer = maybe_cons.unwrap();
        let ctrl = engine.control();

        // Check defaults for all 6 v0.1.14a mixer knobs
        assert!((ctrl.master_volume() - 0.90).abs() < 1e-6);
        assert!((ctrl.convolution_mix() - 0.45).abs() < 1e-6);
        assert!((ctrl.hf_boost_gain() - 0.40).abs() < 1e-6);
        assert!((ctrl.lf_noise_level() - 0.08).abs() < 1e-6);
        assert!((ctrl.hf_noise_level() - 0.05).abs() < 1e-6);
        assert!(ctrl.is_leveler_enabled());
        assert_eq!(ctrl.env_ir(), EnvIrPreset::DynoRoom);
        assert!((ctrl.sim_freq_hz() - DEFAULT_SIM_FREQ_HZ).abs() < 1e-3);

        // Setter clamping + roundtrip
        ctrl.set_convolution_mix(1.5);
        assert!((ctrl.convolution_mix() - 1.0).abs() < 1e-6);
        ctrl.set_hf_boost_gain(2.0);
        assert!((ctrl.hf_boost_gain() - 2.0).abs() < 1e-6);
        ctrl.set_lf_noise_level(0.5);
        assert!((ctrl.lf_noise_level() - 0.5).abs() < 1e-6);
        ctrl.set_hf_noise_level(0.4);
        assert!((ctrl.hf_noise_level() - 0.4).abs() < 1e-6);
        ctrl.set_leveler_enabled(false);
        assert!(!ctrl.is_leveler_enabled());
        ctrl.set_env_ir(EnvIrPreset::OpenAir);
        assert_eq!(ctrl.env_ir(), EnvIrPreset::OpenAir);
        ctrl.set_env_ir(EnvIrPreset::Dry);
        assert_eq!(ctrl.env_ir(), EnvIrPreset::Dry);

        // 0 RPM with zero frames (and even with stale non-zero turbo values) MUST be < -90 dBFS
        let mut snap = TelemetrySnapshot {
            rpm: 0.0,
            starter_on: false,
            has_turbo: true,
            turbo_can_spool: true,
            turbo_rpm: 12_000.0,
            boost_psi: 1.5,
            ..Default::default()
        };
        snap.sfx.bov_flutter_seq = 2;
        ctrl.update_from_snapshot(&snap, 0.8);
        for _ in 0..2048 {
            let _ = producer.push(AcousticSampleFrame::default());
        }
        let mut out_stereo = vec![0.0_f32; 1024 * 2];
        engine.render_offline_block(&mut consumer, &mut out_stereo);
        let rms = (out_stereo.iter().map(|&x| (x as f64) * (x as f64)).sum::<f64>()
            / out_stereo.len() as f64)
            .sqrt();
        let rms_dbfs = if rms > 1e-12 { 20.0 * rms.log10() } else { -180.0 };
        assert!(rms_dbfs < -90.0, "expected strict 0-RPM silence < -90 dBFS, got {rms_dbfs:.2}");
    }

    #[test]
    fn test_pause_and_suppress_underrun_plus_diagnostics_latency() {
        let dir = repo_assets_audio_dir();
        let (mut engine, mut producer, maybe_cons) = AudioEngine::new_offline(&dir, 48_000);
        let mut consumer = maybe_cons.unwrap();
        let ctrl = engine.control();
        ctrl.set_sim_freq_hz(24_000.0);

        for _ in 0..2048 {
            let _ = producer.push(AcousticSampleFrame {
                exhaust_sample: 0.1,
                intake_sample: -0.05,
                mechanical_sample: 0.01,
                mixed_sample: 0.08,
            });
        }

        let mut out_stereo = vec![0.0_f32; 512 * 2];
        engine.render_offline_block(&mut consumer, &mut out_stereo);
        let diag_run = engine.diagnostics();
        assert_eq!(diag_run.underruns, 0);
        assert!(diag_run.input_buffer_fill > 0.0 && diag_run.input_buffer_fill <= 1.0);
        assert!(diag_run.latency_ms > 0.0);

        // Pausing must not pop buffered frames and must never increment underruns
        let slots_before_pause = consumer.slots();
        ctrl.set_audio_paused(true);
        for _ in 0..10 {
            engine.render_offline_block(&mut consumer, &mut out_stereo);
        }
        assert_eq!(consumer.slots(), slots_before_pause);
        assert_eq!(engine.diagnostics().underruns, 0);

        // Suppressing underruns during preset reload prevents artificial underrun increment
        ctrl.set_audio_paused(false);
        ctrl.set_suppress_underrun(true);
        while consumer.pop().is_ok() {}
        engine.render_offline_block(&mut consumer, &mut out_stereo);
        assert_eq!(engine.diagnostics().underruns, 0);
    }

    fn goertzel_mag(samples: &[f32], freq_hz: f64, sample_rate_hz: f64) -> f64 {
        let n = samples.len().max(1) as f64;
        let omega = 2.0 * F64_PI * freq_hz / sample_rate_hz;
        let cos_w = omega.cos();
        let coeff = 2.0 * cos_w;
        let mut s_prev = 0.0_f64;
        let mut s_prev2 = 0.0_f64;
        for &x in samples {
            let s = x as f64 + coeff * s_prev - s_prev2;
            s_prev2 = s_prev;
            s_prev = s;
        }
        let real = s_prev - s_prev2 * cos_w;
        let imag = s_prev2 * omega.sin();
        (2.0 / n) * (real * real + imag * imag).sqrt()
    }

    fn measure_resampler_tone(
        sim_freq_hz: f64,
        target_freq_arg: f32,
        tone_hz: f64,
    ) -> (f64, f64, bool) {
        let mut resampler = DcResampler::new(48_000);
        let (mut prod, mut cons) = RingBuffer::<AcousticSampleFrame>::new(32_768);
        // Prime ~65 ms around drift_trim neutral target buffer, then stream 16 ms chunks at exact sim_freq_hz
        let prefill = (sim_freq_hz * 0.065).round() as usize;
        let mut in_idx = 0usize;
        let mut push_frames = |count: usize, prod: &mut Producer<AcousticSampleFrame>| {
            for _ in 0..count {
                let t = in_idx as f64 / sim_freq_hz;
                let s = 0.5 * (2.0 * F64_PI * tone_hz * t).sin() as f32;
                let _ = prod.push(AcousticSampleFrame {
                    exhaust_sample: s,
                    intake_sample: s,
                    mechanical_sample: 0.0,
                    mixed_sample: s,
                });
                in_idx += 1;
            }
        };
        push_frames(prefill, &mut prod);

        let chunk_out = 768usize; // 16 ms at 48 kHz
        let chunk_in = (sim_freq_hz * (chunk_out as f64 / 48_000.0)).round() as usize;
        let mut exh = vec![0.0_f32; chunk_out];
        let mut int = vec![0.0_f32; chunk_out];
        let mut mech = vec![0.0_f32; chunk_out];
        let mut any_ur = false;

        // Warm up 6 blocks (~96 ms) for DC blocker & SVF settling
        for _ in 0..6 {
            push_frames(chunk_in, &mut prod);
            let st = resampler.process_block(&mut cons, target_freq_arg, 1.0, &mut exh, &mut int, &mut mech);
            any_ur |= st.underrun_occurred;
        }

        // Capture steady-state 6 blocks (~4608 samples = 96 ms)
        let mut captured = Vec::with_capacity(chunk_out * 6);
        for _ in 0..6 {
            push_frames(chunk_in, &mut prod);
            let st = resampler.process_block(&mut cons, target_freq_arg, 1.0, &mut exh, &mut int, &mut mech);
            any_ur |= st.underrun_occurred;
            captured.extend_from_slice(&exh);
        }

        let mag_tone = goertzel_mag(&captured, tone_hz, 48_000.0);
        let gain_db = 20.0 * (mag_tone / 0.5).max(1e-9).log10();
        let img_freq = (sim_freq_hz - tone_hz).abs();
        let mag_img = goertzel_mag(&captured, img_freq, 48_000.0);
        let img_rej_db = 20.0 * (mag_tone / mag_img.max(1e-9)).log10();
        (gain_db, img_rej_db, any_ur)
    }

    #[test]
    fn test_dc_resampler_16k_to_20k_bandwidth_bass_and_nyquist_guard() {
        // 1. Verify initial/fallback sim_freq_hz defaults to 18_000 Hz when target is NaN
        let (fallback_db, _, fallback_ur) = measure_resampler_tone(18_000.0, f32::NAN, 440.0);
        assert!(!fallback_ur);
        assert!(
            fallback_db.abs() < 0.35,
            "18 kHz NaN fallback must track 18 kHz stream at 440 Hz: {fallback_db:.2} dB"
        );

        // 2. Across 16–20 kHz, 35–250 Hz bass and 250–6500+ Hz passband must not be choked
        for &(sim_hz, min_6500_db, high_probe_hz, min_high_db, min_img_rej_db) in &[
            (16_000.0_f64, -2.8_f64, 7_000.0_f64, -5.0_f64, 18.0_f64),
            (18_000.0_f64, -1.5_f64, 7_500.0_f64, -3.5_f64, 26.0_f64),
            (20_000.0_f64, -0.8_f64, 8_500.0_f64, -3.8_f64, 33.0_f64),
        ] {
            let (db_35, _, ur_35) = measure_resampler_tone(sim_hz, sim_hz as f32, 35.0);
            let (db_100, _, ur_100) = measure_resampler_tone(sim_hz, sim_hz as f32, 100.0);
            let (db_250, _, ur_250) = measure_resampler_tone(sim_hz, sim_hz as f32, 250.0);
            let (db_3500, _, ur_3500) = measure_resampler_tone(sim_hz, sim_hz as f32, 3_500.0);
            let (db_6500, img_rej_6500, ur_6500) =
                measure_resampler_tone(sim_hz, sim_hz as f32, 6_500.0);
            let (db_hi, _, ur_hi) = measure_resampler_tone(sim_hz, sim_hz as f32, high_probe_hz);

            assert!(!ur_35 && !ur_100 && !ur_250 && !ur_3500 && !ur_6500 && !ur_hi);
            assert!(
                db_35 >= -2.0,
                "sim={sim_hz}: 35 Hz bass over-attenuated by DC blocker: {db_35:.2} dB"
            );
            assert!(
                db_100 >= -0.5 && db_250 >= -0.3 && db_3500 >= -0.5,
                "sim={sim_hz}: mid-bass/midrange passband not flat: 100={db_100:.2}, 250={db_250:.2}, 3500={db_3500:.2}"
            );
            assert!(
                db_6500 >= min_6500_db,
                "sim={sim_hz}: 6.5 kHz choked ({db_6500:.2} dB < {min_6500_db:.2} dB)"
            );
            assert!(
                db_hi >= min_high_db,
                "sim={sim_hz}: {high_probe_hz} Hz choked ({db_hi:.2} dB < {min_high_db:.2} dB)"
            );
            assert!(
                img_rej_6500 >= min_img_rej_db,
                "sim={sim_hz}: aliasing image rejection at {} Hz insufficient ({img_rej_6500:.2} dB < {min_img_rej_db:.2} dB)",
                sim_hz - 6_500.0
            );
        }

        // 3. Slow-motion time_warp=0.25 at 16_000 Hz (eff_in_rate=4_000 Hz, AA ~1_840 Hz)
        // must pass 300 Hz cleanly while attenuating > Nyquist mirror images without NaN.
        let mut resampler_sm = DcResampler::new(48_000);
        let (mut prod_sm, mut cons_sm) = RingBuffer::<AcousticSampleFrame>::new(32_768);
        for n in 0..8_000 {
            let t = n as f64 / 16_000.0;
            let s = 0.45 * (2.0 * F64_PI * 1_200.0 * t).sin() as f32;
            let _ = prod_sm.push(AcousticSampleFrame {
                exhaust_sample: s,
                intake_sample: s,
                mechanical_sample: 0.0,
                mixed_sample: s,
            });
        }
        let mut exh_sm = vec![0.0_f32; 4096];
        let mut int_sm = vec![0.0_f32; 4096];
        let mut mech_sm = vec![0.0_f32; 4096];
        let st1_sm =
            resampler_sm.process_block(&mut cons_sm, 16_000.0, 0.25, &mut exh_sm, &mut int_sm, &mut mech_sm);
        let st2_sm =
            resampler_sm.process_block(&mut cons_sm, 16_000.0, 0.25, &mut exh_sm, &mut int_sm, &mut mech_sm);
        assert!(!st1_sm.underrun_occurred && !st2_sm.underrun_occurred);
        assert!(exh_sm.iter().all(|x| x.is_finite()));
        // 1200 Hz * 0.25 = 300 Hz output pitch passes unattenuated (< 1 dB)
        let mag_300 = goertzel_mag(&exh_sm, 300.0, 48_000.0);
        let db_300 = 20.0 * (mag_300 / 0.45).max(1e-9).log10();
        assert!(db_300.abs() < 1.0, "slow-motion 300 Hz attenuated: {db_300:.2} dB");
    }

    #[test]
    fn test_derivative_filter_proportional_hf_blowdown_rasp_and_soft_clamp() {
        // 1. Direct HighShelfEq test on asymmetric blowdown pulse train (steep rising dF/dt)
        let sr = 48_000_u32;
        let fund_hz = 110.0_f64;
        let mut raw_pulse = vec![0.0_f32; 4096];
        for (i, slot) in raw_pulse.iter_mut().enumerate() {
            let phase = (i as f64 * fund_hz / sr as f64).fract();
            // Steep 6% rise blowdown edge + exponential tail
            *slot = if phase < 0.06 {
                (phase / 0.06) as f32 * 0.45 - 0.15
            } else {
                ((-4.5 * (phase - 0.06)).exp() as f32) * 0.45 - 0.15
            };
        }

        let measure_hf_band = |sig: &[f32]| -> f64 {
            // Cascaded 2-pole 1.8 kHz high-pass RMS probe (suppresses low-mid leakthrough)
            let a = 1.0 - (-2.0 * F64_PI * 1_800.0 / sr as f64).exp();
            let mut lp1 = 0.0_f64;
            let mut lp2 = 0.0_f64;
            let mut sq = 0.0_f64;
            for (idx, &x) in sig.iter().enumerate() {
                lp1 += a * (x as f64 - lp1);
                let hp1 = x as f64 - lp1;
                lp2 += a * (hp1 - lp2);
                let hp2 = hp1 - lp2;
                if idx >= 1024 {
                    sq += hp2 * hp2;
                }
            }
            (sq / (sig.len() - 1024) as f64).sqrt()
        };

        let raw_hf = measure_hf_band(&raw_pulse);
        let mut hf_rms_by_boost = Vec::new();
        for boost in [0.0_f32, 0.34, 1.70] {
            let mut eq = HighShelfEq::new(2_300.0, boost, 0.18, 1.05, 1_100.0, 6_200.0, sr);
            let out: Vec<f32> = raw_pulse.iter().map(|&x| eq.process(x, boost)).collect();
            assert!(out.iter().all(|x| x.is_finite()));
            let fund_in = goertzel_mag(&raw_pulse[1024..], fund_hz, sr as f64);
            let fund_out = goertzel_mag(&out[1024..], fund_hz, sr as f64);
            assert!(
                (fund_out / fund_in - 1.0).abs() < 0.08,
                "110 Hz bass fundamental shifted by derivative filter at boost={boost}"
            );
            hf_rms_by_boost.push(measure_hf_band(&out));
        }
        assert!(
            hf_rms_by_boost[0] > raw_hf * 1.07,
            "natural dF/dt response must enhance blowdown edge even at hf_boost=0: raw={raw_hf}, out0={}",
            hf_rms_by_boost[0]
        );
        assert!(
            hf_rms_by_boost[1] > hf_rms_by_boost[0] * 1.30
                && hf_rms_by_boost[2] > hf_rms_by_boost[1] * 2.00,
            "HF blowdown presence must scale with hf_boost: {hf_rms_by_boost:?}"
        );

        // Extreme step & NaN soft-clamping check
        let mut eq_clamp = HighShelfEq::new(2_300.0, 1.70, 0.18, 1.05, 1_100.0, 6_200.0, sr);
        let spike = eq_clamp.process(5.0, 1.70);
        assert!(spike.is_finite() && spike < 13.0, "derivative spike not soft-clamped: {spike}");
        let after_nan = eq_clamp.process(f32::NAN, 1.70);
        assert!(after_nan.is_finite());

        // 2. End-to-end AudioDspProcessor at 18_000 Hz sim_freq_hz: proportional HF, peak < -0.5 dBFS, 0 UR
        let dir = repo_assets_audio_dir();
        let mut proc_zero_hf = AudioDspProcessor::try_new(&dir, 48_000).unwrap();
        let mut proc_def_hf = AudioDspProcessor::try_new(&dir, 48_000).unwrap();
        let mut proc_high_hf = AudioDspProcessor::try_new(&dir, 48_000).unwrap();

        let sim_sr = 18_000.0_f64;
        let run_dsp = |proc_dsp: &mut AudioDspProcessor, hf_gain: f32| -> (f64, f32, bool) {
            let (mut prod, mut cons) = RingBuffer::<AcousticSampleFrame>::new(16_384);
            let ctrl = AudioControlState::new();
            ctrl.set_sim_freq_hz(sim_sr as f32);
            ctrl.set_env_ir(EnvIrPreset::Dry);
            ctrl.set_convolution_mix(0.0);
            ctrl.set_lf_noise_level(0.0);
            ctrl.set_hf_noise_level(0.0);
            ctrl.set_leveler_enabled(false);
            ctrl.set_master_volume(0.90);
            ctrl.set_hf_boost_gain(hf_gain);

            for n in 0..8_000 {
                let phase = (n as f64 * 120.0 / sim_sr).fract();
                let s = if phase < 0.08 {
                    (phase / 0.08) as f32 * 0.40 - 0.12
                } else {
                    ((-4.0 * (phase - 0.08)).exp() as f32) * 0.40 - 0.12
                };
                let _ = prod.push(AcousticSampleFrame {
                    exhaust_sample: s,
                    intake_sample: -0.35 * s,
                    mechanical_sample: 0.0,
                    mixed_sample: s,
                });
            }
            let mut stereo = vec![0.0_f32; 4096 * 2];
            let st1 = proc_dsp.process_interleaved_stereo(&mut cons, &ctrl, &mut stereo);
            let st2 = proc_dsp.process_interleaved_stereo(&mut cons, &ctrl, &mut stereo);
            let mono: Vec<f32> = stereo.as_chunks::<2>().0.iter().map(|lr| lr[0]).collect();
            (
                measure_hf_band(&mono),
                st1.peak_linear.max(st2.peak_linear),
                st1.underrun_occurred || st2.underrun_occurred,
            )
        };

        let (hf0, pk0, ur0) = run_dsp(&mut proc_zero_hf, 0.0);
        let (hf_def, pk_def, ur_def) = run_dsp(&mut proc_def_hf, 0.40);
        let (hf_hi, pk_hi, ur_hi) = run_dsp(&mut proc_high_hf, 1.60);

        assert!(!ur0 && !ur_def && !ur_hi);
        assert!(pk0 < 0.944 && pk_def < 0.944 && pk_hi < 0.944);
        assert!(
            hf_def > hf0 * 1.25 && hf_hi > hf_def * 1.35,
            "AudioDspProcessor +HF dF/dt must scale with hf_boost: 0.0={hf0:.5}, 0.4={hf_def:.5}, 1.6={hf_hi:.5}"
        );

        // 3. 0 RPM must remain strictly silent (< -90 dBFS) even with max hf_boost = 2.0
        let mut proc_silence = AudioDspProcessor::try_new(&dir, 48_000).unwrap();
        let (mut prod_z, mut cons_z) = RingBuffer::<AcousticSampleFrame>::new(8_192);
        let ctrl_z = AudioControlState::new();
        ctrl_z.set_hf_boost_gain(2.0);
        for _ in 0..2_048 {
            let _ = prod_z.push(AcousticSampleFrame::default());
        }
        let mut stereo_z = vec![0.0_f32; 1024 * 2];
        let st_z = proc_silence.process_interleaved_stereo(&mut cons_z, &ctrl_z, &mut stereo_z);
        assert!(!st_z.underrun_occurred);
        let rms_z = (stereo_z.iter().map(|&x| (x as f64) * (x as f64)).sum::<f64>()
            / stereo_z.len() as f64)
            .sqrt();
        let db_z = if rms_z > 1e-12 { 20.0 * rms_z.log10() } else { -180.0 };
        assert!(db_z < -90.0, "0 RPM with max +HF must stay < -90 dBFS, got {db_z:.2}");
    }
}
