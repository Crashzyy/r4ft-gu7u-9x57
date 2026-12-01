use crate::audio::convolver::{resolve_audio_dir, resolve_manifest_asset_path};
use hound::{SampleFormat as WavSampleFormat, WavReader};
use serde::Deserialize;
use sim_core::ShiftSfxKind;
use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;

#[derive(Debug, Deserialize)]
struct SfxManifestRoot {
    assets: HashMap<String, SfxManifestEntry>,
}

#[derive(Debug, Deserialize)]
struct SfxManifestEntry {
    path: String,
    #[serde(default)]
    recommended_gain_db: Option<f32>,
    #[serde(default)]
    base_crank_rpm: Option<f32>,
    #[serde(default)]
    base_pitch_hz: Option<f32>,
}

#[inline]
fn db_to_linear(db: f32) -> f32 {
    if db.is_finite() {
        10.0_f32.powf(db.clamp(-60.0, 12.0) / 20.0)
    } else {
        1.0
    }
}

#[inline]
fn cubic_hermite(y0: f32, y1: f32, y2: f32, y3: f32, t: f32) -> f32 {
    let c0 = y1;
    let c1 = 0.5 * (y2 - y0);
    let c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
    let c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
    ((c3 * t + c2) * t + c1) * t + c0
}

#[derive(Debug, Clone)]
pub struct SfxWave {
    pub samples: Vec<f32>,
    pub sample_rate_hz: u32,
    pub base_gain: f32,
    pub base_ref: f32,
}

impl SfxWave {
    fn empty(base_gain: f32, base_ref: f32) -> Self {
        Self {
            samples: Vec::new(),
            sample_rate_hz: 48_000,
            base_gain,
            base_ref,
        }
    }

    fn load_mono_wav(path: &Path, base_gain: f32, base_ref: f32) -> Result<Self, String> {
        let mut reader = WavReader::open(path)
            .map_err(|e| format!("failed to open SFX wav {}: {e}", path.display()))?;
        let spec = reader.spec();
        let ch = spec.channels as usize;
        if ch == 0 {
            return Err(format!("SFX wav {} has 0 channels", path.display()));
        }

        let raw: Vec<f32> = match spec.sample_format {
            WavSampleFormat::Float => reader
                .samples::<f32>()
                .map(|s| s.unwrap_or(0.0))
                .collect(),
            WavSampleFormat::Int => {
                let max_val = (1_i64 << (spec.bits_per_sample.saturating_sub(1).min(30))) as f32;
                reader
                    .samples::<i32>()
                    .map(|s| (s.unwrap_or(0) as f32) / max_val)
                    .collect()
            }
        };

        let frames = raw.len() / ch;
        let mut mono = Vec::with_capacity(frames);
        if ch == 1 {
            for &s in &raw {
                mono.push(if s.is_finite() { s } else { 0.0 });
            }
        } else {
            let inv_ch = 1.0 / (ch as f32);
            for f in 0..frames {
                let mut acc = 0.0_f32;
                for c in 0..ch {
                    let v = raw[f * ch + c];
                    if v.is_finite() {
                        acc += v;
                    }
                }
                mono.push(acc * inv_ch);
            }
        }

        if mono.len() < 4 {
            return Err(format!("SFX wav {} too short (< 4 frames)", path.display()));
        }

        Ok(Self {
            samples: mono,
            sample_rate_hz: spec.sample_rate.max(8_000),
            base_gain,
            base_ref,
        })
    }

    #[inline]
    pub fn sample_loop_hermite(&self, phase: f64) -> f32 {
        let len = self.samples.len();
        if len < 4 {
            return 0.0;
        }
        let len_f = len as f64;
        let wrapped = phase.rem_euclid(len_f);
        let idx1 = (wrapped.floor() as usize).min(len - 1);
        let frac = (wrapped - (idx1 as f64)).clamp(0.0, 1.0) as f32;

        let idx0 = if idx1 == 0 { len - 1 } else { idx1 - 1 };
        let idx2 = if idx1 + 1 >= len { 0 } else { idx1 + 1 };
        let idx3 = if idx2 + 1 >= len { 0 } else { idx2 + 1 };

        cubic_hermite(
            self.samples[idx0],
            self.samples[idx1],
            self.samples[idx2],
            self.samples[idx3],
            frac,
        )
    }

    #[inline]
    pub fn sample_oneshot_hermite(&self, phase: f64) -> f32 {
        let len = self.samples.len();
        if len < 4 || phase < 0.0 || phase >= (len as f64) {
            return 0.0;
        }
        let idx1 = phase.floor() as usize;
        if idx1 >= len {
            return 0.0;
        }
        let frac = (phase - (idx1 as f64)).clamp(0.0, 1.0) as f32;

        let y0 = if idx1 == 0 { 0.0 } else { self.samples[idx1 - 1] };
        let y1 = self.samples[idx1];
        let y2 = if idx1 + 1 < len { self.samples[idx1 + 1] } else { 0.0 };
        let y3 = if idx1 + 2 < len { self.samples[idx1 + 2] } else { 0.0 };

        cubic_hermite(y0, y1, y2, y3, frac)
    }
}

/// Shared read-only collection of all 7 mechanical & forced-induction WAV assets.
#[derive(Debug, Clone)]
pub struct SfxBank {
    pub starter_crank_loop: SfxWave,
    pub gear_whine_loop: SfxWave,
    pub turbo_spool_loop: SfxWave,
    pub supercharger_whine_loop: SfxWave,
    pub ignition_click: SfxWave,
    pub shift_clunk_mt: SfxWave,
    pub turbo_bov_flutter: SfxWave,
}

impl SfxBank {
    pub fn try_load(assets_dir: &Path) -> Result<Self, String> {
        let audio_dir = resolve_audio_dir(assets_dir);
        let manifest_path = audio_dir.join("audio_manifest.json");
        let manifest_str = std::fs::read_to_string(&manifest_path)
            .map_err(|e| format!("failed to read {}: {e}", manifest_path.display()))?;
        let manifest: SfxManifestRoot = serde_json::from_str(&manifest_str)
            .map_err(|e| format!("failed to parse {}: {e}", manifest_path.display()))?;

        let load_entry = |key: &str, max_db: f32, default_ref: f32| -> Result<SfxWave, String> {
            let entry = manifest
                .assets
                .get(key)
                .ok_or_else(|| format!("missing {key} in audio_manifest.json"))?;
            let path = resolve_manifest_asset_path(assets_dir, &audio_dir, &entry.path);
            let gain = db_to_linear(entry.recommended_gain_db.unwrap_or(max_db).min(max_db));
            let base_ref = entry
                .base_crank_rpm
                .or(entry.base_pitch_hz)
                .unwrap_or(default_ref)
                .max(1.0);
            SfxWave::load_mono_wav(&path, gain, base_ref)
        };

        Ok(Self {
            starter_crank_loop: load_entry("starter_crank_loop", -8.0, 240.0)?,
            gear_whine_loop: load_entry("gear_whine_loop", -12.0, 960.0)?,
            turbo_spool_loop: load_entry("turbo_spool_loop", -14.0, 3200.0)?,
            supercharger_whine_loop: load_entry("supercharger_whine_loop", -10.0, 1350.0)?,
            ignition_click: load_entry("ignition_click", -3.0, 1.0)?,
            shift_clunk_mt: load_entry("shift_clunk_mt", -2.5, 1.0)?,
            turbo_bov_flutter: load_entry("turbo_bov_flutter", -5.0, 1.0)?,
        })
    }

    pub fn load_or_fallback(assets_dir: &Path) -> Self {
        Self::try_load(assets_dir).unwrap_or_else(|_| Self {
            starter_crank_loop: SfxWave::empty(db_to_linear(-8.0), 240.0),
            gear_whine_loop: SfxWave::empty(db_to_linear(-12.0), 960.0),
            turbo_spool_loop: SfxWave::empty(db_to_linear(-14.0), 3200.0),
            supercharger_whine_loop: SfxWave::empty(db_to_linear(-10.0), 1350.0),
            ignition_click: SfxWave::empty(db_to_linear(-3.0), 1.0),
            shift_clunk_mt: SfxWave::empty(db_to_linear(-2.5), 1.0),
            turbo_bov_flutter: SfxWave::empty(db_to_linear(-5.0), 1.0),
        })
    }
}

/// Variable-rate looping sampler with `f64` phase accumulator, one-pole pitch & gain smoothers,
/// and 4-point cubic Hermite interpolation.
#[derive(Debug, Clone)]
pub struct VariableRateLoopVoice {
    phase: f64,
    smoothed_rate: f64,
    smoothed_gain: f32,
}

impl VariableRateLoopVoice {
    pub fn new() -> Self {
        Self {
            phase: 0.0,
            smoothed_rate: 1.0,
            smoothed_gain: 0.0,
        }
    }

    #[inline]
    pub fn next_sample(
        &mut self,
        wave: &SfxWave,
        target_pitch_ratio: f64,
        target_gain: f32,
        out_sample_rate_hz: f64,
        rate_alpha: f64,
        gain_alpha: f32,
    ) -> f32 {
        let len = wave.samples.len();
        if len < 4 {
            self.smoothed_gain = 0.0;
            return 0.0;
        }

        let safe_pitch = if target_pitch_ratio.is_finite() {
            target_pitch_ratio.clamp(0.05, 6.0)
        } else {
            1.0
        };
        let target_rate = (wave.sample_rate_hz as f64 / out_sample_rate_hz) * safe_pitch;
        self.smoothed_rate += rate_alpha * (target_rate - self.smoothed_rate);

        let safe_gain = if target_gain.is_finite() {
            target_gain.clamp(0.0, 2.0)
        } else {
            0.0
        };
        self.smoothed_gain += gain_alpha * (safe_gain - self.smoothed_gain);

        // Advance phase seamlessly even during gentle fade-outs, halt work only once completely silent.
        if self.smoothed_gain < 1e-6 && safe_gain <= 0.0 {
            self.smoothed_gain = 0.0;
            return 0.0;
        }

        let sample = wave.sample_loop_hermite(self.phase);
        self.phase = (self.phase + self.smoothed_rate).rem_euclid(len as f64);
        sample * self.smoothed_gain
    }
}

impl Default for VariableRateLoopVoice {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct OneShotVoice {
    active: bool,
    phase: f64,
    rate_scale: f64,
    gain: f32,
}

impl OneShotVoice {
    #[inline]
    fn trigger(&mut self, rate_scale: f64, gain: f32) {
        self.active = true;
        self.phase = 0.0;
        self.rate_scale = rate_scale.clamp(0.05, 4.0);
        self.gain = gain.clamp(0.0, 2.0);
    }

    #[inline]
    fn next_sample(&mut self, wave: &SfxWave, out_sample_rate_hz: f64, time_warp: f64) -> f32 {
        if !self.active || wave.samples.len() < 4 {
            self.active = false;
            return 0.0;
        }
        let s = wave.sample_oneshot_hermite(self.phase) * self.gain;
        let step = (wave.sample_rate_hz as f64 / out_sample_rate_hz) * self.rate_scale * time_warp;
        self.phase += step;
        if self.phase >= (wave.samples.len() as f64) {
            self.active = false;
            self.phase = 0.0;
        }
        s
    }
}

/// Snapshot of mechanical & forced-induction parameters passed per block into `SfxSampler`.
#[derive(Debug, Clone, Copy)]
pub struct SfxMixParams {
    pub rpm: f32,
    pub starter_on: bool,
    pub gear_whine_level: f32,
    pub has_turbo: bool,
    pub turbo_can_spool: bool,
    pub turbo_rpm: f32,
    pub max_turbo_rpm: f32,
    pub boost_psi: f32,
    pub has_supercharger: bool,
    pub sc_boost_psi: f32,
    pub time_warp: f32,
    pub ignition_click_seq: u64,
    pub shift_clunk_seq: u64,
    pub bov_flutter_seq: u64,
    pub last_shift_kind: ShiftSfxKind,
}

impl Default for SfxMixParams {
    fn default() -> Self {
        Self {
            rpm: 0.0,
            starter_on: false,
            gear_whine_level: 0.0,
            has_turbo: false,
            turbo_can_spool: false,
            turbo_rpm: 0.0,
            max_turbo_rpm: 160_000.0,
            boost_psi: 0.0,
            has_supercharger: false,
            sc_boost_psi: 0.0,
            time_warp: 1.0,
            ignition_click_seq: 0,
            shift_clunk_seq: 0,
            bov_flutter_seq: 0,
            last_shift_kind: ShiftSfxKind::None,
        }
    }
}

/// Stereo output channels split for subtle stage imaging (`mech` center, `turbo/sc` front-bay).
#[derive(Debug, Clone, Copy, Default)]
pub struct SfxStereoFrame {
    pub left: f32,
    pub right: f32,
}

/// Zero-allocation mechanical & forced-induction SFX mixer using variable-rate cubic Hermite
/// loopers and 2-voice polyphonic one-shot slots.
pub struct SfxSampler {
    bank: Arc<SfxBank>,
    out_sample_rate_hz: f64,
    rate_alpha: f64,
    gain_alpha: f32,
    starter_voice: VariableRateLoopVoice,
    gear_voice: VariableRateLoopVoice,
    turbo_voice: VariableRateLoopVoice,
    supercharger_voice: VariableRateLoopVoice,
    ignition_voices: [OneShotVoice; 2],
    shift_voices: [OneShotVoice; 2],
    bov_voices: [OneShotVoice; 2],
    next_ign_slot: usize,
    next_shift_slot: usize,
    next_bov_slot: usize,
    last_ignition_seq: u64,
    last_shift_seq: u64,
    last_bov_seq: u64,
    seq_initialized: bool,
}

impl SfxSampler {
    pub fn new(bank: Arc<SfxBank>, sample_rate_hz: u32) -> Self {
        let out_sr = (sample_rate_hz as f64).clamp(8_000.0, 192_000.0);
        let rate_alpha = 1.0 - (-1.0 / (0.015 * out_sr)).exp();
        let gain_alpha = (1.0 - (-1.0 / (0.012 * out_sr)).exp()) as f32;
        Self {
            bank,
            out_sample_rate_hz: out_sr,
            rate_alpha,
            gain_alpha,
            starter_voice: VariableRateLoopVoice::new(),
            gear_voice: VariableRateLoopVoice::new(),
            turbo_voice: VariableRateLoopVoice::new(),
            supercharger_voice: VariableRateLoopVoice::new(),
            ignition_voices: [OneShotVoice::default(); 2],
            shift_voices: [OneShotVoice::default(); 2],
            bov_voices: [OneShotVoice::default(); 2],
            next_ign_slot: 0,
            next_shift_slot: 0,
            next_bov_slot: 0,
            last_ignition_seq: 0,
            last_shift_seq: 0,
            last_bov_seq: 0,
            seq_initialized: false,
        }
    }

    #[inline]
    pub fn bank(&self) -> &SfxBank {
        &self.bank
    }

    fn check_triggers(&mut self, params: &SfxMixParams) {
        let rpm = if params.rpm.is_finite() {
            params.rpm.clamp(0.0, 35_000.0)
        } else {
            0.0
        };
        let bov_allowed = params.has_turbo && params.turbo_can_spool && rpm >= 300.0;

        if !self.seq_initialized {
            self.last_ignition_seq = params.ignition_click_seq;
            self.last_shift_seq = params.shift_clunk_seq;
            self.last_bov_seq = params.bov_flutter_seq;
            self.seq_initialized = true;
            // If sequences were already non-zero on first frame (e.g. direct unit test trigger),
            // fire once when > 0.
            if params.ignition_click_seq > 0 {
                self.ignition_voices[0].trigger(1.0, self.bank.ignition_click.base_gain);
                self.next_ign_slot = 1;
            }
            if params.shift_clunk_seq > 0 {
                self.trigger_shift(params.last_shift_kind);
            }
            if params.bov_flutter_seq > 0 && bov_allowed {
                self.bov_voices[0].trigger(1.0, self.bank.turbo_bov_flutter.base_gain);
                self.next_bov_slot = 1;
            }
            return;
        }

        if params.ignition_click_seq != self.last_ignition_seq {
            self.last_ignition_seq = params.ignition_click_seq;
            if params.ignition_click_seq > 0 {
                self.ignition_voices[self.next_ign_slot]
                    .trigger(1.0, self.bank.ignition_click.base_gain);
                self.next_ign_slot = (self.next_ign_slot + 1) & 1;
            }
        }

        if params.shift_clunk_seq != self.last_shift_seq {
            self.last_shift_seq = params.shift_clunk_seq;
            if params.shift_clunk_seq > 0 {
                self.trigger_shift(params.last_shift_kind);
            }
        }

        if params.bov_flutter_seq != self.last_bov_seq {
            self.last_bov_seq = params.bov_flutter_seq;
            if bov_allowed && params.bov_flutter_seq > 0 {
                self.bov_voices[self.next_bov_slot]
                    .trigger(1.0, self.bank.turbo_bov_flutter.base_gain);
                self.next_bov_slot = (self.next_bov_slot + 1) & 1;
            }
        }
    }

    fn trigger_shift(&mut self, kind: ShiftSfxKind) {
        let base = self.bank.shift_clunk_mt.base_gain;
        let (rate, gain) = match kind {
            ShiftSfxKind::None | ShiftSfxKind::ManualClunk => (1.0, base),
            ShiftSfxKind::SequentialClunk => (1.10, base * 1.08),
            ShiftSfxKind::DctPop => (1.28, base * 0.55),
            ShiftSfxKind::QuickshifterCut => (1.20, base * 0.65),
        };
        self.shift_voices[self.next_shift_slot].trigger(rate, gain);
        self.next_shift_slot = (self.next_shift_slot + 1) & 1;
    }

    /// Synthesizes `out_l.len()` stereo samples of mechanical & forced-induction SFX with zero heap allocation.
    pub fn process_block(
        &mut self,
        params: &SfxMixParams,
        out_l: &mut [f32],
        out_r: &mut [f32],
    ) {
        let frames = out_l.len().min(out_r.len());
        if frames == 0 {
            return;
        }

        self.check_triggers(params);

        let rpm = if params.rpm.is_finite() {
            params.rpm.clamp(0.0, 35_000.0)
        } else {
            0.0
        };
        let warp = if params.time_warp.is_finite() {
            (params.time_warp as f64).clamp(0.05, 1.0)
        } else {
            1.0
        };

        // 1. Starter crank loop
        let starter_pitch = ((rpm.max(60.0) / self.bank.starter_crank_loop.base_ref) as f64)
            .clamp(0.35, 2.5)
            * warp;
        let starter_gain = if params.starter_on {
            self.bank.starter_crank_loop.base_gain
        } else {
            0.0
        };

        // 2. Straight-cut sequential gear whine loop
        let gear_whine_lvl = if params.gear_whine_level.is_finite() {
            params.gear_whine_level.clamp(0.0, 2.0)
        } else {
            0.0
        };
        let gear_pitch = (0.35 + 0.65 * (rpm as f64 / 3500.0)).clamp(0.2, 3.0) * warp;
        let gear_gain = if gear_whine_lvl > 0.001 && rpm > 40.0 {
            self.bank.gear_whine_loop.base_gain
                * gear_whine_lvl
                * (rpm / 800.0).clamp(0.0, 1.0)
        } else {
            0.0
        };

        // 3. Turbo spool loop (strictly silent unless rpm >= 300, turbo_rpm >= 8000, boost >= 0.3 PSI)
        let boost_psi = if params.boost_psi.is_finite() {
            params.boost_psi.max(0.0)
        } else {
            0.0
        };
        let turbo_rpm = if params.turbo_rpm.is_finite() {
            params.turbo_rpm.max(0.0)
        } else {
            0.0
        };
        let max_t_rpm = if params.max_turbo_rpm.is_finite() && params.max_turbo_rpm > 1.0 {
            params.max_turbo_rpm
        } else {
            160_000.0
        };
        let turbo_active = params.has_turbo
            && params.turbo_can_spool
            && rpm >= 300.0
            && turbo_rpm >= 8_000.0
            && boost_psi >= 0.3;
        let t_ratio = if turbo_active {
            (turbo_rpm / max_t_rpm).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let turbo_pitch = (0.30 + 1.90 * (t_ratio as f64)).clamp(0.30, 2.20) * warp;
        let turbo_gain = if turbo_active {
            let u = ((boost_psi - 0.3) / (11.0 - 0.3)).clamp(0.0, 1.0);
            let smooth_boost = u * u * (3.0 - 2.0 * u);
            self.bank.turbo_spool_loop.base_gain * smooth_boost
        } else {
            0.0
        };
        let bov_allowed = params.has_turbo && params.turbo_can_spool && rpm >= 300.0;
        if !bov_allowed {
            for v in &mut self.bov_voices {
                v.active = false;
            }
        }

        // 4. Supercharger whine loop (active when has_supercharger && rpm >= 250 && sc_boost_psi >= 0.1)
        let sc_boost = if params.sc_boost_psi.is_finite() {
            params.sc_boost_psi
        } else {
            0.0
        };
        let sc_active = params.has_supercharger && rpm >= 250.0 && sc_boost >= 0.1;
        let sc_pitch = (0.35 + (rpm as f64 / 4200.0)).clamp(0.3, 2.6) * warp;
        let sc_gain = if sc_active {
            let boost_scale = ((sc_boost - 0.1) / 10.0).clamp(0.0, 1.25);
            self.bank.supercharger_whine_loop.base_gain * boost_scale
        } else {
            0.0
        };

        for i in 0..frames {
            let starter = self.starter_voice.next_sample(
                &self.bank.starter_crank_loop,
                starter_pitch,
                starter_gain,
                self.out_sample_rate_hz,
                self.rate_alpha,
                self.gain_alpha,
            );
            let gear = self.gear_voice.next_sample(
                &self.bank.gear_whine_loop,
                gear_pitch,
                gear_gain,
                self.out_sample_rate_hz,
                self.rate_alpha,
                self.gain_alpha,
            );
            let turbo = if turbo_active || self.turbo_voice.smoothed_gain > 1e-6 {
                self.turbo_voice.next_sample(
                    &self.bank.turbo_spool_loop,
                    turbo_pitch,
                    turbo_gain,
                    self.out_sample_rate_hz,
                    self.rate_alpha,
                    self.gain_alpha,
                )
            } else {
                0.0
            };
            let sc = self.supercharger_voice.next_sample(
                &self.bank.supercharger_whine_loop,
                sc_pitch,
                sc_gain,
                self.out_sample_rate_hz,
                self.rate_alpha,
                self.gain_alpha,
            );

            let mut ign = 0.0_f32;
            for v in &mut self.ignition_voices {
                ign += v.next_sample(&self.bank.ignition_click, self.out_sample_rate_hz, warp);
            }
            let mut shift = 0.0_f32;
            for v in &mut self.shift_voices {
                shift += v.next_sample(&self.bank.shift_clunk_mt, self.out_sample_rate_hz, warp);
            }
            let mut bov = 0.0_f32;
            if bov_allowed {
                for v in &mut self.bov_voices {
                    bov += v.next_sample(&self.bank.turbo_bov_flutter, self.out_sample_rate_hz, warp);
                }
            }

            // Subtle realistic spatial panning: starter/gear/clicks centered, forced induction slightly wide.
            let center = starter + gear + ign + shift;
            let forced_ind_l = (turbo + bov) * 1.06 + sc * 0.94;
            let forced_ind_r = (turbo + bov) * 0.94 + sc * 1.06;

            out_l[i] = center + forced_ind_l;
            out_r[i] = center + forced_ind_r;
        }
    }
}
