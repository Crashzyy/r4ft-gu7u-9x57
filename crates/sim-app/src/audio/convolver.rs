use hound::{SampleFormat as WavSampleFormat, WavReader};
use rustfft::{Fft, FftPlanner, num_complex::Complex};
use serde::Deserialize;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

pub const PARTITION_SIZE: usize = 256;
pub const FFT_SIZE: usize = PARTITION_SIZE * 2;
pub const HALF_BINS: usize = PARTITION_SIZE + 1;

/// Selectable environmental impulse response acoustic space.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum EnvIrPreset {
    #[default]
    DynoRoom = 0,
    OpenAir = 1,
    Dry = 2,
}

impl EnvIrPreset {
    #[inline]
    pub fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::DynoRoom,
            1 => Self::OpenAir,
            _ => Self::Dry,
        }
    }

    #[inline]
    pub fn label(self) -> &'static str {
        match self {
            Self::DynoRoom => "Dyno Room",
            Self::OpenAir => "Open Air",
            Self::Dry => "Dry Bypass",
        }
    }
}

#[derive(Debug, Deserialize)]
struct ManifestRoot {
    assets: HashMap<String, ManifestAssetEntry>,
}

#[derive(Debug, Deserialize)]
struct ManifestAssetEntry {
    path: String,
    #[serde(default)]
    recommended_wet_mix: Option<f32>,
}

/// Resolves the directory containing `audio_manifest.json` from any common caller root
/// (`repo_root`, `assets`, or `assets/audio`).
pub(crate) fn resolve_audio_dir(assets_dir: &Path) -> PathBuf {
    if assets_dir.join("audio_manifest.json").is_file() {
        return assets_dir.to_path_buf();
    }
    let sub_audio = assets_dir.join("audio");
    if sub_audio.join("audio_manifest.json").is_file() {
        return sub_audio;
    }
    let sub_assets_audio = assets_dir.join("assets").join("audio");
    if sub_assets_audio.join("audio_manifest.json").is_file() {
        return sub_assets_audio;
    }
    assets_dir.to_path_buf()
}

pub(crate) fn resolve_manifest_asset_path(
    assets_dir: &Path,
    audio_dir: &Path,
    manifest_path: &str,
) -> PathBuf {
    let trimmed = manifest_path
        .strip_prefix("assets/audio/")
        .or_else(|| manifest_path.strip_prefix("audio/"))
        .unwrap_or(manifest_path);
    let candidate = audio_dir.join(trimmed);
    if candidate.is_file() {
        return candidate;
    }
    let alt = assets_dir.join(manifest_path);
    if alt.is_file() {
        return alt;
    }
    candidate
}

fn load_wav_stereo_at_rate(
    path: &Path,
    target_sample_rate_hz: u32,
) -> Result<(Vec<f32>, Vec<f32>), String> {
    let mut reader = WavReader::open(path)
        .map_err(|e| format!("failed to open IR wav {}: {e}", path.display()))?;
    let spec = reader.spec();
    let channels = spec.channels as usize;
    if channels == 0 {
        return Err(format!("IR wav {} has 0 channels", path.display()));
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

    let frames = raw.len() / channels;
    let mut left = Vec::with_capacity(frames.max(1));
    let mut right = Vec::with_capacity(frames.max(1));
    if channels == 1 {
        for &s in &raw {
            let clean = if s.is_finite() { s } else { 0.0 };
            left.push(clean);
            right.push(clean);
        }
    } else {
        for f in 0..frames {
            let l = raw[f * channels];
            let r = raw[f * channels + 1];
            left.push(if l.is_finite() { l } else { 0.0 });
            right.push(if r.is_finite() { r } else { 0.0 });
        }
    }

    if left.is_empty() {
        left.push(1.0);
        right.push(1.0);
    }

    if spec.sample_rate != target_sample_rate_hz && spec.sample_rate > 0 {
        let resampled_l = resample_ir_in_memory(&left, spec.sample_rate, target_sample_rate_hz);
        let resampled_r = resample_ir_in_memory(&right, spec.sample_rate, target_sample_rate_hz);
        return Ok((resampled_l, resampled_r));
    }

    Ok((left, right))
}

fn resample_ir_in_memory(src: &[f32], src_sr: u32, dst_sr: u32) -> Vec<f32> {
    if src.is_empty() || src_sr == 0 || dst_sr == 0 || src_sr == dst_sr {
        return src.to_vec();
    }
    let ratio = src_sr as f64 / dst_sr as f64;
    let out_len = ((src.len() as f64 / ratio).ceil() as usize).max(1);
    let mut out = Vec::with_capacity(out_len);
    let gain_scale = ratio.min(1.5) as f32;
    let last = src.len() - 1;
    for i in 0..out_len {
        let pos = i as f64 * ratio;
        let idx = (pos.floor() as usize).min(last);
        let next = (idx + 1).min(last);
        let t = (pos - pos.floor()) as f32;
        let v = src[idx] + (src[next] - src[idx]) * t;
        out.push(v * gain_scale);
    }
    out
}

#[derive(Debug, Clone)]
struct IrSpectrum {
    /// Time-reversed first `PARTITION_SIZE` taps for zero-latency direct SIMD FIR (`h[255..=0]`).
    h0_l_rev: [f32; PARTITION_SIZE],
    h0_r_rev: [f32; PARTITION_SIZE],
    /// Number of tail FFT partitions (`p >= 1`).
    tail_partitions: usize,
    left_tail_partitions: Vec<Complex<f32>>,
    right_tail_partitions: Vec<Complex<f32>>,
    recommended_wet_mix: f32,
}

impl IrSpectrum {
    fn from_stereo_samples(
        left: &[f32],
        right: &[f32],
        recommended_wet_mix: f32,
        fft_fwd: &Arc<dyn Fft<f32>>,
    ) -> Self {
        let mut h0_l_rev = [0.0_f32; PARTITION_SIZE];
        let mut h0_r_rev = [0.0_f32; PARTITION_SIZE];
        for k in 0..PARTITION_SIZE {
            let rev_idx = PARTITION_SIZE - 1 - k;
            if k < left.len() {
                h0_l_rev[rev_idx] = left[k];
            }
            if k < right.len() {
                h0_r_rev[rev_idx] = right[k];
            }
        }

        let len = left.len().max(right.len()).max(1);
        let total_partitions = len.div_ceil(PARTITION_SIZE).max(1);
        let tail_partitions = total_partitions.saturating_sub(1);
        let mut left_tail_partitions = vec![Complex::new(0.0, 0.0); tail_partitions * HALF_BINS];
        let mut right_tail_partitions = vec![Complex::new(0.0, 0.0); tail_partitions * HALF_BINS];

        if tail_partitions > 0 {
            let mut buf = vec![Complex::new(0.0, 0.0); FFT_SIZE];
            let mut scratch = vec![Complex::new(0.0, 0.0); fft_fwd.get_inplace_scratch_len()];

            for tp in 0..tail_partitions {
                let start = (tp + 1) * PARTITION_SIZE;
                buf.fill(Complex::new(0.0, 0.0));
                for (slot, &sample) in buf[..PARTITION_SIZE]
                    .iter_mut()
                    .zip(left.get(start..).unwrap_or(&[]).iter())
                {
                    slot.re = sample;
                }
                fft_fwd.process_with_scratch(&mut buf, &mut scratch);
                left_tail_partitions[tp * HALF_BINS..(tp + 1) * HALF_BINS]
                    .copy_from_slice(&buf[..HALF_BINS]);

                buf.fill(Complex::new(0.0, 0.0));
                for (slot, &sample) in buf[..PARTITION_SIZE]
                    .iter_mut()
                    .zip(right.get(start..).unwrap_or(&[]).iter())
                {
                    slot.re = sample;
                }
                fft_fwd.process_with_scratch(&mut buf, &mut scratch);
                right_tail_partitions[tp * HALF_BINS..(tp + 1) * HALF_BINS]
                    .copy_from_slice(&buf[..HALF_BINS]);
            }
        }

        Self {
            h0_l_rev,
            h0_r_rev,
            tail_partitions,
            left_tail_partitions,
            right_tail_partitions,
            recommended_wet_mix: recommended_wet_mix.clamp(0.0, 1.0),
        }
    }

    fn identity_impulse(recommended_wet_mix: f32, fft_fwd: &Arc<dyn Fft<f32>>) -> Self {
        Self::from_stereo_samples(&[1.0], &[1.0], recommended_wet_mix, fft_fwd)
    }
}

/// Shared pre-transformed FFT environment impulse response spectra and plans for both exhaust and intake paths.
#[derive(Clone)]
pub struct IrBank {
    fft_fwd: Arc<dyn Fft<f32>>,
    fft_inv: Arc<dyn Fft<f32>>,
    dyno_room: IrSpectrum,
    open_air: IrSpectrum,
}

impl IrBank {
    /// Loads `env_dyno_room.wav` and `env_open_air.wav` read-only via `audio_manifest.json` + `hound`.
    pub fn try_load(assets_dir: &Path, sample_rate_hz: u32) -> Result<Self, String> {
        let audio_dir = resolve_audio_dir(assets_dir);
        let manifest_path = audio_dir.join("audio_manifest.json");
        let manifest_str = std::fs::read_to_string(&manifest_path)
            .map_err(|e| format!("failed to read {}: {e}", manifest_path.display()))?;
        let manifest: ManifestRoot = serde_json::from_str(&manifest_str)
            .map_err(|e| format!("failed to parse {}: {e}", manifest_path.display()))?;

        let mut planner = FftPlanner::<f32>::new();
        let fft_fwd = planner.plan_fft_forward(FFT_SIZE);
        let fft_inv = planner.plan_fft_inverse(FFT_SIZE);

        let dyno_entry = manifest
            .assets
            .get("env_dyno_room")
            .ok_or_else(|| "missing env_dyno_room in audio_manifest.json".to_string())?;
        let dyno_path = resolve_manifest_asset_path(assets_dir, &audio_dir, &dyno_entry.path);
        let (dyno_l, dyno_r) = load_wav_stereo_at_rate(&dyno_path, sample_rate_hz)?;
        let dyno_wet = dyno_entry.recommended_wet_mix.unwrap_or(0.28);
        let dyno_room = IrSpectrum::from_stereo_samples(&dyno_l, &dyno_r, dyno_wet, &fft_fwd);

        let open_entry = manifest
            .assets
            .get("env_open_air")
            .ok_or_else(|| "missing env_open_air in audio_manifest.json".to_string())?;
        let open_path = resolve_manifest_asset_path(assets_dir, &audio_dir, &open_entry.path);
        let (open_l, open_r) = load_wav_stereo_at_rate(&open_path, sample_rate_hz)?;
        let open_wet = open_entry.recommended_wet_mix.unwrap_or(0.18);
        let open_air = IrSpectrum::from_stereo_samples(&open_l, &open_r, open_wet, &fft_fwd);

        Ok(Self {
            fft_fwd,
            fft_inv,
            dyno_room,
            open_air,
        })
    }

    /// Loads IR assets, falling back to an identity impulse if assets are unavailable.
    pub fn load_or_fallback(assets_dir: &Path, sample_rate_hz: u32) -> Self {
        match Self::try_load(assets_dir, sample_rate_hz) {
            Ok(bank) => bank,
            Err(_) => {
                let mut planner = FftPlanner::<f32>::new();
                let fft_fwd = planner.plan_fft_forward(FFT_SIZE);
                let fft_inv = planner.plan_fft_inverse(FFT_SIZE);
                Self {
                    dyno_room: IrSpectrum::identity_impulse(0.28, &fft_fwd),
                    open_air: IrSpectrum::identity_impulse(0.18, &fft_fwd),
                    fft_fwd,
                    fft_inv,
                }
            }
        }
    }

    #[inline]
    pub fn recommended_wet_mix(&self, preset: EnvIrPreset) -> f32 {
        match preset {
            EnvIrPreset::DynoRoom => self.dyno_room.recommended_wet_mix,
            EnvIrPreset::OpenAir => self.open_air.recommended_wet_mix,
            EnvIrPreset::Dry => 0.0,
        }
    }

    #[inline]
    pub fn partition_counts(&self) -> (usize, usize) {
        (
            self.dyno_room.tail_partitions + 1,
            self.open_air.tail_partitions + 1,
        )
    }
}

/// Pre-allocated Zero-Latency Uniformly Partitioned Overlap-Save (UPOLS) stereo IR convolver slot.
/// Partition 0 (`0..256` taps) is evaluated directly in time domain via a contiguous double-mapped
/// ring buffer (`td_ring`), while partitions `1..P` run in FFT domain for exact zero-sample delay.
struct ConvolverSlot {
    tail_partitions: usize,
    fdl: Vec<Complex<f32>>,
    fdl_head: usize,
    active: bool,
    td_ring: [f32; FFT_SIZE],
    td_pos: usize,
    in_shift: [f32; FFT_SIZE],
    fft_buf: [Complex<f32>; FFT_SIZE],
    acc_l: [Complex<f32>; HALF_BINS],
    acc_r: [Complex<f32>; HALF_BINS],
    ifft_buf: [Complex<f32>; FFT_SIZE],
    fft_scratch: Vec<Complex<f32>>,
    out_l: [f32; PARTITION_SIZE],
    out_r: [f32; PARTITION_SIZE],
    io_pos: usize,
}

impl ConvolverSlot {
    fn new(tail_partitions: usize, fft_fwd: &Arc<dyn Fft<f32>>, fft_inv: &Arc<dyn Fft<f32>>) -> Self {
        let scratch_len = fft_fwd
            .get_inplace_scratch_len()
            .max(fft_inv.get_inplace_scratch_len());
        let p = tail_partitions.max(1);
        Self {
            tail_partitions,
            fdl: vec![Complex::new(0.0, 0.0); p * HALF_BINS],
            fdl_head: 0,
            active: false,
            td_ring: [0.0; FFT_SIZE],
            td_pos: 0,
            in_shift: [0.0; FFT_SIZE],
            fft_buf: [Complex::new(0.0, 0.0); FFT_SIZE],
            acc_l: [Complex::new(0.0, 0.0); HALF_BINS],
            acc_r: [Complex::new(0.0, 0.0); HALF_BINS],
            ifft_buf: [Complex::new(0.0, 0.0); FFT_SIZE],
            fft_scratch: vec![Complex::new(0.0, 0.0); scratch_len],
            out_l: [0.0; PARTITION_SIZE],
            out_r: [0.0; PARTITION_SIZE],
            io_pos: 0,
        }
    }

    fn reset(&mut self) {
        if self.active {
            self.fdl.fill(Complex::new(0.0, 0.0));
            self.fdl_head = 0;
            self.td_ring.fill(0.0);
            self.td_pos = 0;
            self.in_shift.fill(0.0);
            self.out_l.fill(0.0);
            self.out_r.fill(0.0);
            self.io_pos = 0;
            self.active = false;
        }
    }

    #[inline]
    fn process_sample(
        &mut self,
        x: f32,
        ir: &IrSpectrum,
        fft_fwd: &Arc<dyn Fft<f32>>,
        fft_inv: &Arc<dyn Fft<f32>>,
    ) -> (f32, f32) {
        self.active = true;

        // Direct partition 0 (zero-latency contiguous dot product over last PARTITION_SIZE samples)
        self.td_ring[self.td_pos] = x;
        self.td_ring[self.td_pos + PARTITION_SIZE] = x;
        let window = &self.td_ring[self.td_pos + 1..self.td_pos + 1 + PARTITION_SIZE];
        let mut early_l = 0.0_f32;
        let mut early_r = 0.0_f32;
        for k in 0..PARTITION_SIZE {
            let s = window[k];
            early_l += s * ir.h0_l_rev[k];
            early_r += s * ir.h0_r_rev[k];
        }
        self.td_pos = (self.td_pos + 1) & (PARTITION_SIZE - 1);

        let idx = self.io_pos;
        let wet_l = early_l + self.out_l[idx];
        let wet_r = early_r + self.out_r[idx];
        self.in_shift[PARTITION_SIZE + idx] = x;
        self.io_pos += 1;

        if self.io_pos == PARTITION_SIZE {
            if self.tail_partitions > 0 {
                self.process_tail_partitions(ir, fft_fwd, fft_inv);
            }
            self.in_shift.copy_within(PARTITION_SIZE..FFT_SIZE, 0);
            self.io_pos = 0;
        }

        (wet_l, wet_r)
    }

    fn process_tail_partitions(
        &mut self,
        ir: &IrSpectrum,
        fft_fwd: &Arc<dyn Fft<f32>>,
        fft_inv: &Arc<dyn Fft<f32>>,
    ) {
        for (dst, &src) in self.fft_buf.iter_mut().zip(self.in_shift.iter()) {
            *dst = Complex::new(src, 0.0);
        }
        fft_fwd.process_with_scratch(&mut self.fft_buf, &mut self.fft_scratch);

        let p_count = self.tail_partitions;
        self.fdl_head = (self.fdl_head + 1) % p_count;
        let head_off = self.fdl_head * HALF_BINS;
        self.fdl[head_off..head_off + HALF_BINS].copy_from_slice(&self.fft_buf[..HALF_BINS]);

        self.acc_l.fill(Complex::new(0.0, 0.0));
        self.acc_r.fill(Complex::new(0.0, 0.0));

        for tp in 0..p_count {
            let fdl_idx = (self.fdl_head + p_count - tp) % p_count;
            let x_slice = &self.fdl[fdl_idx * HALF_BINS..(fdl_idx + 1) * HALF_BINS];
            let hl_slice = &ir.left_tail_partitions[tp * HALF_BINS..(tp + 1) * HALF_BINS];
            let hr_slice = &ir.right_tail_partitions[tp * HALF_BINS..(tp + 1) * HALF_BINS];
            for k in 0..HALF_BINS {
                let xk = x_slice[k];
                self.acc_l[k] += xk * hl_slice[k];
                self.acc_r[k] += xk * hr_slice[k];
            }
        }

        let inv_scale = 1.0 / (FFT_SIZE as f32);
        apply_hermitian_ifft(
            &self.acc_l,
            &mut self.ifft_buf,
            &mut self.fft_scratch,
            fft_inv,
            inv_scale,
            &mut self.out_l,
        );
        apply_hermitian_ifft(
            &self.acc_r,
            &mut self.ifft_buf,
            &mut self.fft_scratch,
            fft_inv,
            inv_scale,
            &mut self.out_r,
        );
    }
}

#[inline]
fn apply_hermitian_ifft(
    acc: &[Complex<f32>; HALF_BINS],
    ifft_buf: &mut [Complex<f32>; FFT_SIZE],
    fft_scratch: &mut [Complex<f32>],
    fft_inv: &Arc<dyn Fft<f32>>,
    inv_scale: f32,
    out: &mut [f32; PARTITION_SIZE],
) {
    ifft_buf[0] = Complex::new(acc[0].re, 0.0);
    ifft_buf[PARTITION_SIZE] = Complex::new(acc[PARTITION_SIZE].re, 0.0);
    for k in 1..PARTITION_SIZE {
        let v = acc[k];
        ifft_buf[k] = v;
        ifft_buf[FFT_SIZE - k] = v.conj();
    }
    fft_inv.process_with_scratch(ifft_buf, fft_scratch);
    for k in 0..PARTITION_SIZE {
        let v = ifft_buf[PARTITION_SIZE + k].re * inv_scale;
        out[k] = if v.is_finite() { v } else { 0.0 };
    }
}

/// Zero-allocation, zero-latency mono-to-stereo partitioned FFT IR convolver supporting smooth,
/// click-free transitions between `EnvIrPreset::{DynoRoom, OpenAir, Dry}` and dynamic `Conv.` wet mix.
pub struct PartitionedConvolver {
    bank: Arc<IrBank>,
    dyno_slot: ConvolverSlot,
    open_slot: ConvolverSlot,
    wet_dyno: f32,
    wet_open: f32,
    dry_gain: f32,
    wet_scale: f32,
    smooth_alpha: f32,
}

impl PartitionedConvolver {
    pub fn new(
        bank: Arc<IrBank>,
        sample_rate_hz: u32,
        initial_preset: EnvIrPreset,
        wet_scale: f32,
    ) -> Self {
        let dyno_slot =
            ConvolverSlot::new(bank.dyno_room.tail_partitions, &bank.fft_fwd, &bank.fft_inv);
        let open_slot =
            ConvolverSlot::new(bank.open_air.tail_partitions, &bank.fft_fwd, &bank.fft_inv);
        let sr = (sample_rate_hz as f32).clamp(8_000.0, 192_000.0);
        // ~8 ms smoothing time constant for click-free dry/wet preset transitions
        let smooth_alpha = 1.0 - (-1.0 / (0.008 * sr)).exp();
        let w_scale = wet_scale.clamp(0.0, 2.0);
        let (wet_dyno, wet_open, dry_gain) = Self::target_gains(&bank, initial_preset, w_scale);
        Self {
            bank,
            dyno_slot,
            open_slot,
            wet_dyno,
            wet_open,
            dry_gain,
            wet_scale: w_scale,
            smooth_alpha,
        }
    }

    #[inline]
    fn target_gains(bank: &IrBank, preset: EnvIrPreset, wet_scale: f32) -> (f32, f32, f32) {
        match preset {
            EnvIrPreset::DynoRoom => {
                let w = (bank.dyno_room.recommended_wet_mix * wet_scale).clamp(0.0, 1.0);
                (w, 0.0, 1.0 - w)
            }
            EnvIrPreset::OpenAir => {
                let w = (bank.open_air.recommended_wet_mix * wet_scale).clamp(0.0, 1.0);
                (0.0, w, 1.0 - w)
            }
            EnvIrPreset::Dry => (0.0, 0.0, 1.0),
        }
    }

    /// Convolves mono `input` into stereo `out_l` and `out_r` at nominal `0.45` mix with zero heap allocations.
    pub fn process_block(
        &mut self,
        input: &[f32],
        preset: EnvIrPreset,
        out_l: &mut [f32],
        out_r: &mut [f32],
    ) {
        self.process_block_with_mix(input, preset, 0.45, out_l, out_r);
    }

    /// Convolves mono `input` into stereo `out_l` and `out_r` with dynamic `convolution_mix` (`0.0..=1.0`)
    /// scaling the optional environment IR wet mix smoothly from `0%` dry up cleanly.
    pub fn process_block_with_mix(
        &mut self,
        input: &[f32],
        preset: EnvIrPreset,
        convolution_mix: f32,
        out_l: &mut [f32],
        out_r: &mut [f32],
    ) {
        let frames = input.len().min(out_l.len()).min(out_r.len());
        if frames == 0 {
            return;
        }

        let mix_scale = if convolution_mix.is_finite() {
            (convolution_mix / 0.45).clamp(0.0, 2.0)
        } else {
            1.0
        };
        let effective_wet_scale = (self.wet_scale * mix_scale).clamp(0.0, 2.0);
        let (t_dyno, t_open, t_dry) =
            Self::target_gains(&self.bank, preset, effective_wet_scale);
        let alpha = self.smooth_alpha;

        for i in 0..frames {
            let x = if input[i].is_finite() { input[i] } else { 0.0 };

            self.wet_dyno += alpha * (t_dyno - self.wet_dyno);
            self.wet_open += alpha * (t_open - self.wet_open);
            self.dry_gain += alpha * (t_dry - self.dry_gain);

            let mut mix_l = x * self.dry_gain;
            let mut mix_r = x * self.dry_gain;

            if self.wet_dyno > 1e-5 || t_dyno > 0.0 {
                let (wl, wr) = self.dyno_slot.process_sample(
                    x,
                    &self.bank.dyno_room,
                    &self.bank.fft_fwd,
                    &self.bank.fft_inv,
                );
                mix_l += wl * self.wet_dyno;
                mix_r += wr * self.wet_dyno;
            } else if self.dyno_slot.active {
                self.dyno_slot.reset();
                self.wet_dyno = 0.0;
            }

            if self.wet_open > 1e-5 || t_open > 0.0 {
                let (wl, wr) = self.open_slot.process_sample(
                    x,
                    &self.bank.open_air,
                    &self.bank.fft_fwd,
                    &self.bank.fft_inv,
                );
                mix_l += wl * self.wet_open;
                mix_r += wr * self.wet_open;
            } else if self.open_slot.active {
                self.open_slot.reset();
                self.wet_open = 0.0;
            }

            out_l[i] = mix_l;
            out_r[i] = mix_r;
        }
    }
}
