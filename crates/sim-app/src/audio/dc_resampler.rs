use rtrb::{Consumer, PopError};
use sim_core::AcousticSampleFrame;
use std::f64::consts::PI;

const MIN_SIM_FREQ_HZ: f64 = 400.0;
const MAX_SIM_FREQ_HZ: f64 = 400_000.0;
const DEFAULT_SIM_FREQ_HZ: f64 = 18_000.0;
const MIN_TIME_WARP: f64 = 0.05;
const MAX_TIME_WARP: f64 = 1.0;
const DC_BLOCK_CUTOFF_HZ: f64 = 20.0;
const AA_CUTOFF_RATIO: f64 = 0.445;
const AA_STAGE1_K: f32 = 1.0 / 0.62;
const AA_STAGE2_K: f32 = 1.0 / 1.44;

#[inline]
fn sanitize_f32(v: f32) -> f32 {
    if v.is_finite() { v.clamp(-16.0, 16.0) } else { 0.0 }
}

#[inline]
fn sanitize_f64(v: f64) -> f64 {
    if v.is_finite() { v.clamp(-16.0, 16.0) } else { 0.0 }
}

#[inline]
fn cubic_hermite(y0: f32, y1: f32, y2: f32, y3: f32, t: f32) -> f32 {
    let c0 = y1;
    let c1 = 0.5 * (y2 - y0);
    let c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
    let c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
    ((c3 * t + c2) * t + c1) * t + c0
}

#[derive(Debug, Clone, Default)]
struct DcBlockerChannel {
    prev_x: f64,
    prev_y: f64,
}

impl DcBlockerChannel {
    #[inline]
    fn process(&mut self, x: f64, pole_r: f64) -> f32 {
        let safe_x = sanitize_f64(x);
        let y = safe_x - self.prev_x + pole_r * self.prev_y;
        self.prev_x = safe_x;
        self.prev_y = if y.is_finite() {
            y.clamp(-16.0, 16.0)
        } else {
            0.0
        };
        self.prev_y as f32
    }
}

#[derive(Debug, Clone, Copy)]
struct SvfCoeffs {
    a1: f32,
    a2: f32,
    a3: f32,
}

impl SvfCoeffs {
    #[inline]
    fn lowpass(g: f32, k: f32) -> Self {
        let a1 = 1.0 / (1.0 + g * (g + k));
        let a2 = g * a1;
        let a3 = g * a2;
        Self { a1, a2, a3 }
    }
}

#[inline]
fn step_svf_stage(x: f32, ic1: &mut f32, ic2: &mut f32, c: SvfCoeffs) -> f32 {
    let v3 = x - *ic2;
    let v1 = c.a1 * *ic1 + c.a2 * v3;
    let v2 = *ic2 + c.a2 * *ic1 + c.a3 * v3;
    *ic1 = 2.0 * v1 - *ic1;
    *ic2 = 2.0 * v2 - *ic2;
    if !ic1.is_finite() || !ic2.is_finite() {
        *ic1 = 0.0;
        *ic2 = 0.0;
        return 0.0;
    }
    v2
}

/// Zero-delay-feedback 4-pole (cascaded dual TPT SVF) anti-aliasing low-pass filter.
/// Compensates 4-point cubic Hermite passband droop so 250 Hz – 6.5+ kHz stays flat
/// at 16–20 kHz sim rates while preserving steep Nyquist foldback attenuation.
#[derive(Debug, Clone, Default)]
struct SvLowPassChannel {
    s1_ic1: f32,
    s1_ic2: f32,
    s2_ic1: f32,
    s2_ic2: f32,
}

impl SvLowPassChannel {
    #[inline]
    fn process(&mut self, x: f32, c1: SvfCoeffs, c2: SvfCoeffs) -> f32 {
        let safe_x = sanitize_f32(x);
        let stage1 = step_svf_stage(safe_x, &mut self.s1_ic1, &mut self.s1_ic2, c1);
        step_svf_stage(stage1, &mut self.s2_ic1, &mut self.s2_ic2, c2)
    }
}

#[derive(Debug, Clone, Default)]
struct ChannelHistory {
    dc: DcBlockerChannel,
    aa: SvLowPassChannel,
    s: [f32; 4],
}

impl ChannelHistory {
    #[inline]
    fn push_sample(&mut self, raw: f32, pole_r: f64) {
        let blocked = self.dc.process(raw as f64, pole_r);
        self.s[0] = self.s[1];
        self.s[1] = self.s[2];
        self.s[2] = self.s[3];
        self.s[3] = blocked;
    }

    #[inline]
    fn decay_hold(&mut self) {
        self.s[0] = self.s[1];
        self.s[1] = self.s[2];
        self.s[2] = self.s[3];
        self.s[3] *= 0.96;
    }

    #[inline]
    fn sample_cubic(&self, frac: f32) -> f32 {
        cubic_hermite(self.s[0], self.s[1], self.s[2], self.s[3], frac)
    }
}

/// Result summary from resampling one output audio block.
#[derive(Debug, Clone, Copy, Default)]
pub struct ResampleStats {
    pub frames_written: usize,
    pub underrun_occurred: bool,
}

/// Real-time 20 Hz first-order IIR DC-blocker + time-warp-aware variable-dt to fixed-rate
/// 4-point cubic Hermite + anti-aliasing TPT SVF resampler.
///
/// Strictly zero heap allocation during `process_block`.
#[derive(Debug, Clone)]
pub struct DcResampler {
    out_sample_rate_hz: f64,
    smoothed_sim_freq_hz: f64,
    smoothed_time_warp: f64,
    smoothed_aa_cutoff_hz: f64,
    frac_phase: f64,
    has_received_audio: bool,
    exh: ChannelHistory,
    int: ChannelHistory,
    mech: ChannelHistory,
}

impl DcResampler {
    pub fn new(out_sample_rate_hz: u32) -> Self {
        let out_sr = (out_sample_rate_hz as f64).clamp(8_000.0, 192_000.0);
        Self {
            out_sample_rate_hz: out_sr,
            smoothed_sim_freq_hz: DEFAULT_SIM_FREQ_HZ,
            smoothed_time_warp: 1.0,
            smoothed_aa_cutoff_hz: (AA_CUTOFF_RATIO * DEFAULT_SIM_FREQ_HZ)
                .clamp(160.0, 0.45 * out_sr),
            frac_phase: 0.0,
            has_received_audio: false,
            exh: ChannelHistory::default(),
            int: ChannelHistory::default(),
            mech: ChannelHistory::default(),
        }
    }

    #[inline]
    pub fn out_sample_rate_hz(&self) -> f64 {
        self.out_sample_rate_hz
    }

    #[inline]
    fn push_frame(&mut self, frame: AcousticSampleFrame, pole_r: f64) {
        self.exh.push_sample(frame.exhaust_sample, pole_r);
        self.int.push_sample(frame.intake_sample, pole_r);
        self.mech.push_sample(frame.mechanical_sample, pole_r);
    }

    /// Consumes variable-rate simulation `AcousticSampleFrame`s from `consumer`, applies the
    /// 20 Hz DC-blocker per channel, resamples to `out_sample_rate_hz` accounting for `time_warp`,
    /// and applies anti-aliasing low-pass filtering into `out_exh`, `out_int`, and `out_mech`.
    pub fn process_block(
        &mut self,
        consumer: &mut Consumer<AcousticSampleFrame>,
        target_sim_freq_hz: f32,
        target_time_warp: f32,
        out_exh: &mut [f32],
        out_int: &mut [f32],
        out_mech: &mut [f32],
    ) -> ResampleStats {
        self.process_block_controlled(
            consumer,
            target_sim_freq_hz,
            target_time_warp,
            false,
            false,
            out_exh,
            out_int,
            out_mech,
        )
    }

    /// Pause- and underrun-suppression-aware variant of `process_block`.
    #[allow(clippy::too_many_arguments)]
    pub fn process_block_controlled(
        &mut self,
        consumer: &mut Consumer<AcousticSampleFrame>,
        target_sim_freq_hz: f32,
        target_time_warp: f32,
        audio_paused: bool,
        suppress_underrun: bool,
        out_exh: &mut [f32],
        out_int: &mut [f32],
        out_mech: &mut [f32],
    ) -> ResampleStats {
        let frames = out_exh.len().min(out_int.len()).min(out_mech.len());
        if frames == 0 {
            return ResampleStats::default();
        }

        if audio_paused {
            out_exh[..frames].fill(0.0);
            out_int[..frames].fill(0.0);
            out_mech[..frames].fill(0.0);
            return ResampleStats {
                frames_written: frames,
                underrun_occurred: false,
            };
        }

        let fallback_freq = if self.smoothed_sim_freq_hz.is_finite() {
            self.smoothed_sim_freq_hz.clamp(MIN_SIM_FREQ_HZ, MAX_SIM_FREQ_HZ)
        } else {
            DEFAULT_SIM_FREQ_HZ
        };
        let target_freq = if target_sim_freq_hz.is_finite() {
            (target_sim_freq_hz as f64).clamp(MIN_SIM_FREQ_HZ, MAX_SIM_FREQ_HZ)
        } else {
            fallback_freq
        };
        let fallback_warp = if self.smoothed_time_warp.is_finite() {
            self.smoothed_time_warp.clamp(MIN_TIME_WARP, MAX_TIME_WARP)
        } else {
            1.0
        };
        let target_warp = if target_time_warp.is_finite() {
            (target_time_warp as f64).clamp(MIN_TIME_WARP, MAX_TIME_WARP)
        } else {
            fallback_warp
        };

        let cap = consumer.buffer().capacity();
        let mut slots = consumer.slots();

        if !self.has_received_audio && slots == 0 {
            out_exh[..frames].fill(0.0);
            out_int[..frames].fill(0.0);
            out_mech[..frames].fill(0.0);
            return ResampleStats {
                frames_written: frames,
                underrun_occurred: false,
            };
        }

        // Guard against massive latency buildup if simulation dumped a burst while OS stalled.
        let overflow_limit = ((cap * 9) / 10).max(64);
        if cap >= 128 && slots > overflow_limit {
            if !self.has_received_audio {
                self.smoothed_sim_freq_hz = target_freq;
                self.smoothed_time_warp = target_warp;
                let init_eff_rate = (target_freq * target_warp)
                    .clamp(MIN_SIM_FREQ_HZ * MIN_TIME_WARP, MAX_SIM_FREQ_HZ);
                self.smoothed_aa_cutoff_hz =
                    (AA_CUTOFF_RATIO * init_eff_rate).clamp(160.0, 0.45 * self.out_sample_rate_hz);
            }
            let dc_r_fast = (-2.0 * PI * DC_BLOCK_CUTOFF_HZ / target_freq).exp().clamp(0.80, 0.9999);
            let drop_count = slots - (cap / 2);
            for _ in 0..drop_count {
                match consumer.pop() {
                    Ok(frame) => {
                        self.has_received_audio = true;
                        self.push_frame(frame, dc_r_fast);
                    }
                    Err(PopError::Empty) => break,
                }
            }
            slots = consumer.slots();
        }

        // Prime 4-point history cleanly on first valid audio frame.
        if !self.has_received_audio && slots > 0 {
            let dc_r_init = (-2.0 * PI * DC_BLOCK_CUTOFF_HZ / target_freq).exp().clamp(0.80, 0.9999);
            if let Ok(first) = consumer.pop() {
                self.has_received_audio = true;
                self.smoothed_sim_freq_hz = target_freq;
                self.smoothed_time_warp = target_warp;
                let init_eff_rate = (target_freq * target_warp)
                    .clamp(MIN_SIM_FREQ_HZ * MIN_TIME_WARP, MAX_SIM_FREQ_HZ);
                self.smoothed_aa_cutoff_hz =
                    (AA_CUTOFF_RATIO * init_eff_rate).clamp(160.0, 0.45 * self.out_sample_rate_hz);
                self.push_frame(first, dc_r_init);
                for _ in 0..2 {
                    if let Ok(next_f) = consumer.pop() {
                        self.push_frame(next_f, dc_r_init);
                    }
                }
                slots = consumer.slots();
            }
        }

        // Smooth bidirectional clock-skew trim (0.985..=1.015) around ~65 ms target buffer
        // so normal OS scheduling jitter never hits `PopError::Empty`.
        let drift_trim = if cap >= 256 {
            let eff_rate = (self.smoothed_sim_freq_hz * self.smoothed_time_warp)
                .clamp(MIN_SIM_FREQ_HZ * MIN_TIME_WARP, MAX_SIM_FREQ_HZ);
            let max_target = (cap as f64) * 0.42;
            let min_target = 1024.0_f64.min(max_target * 0.5);
            let target_buf = (eff_rate * 0.065).clamp(min_target, max_target);
            let s = slots as f64;
            if s > target_buf * 1.5 {
                let span = (max_target * 2.0 - target_buf * 1.5).max(target_buf).max(1.0);
                let t = ((s - target_buf * 1.5) / span).clamp(0.0, 1.0);
                (1.0 + 0.015 * t).clamp(0.985, 1.015)
            } else if s < target_buf * 0.75 {
                let t = ((target_buf * 0.75 - s) / (target_buf * 0.75).max(1.0)).clamp(0.0, 1.0);
                (1.0 - 0.015 * t).clamp(0.985, 1.015)
            } else {
                1.0
            }
        } else {
            1.0
        };

        // Smooth rate changes with ~22 ms time constant so time_warp transitions never click/step.
        let rate_alpha = 1.0 - (-1.0 / (0.022 * self.out_sample_rate_hz)).exp();
        let aa_alpha = 1.0 - (-1.0 / (0.015 * self.out_sample_rate_hz)).exp();
        let mut underrun_occurred = false;

        for i in 0..frames {
            self.smoothed_sim_freq_hz += rate_alpha * (target_freq - self.smoothed_sim_freq_hz);
            self.smoothed_time_warp += rate_alpha * (target_warp - self.smoothed_time_warp);

            let eff_in_rate = (self.smoothed_sim_freq_hz * self.smoothed_time_warp)
                .clamp(MIN_SIM_FREQ_HZ * MIN_TIME_WARP, MAX_SIM_FREQ_HZ);
            let step = (eff_in_rate / self.out_sample_rate_hz) * drift_trim;

            let dc_r = (-2.0 * PI * DC_BLOCK_CUTOFF_HZ / self.smoothed_sim_freq_hz)
                .exp()
                .clamp(0.80, 0.9999);

            let frac = self.frac_phase.clamp(0.0, 0.999_999) as f32;
            let raw_exh = self.exh.sample_cubic(frac);
            let raw_int = self.int.sample_cubic(frac);
            let raw_mech = self.mech.sample_cubic(frac);

            // Compute 4-pole anti-aliasing TPT SVF coefficients preserving 250 Hz – 6.5+ kHz passband
            // while rejecting imaging replicas above effective input Nyquist (`0.5 * eff_in_rate`).
            let target_fc =
                (AA_CUTOFF_RATIO * eff_in_rate).clamp(160.0, 0.45 * self.out_sample_rate_hz);
            self.smoothed_aa_cutoff_hz += aa_alpha * (target_fc - self.smoothed_aa_cutoff_hz);
            let g = (PI * self.smoothed_aa_cutoff_hz / self.out_sample_rate_hz)
                .tan()
                .clamp(0.001, 8.0) as f32;
            let c1 = SvfCoeffs::lowpass(g, AA_STAGE1_K);
            let c2 = SvfCoeffs::lowpass(g, AA_STAGE2_K);

            out_exh[i] = self.exh.aa.process(raw_exh, c1, c2);
            out_int[i] = self.int.aa.process(raw_int, c1, c2);
            out_mech[i] = self.mech.aa.process(raw_mech, c1, c2);

            self.frac_phase += step;
            while self.frac_phase >= 1.0 {
                match consumer.pop() {
                    Ok(frame) => {
                        self.push_frame(frame, dc_r);
                    }
                    Err(PopError::Empty) => {
                        if !suppress_underrun {
                            underrun_occurred = true;
                        }
                        self.exh.decay_hold();
                        self.int.decay_hold();
                        self.mech.decay_hold();
                    }
                }
                self.frac_phase -= 1.0;
            }
        }

        ResampleStats {
            frames_written: frames,
            underrun_occurred,
        }
    }
}
