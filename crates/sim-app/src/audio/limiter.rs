use std::f32::consts::PI;

/// Strict output amplitude ceiling (`-0.537 dBFS`), strictly `< -0.5 dBFS` (`<= 0.944`).
pub const MAX_CEILING_LINEAR: f32 = 0.940;
const ENV_KNEE_THRESH: f32 = 0.65;
const ENV_TARGET_CEIL: f32 = 0.88;
const SAT_KNEE_THRESH: f32 = 0.70;
const MAX_FADE_SAMPLES: usize = 512;

#[inline]
fn sanitize_f32(v: f32) -> f32 {
    if v.is_finite() { v } else { 0.0 }
}

/// C2-continuous look-ahead-free `tanh` soft-saturation ceiling guard.
/// Linear below `0.70`, smoothly saturating into `MAX_CEILING_LINEAR` (`0.940`, `< -0.5 dBFS`).
#[inline]
pub fn soft_clip_ceiling(x: f32) -> f32 {
    if !x.is_finite() {
        return 0.0;
    }
    let ax = x.abs();
    if ax <= SAT_KNEE_THRESH {
        x
    } else {
        let span = MAX_CEILING_LINEAR - SAT_KNEE_THRESH;
        let mag = SAT_KNEE_THRESH + span * ((ax - SAT_KNEE_THRESH) / span).tanh();
        (x.signum() * mag).clamp(-MAX_CEILING_LINEAR, MAX_CEILING_LINEAR)
    }
}

/// Zero-allocation 2–5 ms raised-cosine crossfade state machine + stereo-linked smooth
/// soft-knee envelope limiter + look-free `tanh` ceiling saturation.
#[derive(Debug, Clone)]
pub struct CrossfadeLimiter {
    fade_len: usize,
    fade_pos: usize,
    fading: bool,
    last_crossfade_seq: u64,
    seq_initialized: bool,
    history_l: [f32; MAX_FADE_SAMPLES],
    history_r: [f32; MAX_FADE_SAMPLES],
    history_pos: usize,
    fade_tail_l: [f32; MAX_FADE_SAMPLES],
    fade_tail_r: [f32; MAX_FADE_SAMPLES],
    env: f32,
    attack_alpha: f32,
    release_alpha: f32,
}

impl CrossfadeLimiter {
    pub fn new(sample_rate_hz: u32) -> Self {
        let sr = (sample_rate_hz as f64).clamp(8_000.0, 192_000.0);
        // 3.5 ms crossfade length (strictly within 2–5 ms window)
        let fade_len = ((0.0035 * sr).round() as usize).clamp(32, MAX_FADE_SAMPLES);
        let attack_alpha = (1.0 - (-1.0 / (0.0002 * sr)).exp()) as f32;
        let release_alpha = (1.0 - (-1.0 / (0.065 * sr)).exp()) as f32;
        Self {
            fade_len,
            fade_pos: 0,
            fading: false,
            last_crossfade_seq: 0,
            seq_initialized: false,
            history_l: [0.0; MAX_FADE_SAMPLES],
            history_r: [0.0; MAX_FADE_SAMPLES],
            history_pos: 0,
            fade_tail_l: [0.0; MAX_FADE_SAMPLES],
            fade_tail_r: [0.0; MAX_FADE_SAMPLES],
            env: 0.0,
            attack_alpha,
            release_alpha,
        }
    }

    #[inline]
    pub fn fade_len_samples(&self) -> usize {
        self.fade_len
    }

    #[inline]
    pub fn is_crossfading(&self) -> bool {
        self.fading
    }

    fn start_crossfade(&mut self) {
        // Snapshot the most recent `fade_len` pre-limiter frames in reverse-mirror order
        // so `fade_tail[0]` equals the exact last emitted sample (zero step discontinuity).
        for i in 0..self.fade_len {
            let idx = (self.history_pos + MAX_FADE_SAMPLES - 1 - i) % MAX_FADE_SAMPLES;
            self.fade_tail_l[i] = self.history_l[idx];
            self.fade_tail_r[i] = self.history_r[idx];
        }
        self.fade_pos = 0;
        self.fading = true;
    }

    /// Processes stereo `(left, right)` slices into interleaved `out_stereo` (`[L0, R0, L1, R1, ...]`),
    /// applying master gain, 3.5 ms crossfade on `crossfade_seq` increment, soft-knee envelope limiting,
    /// and strict `< -0.5 dBFS` `tanh` ceiling saturation. Returns block peak linear amplitude.
    pub fn process_interleaved(
        &mut self,
        left: &[f32],
        right: &[f32],
        master_gain: f32,
        crossfade_seq: u64,
        out_stereo: &mut [f32],
    ) -> f32 {
        let frames = left.len().min(right.len()).min(out_stereo.len() / 2);
        if frames == 0 {
            return 0.0;
        }

        if !self.seq_initialized {
            self.last_crossfade_seq = crossfade_seq;
            self.seq_initialized = true;
            if crossfade_seq > 0 {
                self.start_crossfade();
            }
        } else if crossfade_seq != self.last_crossfade_seq {
            self.last_crossfade_seq = crossfade_seq;
            self.start_crossfade();
        }

        let gain_master = if master_gain.is_finite() {
            master_gain.clamp(0.0, 2.0)
        } else {
            1.0
        };

        let mut block_peak = 0.0_f32;
        let inv_fade_len = 1.0 / (self.fade_len as f32);

        for i in 0..frames {
            let raw_l = sanitize_f32(left[i]) * gain_master;
            let raw_r = sanitize_f32(right[i]) * gain_master;

            let (cf_l, cf_r) = if self.fading {
                let pos = self.fade_pos;
                let u = (pos as f32) * inv_fade_len;
                let w_out = 0.5 * (1.0 + (PI * u).cos());
                let w_in = 1.0 - w_out;
                let mixed_l = self.fade_tail_l[pos] * w_out + raw_l * w_in;
                let mixed_r = self.fade_tail_r[pos] * w_out + raw_r * w_in;
                self.fade_pos += 1;
                if self.fade_pos >= self.fade_len {
                    self.fading = false;
                    self.fade_pos = 0;
                }
                (mixed_l, mixed_r)
            } else {
                (raw_l, raw_r)
            };

            self.history_l[self.history_pos] = cf_l;
            self.history_r[self.history_pos] = cf_r;
            self.history_pos = (self.history_pos + 1) % MAX_FADE_SAMPLES;

            let abs_peak = cf_l.abs().max(cf_r.abs());
            if abs_peak > self.env {
                self.env += self.attack_alpha * (abs_peak - self.env);
            } else {
                self.env += self.release_alpha * (abs_peak - self.env);
            }
            if !self.env.is_finite() {
                self.env = 0.0;
            }

            let env_gain = if self.env > ENV_KNEE_THRESH {
                let over = self.env - ENV_KNEE_THRESH;
                let span = ENV_TARGET_CEIL - ENV_KNEE_THRESH;
                let compressed = ENV_KNEE_THRESH + span * (over / span).tanh();
                (compressed / self.env).min(1.0)
            } else {
                1.0
            };

            let lim_l = soft_clip_ceiling(cf_l * env_gain);
            let lim_r = soft_clip_ceiling(cf_r * env_gain);

            out_stereo[i * 2] = lim_l;
            out_stereo[i * 2 + 1] = lim_r;

            let frame_peak = lim_l.abs().max(lim_r.abs());
            if frame_peak > block_peak {
                block_peak = frame_peak;
            }
        }

        block_peak
    }
}
