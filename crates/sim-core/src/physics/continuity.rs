use std::f64::consts::PI;

const RT_EMA_TAU_S: f64 = 0.15;

/// Fixed-timestep and time-warp scheduler for 10-48 kHz physics stepping.
#[derive(Debug, Clone, Copy)]
pub struct FixedTimestep {
    pub sim_freq_hz: f64,
    pub time_warp: f64,
    pub accumulator_s: f64,
    pub max_steps_per_tick: usize,
    pub rt_dt_ratio: f64,
    ema_executed_s: f64,
    ema_target_s: f64,
}

impl Default for FixedTimestep {
    fn default() -> Self {
        Self::new(24_000.0)
    }
}

impl FixedTimestep {
    pub fn new(sim_freq_hz: f64) -> Self {
        Self {
            sim_freq_hz: sim_freq_hz.clamp(400.0, 400_000.0),
            time_warp: 1.0,
            accumulator_s: 0.0,
            max_steps_per_tick: 4096,
            rt_dt_ratio: 1.0,
            ema_executed_s: RT_EMA_TAU_S,
            ema_target_s: RT_EMA_TAU_S,
        }
    }

    pub fn set_sim_frequency(&mut self, freq_hz: f64) {
        if freq_hz.is_finite() {
            self.sim_freq_hz = freq_hz.clamp(400.0, 400_000.0);
        }
    }

    pub fn set_time_warp(&mut self, warp: f64) {
        if warp.is_finite() {
            self.time_warp = warp.clamp(0.05, 1.0);
        }
    }

    #[inline]
    pub fn dt(&self) -> f64 {
        1.0 / self.sim_freq_hz.clamp(400.0, 400_000.0)
    }

    /// Accumulates real frame elapsed time scaled by `time_warp` and returns how many
    /// fixed substeps should execute this frame (bounded to avoid spiral-of-death).
    pub fn advance_frame(&mut self, wall_dt_s: f64) -> usize {
        if !wall_dt_s.is_finite() || wall_dt_s <= 0.0 {
            return 0;
        }
        if !self.accumulator_s.is_finite() || self.accumulator_s < 0.0 {
            self.accumulator_s = 0.0;
        }
        let raw_target_sim_dt = wall_dt_s * self.time_warp;
        let clamped_wall = wall_dt_s.min(0.10);
        let dt = self.dt();
        let target_sim_dt = clamped_wall * self.time_warp;
        self.accumulator_s += target_sim_dt;
        let max_steps = self.max_steps_per_tick.max(1);
        let mut steps = 0usize;
        while self.accumulator_s >= dt && steps < max_steps {
            self.accumulator_s -= dt;
            steps += 1;
        }
        if steps >= max_steps && self.accumulator_s > dt * 4.0 {
            // Drop excess backlog gracefully only when CPU/step budget is saturated,
            // preserving fractional sub-dt phase remainder.
            self.accumulator_s = (self.accumulator_s % dt).min(dt * 0.999_999);
        }
        let executed = steps as f64 * dt;
        let decay = (-wall_dt_s / RT_EMA_TAU_S).exp();
        if !self.ema_executed_s.is_finite() || !self.ema_target_s.is_finite() {
            self.ema_executed_s = RT_EMA_TAU_S;
            self.ema_target_s = RT_EMA_TAU_S;
        }
        self.ema_executed_s = self.ema_executed_s * decay + executed;
        self.ema_target_s = self.ema_target_s * decay + raw_target_sim_dt;
        self.rt_dt_ratio = if self.ema_target_s > 1e-12 {
            (self.ema_executed_s / self.ema_target_s).clamp(0.0, 1.0)
        } else {
            1.0
        };
        steps
    }
}

/// Captured dynamic state preserved across live parameter edits or JSON hot-reloads.
#[derive(Debug, Clone, Copy)]
pub struct ContinuityState {
    pub crank_angle_rad: f64,
    pub crank_omega_rad_s: f64,
    pub rotary_angle_rad: f64,
    pub flywheel_inertia_kg_m2: f64,
    pub flywheel_angular_momentum: f64,
    pub vehicle_mass_kg: f64,
    pub vehicle_speed_mps: f64,
    pub vehicle_linear_momentum: f64,
    pub drivetrain_twist_rad: f64,
    pub drivetrain_twist_vel_rad_s: f64,
    pub gear_index: i8,
    pub clutch_engagement: f64,
    pub valid: bool,
}

impl Default for ContinuityState {
    fn default() -> Self {
        Self {
            crank_angle_rad: 0.0,
            crank_omega_rad_s: 0.0,
            rotary_angle_rad: 0.0,
            flywheel_inertia_kg_m2: 0.05,
            flywheel_angular_momentum: 0.0,
            vehicle_mass_kg: 1350.0,
            vehicle_speed_mps: 0.0,
            vehicle_linear_momentum: 0.0,
            drivetrain_twist_rad: 0.0,
            drivetrain_twist_vel_rad_s: 0.0,
            gear_index: 0,
            clutch_engagement: 1.0,
            valid: false,
        }
    }
}

impl ContinuityState {
    /// Sanitizes every numeric field against `NaN` or `Inf`, returning count of clamped fields.
    pub fn sanitize(&mut self) -> u64 {
        let mut clamped = 0u64;
        if !self.crank_angle_rad.is_finite() {
            self.crank_angle_rad = 0.0;
            clamped += 1;
        } else {
            self.crank_angle_rad = self.crank_angle_rad.rem_euclid(12.0 * PI);
        }
        if !self.crank_omega_rad_s.is_finite() {
            self.crank_omega_rad_s = 0.0;
            clamped += 1;
        } else {
            // Hard safety ceiling at 35,000 RPM (~3665 rad/s).
            self.crank_omega_rad_s = self.crank_omega_rad_s.clamp(-3665.0, 3665.0);
        }
        if !self.rotary_angle_rad.is_finite() {
            self.rotary_angle_rad = self.crank_angle_rad / 3.0;
            clamped += 1;
        }
        if !self.flywheel_inertia_kg_m2.is_finite() || self.flywheel_inertia_kg_m2 <= 0.0 {
            self.flywheel_inertia_kg_m2 = 0.05;
            clamped += 1;
        }
        if !self.flywheel_angular_momentum.is_finite() {
            self.flywheel_angular_momentum =
                self.flywheel_inertia_kg_m2 * self.crank_omega_rad_s;
            clamped += 1;
        }
        if !self.vehicle_mass_kg.is_finite() || self.vehicle_mass_kg <= 0.0 {
            self.vehicle_mass_kg = 1350.0;
            clamped += 1;
        }
        if !self.vehicle_speed_mps.is_finite() {
            self.vehicle_speed_mps = 0.0;
            clamped += 1;
        }
        if !self.vehicle_linear_momentum.is_finite() {
            self.vehicle_linear_momentum = self.vehicle_mass_kg * self.vehicle_speed_mps;
            clamped += 1;
        }
        if !self.drivetrain_twist_rad.is_finite() {
            self.drivetrain_twist_rad = 0.0;
            clamped += 1;
        } else {
            self.drivetrain_twist_rad = self.drivetrain_twist_rad.clamp(-0.5, 0.5);
        }
        if !self.drivetrain_twist_vel_rad_s.is_finite() {
            self.drivetrain_twist_vel_rad_s = 0.0;
            clamped += 1;
        }
        if !self.clutch_engagement.is_finite() {
            self.clutch_engagement = 1.0;
            clamped += 1;
        } else {
            self.clutch_engagement = self.clutch_engagement.clamp(0.0, 1.0);
        }
        clamped
    }
}

/// Manages smooth parameter transitions across engine rebuilds / JSON hot-reloads
/// while preserving crank angle, angular velocity (RPM), rotary angle, and momentum.
#[derive(Debug, Clone)]
pub struct StateContinuityManager {
    pub ramp_duration_s: f64,
    pub ramp_elapsed_s: f64,
    pub active_ramp: bool,
    pub start_inertia_kg_m2: f64,
    pub target_inertia_kg_m2: f64,
    pub current_inertia_kg_m2: f64,
    pub start_friction_scale: f64,
    pub target_friction_scale: f64,
    pub current_friction_scale: f64,
    pub preserved_flywheel_momentum: f64,
    pub preserved_vehicle_momentum: f64,
    pub nan_clamped_total: u64,
}

impl Default for StateContinuityManager {
    fn default() -> Self {
        Self::new(0.05)
    }
}

impl StateContinuityManager {
    pub fn new(ramp_duration_s: f64) -> Self {
        let dur = if ramp_duration_s.is_finite() && ramp_duration_s > 0.0 {
            ramp_duration_s
        } else {
            0.05
        };
        Self {
            ramp_duration_s: dur,
            ramp_elapsed_s: dur,
            active_ramp: false,
            start_inertia_kg_m2: 0.05,
            target_inertia_kg_m2: 0.05,
            current_inertia_kg_m2: 0.05,
            start_friction_scale: 1.0,
            target_friction_scale: 1.0,
            current_friction_scale: 1.0,
            preserved_flywheel_momentum: 0.0,
            preserved_vehicle_momentum: 0.0,
            nan_clamped_total: 0,
        }
    }

    /// Configures a smooth ramp from `prev` inertia/momentum to `new_target_inertia`.
    /// Returns a sanitized `ContinuityState` preserving `theta`, `omega` (never zeroed),
    /// and rotary angle.
    pub fn begin_transition(
        &mut self,
        prev: &ContinuityState,
        new_target_inertia: f64,
    ) -> ContinuityState {
        let mut clean = *prev;
        self.nan_clamped_total += clean.sanitize();

        let safe_target_i = if new_target_inertia.is_finite() && new_target_inertia > 0.001 {
            new_target_inertia
        } else {
            0.05
        };

        self.start_inertia_kg_m2 = clean.flywheel_inertia_kg_m2.max(0.001);
        self.target_inertia_kg_m2 = safe_target_i;
        self.current_inertia_kg_m2 = self.start_inertia_kg_m2;
        self.preserved_flywheel_momentum = clean.flywheel_angular_momentum;
        self.preserved_vehicle_momentum = clean.vehicle_linear_momentum;
        self.start_friction_scale = 0.25;
        self.target_friction_scale = 1.0;
        self.current_friction_scale = if clean.valid { 0.25 } else { 1.0 };
        self.ramp_elapsed_s = 0.0;
        self.active_ramp = clean.valid;

        if !self.active_ramp {
            self.current_inertia_kg_m2 = safe_target_i;
            self.current_friction_scale = 1.0;
        }
        clean
    }

    /// Advances smooth parameter interpolation by `dt` seconds using an S-curve (`smoothstep`).
    /// Returns `(ramped_inertia_kg_m2, ramped_friction_scale)`.
    pub fn advance_ramp(&mut self, dt: f64) -> (f64, f64) {
        if !self.active_ramp || !dt.is_finite() || dt <= 0.0 {
            return (self.target_inertia_kg_m2, self.target_friction_scale);
        }
        self.ramp_elapsed_s += dt;
        let u = (self.ramp_elapsed_s / self.ramp_duration_s).clamp(0.0, 1.0);
        // Cubic smoothstep: zero derivative at start and end for click-free transitions.
        let s = u * u * (3.0 - 2.0 * u);
        self.current_inertia_kg_m2 =
            self.start_inertia_kg_m2 + (self.target_inertia_kg_m2 - self.start_inertia_kg_m2) * s;
        self.current_friction_scale =
            self.start_friction_scale + (self.target_friction_scale - self.start_friction_scale) * s;
        if u >= 1.0 {
            self.active_ramp = false;
            self.current_inertia_kg_m2 = self.target_inertia_kg_m2;
            self.current_friction_scale = self.target_friction_scale;
        }
        (self.current_inertia_kg_m2, self.current_friction_scale)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed_timestep_rt_dt_ratio_stable_under_realtime_and_subms_jitter() {
        for freq in [16_000.0, 20_000.0, 24_000.0, 400.0] {
            let mut ts = FixedTimestep::new(freq);
            let jitter_seq = [0.0020, 0.000_08, 0.000_099, 0.0017, 0.0033, 0.0021];
            for i in 0..240 {
                let wall = jitter_seq[i % jitter_seq.len()];
                ts.advance_frame(wall);
                assert!(
                    (0.98..=1.00).contains(&ts.rt_dt_ratio),
                    "freq={freq}, tick={i}, wall={wall}: rt_dt_ratio={} outside 0.98..=1.00",
                    ts.rt_dt_ratio
                );
            }
        }
    }

    #[test]
    fn fixed_timestep_reports_real_cpu_lag_when_exceeding_budget() {
        // 1. Clamped wall delta > 0.10 s must drop rt_dt_ratio rather than reporting 1.0x.
        let mut ts = FixedTimestep::new(20_000.0);
        for _ in 0..10 {
            ts.advance_frame(0.25);
        }
        assert!(
            (ts.rt_dt_ratio - 0.40).abs() < 0.05,
            "expected ~0.40x under 250ms lag, got {}",
            ts.rt_dt_ratio
        );

        // 2. max_steps_per_tick saturation must report true shortfall and avoid NaN.
        let mut ts_cap = FixedTimestep::new(20_000.0);
        ts_cap.max_steps_per_tick = 500; // 25ms max executed per tick
        for _ in 0..20 {
            ts_cap.advance_frame(0.05); // 50ms requested per tick
        }
        assert!(
            (ts_cap.rt_dt_ratio - 0.50).abs() < 0.05,
            "expected ~0.50x under step cap lag, got {}",
            ts_cap.rt_dt_ratio
        );
        assert!(ts_cap.accumulator_s.is_finite() && ts_cap.accumulator_s < ts_cap.dt());
    }
}
