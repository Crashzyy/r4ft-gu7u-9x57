use std::f64::consts::PI;

/// Virtual Dynamometer PID controller with RPM Hold and anti-windup.
///
/// Computes absorbing load torque (N*m) and filtered torque/power metrics (`Nm`, `LB-FT`, `HP`, `kW`).
#[derive(Debug, Clone)]
pub struct VirtualDynoPid {
    pub enabled: bool,
    pub hold_enabled: bool,
    pub target_rpm: f64,
    pub max_brake_torque_nm: f64,
    pub kp_omega: f64,
    pub ki_omega: f64,
    pub kd_omega: f64,
    integral: f64,
    prev_omega: f64,
    filtered_domega: f64,
    has_prev: bool,
    pub last_load_nm: f64,
    pub filtered_torque_nm: f64,
    pub torque_lbft: f64,
    pub power_kw: f64,
    pub power_hp: f64,
}

impl VirtualDynoPid {
    pub fn new(ref_inertia_kg_m2: f64, max_clutch_torque_nm: f64) -> Self {
        let mut dyno = Self {
            enabled: false,
            hold_enabled: false,
            target_rpm: 2000.0,
            max_brake_torque_nm: (max_clutch_torque_nm * 2.5).max(200.0),
            kp_omega: 1.0,
            ki_omega: 1.0,
            kd_omega: 0.01,
            integral: 0.0,
            prev_omega: 0.0,
            filtered_domega: 0.0,
            has_prev: false,
            last_load_nm: 0.0,
            filtered_torque_nm: 0.0,
            torque_lbft: 0.0,
            power_kw: 0.0,
            power_hp: 0.0,
        };
        dyno.tune_for_engine(ref_inertia_kg_m2, max_clutch_torque_nm);
        dyno
    }

    /// Scales PID gains by pole placement relative to engine flywheel inertia & torque capacity.
    pub fn tune_for_engine(&mut self, ref_inertia_kg_m2: f64, max_clutch_torque_nm: f64) {
        let j = ref_inertia_kg_m2.clamp(0.005, 25.0);
        let omega_bw = 18.0;
        self.kp_omega = 2.0 * omega_bw * j;
        self.ki_omega = omega_bw * omega_bw * j;
        self.kd_omega = 0.08 * j;
        self.max_brake_torque_nm = (max_clutch_torque_nm * 2.5).max(200.0);
    }

    pub fn set_enabled(&mut self, enabled: bool) {
        if !enabled {
            self.reset_integrator();
            self.clear_readouts();
        }
        self.enabled = enabled;
    }

    pub fn set_hold_enabled(&mut self, hold: bool) {
        if !hold {
            self.reset_integrator();
        }
        self.hold_enabled = hold;
    }

    pub fn set_target_rpm(&mut self, rpm: f64) {
        if rpm.is_finite() {
            self.target_rpm = rpm.clamp(400.0, 22_000.0);
        }
    }

    pub fn reset_integrator(&mut self) {
        self.integral = 0.0;
        self.filtered_domega = 0.0;
        self.has_prev = false;
        self.last_load_nm = 0.0;
    }

    #[inline]
    fn clear_readouts(&mut self) {
        self.last_load_nm = 0.0;
        self.filtered_torque_nm = 0.0;
        self.torque_lbft = 0.0;
        self.power_kw = 0.0;
        self.power_hp = 0.0;
    }

    /// Steps the Virtual Dyno PID and updates `torque_nm`, `torque_lbft`, `power_kw`, and `power_hp`.
    ///
    /// Returns braking load torque (N*m) applied to the engine crankshaft when `enabled == true`.
    /// When `enabled == false`, clears and outputs exact `0.0` for load, torque, and power.
    pub fn step(
        &mut self,
        dt: f64,
        measured_omega_rad_s: f64,
        shaft_torque_estimate_nm: f64,
    ) -> f64 {
        if !self.enabled {
            self.reset_integrator();
            self.clear_readouts();
            return 0.0;
        }
        if !dt.is_finite() || dt <= 0.0 || !measured_omega_rad_s.is_finite() {
            self.last_load_nm = 0.0;
            return 0.0;
        }

        // Smooth derivative-on-measurement filter (prevents firing pulse D-kick).
        if self.has_prev {
            let raw_domega = (measured_omega_rad_s - self.prev_omega) / dt;
            let alpha_d = (dt / (0.015 + dt)).clamp(0.0, 1.0);
            self.filtered_domega += (raw_domega - self.filtered_domega) * alpha_d;
        } else {
            self.has_prev = true;
            self.filtered_domega = 0.0;
        }
        self.prev_omega = measured_omega_rad_s;

        let load_nm = if self.hold_enabled {
            let target_omega = self.target_rpm * (2.0 * PI / 60.0);
            let err_omega = measured_omega_rad_s - target_omega;

            let p_term = self.kp_omega * err_omega;
            let d_term = self.kd_omega * self.filtered_domega;
            let i_candidate = self.integral + err_omega * dt;
            let raw_u = p_term + self.ki_omega * i_candidate + d_term;
            let clamped_u = raw_u.clamp(0.0, self.max_brake_torque_nm);

            // Conditional anti-windup + gentle back-calculation.
            if (raw_u - clamped_u).abs() < 1e-9
                || (raw_u > self.max_brake_torque_nm && err_omega < 0.0)
                || (raw_u < 0.0 && err_omega > 0.0)
            {
                self.integral = i_candidate;
            } else {
                self.integral = (self.integral + (clamped_u - raw_u) * 0.25 * dt).clamp(-200.0, 200.0);
            }
            clamped_u
        } else {
            // Inertia sweep mode: light calibrated absorber load.
            self.integral = 0.0;
            (0.015 * measured_omega_rad_s.max(0.0)).min(self.max_brake_torque_nm)
        };

        self.last_load_nm = if load_nm.is_finite() { load_nm } else { 0.0 };

        // Update filtered dyno readout metrics only while dyno mode is active.
        let instant_torque = if self.hold_enabled {
            self.last_load_nm
        } else if shaft_torque_estimate_nm.is_finite() {
            shaft_torque_estimate_nm
        } else {
            0.0
        };
        let alpha_t = (dt / (0.100 + dt)).clamp(0.0, 1.0);
        self.filtered_torque_nm += (instant_torque - self.filtered_torque_nm) * alpha_t;
        if !self.filtered_torque_nm.is_finite() || self.filtered_torque_nm.abs() < 1e-12 {
            self.filtered_torque_nm = 0.0;
        }

        if self.filtered_torque_nm == 0.0 {
            self.torque_lbft = 0.0;
            self.power_kw = 0.0;
            self.power_hp = 0.0;
        } else {
            let lbft = self.filtered_torque_nm * 0.737_562_149;
            let kw = (self.filtered_torque_nm * measured_omega_rad_s) / 1000.0;
            let hp = kw * 1.341_022_09;
            self.torque_lbft = if lbft.is_finite() { lbft } else { 0.0 };
            self.power_kw = if kw.is_finite() { kw } else { 0.0 };
            self.power_hp = if hp.is_finite() { hp } else { 0.0 };
        }

        self.last_load_nm
    }
}
