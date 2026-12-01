/// Friction clutch coupling between engine crankshaft and transmission input shaft.
#[derive(Debug, Clone)]
pub struct ClutchModel {
    pub max_torque_nm: f64,
    pub user_engagement: f64,
    pub shift_engagement: f64,
}

impl ClutchModel {
    pub fn new(max_torque_nm: f64) -> Self {
        Self {
            max_torque_nm: max_torque_nm.max(20.0),
            user_engagement: 1.0,
            shift_engagement: 1.0,
        }
    }

    /// Sets user pedal/lever engagement (`0.0` = disengaged, `1.0` = fully engaged).
    pub fn set_user_engagement(&mut self, eng: f64) {
        if eng.is_finite() {
            self.user_engagement = eng.clamp(0.0, 1.0);
        }
    }

    /// Combined clutch engagement `[0.0, 1.0]`.
    #[inline]
    pub fn effective_engagement(&self) -> f64 {
        (self.user_engagement * self.shift_engagement).clamp(0.0, 1.0)
    }

    /// Computes clutch torque transmitted from engine to transmission input shaft (N*m).
    ///
    /// Positive torque accelerates the transmission input shaft and loads the engine.
    /// Bounded by physical impulse reversal limit to remain unconditionally stable at any `dt`.
    pub fn compute_torque(
        &self,
        dt: f64,
        engine_omega: f64,
        input_shaft_omega: f64,
        engine_inertia: f64,
        input_shaft_inertia: f64,
    ) -> f64 {
        let eng = self.effective_engagement();
        if eng <= 1e-4 || !dt.is_finite() || dt <= 0.0 {
            return 0.0;
        }
        let slip = engine_omega - input_shaft_omega;
        if !slip.is_finite() {
            return 0.0;
        }

        let capacity = self.max_torque_nm * eng;
        let raw_torque = capacity * (slip / 4.0).tanh();

        let ie = engine_inertia.max(1e-4);
        let ii = input_shaft_inertia.max(1e-4);
        let i_red = (ie * ii) / (ie + ii);
        let max_no_reversal = (i_red * slip.abs()) / dt.max(1e-7);

        raw_torque.clamp(-max_no_reversal, max_no_reversal)
    }
}

/// Hydrodynamic torque converter model for `TransmissionType::Auto`.
#[derive(Debug, Clone)]
pub struct TorqueConverterModel {
    pub stall_torque_ratio: f64,
    pub coupling_speed_ratio: f64,
    pub k_factor_coeff: f64,
}

impl TorqueConverterModel {
    pub fn new(ref_peak_torque_nm: f64) -> Self {
        // Calibrate fluid K-factor so full throttle stalls cleanly near ~2200-2500 RPM.
        let stall_omega = 2300.0 * (2.0 * std::f64::consts::PI / 60.0);
        let k_coeff = (ref_peak_torque_nm.max(50.0) / (stall_omega * stall_omega)).max(1e-4);
        Self {
            stall_torque_ratio: 2.1,
            coupling_speed_ratio: 0.85,
            k_factor_coeff: k_coeff,
        }
    }

    /// Returns `(impeller_load_on_engine_nm, turbine_drive_torque_nm)`.
    pub fn compute_torques(
        &self,
        engine_omega: f64,
        turbine_omega: f64,
        gear_engaged: bool,
        clutch_engagement: f64,
    ) -> (f64, f64) {
        if !engine_omega.is_finite() || !turbine_omega.is_finite() {
            return (0.0, 0.0);
        }
        if !gear_engaged || clutch_engagement < 0.05 {
            // Unloaded fluid churn in Neutral.
            let churn = 0.004 * engine_omega;
            return (churn, 0.0);
        }

        let speed_ratio = if engine_omega.abs() > 5.0 {
            (turbine_omega / engine_omega).clamp(-0.5, 1.5)
        } else {
            0.0
        };

        if speed_ratio > 1.0 {
            // Coasting / overrun engine braking through converter.
            let slip = speed_ratio - 1.0;
            let drag = -self.k_factor_coeff
                * turbine_omega.abs()
                * (engine_omega.abs().max(20.0))
                * slip
                * 1.4
                * clutch_engagement;
            return (drag, drag);
        }

        let sr_pos = speed_ratio.clamp(0.0, 1.0);
        let mult = if sr_pos < self.coupling_speed_ratio {
            1.0 + (self.stall_torque_ratio - 1.0) * (1.0 - sr_pos / self.coupling_speed_ratio)
        } else {
            1.0
        };

        let slip_factor = (1.0 - speed_ratio) * (1.0 - 0.30 * sr_pos);
        let impeller_nm = self.k_factor_coeff
            * engine_omega
            * engine_omega.abs()
            * slip_factor
            * clutch_engagement;
        let turbine_nm = impeller_nm * mult;
        (impeller_nm, turbine_nm)
    }
}
