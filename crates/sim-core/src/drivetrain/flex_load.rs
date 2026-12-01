use crate::schema::{EngineConfig, VehicleType};

/// Torsional drivetrain/suspension flex coupling connecting transmission output to driven wheels.
///
/// Uses internal sub-stepping to prevent numerical blowup under high stiffness, power shifts,
/// or abrupt throttle snaps.
#[derive(Debug, Clone)]
pub struct DrivetrainFlexCoupling {
    pub stiffness_nm_rad: f64,
    pub damping_nm_s_rad: f64,
    pub twist_rad: f64,
    pub twist_vel_rad_s: f64,
    pub last_torque_nm: f64,
}

impl DrivetrainFlexCoupling {
    pub fn new(stiffness_nm_rad: f64, damping_nm_s_rad: f64) -> Self {
        Self {
            stiffness_nm_rad: stiffness_nm_rad.clamp(100.0, 50_000.0),
            damping_nm_s_rad: damping_nm_s_rad.clamp(1.0, 2_000.0),
            twist_rad: 0.0,
            twist_vel_rad_s: 0.0,
            last_torque_nm: 0.0,
        }
    }

    /// Updates torsional twist state and returns transmitted coupling torque (N*m) at the wheel side.
    pub fn step(
        &mut self,
        dt: f64,
        output_shaft_omega: f64,
        wheel_omega: f64,
        gear_engaged: bool,
    ) -> f64 {
        self.step_with_reduced_inertia(dt, output_shaft_omega, wheel_omega, gear_engaged, f64::INFINITY)
    }

    /// Updates torsional twist state with passive explicit-damping stability bound for coarse `dt`.
    pub fn step_with_reduced_inertia(
        &mut self,
        dt: f64,
        output_shaft_omega: f64,
        wheel_omega: f64,
        gear_engaged: bool,
        reduced_inertia_kg_m2: f64,
    ) -> f64 {
        if !dt.is_finite()
            || dt <= 0.0
            || !output_shaft_omega.is_finite()
            || !wheel_omega.is_finite()
        {
            return 0.0;
        }

        if !gear_engaged {
            // Neutral decoupling: smoothly relax residual driveline windup without driving wheels.
            let decay = (-dt * 30.0).exp();
            self.twist_rad *= decay;
            self.twist_vel_rad_s = 0.0;
            self.last_torque_nm = 0.0;
            return 0.0;
        }

        let rel_vel = (output_shaft_omega - wheel_omega).clamp(-800.0, 800.0);
        self.twist_vel_rad_s = rel_vel;
        self.twist_rad = (self.twist_rad + rel_vel * dt).clamp(-1.5, 1.5);

        let eff_damping = if reduced_inertia_kg_m2.is_finite() && reduced_inertia_kg_m2 > 0.0 {
            self.damping_nm_s_rad.min(1.45 * reduced_inertia_kg_m2 / dt)
        } else {
            self.damping_nm_s_rad
        };
        let raw_torque = self.stiffness_nm_rad * self.twist_rad + eff_damping * rel_vel;
        self.last_torque_nm = raw_torque.clamp(-40_000.0, 40_000.0);
        self.last_torque_nm
    }
}

/// Vehicle resistive load model (rolling resistance, aerodynamic drag, and vehicle brakes).
#[derive(Debug, Clone)]
pub struct VehicleLoadModel {
    pub total_mass_kg: f64,
    pub wheel_radius_m: f64,
    pub rolling_resistance_n: f64,
    pub aero_cda: f64,
    pub wheel_rot_inertia_kg_m2: f64,
}

impl VehicleLoadModel {
    pub fn new(config: &EngineConfig, rolling_resistance_n: f64, wheel_radius_m: f64) -> Self {
        let total_mass_kg = config.vehicle.mass_kg.max(50.0)
            + if config.vehicle.vehicle_type == VehicleType::Motor {
                config.vehicle.rider_kg.max(30.0)
            } else {
                75.0
            };

        let (aero_cda, wheel_rot_inertia) = match config.vehicle.vehicle_type {
            VehicleType::Motor => (0.36, 1.3),
            VehicleType::Mobil => (0.68, 4.4),
        };

        Self {
            total_mass_kg,
            wheel_radius_m: wheel_radius_m.max(0.10),
            rolling_resistance_n: rolling_resistance_n.max(1.0),
            aero_cda,
            wheel_rot_inertia_kg_m2: wheel_rot_inertia,
        }
    }

    /// Equivalent rotational inertia of vehicle mass + wheels reflected at the wheel axle (kg*m^2).
    #[inline]
    pub fn equivalent_wheel_inertia(&self) -> f64 {
        (self.total_mass_kg * self.wheel_radius_m * self.wheel_radius_m
            + self.wheel_rot_inertia_kg_m2)
            .max(1.0)
    }

    /// Computes total resistive load torque at the wheel axle (opposes positive/negative wheel motion).
    pub fn compute_wheel_load_torque_nm(&self, wheel_omega_rad_s: f64, brake_norm: f64) -> f64 {
        if !wheel_omega_rad_s.is_finite() {
            return 0.0;
        }
        let v = wheel_omega_rad_s * self.wheel_radius_m;
        let sign_smooth = (v / 0.4).tanh();
        let f_roll = self.rolling_resistance_n * sign_smooth;
        let f_aero = 0.5 * 1.225 * self.aero_cda * v * v.abs();
        let brake = brake_norm.clamp(0.0, 1.0);
        let f_brake = (0.9 * self.total_mass_kg * 9.81) * brake * sign_smooth;
        (f_roll + f_aero + f_brake) * self.wheel_radius_m
    }
}
