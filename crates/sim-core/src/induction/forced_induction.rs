use super::super::fluid::gas_reservoir::{P_ATM_PA, T_AMB_K};
use crate::schema::{
    EngineConfig, ExhaustTopology, InductionType, SuperchargerType,
};
use std::f64::consts::PI;

const PSI_PER_PA: f64 = 1.0 / 6_894.757_293;
const PA_PER_PSI: f64 = 6_894.757_293;
const GAMMA_EXH: f64 = 1.35;
const CP_EXH: f64 = 1_150.0;
const GAMMA_AIR: f64 = 1.40;
const CP_AIR: f64 = 1_005.0;

/// Common trait for modular forced-induction / air-path nodes (roadmap Phase 8+).
pub trait InductionNode {
    fn name(&self) -> &'static str;
    fn reset(&mut self);
}

/// Trait for compressor stages (Turbo compressor wheel or Supercharger rotors).
pub trait CompressorNode: InductionNode {
    fn pressure_ratio(&self) -> f64;
    fn outlet_temp_k(&self) -> f64;
    fn boost_psi(&self) -> f64;
    fn absorbed_power_w(&self) -> f64;
}

/// Trait for exhaust-driven turbine stages.
pub trait TurbineNode: InductionNode {
    fn can_spool(&self) -> bool;
    fn backpressure_pa(&self) -> f64;
    fn shaft_power_w(&self) -> f64;
    fn shaft_rpm(&self) -> f64;
}

#[derive(Debug, Clone)]
pub struct TurboTurbineNode {
    pub can_spool: bool,
    pub turbo_ar: f64,
    pub is_twin: bool,
    pub nozzle_area_m2: f64,
    pub backpressure_pa: f64,
    pub shaft_power_w: f64,
    pub wastegate_open: f64,
    pub shaft_rpm: f64,
}

impl InductionNode for TurboTurbineNode {
    fn name(&self) -> &'static str {
        if self.is_twin {
            "TwinTurbineNode"
        } else {
            "TurbineNode"
        }
    }

    fn reset(&mut self) {
        self.backpressure_pa = P_ATM_PA;
        self.shaft_power_w = 0.0;
        self.wastegate_open = 0.0;
        self.shaft_rpm = 0.0;
    }
}

impl TurbineNode for TurboTurbineNode {
    fn can_spool(&self) -> bool {
        self.can_spool
    }

    fn backpressure_pa(&self) -> f64 {
        self.backpressure_pa
    }

    fn shaft_power_w(&self) -> f64 {
        self.shaft_power_w
    }

    fn shaft_rpm(&self) -> f64 {
        self.shaft_rpm
    }
}

#[derive(Debug, Clone)]
pub struct TurboCompressorNode {
    pub active: bool,
    pub pressure_ratio: f64,
    pub outlet_temp_k: f64,
    pub boost_psi: f64,
    pub absorbed_power_w: f64,
    pub efficiency: f64,
}

impl InductionNode for TurboCompressorNode {
    fn name(&self) -> &'static str {
        "CompressorNode"
    }

    fn reset(&mut self) {
        self.pressure_ratio = 1.0;
        self.outlet_temp_k = T_AMB_K;
        self.boost_psi = 0.0;
        self.absorbed_power_w = 0.0;
    }
}

impl CompressorNode for TurboCompressorNode {
    fn pressure_ratio(&self) -> f64 {
        self.pressure_ratio
    }

    fn outlet_temp_k(&self) -> f64 {
        self.outlet_temp_k
    }

    fn boost_psi(&self) -> f64 {
        self.boost_psi
    }

    fn absorbed_power_w(&self) -> f64 {
        self.absorbed_power_w
    }
}

/// Complete forced induction physics state: Turbo, TwinTurbo, Supercharger, Twincharged.
#[derive(Debug, Clone)]
pub struct ForcedInductionState {
    pub induction_type: InductionType,
    pub sc_type: SuperchargerType,
    pub exhaust_topology: ExhaustTopology,
    pub has_turbo: bool,
    pub has_supercharger: bool,
    pub turbo_can_spool: bool,

    pub target_turbo_boost_psi: f64,
    pub turbo_ar: f64,
    pub target_sc_boost_psi: f64,
    pub has_intercooler: bool,
    pub intercooler_efficiency: f64,
    pub disp_liters: f64,
    pub redline_rpm: f64,

    // Physical turbocharger rotor dynamics
    pub rotor_inertia_kg_m2: f64,
    pub turbo_omega_rad_s: f64,
    pub turbo_rpm: f64,
    pub max_turbo_rpm: f64,
    pub turbo_boost_psi: f64,

    // Supercharger belt-driven state
    pub sc_boost_psi: f64,
    pub sc_parasitic_drag_frac: f64,
    pub sc_parasitic_torque_nm: f64,

    // Combined boost & thermal state
    pub boost_psi: f64,
    pub charge_pressure_pa: f64,
    pub charge_temp_k: f64,
    pub turbine_backpressure_pa: f64,

    // BOV flutter detection
    pub prev_throttle_norm: f64,
    pub bov_flutter_timer_s: f64,
    pub bov_flutter_seq: u64,
    pub bov_vent_frac: f64,

    // Roadmap modular nodes
    pub turbine_node: TurboTurbineNode,
    pub compressor_node: TurboCompressorNode,
}

impl ForcedInductionState {
    pub fn from_config(config: &EngineConfig) -> Self {
        let derived = config.auto_physics();
        let ind = &config.induction;
        let has_turbo = matches!(
            ind.induction_type,
            InductionType::Turbo | InductionType::TwinTurbo | InductionType::Twincharged
        );
        let has_supercharger = matches!(
            ind.induction_type,
            InductionType::Supercharger | InductionType::Twincharged
        );
        // Physical coupling invariant: ExhaustTopology::None or Zoomies dumps directly to atmosphere
        // with zero exhaust flow passing through the turbine!
        let exhaust_feeds_turbine = !matches!(
            config.exhaust_topology,
            ExhaustTopology::None | ExhaustTopology::Zoomies
        );
        let turbo_can_spool = has_turbo && exhaust_feeds_turbine;

        let ar = ind.turbo_ar.clamp(0.35, 1.40);
        let is_twin = ind.induction_type == InductionType::TwinTurbo;
        let disp_liters = (derived.disp_cc / 1000.0).clamp(0.1, 30.0);

        // Realistic turbo wheel rotational inertia scaled with A/R and displacement
        let base_inertia = 4.2e-5 * (ar / 0.68).powf(1.65) * (disp_liters / 2.0).sqrt().clamp(0.6, 2.8);
        let rotor_inertia_kg_m2 = if is_twin {
            base_inertia * 0.52
        } else {
            base_inertia
        };

        let nozzle_area_m2 = (0.000_95 * ar * (disp_liters / 2.0).clamp(0.4, 4.0)).max(2.5e-4);
        let max_turbo_rpm = if is_twin { 185_000.0 } else { 160_000.0 };

        let sc_parasitic_drag_frac = match ind.sc_type {
            SuperchargerType::Centrifugal => 0.09,
            SuperchargerType::TwinScrew => 0.12,
            SuperchargerType::Roots => 0.16,
        };

        let ic_eff = if ind.intercooler { 0.78 } else { 0.0 };

        Self {
            induction_type: ind.induction_type,
            sc_type: ind.sc_type,
            exhaust_topology: config.exhaust_topology,
            has_turbo,
            has_supercharger,
            turbo_can_spool,
            target_turbo_boost_psi: ind.turbo_boost_psi.clamp(0.0, 60.0),
            turbo_ar: ar,
            target_sc_boost_psi: ind.sc_boost_psi.clamp(0.0, 40.0),
            has_intercooler: ind.intercooler,
            intercooler_efficiency: ic_eff,
            disp_liters,
            redline_rpm: config.redline_rpm.max(2000.0),
            rotor_inertia_kg_m2,
            turbo_omega_rad_s: 0.0,
            turbo_rpm: 0.0,
            max_turbo_rpm,
            turbo_boost_psi: 0.0,
            sc_boost_psi: 0.0,
            sc_parasitic_drag_frac,
            sc_parasitic_torque_nm: 0.0,
            boost_psi: 0.0,
            charge_pressure_pa: P_ATM_PA,
            charge_temp_k: T_AMB_K,
            turbine_backpressure_pa: P_ATM_PA,
            prev_throttle_norm: 0.0,
            bov_flutter_timer_s: 0.0,
            bov_flutter_seq: 0,
            bov_vent_frac: 0.0,
            turbine_node: TurboTurbineNode {
                can_spool: turbo_can_spool,
                turbo_ar: ar,
                is_twin,
                nozzle_area_m2,
                backpressure_pa: P_ATM_PA,
                shaft_power_w: 0.0,
                wastegate_open: 0.0,
                shaft_rpm: 0.0,
            },
            compressor_node: TurboCompressorNode {
                active: has_turbo,
                pressure_ratio: 1.0,
                outlet_temp_k: T_AMB_K,
                boost_psi: 0.0,
                absorbed_power_w: 0.0,
                efficiency: 0.74,
            },
        }
    }

    /// Advances forced induction dynamics for `dt` seconds.
    /// Zero heap allocation, zero NaN/Inf, strictly enforces `turbo_can_spool` coupling.
    pub fn step(
        &mut self,
        engine_rpm: f64,
        engine_torque_gross_nm: f64,
        throttle_norm: f64,
        exhaust_mass_flow_kg_s: f64,
        exhaust_temp_k: f64,
        dt: f64,
    ) {
        let safe_dt = if dt.is_finite() { dt.clamp(0.0, 0.05) } else { 0.0 };
        let safe_rpm = if engine_rpm.is_finite() {
            engine_rpm.max(0.0)
        } else {
            0.0
        };
        let safe_throttle = if throttle_norm.is_finite() {
            throttle_norm.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let safe_exh_t = if exhaust_temp_k.is_finite() {
            exhaust_temp_k.clamp(250.0, 1800.0)
        } else {
            T_AMB_K
        };

        // Detect BOV flutter on rapid throttle snap closed while under boost
        let d_throttle = safe_throttle - self.prev_throttle_norm;
        if d_throttle < -0.35 && self.boost_psi > 4.0 {
            self.bov_flutter_seq = self.bov_flutter_seq.saturating_add(1);
            self.bov_flutter_timer_s = 0.65;
            self.bov_vent_frac = 1.0;
        }
        self.prev_throttle_norm = safe_throttle;
        if self.bov_flutter_timer_s > 0.0 {
            self.bov_flutter_timer_s = (self.bov_flutter_timer_s - safe_dt).max(0.0);
        }
        if self.bov_vent_frac > 0.0 {
            let decay = (-safe_dt / 0.08).exp();
            self.bov_vent_frac *= decay;
            if self.bov_vent_frac < 0.01 {
                self.bov_vent_frac = 0.0;
            }
        }

        // 1. Turbocharger shaft dynamics (strictly gated by turbo_can_spool!)
        let mut turbo_outlet_t_k = T_AMB_K;
        if !self.has_turbo || !self.turbo_can_spool {
            // Physical invariant: ExhaustTopology::None / Zoomies gives 0 exhaust mass flow to turbine!
            self.turbo_omega_rad_s = 0.0;
            self.turbo_rpm = 0.0;
            self.turbo_boost_psi = 0.0;
            self.turbine_backpressure_pa = P_ATM_PA;
            self.turbine_node.can_spool = false;
            self.turbine_node.backpressure_pa = P_ATM_PA;
            self.turbine_node.shaft_power_w = 0.0;
            self.turbine_node.shaft_rpm = 0.0;
            self.turbine_node.wastegate_open = 0.0;
            self.compressor_node.pressure_ratio = 1.0;
            self.compressor_node.boost_psi = 0.0;
            self.compressor_node.outlet_temp_k = T_AMB_K;
            self.compressor_node.absorbed_power_w = 0.0;
        } else {
            self.turbine_node.can_spool = true;
            let raw_mdot = if exhaust_mass_flow_kg_s.is_finite() {
                exhaust_mass_flow_kg_s.max(0.0)
            } else {
                0.0
            };
            let turbine_active = safe_rpm >= 300.0 && raw_mdot > 1e-4 && safe_exh_t >= 340.0;

            let p_turb_w = if turbine_active {
                // Wastegate regulates boost smoothly around target_turbo_boost_psi
                let boost_err = self.turbo_boost_psi - self.target_turbo_boost_psi;
                let wg_target = ((boost_err + 1.2) / 2.2).clamp(0.0, 0.92);
                self.turbine_node.wastegate_open +=
                    (safe_dt / 0.025).clamp(0.0, 1.0) * (wg_target - self.turbine_node.wastegate_open);
                let mdot_turbine = raw_mdot * (1.0 - self.turbine_node.wastegate_open);

                // Turbine expansion ratio & backpressure upstream of turbine wheel
                let flow_param = mdot_turbine * (287.055 * safe_exh_t).sqrt()
                    / (P_ATM_PA * self.turbine_node.nozzle_area_m2);
                let pr_turb = (1.0 + 1.35 * flow_param * flow_param).clamp(1.0, 4.2);
                self.turbine_backpressure_pa = P_ATM_PA * pr_turb;
                self.turbine_node.backpressure_pa = self.turbine_backpressure_pa;

                let eta_t = 0.74;
                mdot_turbine
                    * CP_EXH
                    * safe_exh_t
                    * eta_t
                    * (1.0 - pr_turb.powf(-(GAMMA_EXH - 1.0) / GAMMA_EXH))
            } else {
                self.turbine_node.wastegate_open = 0.0;
                self.turbine_backpressure_pa = P_ATM_PA;
                self.turbine_node.backpressure_pa = P_ATM_PA;
                0.0
            };

            // Compressor aerodynamic load + bearing friction
            // Below ~15,000 turbo RPM, compressor wheel builds zero positive pressure ratio.
            const TURBO_BOOST_THRESHOLD_RPM: f64 = 15_000.0;
            let max_omega = self.max_turbo_rpm * 2.0 * PI / 60.0;
            let omega_norm = (self.turbo_omega_rad_s / max_omega).clamp(0.0, 1.2);
            let boost_span_rpm = (self.max_turbo_rpm - TURBO_BOOST_THRESHOLD_RPM).max(10_000.0);
            let omega_boost_norm =
                ((self.turbo_rpm - TURBO_BOOST_THRESHOLD_RPM) / boost_span_rpm).clamp(0.0, 1.2);
            let max_pr_c = 1.0 + (self.target_turbo_boost_psi * PA_PER_PSI) / P_ATM_PA;
            let pr_c = (1.0 + (max_pr_c - 1.0) * omega_boost_norm.powf(1.75)).clamp(1.0, 5.2);

            let mdot_air = raw_mdot.max(0.01) * (1.0 - 0.65 * self.bov_vent_frac);
            let eta_c = self.compressor_node.efficiency;
            let p_comp_w = mdot_air
                * CP_AIR
                * T_AMB_K
                * ((pr_c.powf((GAMMA_AIR - 1.0) / GAMMA_AIR) - 1.0) / eta_c);

            // Viscous bearing & windage drag
            let p_bearing_w = 18.0 + 480.0 * omega_norm * omega_norm;
            let net_power_w = p_turb_w - p_comp_w * 0.75 - p_bearing_w;

            // Rotor d(0.5 * I * omega^2)/dt = net_power_w  =>  d(omega)/dt = net_power / (I * omega)
            let denom = self.rotor_inertia_kg_m2 * self.turbo_omega_rad_s.max(350.0);
            let d_omega = (net_power_w / denom) * safe_dt;
            self.turbo_omega_rad_s = (self.turbo_omega_rad_s + d_omega).clamp(0.0, max_omega);
            if !turbine_active && self.turbo_omega_rad_s < 1e-2 {
                self.turbo_omega_rad_s = 0.0;
            }
            self.turbo_rpm = self.turbo_omega_rad_s * 60.0 / (2.0 * PI);

            let omega_boost_norm_new =
                ((self.turbo_rpm - TURBO_BOOST_THRESHOLD_RPM) / boost_span_rpm).clamp(0.0, 1.2);
            let pr_c_new =
                (1.0 + (max_pr_c - 1.0) * omega_boost_norm_new.powf(1.75)).clamp(1.0, 5.2);
            let raw_boost_psi = ((pr_c_new - 1.0) * P_ATM_PA * PSI_PER_PA).max(0.0);
            // BOV vents downstream boost quickly on sudden throttle slam
            self.turbo_boost_psi =
                (raw_boost_psi * (1.0 - 0.85 * self.bov_vent_frac) * (0.25 + 0.75 * safe_throttle))
                    .clamp(0.0, self.target_turbo_boost_psi + 2.0);

            let eff_pr = 1.0 + (self.turbo_boost_psi * PA_PER_PSI) / P_ATM_PA;
            turbo_outlet_t_k =
                T_AMB_K * (1.0 + (eff_pr.powf((GAMMA_AIR - 1.0) / GAMMA_AIR) - 1.0) / eta_c);

            self.turbine_node.shaft_power_w = p_turb_w;
            self.turbine_node.shaft_rpm = self.turbo_rpm;
            self.compressor_node.pressure_ratio = eff_pr;
            self.compressor_node.boost_psi = self.turbo_boost_psi;
            self.compressor_node.outlet_temp_k = turbo_outlet_t_k;
            self.compressor_node.absorbed_power_w = p_comp_w;
        }

        // 2. Supercharger dynamics (belt-driven directly from crankshaft -> 0 lag, independent of exhaust)
        let mut sc_outlet_t_k = T_AMB_K;
        if self.has_supercharger && safe_rpm >= 20.0 {
            let crank_ramp = ((safe_rpm - 20.0) / 380.0).clamp(0.0, 1.0);
            let rpm_ratio = (safe_rpm / self.redline_rpm.max(2000.0)).clamp(0.0, 1.3);
            let boost_curve = match self.sc_type {
                SuperchargerType::Roots => 0.45 + 0.55 * (rpm_ratio * 2.2).min(1.0),
                SuperchargerType::TwinScrew => 0.52 + 0.48 * (rpm_ratio * 2.0).min(1.0),
                SuperchargerType::Centrifugal => rpm_ratio.powf(1.85).min(1.2),
            };
            // Bypass valve opens at closed throttle; closes proportionally to throttle
            let bypass_close = (0.12 + 0.88 * safe_throttle).clamp(0.0, 1.0);
            let raw_sc = self.target_sc_boost_psi * boost_curve * bypass_close * crank_ramp;
            self.sc_boost_psi = raw_sc.max(0.0);

            let sc_pr = 1.0 + (self.sc_boost_psi * PA_PER_PSI) / P_ATM_PA;
            let sc_eta = match self.sc_type {
                SuperchargerType::Roots => 0.62,
                SuperchargerType::TwinScrew => 0.74,
                SuperchargerType::Centrifugal => 0.77,
            };
            sc_outlet_t_k =
                T_AMB_K * (1.0 + (sc_pr.powf((GAMMA_AIR - 1.0) / GAMMA_AIR) - 1.0) / sc_eta);

            // Parasitic drag torque (9% Centrifugal, 12% TwinScrew, 16% Roots)
            let base_torque_ref = (self.disp_liters * 92.0).max(engine_torque_gross_nm.abs());
            self.sc_parasitic_torque_nm = base_torque_ref
                * self.sc_parasitic_drag_frac
                * (0.35 + 0.65 * bypass_close)
                * crank_ramp;
        } else {
            self.sc_boost_psi = 0.0;
            self.sc_parasitic_torque_nm = 0.0;
        }

        // 3. Combine Turbo + Supercharger boost & apply intercooler thermal efficiency
        let raw_combined_psi = match self.induction_type {
            InductionType::Na => 0.0,
            InductionType::Turbo | InductionType::TwinTurbo => self.turbo_boost_psi,
            InductionType::Supercharger => self.sc_boost_psi,
            InductionType::Twincharged => {
                // Compound / series blend: SC provides instant base, turbo compounds above spool
                self.sc_boost_psi * 0.72 + self.turbo_boost_psi
            }
        };
        self.boost_psi = if raw_combined_psi.is_finite() {
            raw_combined_psi.max(0.0)
        } else {
            0.0
        };

        let raw_charge_temp = turbo_outlet_t_k.max(sc_outlet_t_k);
        self.charge_temp_k = if self.has_intercooler {
            raw_charge_temp - self.intercooler_efficiency * (raw_charge_temp - T_AMB_K)
        } else {
            raw_charge_temp
        };
        self.charge_pressure_pa = P_ATM_PA + self.boost_psi * PA_PER_PSI;
    }
}
