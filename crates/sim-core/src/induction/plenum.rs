use super::super::fluid::gas_reservoir::{
    benson_orifice_flow, GasReservoir, P_ATM_PA, P_MIN_PA, R_SPEC_AIR, R_UNIVERSAL, T_AMB_K,
    T_MIN_K,
};
use super::super::fluid::pipe_1d::Pipe1DFvm;
use crate::schema::{EngineConfig, ExhaustMaterial, PlenumShape};
use crate::valvetrain::cfm_to_eff_area;
use std::f64::consts::PI;

const PA_TO_INHG: f64 = 0.000_295_299_83;
const KG_S_TO_SCFM: f64 = 1_762.8; // Air at standard 1.204 kg/m^3 -> ~1762.8 SCFM per kg/s
const INTAKE_GAMMA: f64 = 1.40;

#[derive(Debug, Clone)]
pub struct PlenumState {
    pub shape: PlenumShape,
    pub runner_len_mm: f64,
    pub helmholtz_ram_rpm: f64,
    pub plenums: [GasReservoir; 2],
    pub intake_pipe: Pipe1DFvm,
    pub max_throttle_area_m2: f64,
    pub idle_throttle_plate: f64,
    pub disp_liters: f64,

    pub air_mass_flow_kg_s: f64,
    pub air_scfm: f64,
    pub manifold_pressure_inhg: f64,
    pub volumetric_eff_pct: f64,
    pub intake_exit_mass_flux_kg_s: f64,
    pub intake_exit_vel_m_s: f64,
}

impl PlenumState {
    pub fn from_config(config: &EngineConfig) -> Self {
        let derived = config.auto_physics();
        let ind = &config.induction;
        let shape = ind.plenum_shape;
        let cyls = derived.total_cyls.max(1);
        let disp_liters = (derived.disp_cc / 1000.0).max(0.1);
        let runner_len_mm = ind.runner_len_mm.clamp(60.0, 650.0);
        let helmholtz_ram_rpm = (1_550_000.0 / runner_len_mm).clamp(1500.0, 18_000.0);

        let default_plenum_vol = match shape {
            PlenumShape::SinglePlane => (disp_liters * 1.15 * 1e-3).clamp(0.0008, 0.025),
            PlenumShape::DualPlane => (disp_liters * 0.65 * 1e-3).clamp(0.0005, 0.015),
            PlenumShape::Itb => (disp_liters * 0.25 * 1e-3).clamp(0.0003, 0.008),
            PlenumShape::ItbPlenum => (disp_liters * 0.85 * 1e-3).clamp(0.0006, 0.020),
        };
        let plenum_vol = ind
            .plenum_volume_l
            .filter(|v| v.is_finite() && *v > 0.05)
            .map(|l| (l * 1e-3).clamp(0.0001, 0.050))
            .unwrap_or(default_plenum_vol);

        let throttle_dia_m = ind
            .plenum_diameter_mm
            .filter(|v| v.is_finite() && *v > 5.0)
            .map(|mm| (mm * 1e-3).clamp(0.012, 0.250))
            .unwrap_or_else(|| (0.044 * (disp_liters / 1.8).powf(0.42)).clamp(0.026, 0.140));
        let default_throttle_area = 0.25 * PI * throttle_dia_m * throttle_dia_m
            * if matches!(shape, PlenumShape::Itb | PlenumShape::ItbPlenum) {
                1.35 * (cyls as f64 / 4.0).clamp(0.5, 4.0)
            } else {
                1.0
            };
        let max_throttle_area_m2 = ind
            .carb_flow_cfm
            .filter(|cfm| cfm.is_finite() && *cfm > 5.0)
            .map(|cfm| cfm_to_eff_area(cfm).clamp(1e-5, 0.05))
            .unwrap_or(default_throttle_area);
        let runner_dia_mm = ind
            .runner_diameter_mm
            .filter(|v| v.is_finite() && *v > 5.0)
            .map(|mm| mm.clamp(12.0, 150.0))
            .unwrap_or(throttle_dia_m * 1000.0);

        let intake_pipe = if config.intake_nodes.len() >= 2 {
            Pipe1DFvm::from_nodes(
                &config.intake_nodes,
                360.0,
                INTAKE_GAMMA,
                ExhaustMaterial::Stainless,
                T_AMB_K,
            )
        } else {
            Pipe1DFvm::new_uniform(
                runner_len_mm + 280.0,
                runner_dia_mm,
                INTAKE_GAMMA,
                ExhaustMaterial::Stainless,
                T_AMB_K,
            )
        };

        Self {
            shape,
            runner_len_mm,
            helmholtz_ram_rpm,
            plenums: [
                GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, plenum_vol, INTAKE_GAMMA),
                GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, plenum_vol, INTAKE_GAMMA),
            ],
            intake_pipe,
            max_throttle_area_m2,
            idle_throttle_plate: derived.idle_throttle_plate,
            disp_liters,
            air_mass_flow_kg_s: 0.0,
            air_scfm: 0.0,
            manifold_pressure_inhg: P_ATM_PA * PA_TO_INHG,
            volumetric_eff_pct: 0.0,
            intake_exit_mass_flux_kg_s: 0.0,
            intake_exit_vel_m_s: 0.0,
        }
    }

    /// Computes Helmholtz/ram-tuning VE multiplier as a function of engine RPM & `PlenumShape`.
    #[inline]
    pub fn ram_ve_multiplier(&self, rpm: f64) -> f64 {
        let safe_rpm = if rpm.is_finite() { rpm.max(0.0) } else { 0.0 };
        let ratio = safe_rpm / self.helmholtz_ram_rpm.max(1000.0);
        // Gaussian Helmholtz acoustic resonance centered around ram peak RPM
        let resonance = (-((ratio - 1.0) / 0.42).powi(2)).exp();
        match self.shape {
            PlenumShape::SinglePlane => 0.96 + 0.14 * resonance,
            PlenumShape::DualPlane => 1.03 - 0.04 * (ratio - 0.65).abs().min(0.6) + 0.09 * resonance,
            PlenumShape::Itb => 1.02 + 0.16 * resonance,
            PlenumShape::ItbPlenum => 1.00 + 0.14 * resonance,
        }
    }

    /// Updates intake plenum state over `dt` from upstream charge air `(charge_pressure_pa, charge_temp_k)`
    /// across the throttle plate (`throttle_norm` in `0.0..=1.0`). Zero heap allocation.
    pub fn step_plenum(
        &mut self,
        engine_rpm: f64,
        throttle_norm: f64,
        charge_pressure_pa: f64,
        charge_temp_k: f64,
        dt: f64,
    ) {
        let safe_dt = if dt.is_finite() { dt.clamp(0.0, 0.05) } else { 0.0 };
        if safe_dt <= 0.0 {
            return;
        }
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
        let p_up = if charge_pressure_pa.is_finite() {
            charge_pressure_pa.max(P_MIN_PA)
        } else {
            P_ATM_PA
        };
        let t_up = if charge_temp_k.is_finite() {
            charge_temp_k.max(T_MIN_K)
        } else {
            T_AMB_K
        };

        // When engine is stopped (< 5 RPM) and upstream/plenum are near atmospheric equilibrium,
        // clamp tiny ambient settling fluctuations so air_scfm == 0.0 and MAP == 29.92 inHg (0 gauge).
        if safe_rpm < 5.0
            && (p_up - P_ATM_PA).abs() < 25.0
            && (self.plenums[0].pressure_pa() - P_ATM_PA).abs() < 250.0
        {
            for plenum in &mut self.plenums {
                let vol = plenum.volume_m3;
                *plenum = GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, vol, INTAKE_GAMMA);
            }
            self.intake_pipe.ambient_pa = P_ATM_PA;
            self.intake_pipe.ambient_temp_k = T_AMB_K;
            self.intake_pipe.step_euler(safe_dt, true, false);
            self.air_mass_flow_kg_s = 0.0;
            self.air_scfm = 0.0;
            self.manifold_pressure_inhg = P_ATM_PA * PA_TO_INHG;
            self.volumetric_eff_pct = 0.0;
            self.intake_exit_mass_flux_kg_s = 0.0;
            self.intake_exit_vel_m_s = 0.0;
            return;
        }

        // Effective butterfly area with progressive nonlinear idle -> WOT flow curve
        let plate_frac = (self.idle_throttle_plate + (1.0 - self.idle_throttle_plate) * safe_throttle.powf(1.55))
            .clamp(0.001, 1.0);
        let eff_throttle_area = self.max_throttle_area_m2 * plate_frac;

        let active_plenums = if self.shape == PlenumShape::DualPlane { 2 } else { 1 };
        let area_each = eff_throttle_area / active_plenums as f64;
        let ram_mult = self.ram_ve_multiplier(engine_rpm);
        let mut total_mdot = 0.0;
        let mut max_vel = 0.0_f64;

        for plenum in self.plenums.iter_mut().take(active_plenums) {
            plenum.sanitize();
            let flow = benson_orifice_flow(
                p_up,
                t_up,
                plenum.pressure_pa(),
                plenum.temperature_k(),
                area_each,
                INTAKE_GAMMA,
                R_SPEC_AIR,
            );
            let dm = flow.mass_flow_kg_s * safe_dt;
            if dm > 0.0 {
                let dm_safe = dm.min(plenum.mass_kg() * 0.40);
                let dn = dm_safe / plenum.molar_mass_kg.max(1e-4);
                let dh = dm_safe * plenum.cp() * t_up;
                plenum.moles += dn;
                plenum.thermal_energy_j += dh;
            } else if dm < 0.0 {
                let dm_abs = (-dm).min(plenum.mass_kg() * 0.25);
                let dn = dm_abs / plenum.molar_mass_kg.max(1e-4);
                let dh = dm_abs * plenum.cp() * plenum.temperature_k();
                let avail_e = (plenum.thermal_energy_j
                    - plenum.moles * R_UNIVERSAL * T_MIN_K / (plenum.gamma - 1.0))
                    .max(0.0);
                plenum.moles -= dn;
                plenum.thermal_energy_j -= dh.min(avail_e * 0.45);
            }
            // Add Helmholtz bulk velocity ram impulse from intake wave tuning
            plenum.bulk_velocity_m_s = (flow.throat_velocity_m_s * 0.35 * ram_mult).clamp(-450.0, 450.0);
            plenum.sanitize();

            total_mdot += flow.mass_flow_kg_s;
            max_vel = max_vel.max(flow.throat_velocity_m_s.abs());
        }

        // Keep dual-plane copy synced when single-plenum mode is active
        if active_plenums == 1 {
            self.plenums[1] = self.plenums[0];
        }

        // Advance intake acoustic pipe with inlet open to upstream charge pressure
        self.intake_pipe.ambient_pa = p_up;
        self.intake_pipe.ambient_temp_k = t_up;
        self.intake_pipe.couple_reservoir_at_cell(0, &mut self.plenums[0], eff_throttle_area, safe_dt);
        self.intake_pipe.step_euler(safe_dt, true, false);

        self.air_mass_flow_kg_s = total_mdot.max(0.0);
        self.air_scfm = self.air_mass_flow_kg_s * KG_S_TO_SCFM;
        self.manifold_pressure_inhg = self.plenums[0].pressure_pa() * PA_TO_INHG;
        self.intake_exit_mass_flux_kg_s = total_mdot;
        self.intake_exit_vel_m_s = max_vel;

        // Theoretical 4-stroke NA displacement air consumption at STP for VE% telemetry
        let theo_mdot = (self.disp_liters * 1e-3) * (engine_rpm.max(0.0) / 120.0) * 1.204;
        self.volumetric_eff_pct = if theo_mdot > 1e-6 {
            ((self.air_mass_flow_kg_s / theo_mdot) * 100.0).clamp(0.0, 350.0)
        } else {
            0.0
        };
    }

    #[inline]
    pub fn active_plenums_mut(&mut self) -> &mut [GasReservoir] {
        if self.shape == PlenumShape::DualPlane {
            &mut self.plenums[..2]
        } else {
            &mut self.plenums[..1]
        }
    }
}
