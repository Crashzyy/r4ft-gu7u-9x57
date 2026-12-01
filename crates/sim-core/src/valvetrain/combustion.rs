use crate::fluid::T_AMB_K;
use crate::schema::{EngineConfig, EngineLayout, FuelConfig, ValvetrainType};
use std::f64::consts::PI;

const GASOLINE_LHV_J_KG: f64 = 44_000_000.0;
const STOICH_AFR: f64 = 14.7;
const WIEBE_A: f64 = 5.0;
const WIEBE_M: f64 = 2.0;

/// Ignition spark timing controller supporting flexible firing orders up to 64 cylinders
/// and RPM + load spark advance curves.
#[derive(Debug, Clone)]
pub struct SparkSource {
    pub spark_advance_base_deg: f64,
    pub spark_advance_max_deg: f64,
    pub redline_rpm: f64,
    pub ignition_on: bool,
    pub cycle_deg: f64,
}

impl SparkSource {
    pub fn from_config(config: &EngineConfig) -> Self {
        let cycle_deg = if config.layout == EngineLayout::Rotary {
            1080.0
        } else {
            720.0
        };
        Self {
            spark_advance_base_deg: config.valvetrain.spark_advance_base_deg.clamp(-10.0, 45.0),
            spark_advance_max_deg: config.valvetrain.spark_advance_max_deg.clamp(5.0, 60.0),
            redline_rpm: config.redline_rpm.max(1500.0),
            ignition_on: true,
            cycle_deg,
        }
    }

    /// Computes instantaneous spark advance in crank degrees BTDC as a function of RPM and load [0..1+].
    #[inline]
    pub fn spark_advance_deg(&self, rpm: f64, engine_load_norm: f64) -> f64 {
        let safe_rpm = if rpm.is_finite() { rpm.max(0.0) } else { 0.0 };
        let safe_load = if engine_load_norm.is_finite() {
            engine_load_norm.clamp(0.0, 2.5)
        } else {
            0.5
        };

        let base = self.spark_advance_base_deg;
        let max_adv = self.spark_advance_max_deg.max(base);
        // Centrifugal advance ramps smoothly from idle (~800 RPM) to ~55% of redline
        let peak_adv_rpm = (self.redline_rpm * 0.58).max(3200.0);
        let rpm_norm = ((safe_rpm - 600.0) / (peak_adv_rpm - 600.0)).clamp(0.0, 1.0);
        // Smooth S-curve
        let rpm_curve = rpm_norm * rpm_norm * (3.0 - 2.0 * rpm_norm);
        let mech_adv = base + (max_adv - base) * rpm_curve;

        // Light-load vacuum advance (+5 deg at cruise), boost retard (-4 deg/bar above 1.0 load)
        let load_trim = if safe_load < 0.7 {
            (0.7 - safe_load) * 7.5
        } else {
            -(safe_load - 0.7).min(1.5) * 4.5
        };

        (mech_adv + load_trim).clamp(-5.0, 55.0)
    }

    /// Evaluates whether ignition occurred when advancing from `prev_local_deg` to `curr_local_deg`,
    /// returning `Some(spark_start_deg)` in `[0, cycle_deg)` if the spark firing angle was crossed.
    #[inline]
    pub fn check_spark_trigger(
        &self,
        prev_local_deg: f64,
        curr_local_deg: f64,
        advance_deg: f64,
    ) -> bool {
        if !self.ignition_on {
            return false;
        }
        let spark_deg = (self.cycle_deg - advance_deg).rem_euclid(self.cycle_deg);
        // Check angular wrap crossing on [0, cycle_deg)
        let mut step = (curr_local_deg - prev_local_deg).rem_euclid(self.cycle_deg);
        if step > self.cycle_deg * 0.5 {
            step = 0.0;
        }
        let dist = (spark_deg - prev_local_deg).rem_euclid(self.cycle_deg);
        dist <= step && step > 0.0
    }
}

/// Per-cylinder Wiebe combustion & convective wall heat transfer state.
#[derive(Debug, Clone, Copy, Default)]
pub struct CombustionState {
    pub active: bool,
    pub burned_fraction: f64,
    pub start_deg: f64,
    pub duration_deg: f64,
    pub trapped_fuel_kg: f64,
    pub trapped_air_kg: f64,
    pub combustion_glow: f32,
    pub last_heat_release_j: f64,
    pub last_wall_heat_j: f64,
    pub cycle_efficiency: f64,
    pub rng_state: u64,
}

/// Thermodynamic combustion & charge-heating model parameters.
#[derive(Debug, Clone)]
pub struct CombustionModel {
    pub compression_ratio: f64,
    pub bore_m: f64,
    pub stroke_m: f64,
    pub pent_roof_flame_bonus: f64,
    pub block_temp_k: f64,
    pub heat_transfer_coeff: f64,
    pub cycle_deg: f64,
    pub architecture: ValvetrainType,
    pub fuel_lhv_j_kg: f64,
    pub stoich_afr: f64,
    pub max_burning_efficiency: f64,
    pub burning_efficiency_randomness: f64,
    pub max_dilution_effect: f64,
}

impl CombustionModel {
    pub fn from_config(config: &EngineConfig, pent_roof_flame_bonus: f64) -> Self {
        let derived = config.auto_physics();
        let avg_bore_mm = if config.banks.is_empty() {
            86.0
        } else {
            let sum: f64 = config
                .banks
                .iter()
                .map(|b| b.bore_mm.max(20.0) * b.cyls.max(1) as f64)
                .sum();
            sum / derived.total_cyls.max(1) as f64
        };
        let cycle_deg = if config.layout == EngineLayout::Rotary {
            1080.0
        } else {
            720.0
        };
        Self {
            compression_ratio: derived.compression_ratio,
            bore_m: avg_bore_mm * 1e-3,
            stroke_m: (config.stroke_mm.max(10.0)) * 1e-3,
            pent_roof_flame_bonus: pent_roof_flame_bonus.max(0.5),
            block_temp_k: (config.valvetrain.block_temperature_c + 273.15).clamp(260.0, 500.0),
            heat_transfer_coeff: config.valvetrain.heat_transfer_coefficient.clamp(10.0, 2500.0),
            cycle_deg,
            architecture: if config.layout == EngineLayout::Rotary {
                ValvetrainType::RotaryPort
            } else {
                config.valvetrain.architecture
            },
            fuel_lhv_j_kg: GASOLINE_LHV_J_KG,
            stoich_afr: STOICH_AFR,
            max_burning_efficiency: 0.90,
            burning_efficiency_randomness: 0.0,
            max_dilution_effect: 7.0,
        }
    }

    /// Applies fuel chemistry, energy density, cycle-to-cycle randomness, and dilution sensitivity.
    pub fn apply_fuel(&mut self, fuel: &FuelConfig) {
        if fuel.energy_density_kj_g.is_finite() {
            self.fuel_lhv_j_kg = fuel.energy_density_kj_g.clamp(5.0, 120.0) * 1_000_000.0;
        }
        if fuel.stoich_afr.is_finite() {
            self.stoich_afr = fuel.stoich_afr.clamp(1.0, 35.0);
        }
        if fuel.max_burning_efficiency.is_finite() {
            self.max_burning_efficiency = fuel.max_burning_efficiency.clamp(0.20, 1.0);
        }
        if fuel.burning_efficiency_randomness.is_finite() {
            self.burning_efficiency_randomness = fuel.burning_efficiency_randomness.clamp(0.0, 1.0);
        }
        if fuel.max_dilution_effect.is_finite() {
            self.max_dilution_effect = fuel.max_dilution_effect.clamp(0.0, 50.0);
        }
    }

    #[must_use]
    pub fn with_fuel(mut self, fuel: &FuelConfig) -> Self {
        self.apply_fuel(fuel);
        self
    }

    /// Computes turbulent flame speed multiplier & Wiebe burn duration (crank deg).
    #[inline]
    pub fn burn_duration_deg(&self, rpm: f64, afr: f64) -> (f64, f64) {
        let safe_rpm = if rpm.is_finite() { rpm.max(0.0) } else { 0.0 };
        let stoich = self.stoich_afr.clamp(1.0, 35.0);
        let safe_afr = if afr.is_finite() { afr } else { stoich };

        // Outside flammability range -> misfire / zero flame propagation
        let min_afr = (stoich * 0.44).clamp(0.8, 10.0);
        let max_afr = (stoich * 1.65).clamp(3.0, 40.0);
        if !(min_afr..=max_afr).contains(&safe_afr) {
            return (120.0, 0.0);
        }

        // Flame speed peaks slightly rich (~0.875 * stoich) and decays at lean/ultra-rich extremes
        let peak_afr = stoich * 0.8775;
        let half_span = (stoich * 0.442).max(0.8);
        let dilution_scale = (self.max_dilution_effect / 7.0).clamp(0.5, 2.2);
        let afr_delta = (safe_afr - peak_afr) / half_span;
        let afr_mult = (1.0 - 0.55 * dilution_scale * afr_delta * afr_delta).clamp(0.25, 1.08);

        // Turbulence increases flame speed with RPM so crank-degree duration expands gracefully
        let rpm_turb_mult = (1.0 + 0.000_26 * safe_rpm).clamp(1.0, 4.5);
        let cr_mult = (self.compression_ratio / 10.0).powf(0.32).clamp(0.75, 1.35);

        let flame_speed_mult = afr_mult * self.pent_roof_flame_bonus * cr_mult;
        // Base 42 deg burn at idle/mid, scaling mildly with RPM due to turbulence
        let base_dur = 44.0 + 18.0 * (safe_rpm / 6000.0).min(1.6) / rpm_turb_mult.sqrt();
        let duration_deg = (base_dur / flame_speed_mult.max(0.25)).clamp(24.0, 95.0);
        (duration_deg, flame_speed_mult)
    }

    /// Starts a new Wiebe combustion event if fuel/air mixture is ignitable.
    pub fn ignite(
        &self,
        state: &mut CombustionState,
        spark_deg: f64,
        rpm: f64,
        trapped_air_kg: f64,
        trapped_fuel_kg: f64,
    ) {
        let safe_air = trapped_air_kg.max(1e-9);
        let safe_fuel = trapped_fuel_kg.max(0.0);
        let afr = if safe_fuel > 1e-11 {
            safe_air / safe_fuel
        } else {
            99.0
        };
        let (dur, flame_mult) = self.burn_duration_deg(rpm, afr);
        if flame_mult <= 0.0 || safe_fuel <= 1e-10 {
            state.active = false;
            state.burned_fraction = 0.0;
            return;
        }
        if state.rng_state == 0 {
            let seed = spark_deg.to_bits() ^ safe_air.to_bits() ^ 0x9E37_79B9_7F4A_7C15;
            state.rng_state = if seed == 0 { 0x9E37_79B9_7F4A_7C15 } else { seed };
        }
        let mut x = state.rng_state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        state.rng_state = if x == 0 { 0x9E37_79B9_7F4A_7C15 } else { x };
        let rand_val = state.rng_state.wrapping_mul(0x2545_F491_4F6C_DD1D);
        let u01 = (rand_val >> 11) as f64 / ((1_u64 << 53) as f64);
        let rand_scale = 1.0 - self.burning_efficiency_randomness.clamp(0.0, 1.0) * 0.35 * u01;
        let lean_dilution = if afr > self.stoich_afr * 1.08 {
            let excess = ((afr / self.stoich_afr) - 1.08).clamp(0.0, 0.8);
            (1.0 - excess * (self.max_dilution_effect / 28.0).clamp(0.0, 0.55)).clamp(0.45, 1.0)
        } else {
            1.0
        };

        state.active = true;
        state.burned_fraction = 0.0;
        state.start_deg = spark_deg.rem_euclid(self.cycle_deg);
        state.duration_deg = dur;
        state.trapped_air_kg = safe_air;
        state.trapped_fuel_kg = safe_fuel;
        state.cycle_efficiency = (self.max_burning_efficiency * rand_scale * lean_dilution).clamp(0.20, 1.0);
    }

    /// Advances Wiebe heat release + wall charge heating for one cylinder over `dt`.
    /// Returns `(heat_release_j, wall_heat_to_gas_j)` with strict finite guarantees.
    pub fn step_cylinder(
        &self,
        state: &mut CombustionState,
        local_cycle_deg: f64,
        rpm: f64,
        gas_temp_k: f64,
        cyl_volume_m3: f64,
        dt: f64,
    ) -> (f64, f64) {
        let safe_dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        let safe_rpm = if rpm.is_finite() { rpm.max(0.0) } else { 0.0 };
        let safe_temp = if gas_temp_k.is_finite() {
            gas_temp_k.clamp(120.0, 4500.0)
        } else {
            300.0
        };
        let safe_vol = if cyl_volume_m3.is_finite() {
            cyl_volume_m3.max(1e-7)
        } else {
            5e-5
        };

        let stoich = self.stoich_afr.clamp(1.0, 35.0);
        let lhv = self.fuel_lhv_j_kg.clamp(5_000_000.0, 120_000_000.0);
        let comb_eff = if state.cycle_efficiency > 0.0 {
            state.cycle_efficiency
        } else {
            self.max_burning_efficiency
        };

        let mut heat_release_j = 0.0;
        if state.active {
            let elapsed_deg = (local_cycle_deg - state.start_deg).rem_euclid(self.cycle_deg);
            let dur = state.duration_deg.max(10.0);
            if elapsed_deg <= dur {
                let x_norm = (elapsed_deg / dur).clamp(0.0, 1.0);
                let xb_target = 1.0 - (-WIEBE_A * x_norm.powf(WIEBE_M + 1.0)).exp();
                let d_xb = (xb_target - state.burned_fraction).clamp(0.0, 1.0);
                state.burned_fraction = xb_target.max(state.burned_fraction);

                // Oxygen-limited combustion efficiency (excess rich fuel cannot release full LHV)
                let max_burnable_fuel = state.trapped_air_kg / stoich;
                let effective_fuel = state.trapped_fuel_kg.min(max_burnable_fuel * 1.04);
                heat_release_j = effective_fuel * lhv * comb_eff * d_xb;
                state.combustion_glow = ((1.0 - x_norm * 0.45) as f32).clamp(0.0, 1.0);
            } else {
                // Finish any residual unburned tail smoothly
                let d_xb = (1.0 - state.burned_fraction).clamp(0.0, 1.0);
                if d_xb > 1e-4 && elapsed_deg < dur + 25.0 {
                    let max_burnable_fuel = state.trapped_air_kg / stoich;
                    let effective_fuel = state.trapped_fuel_kg.min(max_burnable_fuel * 1.04);
                    heat_release_j = effective_fuel * lhv * comb_eff * d_xb;
                    state.burned_fraction = 1.0;
                }
                state.active = false;
                decay_combustion_glow(state, safe_rpm, safe_temp, safe_dt);
            }
        } else {
            decay_combustion_glow(state, safe_rpm, safe_temp, safe_dt);
        }

        // Charge heating / wall cooling via HTC & block_temperature.
        // At rest / cold start (rpm < 2 && !state.active), relax wall temp to ambient so
        // stopped cylinders remain in thermal equilibrium without pumping thermoacoustic waves.
        let bore_area = 0.25 * PI * self.bore_m * self.bore_m;
        let cyl_height = (safe_vol / bore_area.max(1e-6)).max(0.002);
        let wall_area_m2 = 2.0 * bore_area + PI * self.bore_m * cyl_height;

        let mean_piston_speed = 2.0 * self.stroke_m * (safe_rpm / 60.0);
        let h_eff = self.heat_transfer_coeff * (1.0 + 0.18 * mean_piston_speed);

        let warm_blend = if safe_rpm < 2.0 && !state.active {
            0.0
        } else {
            ((safe_rpm - 2.0) / 218.0)
                .clamp(0.0, 1.0)
                .max(if state.active { 1.0 } else { 0.0 })
        };
        let effective_wall_temp = T_AMB_K + (self.block_temp_k - T_AMB_K) * warm_blend;

        let raw_q_wall = h_eff * wall_area_m2 * (effective_wall_temp - safe_temp) * safe_dt;
        // Clamp heat transfer energy step to prevent thermal stiffness instability at large dt
        let max_q_step = 0.35 * (safe_vol * 101_325.0 / 0.37).max(5.0);
        let wall_heat_j = if raw_q_wall.is_finite() {
            raw_q_wall.clamp(-max_q_step, max_q_step)
        } else {
            0.0
        };

        state.last_heat_release_j = heat_release_j;
        state.last_wall_heat_j = wall_heat_j;
        (heat_release_j, wall_heat_j)
    }
}

/// Decays post-combustion optical chamber glow using simulation-rate-independent `dt`.
/// Sustains thermal afterglow during early expansion while `gas_temp_k > 1100 K`,
/// and extinguishes immediately to `0.0` when stopped (`rpm < 2.0 && !active`).
#[inline]
fn decay_combustion_glow(
    state: &mut CombustionState,
    safe_rpm: f64,
    safe_temp: f64,
    safe_dt: f64,
) {
    if safe_rpm < 2.0 && !state.active {
        state.combustion_glow = 0.0;
        return;
    }
    let tau = if safe_temp > 1100.0 { 0.036 } else { 0.024 };
    let decay = (-safe_dt / tau).exp() as f32;
    let thermal_floor = if safe_temp > 1100.0 {
        ((safe_temp - 1100.0) / 1500.0).clamp(0.0, 0.45) as f32
    } else {
        0.0
    };
    state.combustion_glow = (state.combustion_glow * decay)
        .max(thermal_floor)
        .clamp(0.0, 1.0);
    if state.combustion_glow < 0.005 {
        state.combustion_glow = 0.0;
    }
}
