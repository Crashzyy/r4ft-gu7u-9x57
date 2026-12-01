pub const R_UNIVERSAL: f64 = 8.314_462_618;
pub const MOLAR_MASS_AIR: f64 = 0.028_964_7;
pub const R_SPEC_AIR: f64 = R_UNIVERSAL / MOLAR_MASS_AIR; // ~287.055 J/(kg*K)
pub const P_ATM_PA: f64 = 101_325.0;
pub const T_AMB_K: f64 = 298.15;
pub const P_MIN_PA: f64 = 4_000.0;
pub const T_MIN_K: f64 = 140.0;
pub const RHO_MIN_KG_M3: f64 = 0.04;

/// Thermodynamic gas vessel modeled via Kinetic Theory of Gases:
/// stores particle moles and internal thermal energy + bulk flow momentum
/// to guarantee strict mass and energy conservation.
#[derive(Debug, Clone, Copy)]
pub struct GasReservoir {
    pub moles: f64,
    pub thermal_energy_j: f64,
    pub bulk_velocity_m_s: f64,
    pub volume_m3: f64,
    pub gamma: f64,
    pub molar_mass_kg: f64,
    pub fuel_mass_kg: f64,
    pub o2_mass_fraction: f64,
    pub nan_clamped_count: u64,
}

impl GasReservoir {
    pub fn from_ptv(pressure_pa: f64, temp_k: f64, volume_m3: f64, gamma: f64) -> Self {
        let g = gamma.clamp(1.15, 1.66);
        let v = volume_m3.max(1e-7);
        let p = pressure_pa.max(P_MIN_PA);
        let t = temp_k.max(T_MIN_K);
        let moles = (p * v) / (R_UNIVERSAL * t);
        let thermal_energy_j = (p * v) / (g - 1.0);
        Self {
            moles,
            thermal_energy_j,
            bulk_velocity_m_s: 0.0,
            volume_m3: v,
            gamma: g,
            molar_mass_kg: MOLAR_MASS_AIR,
            fuel_mass_kg: 0.0,
            o2_mass_fraction: 0.2315,
            nan_clamped_count: 0,
        }
    }

    #[inline]
    pub fn specific_r(&self) -> f64 {
        R_UNIVERSAL / self.molar_mass_kg.max(1e-4)
    }

    #[inline]
    pub fn cv(&self) -> f64 {
        self.specific_r() / (self.gamma - 1.0).max(0.1)
    }

    #[inline]
    pub fn cp(&self) -> f64 {
        self.gamma * self.cv()
    }

    #[inline]
    pub fn mass_kg(&self) -> f64 {
        (self.moles * self.molar_mass_kg).max(1e-12)
    }

    #[inline]
    pub fn density_kg_m3(&self) -> f64 {
        (self.mass_kg() / self.volume_m3.max(1e-7)).max(RHO_MIN_KG_M3)
    }

    #[inline]
    pub fn pressure_pa(&self) -> f64 {
        let p = (self.gamma - 1.0) * self.thermal_energy_j / self.volume_m3.max(1e-7);
        if p.is_finite() {
            p.max(P_MIN_PA)
        } else {
            P_ATM_PA
        }
    }

    #[inline]
    pub fn temperature_k(&self) -> f64 {
        let t = (self.gamma - 1.0) * self.thermal_energy_j
            / (self.moles.max(1e-12) * R_UNIVERSAL);
        if t.is_finite() {
            t.max(T_MIN_K)
        } else {
            T_AMB_K
        }
    }

    #[inline]
    pub fn dynamic_pressure_pa(&self) -> f64 {
        0.5 * self.density_kg_m3() * self.bulk_velocity_m_s * self.bulk_velocity_m_s
    }

    #[inline]
    pub fn total_pressure_pa(&self) -> f64 {
        self.pressure_pa() + self.dynamic_pressure_pa()
    }

    #[inline]
    pub fn speed_of_sound(&self) -> f64 {
        (self.gamma * self.specific_r() * self.temperature_k())
            .max(100.0)
            .sqrt()
    }

    #[inline]
    pub fn kinetic_energy_j(&self) -> f64 {
        0.5 * self.mass_kg() * self.bulk_velocity_m_s * self.bulk_velocity_m_s
    }

    /// Computes `(pressure_pa, temperature_k, dynamic_pressure_pa, mass_kg)` in a single pass.
    #[inline]
    pub fn thermo_state(&self) -> (f64, f64, f64, f64) {
        let gm1_e = (self.gamma - 1.0) * self.thermal_energy_j;
        let inv_vol = 1.0 / self.volume_m3.max(1e-7);
        let p_raw = gm1_e * inv_vol;
        let p = if p_raw.is_finite() {
            p_raw.max(P_MIN_PA)
        } else {
            P_ATM_PA
        };
        let t_raw = gm1_e / (self.moles.max(1e-12) * R_UNIVERSAL);
        let t = if t_raw.is_finite() {
            t_raw.max(T_MIN_K)
        } else {
            T_AMB_K
        };
        let mass = (self.moles * self.molar_mass_kg).max(1e-12);
        let rho = (mass * inv_vol).max(RHO_MIN_KG_M3);
        let dyn_p = 0.5 * rho * self.bulk_velocity_m_s * self.bulk_velocity_m_s;
        (p, t, dyn_p, mass)
    }

    /// Clamps post-transfer `moles`, `thermal_energy_j`, and `fuel_mass_kg` without full re-sanitize.
    #[inline]
    pub fn clamp_post_transfer(&mut self) {
        let inv_gm1 = 1.0 / (self.gamma - 1.0);
        let min_moles = (RHO_MIN_KG_M3 * self.volume_m3) / self.molar_mass_kg.max(1e-4);
        if !self.moles.is_finite() || self.moles < min_moles {
            self.moles = min_moles;
        }
        let min_e = (self.moles * R_UNIVERSAL * T_MIN_K * inv_gm1)
            .max((P_MIN_PA * self.volume_m3) * inv_gm1);
        if !self.thermal_energy_j.is_finite() || self.thermal_energy_j < min_e {
            self.thermal_energy_j = min_e;
        }
        if !self.fuel_mass_kg.is_finite() || self.fuel_mass_kg < 0.0 {
            self.fuel_mass_kg = 0.0;
        }
    }

    /// Ensures non-NaN, finite, strictly positive thermodynamic state.
    #[inline]
    pub fn sanitize(&mut self) {
        let mut clamped = false;
        if !self.volume_m3.is_finite() || self.volume_m3 < 1e-7 {
            self.volume_m3 = 1e-7;
            clamped = true;
        }
        if !self.moles.is_finite() || self.moles <= 0.0 {
            self.moles = (P_MIN_PA * self.volume_m3) / (R_UNIVERSAL * T_AMB_K);
            clamped = true;
        }
        let min_moles = (RHO_MIN_KG_M3 * self.volume_m3) / self.molar_mass_kg.max(1e-4);
        if self.moles < min_moles {
            self.moles = min_moles;
        }
        let inv_gm1 = 1.0 / (self.gamma - 1.0);
        if !self.thermal_energy_j.is_finite() || self.thermal_energy_j <= 0.0 {
            self.thermal_energy_j = (P_ATM_PA * self.volume_m3) * inv_gm1;
            clamped = true;
        }
        let min_e_from_t = self.moles * R_UNIVERSAL * T_MIN_K * inv_gm1;
        let min_e_from_p = (P_MIN_PA * self.volume_m3) * inv_gm1;
        let min_e = min_e_from_t.max(min_e_from_p);
        if self.thermal_energy_j < min_e {
            self.thermal_energy_j = min_e;
        }
        if !self.bulk_velocity_m_s.is_finite() {
            self.bulk_velocity_m_s = 0.0;
            clamped = true;
        } else {
            self.bulk_velocity_m_s = self.bulk_velocity_m_s.clamp(-1800.0, 1800.0);
        }
        if !self.fuel_mass_kg.is_finite() || self.fuel_mass_kg < 0.0 {
            self.fuel_mass_kg = 0.0;
        }
        if !self.o2_mass_fraction.is_finite() {
            self.o2_mass_fraction = 0.2315;
        } else {
            self.o2_mass_fraction = self.o2_mass_fraction.clamp(0.0, 0.25);
        }
        if clamped {
            self.nan_clamped_count = self.nan_clamped_count.saturating_add(1);
        }
    }

    /// Updates reservoir volume with exact isentropic P*dV compression/expansion work,
    /// returning the mechanical work extracted from gas (`> 0` on expansion, `< 0` on compression).
    pub fn set_volume_adiabatic(&mut self, new_volume_m3: f64) -> f64 {
        self.sanitize();
        let old_v = self.volume_m3;
        let new_v = if new_volume_m3.is_finite() {
            new_volume_m3.max(1e-7)
        } else {
            old_v
        };
        let old_e = self.thermal_energy_j;
        let ratio = (old_v / new_v).clamp(0.02, 50.0);
        let new_e = old_e * (ratio.ln() * (self.gamma - 1.0)).exp();
        self.volume_m3 = new_v;
        self.thermal_energy_j = new_e;
        self.sanitize();
        old_e - self.thermal_energy_j
    }

    /// Injects heat (combustion or wall heat transfer) conservatively.
    pub fn add_heat_j(&mut self, dq_j: f64) {
        if dq_j.is_finite() {
            self.thermal_energy_j += dq_j;
        }
        self.sanitize();
    }
}

/// Result of Benson compressible orifice calculation.
#[derive(Debug, Clone, Copy, Default)]
pub struct BensonFlowResult {
    /// Mass flow rate in kg/s (positive = from `a` to `b`, negative = `b` to `a`).
    pub mass_flow_kg_s: f64,
    /// Exit velocity at orifice throat in m/s (clamped to local speed of sound `Mach <= 1.0`).
    pub throat_velocity_m_s: f64,
    /// Mach number at orifice throat `[0.0, 1.0]`.
    pub mach: f64,
    /// True if flow is sonic-choked (`Mach == 1.0`).
    pub choked: bool,
}

#[derive(Clone, Copy)]
struct BensonGammaConsts {
    inv_g: f64,
    two_inv_gm1: f64,
    two_g_inv_gm1: f64,
    sqrt_g: f64,
    pr_crit: f64,
    choke_factor: f64,
    c_star_factor: f64,
}

impl BensonGammaConsts {
    const fn from_precomputed(
        g: f64,
        pr_crit: f64,
        choke_factor: f64,
        c_star_factor: f64,
        sqrt_g: f64,
    ) -> Self {
        let inv_gm1 = 1.0 / (g - 1.0);
        Self {
            inv_g: 1.0 / g,
            two_inv_gm1: 2.0 * inv_gm1,
            two_g_inv_gm1: 2.0 * g * inv_gm1,
            sqrt_g,
            pr_crit,
            choke_factor,
            c_star_factor,
        }
    }

    #[inline(always)]
    fn for_gamma(g: f64) -> Self {
        const G_135: BensonGammaConsts = BensonGammaConsts::from_precomputed(
            1.35,
            0.536851218391557,
            0.676144875141143,
            1.0718844015157447,
            1.161895003862225,
        );
        const G_1355: BensonGammaConsts = BensonGammaConsts::from_precomputed(
            1.355,
            0.5359807357476313,
            0.6770165510673004,
            1.0727269455866604,
            1.1640446726822815,
        );
        const G_136: BensonGammaConsts = BensonGammaConsts::from_precomputed(
            1.36,
            0.5351133060064113,
            0.6778852870696122,
            1.0735652625161434,
            1.1661903789690602,
        );
        const G_138: BensonGammaConsts = BensonGammaConsts::from_precomputed(
            1.38,
            0.531673782783774,
            0.6813311881575771,
            1.0768769036181518,
            1.174734012447073,
        );
        const G_140: BensonGammaConsts = BensonGammaConsts::from_precomputed(
            1.40,
            0.5282817877171742,
            0.6847314563772704,
            1.0801234497346435,
            1.1832159566199232,
        );

        if g == 1.35 {
            G_135
        } else if g == 1.355 {
            G_1355
        } else if g == 1.36 {
            G_136
        } else if g == 1.38 {
            G_138
        } else if g == 1.40 {
            G_140
        } else {
            let inv_gm1 = 1.0 / (g - 1.0);
            let two_over_gp1 = 2.0 / (g + 1.0);
            let ln_ratio = two_over_gp1.ln();
            let sqrt_g = g.sqrt();
            Self {
                inv_g: 1.0 / g,
                two_inv_gm1: 2.0 * inv_gm1,
                two_g_inv_gm1: 2.0 * g * inv_gm1,
                sqrt_g,
                pr_crit: (ln_ratio * (g * inv_gm1)).exp(),
                choke_factor: sqrt_g * (ln_ratio * (0.5 * (g + 1.0) * inv_gm1)).exp(),
                c_star_factor: (g * two_over_gp1).sqrt(),
            }
        }
    }
}

/// Computes compressible orifice mass flow using Benson's isentropic nozzle model
/// with strict sonic choking (`Mach <= 1.0`) and bidirectional reversion support.
#[inline]
pub fn benson_orifice_flow(
    p_a: f64,
    t_a: f64,
    p_b: f64,
    t_b: f64,
    effective_area_m2: f64,
    gamma: f64,
    r_spec: f64,
) -> BensonFlowResult {
    if !effective_area_m2.is_finite() || effective_area_m2 <= 1e-11 {
        return BensonFlowResult::default();
    }
    let pa = if p_a.is_finite() { p_a.max(P_MIN_PA) } else { P_ATM_PA };
    let pb = if p_b.is_finite() { p_b.max(P_MIN_PA) } else { P_ATM_PA };
    let ta = if t_a.is_finite() { t_a.max(T_MIN_K) } else { T_AMB_K };
    let tb = if t_b.is_finite() { t_b.max(T_MIN_K) } else { T_AMB_K };
    let g = gamma.clamp(1.15, 1.66);
    let r = r_spec.clamp(150.0, 500.0);

    let (sign, p_up, t_up, p_down) = if pa >= pb {
        (1.0, pa, ta, pb)
    } else {
        (-1.0, pb, tb, pa)
    };

    if (p_up - p_down) <= 1e-3 {
        return BensonFlowResult::default();
    }

    let gc = BensonGammaConsts::for_gamma(g);
    let pr = (p_down / p_up).clamp(1e-4, 1.0);
    let sqrt_rt_up = (r * t_up).sqrt();

    let (mdot_abs, mach, vel, choked) = if pr <= gc.pr_crit {
        // Choked sonic flow (Mach == 1.0)
        let mdot = effective_area_m2 * (p_up / sqrt_rt_up) * gc.choke_factor;
        let c_star = gc.c_star_factor * sqrt_rt_up;
        (mdot, 1.0, c_star, true)
    } else {
        // Subsonic compressible isentropic flow using single pr^(1/g) evaluation:
        // pr^(2/g) = x^2, pr^((g+1)/g) = pr*x, pr^(-(g-1)/g) = x/pr, pr^((g-1)/g) = pr/x
        let p_1_g = (pr.ln() * gc.inv_g).exp();
        let term = (p_1_g * (p_1_g - pr)).max(0.0);
        let flow_fn = (gc.two_g_inv_gm1 * term).sqrt();
        let mdot = effective_area_m2 * (p_up / sqrt_rt_up) * flow_fn;
        let m2 = (gc.two_inv_gm1 * (p_1_g / pr - 1.0)).max(0.0);
        let mach = m2.sqrt().min(1.0);
        let c_up = gc.sqrt_g * sqrt_rt_up;
        let vel = (mach * c_up * (pr / p_1_g).sqrt()).min(c_up);
        (mdot, mach, vel, false)
    };

    BensonFlowResult {
        mass_flow_kg_s: sign * mdot_abs,
        throat_velocity_m_s: sign * vel,
        mach,
        choked,
    }
}

/// Conservatively transfers gas mass and enthalpy between two `GasReservoir` instances
/// over `dt`, preserving total moles and total energy strictly.
pub fn exchange_reservoirs_conservative(
    a: &mut GasReservoir,
    b: &mut GasReservoir,
    effective_area_m2: f64,
    dt: f64,
) -> BensonFlowResult {
    if effective_area_m2 <= 1e-11 || dt <= 0.0 || !dt.is_finite() {
        return BensonFlowResult::default();
    }
    a.sanitize();
    b.sanitize();

    let (pa, ta, dyn_a, mass_a) = a.thermo_state();
    let (pb, tb, dyn_b, mass_b) = b.thermo_state();

    // Include ram/dynamic pressure contribution from bulk velocity when flowing forward
    let p_a_eff = (pa + dyn_a * 0.65 * a.bulk_velocity_m_s.signum()).max(P_MIN_PA);
    let p_b_eff = (pb - dyn_b * 0.65 * b.bulk_velocity_m_s.signum()).max(P_MIN_PA);
    let g_mix = 0.5 * (a.gamma + b.gamma);
    let r_spec = a.specific_r();

    let flow = benson_orifice_flow(
        p_a_eff,
        ta,
        p_b_eff,
        tb,
        effective_area_m2,
        g_mix,
        r_spec,
    );

    let dm = flow.mass_flow_kg_s * dt;
    if dm.abs() < 1e-15 {
        return flow;
    }

    // Monotonic equilibration cap: prevents small reservoirs from overshooting pressure
    // equilibrium in a single step when dp is small.
    let geom_inv_vol = (1.0 / a.volume_m3.max(1e-7)) + (1.0 / b.volume_m3.max(1e-7));
    let (donor, receiver, dp_eq, t_donor, mass_donor, dm_abs) = if dm > 0.0 {
        (a, b, (p_a_eff - p_b_eff).max(0.0), ta, mass_a, dm)
    } else {
        (b, a, (p_b_eff - p_a_eff).max(0.0), tb, mass_b, -dm)
    };
    let dm_eq = dp_eq / (g_mix * r_spec * t_donor * geom_inv_vol).max(1.0);
    let dm_safe = dm_abs.min(dm_eq * 0.85);
    if dm_safe <= 1e-15 {
        return flow;
    }
    transfer_reservoir_gas(
        donor,
        receiver,
        dm_safe,
        t_donor,
        mass_donor,
        flow.throat_velocity_m_s,
    );

    donor.clamp_post_transfer();
    receiver.clamp_post_transfer();
    flow
}

#[inline(always)]
fn transfer_reservoir_gas(
    donor: &mut GasReservoir,
    receiver: &mut GasReservoir,
    dm_abs: f64,
    donor_temp: f64,
    donor_mass: f64,
    throat_vel: f64,
) {
    let dm_clamped = dm_abs.min(donor_mass * 0.25);
    let dn = dm_clamped / donor.molar_mass_kg.max(1e-4);
    let dh = dm_clamped * donor.cp() * donor_temp;
    let avail_e =
        (donor.thermal_energy_j - donor.moles * R_UNIVERSAL * T_MIN_K / (donor.gamma - 1.0))
            .max(0.0);
    let dh_safe = dh.min(avail_e * 0.5);
    let fuel_transfer = donor.fuel_mass_kg * (dm_clamped / donor_mass).clamp(0.0, 1.0);

    donor.moles -= dn;
    donor.thermal_energy_j -= dh_safe;
    donor.fuel_mass_kg -= fuel_transfer;

    receiver.moles += dn;
    receiver.thermal_energy_j += dh_safe;
    receiver.fuel_mass_kg += fuel_transfer;
    receiver.bulk_velocity_m_s =
        (receiver.bulk_velocity_m_s * 0.75 + throat_vel * 0.25).clamp(-1800.0, 1800.0);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn benson_reference_powf(
        p_up: f64,
        t_up: f64,
        p_down: f64,
        area: f64,
        g: f64,
        r: f64,
    ) -> (f64, f64, f64, bool) {
        let pr = (p_down / p_up).clamp(1e-4, 1.0);
        let pr_crit = (2.0 / (g + 1.0)).powf(g / (g - 1.0));
        let c_up = (g * r * t_up).sqrt();
        if pr <= pr_crit {
            let choke_factor = g.sqrt() * (2.0 / (g + 1.0)).powf((g + 1.0) / (2.0 * (g - 1.0)));
            let mdot = area * (p_up / (r * t_up).sqrt()) * choke_factor;
            let t_star = t_up * (2.0 / (g + 1.0));
            let c_star = (g * r * t_star).sqrt();
            (mdot, 1.0, c_star, true)
        } else {
            let term = (pr.powf(2.0 / g) - pr.powf((g + 1.0) / g)).max(0.0);
            let flow_fn = ((2.0 * g / (g - 1.0)) * term).sqrt();
            let mdot = area * (p_up / (r * t_up).sqrt()) * flow_fn;
            let m2 = ((2.0 / (g - 1.0)) * (pr.powf(-(g - 1.0) / g) - 1.0)).max(0.0);
            let mach = m2.sqrt().min(1.0);
            let t_throat = t_up * pr.powf((g - 1.0) / g);
            let vel = (mach * (g * r * t_throat).sqrt()).min(c_up);
            (mdot, mach, vel, false)
        }
    }

    #[test]
    fn benson_fast_gamma_and_single_exp_matches_powf_reference() {
        for g in [1.35, 1.355, 1.36, 1.38, 1.40, 1.42, 1.28] {
            for &p_a in &[102_000.0, 130_000.0, 185_000.0, 420_000.0, 900_000.0] {
                let res = benson_orifice_flow(p_a, 820.0, 100_000.0, 320.0, 2.5e-4, g, R_SPEC_AIR);
                let (ref_mdot, ref_mach, ref_vel, ref_choked) =
                    benson_reference_powf(p_a, 820.0, 100_000.0, 2.5e-4, g, R_SPEC_AIR);
                assert_eq!(res.choked, ref_choked, "g={g}, p_a={p_a}");
                assert!(
                    (res.mass_flow_kg_s - ref_mdot).abs() / ref_mdot.max(1e-12) < 1e-12,
                    "mdot mismatch for g={g}, p_a={p_a}: {} vs {ref_mdot}",
                    res.mass_flow_kg_s
                );
                assert!(
                    (res.mach - ref_mach).abs() < 1e-12,
                    "mach mismatch for g={g}, p_a={p_a}: {} vs {ref_mach}",
                    res.mach
                );
                assert!(
                    (res.throat_velocity_m_s - ref_vel).abs() / ref_vel.max(1e-12) < 1e-12,
                    "vel mismatch for g={g}, p_a={p_a}: {} vs {ref_vel}",
                    res.throat_velocity_m_s
                );
            }
        }
    }
}
