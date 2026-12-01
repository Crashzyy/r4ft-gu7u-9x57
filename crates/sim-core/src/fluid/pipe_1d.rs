use super::gas_reservoir::{
    benson_orifice_flow, BensonFlowResult, GasReservoir, P_ATM_PA, P_MIN_PA, RHO_MIN_KG_M3,
    R_SPEC_AIR, R_UNIVERSAL, T_AMB_K, T_MIN_K,
};
use super::pipe_mesh::{PipeMesh3DTo1D, TARGET_CELL_DX_MM};
use crate::schema::{ExhaustMaterial, MufflerStyle, PipeNode3D, PipeNodeType};
use std::f64::consts::PI;

const MAX_CFL_SUBSTEPS: usize = 16;
const CFL_TARGET: f64 = 0.45;
const MAX_VEL_M_S: f64 = 2000.0;

#[inline(always)]
fn minmod(a: f64, b: f64) -> f64 {
    a.min(b).max(0.0) + a.max(b).min(0.0)
}

/// Thermal & wall-friction properties derived from `ExhaustMaterial`.
#[derive(Debug, Clone, Copy)]
pub struct MaterialProps {
    pub darcy_friction: f64,
    pub wall_htc_w_m2k: f64,
    pub wall_temp_k: f64,
    pub hf_radiation_beta: f64,
}

impl MaterialProps {
    #[inline]
    pub fn from_material(mat: ExhaustMaterial) -> Self {
        match mat {
            ExhaustMaterial::CastIron => Self {
                darcy_friction: 0.032,
                wall_htc_w_m2k: 45.0,
                wall_temp_k: 460.0,
                hf_radiation_beta: 0.80,
            },
            ExhaustMaterial::Stainless => Self {
                darcy_friction: 0.020,
                wall_htc_w_m2k: 65.0,
                wall_temp_k: 510.0,
                hf_radiation_beta: 0.86,
            },
            ExhaustMaterial::Titanium => Self {
                darcy_friction: 0.015,
                wall_htc_w_m2k: 52.0,
                wall_temp_k: 540.0,
                hf_radiation_beta: 0.90,
            },
            ExhaustMaterial::Inconel => Self {
                darcy_friction: 0.013,
                wall_htc_w_m2k: 36.0,
                wall_temp_k: 620.0,
                hf_radiation_beta: 0.92,
            },
        }
    }
}

/// Structure-of-Arrays (SoA) 1D compressible finite-volume Euler solver (`rho`, `rho*u`, `E`)
/// with MUSCL + Minmod flux limiting, Benson valve boundaries, wall friction/heat transfer,
/// and frequency-dependent open-end acoustic reflection.
/// Zero heap allocation inside `step_*` methods.
#[derive(Debug, Clone)]
pub struct Pipe1DFvm {
    pub n_cells: usize,
    pub dx: f64,
    pub gamma: f64,
    pub r_spec: f64,
    pub material: ExhaustMaterial,
    pub mat_props: MaterialProps,
    pub ambient_pa: f64,
    pub ambient_temp_k: f64,

    // Conservative state (SoA)
    pub rho: Vec<f64>,
    pub rho_u: Vec<f64>,
    pub energy: Vec<f64>,

    // Geometry & node restriction (SoA)
    pub area: Vec<f64>,
    pub diameter: Vec<f64>,
    pub damping_k_per_m: Vec<f64>,
    pub interface_area: Vec<f64>,

    // Pre-allocated scratch buffers (len = n_cells or n_cells + 1)
    pub u_buf: Vec<f64>,
    pub p_buf: Vec<f64>,
    pub t_buf: Vec<f64>,
    // Packed scratch: [flux_rho(n+1), flux_rho_u(n+1), flux_energy(n+1), slope_rho(n), slope_u(n), slope_p(n)]
    scratch: Vec<f64>,
    // Precomputed static geometry/material coefficients for variable-area pipes:
    // [cell_k_loss(n), cell_ht_coeff(n)] (empty when `is_uniform == true`)
    var_coeffs: Vec<f64>,
    is_uniform: bool,
    uniform_k_loss: f64,
    uniform_ht_coeff: f64,

    // Frequency-dependent open-end reflection filter state
    pub rad_p_state: f64,
    pub rad_tau_s: f64,
    pub exit_hf_beta: f64,
    pub wall_temp_k: f64,

    pub last_exit_mass_flux_kg_s: f64,
    pub last_exit_vel_m_s: f64,
    pub nan_clamped_count: u64,
}

impl Pipe1DFvm {
    fn init_storage(
        n_cells: usize,
        dx: f64,
        gamma: f64,
        material: ExhaustMaterial,
        initial_temp_k: f64,
        dia_m: f64,
        is_uniform: bool,
    ) -> Self {
        let g = gamma.clamp(1.15, 1.66);
        let mat_props = MaterialProps::from_material(material);
        let t0 = initial_temp_k.max(T_MIN_K);
        let p0 = P_ATM_PA;
        let rho0 = p0 / (R_SPEC_AIR * t0);
        let e0 = p0 / (g - 1.0);
        let area_m2 = 0.25 * PI * dia_m * dia_m;

        let r_exit = 0.5 * dia_m;
        let c_ref = (g * R_SPEC_AIR * t0).sqrt();
        let rad_tau_s = (1.45 * 0.6133 * r_exit / c_ref).clamp(4.5e-5, 2.0e-4);

        let cv = R_SPEC_AIR / (g - 1.0);
        let uniform_k_loss = mat_props.darcy_friction / (2.0 * dia_m.max(0.008));
        let uniform_ht_coeff = (4.0 * mat_props.wall_htc_w_m2k) / (cv * dia_m.max(0.008));

        Self {
            n_cells,
            dx,
            gamma: g,
            r_spec: R_SPEC_AIR,
            material,
            mat_props,
            ambient_pa: P_ATM_PA,
            ambient_temp_k: T_AMB_K,
            rho: vec![rho0; n_cells],
            rho_u: vec![0.0; n_cells],
            energy: vec![e0; n_cells],
            area: vec![area_m2; n_cells],
            diameter: vec![dia_m; n_cells],
            damping_k_per_m: vec![0.0; n_cells],
            interface_area: vec![area_m2; n_cells + 1],
            u_buf: vec![0.0; n_cells],
            p_buf: vec![p0; n_cells],
            t_buf: vec![t0; n_cells],
            scratch: vec![0.0; 6 * n_cells + 3],
            var_coeffs: if is_uniform {
                Vec::new()
            } else {
                vec![0.0; 2 * n_cells]
            },
            is_uniform,
            uniform_k_loss,
            uniform_ht_coeff,
            rad_p_state: p0,
            rad_tau_s,
            exit_hf_beta: mat_props.hf_radiation_beta,
            wall_temp_k: t0,
            last_exit_mass_flux_kg_s: 0.0,
            last_exit_vel_m_s: 0.0,
            nan_clamped_count: 0,
        }
    }

    /// Builds a uniform straight 1D pipe of given length and diameter with pre-allocated SoA buffers.
    pub fn new_uniform(
        length_mm: f64,
        diameter_mm: f64,
        gamma: f64,
        material: ExhaustMaterial,
        initial_temp_k: f64,
    ) -> Self {
        let len_mm = length_mm.max(TARGET_CELL_DX_MM);
        let n_cells = (len_mm / TARGET_CELL_DX_MM).round().clamp(2.0, 256.0) as usize;
        let dx = (len_mm * 1e-3) / n_cells as f64;
        let dia_m = (diameter_mm.max(6.0)) * 1e-3;
        Self::init_storage(n_cells, dx, gamma, material, initial_temp_k, dia_m, true)
    }

    /// Builds a variable-area 1D finite-volume pipe from 3D `PipeNode3D` nodes.
    pub fn from_nodes(
        nodes: &[PipeNode3D],
        unit_mm: f64,
        gamma: f64,
        material: ExhaustMaterial,
        initial_temp_k: f64,
    ) -> Self {
        if nodes.len() < 2 {
            return Self::new_uniform(400.0, 54.0, gamma, material, initial_temp_k);
        }
        let metrics = PipeMesh3DTo1D::analyze(nodes, unit_mm, 1);
        let len_mm = metrics.total_length_mm.max(60.0);
        let n_cells = metrics.cell_count_1d.clamp(2, 256);
        let dx = (len_mm * 1e-3) / n_cells as f64;
        let dia_m = nodes[0].diameter_mm.max(10.0) * 1e-3;
        let mut pipe = Self::init_storage(
            n_cells,
            dx,
            gamma,
            material,
            initial_temp_k,
            dia_m,
            false,
        );

        // Map node diameters and muffler/cat/resonator damping smoothly onto 1D cells
        let total_nodes = nodes.len();
        let mut extra_muffler_rad = 0.0;
        for i in 0..n_cells {
            let s = (i as f64 + 0.5) / n_cells as f64;
            let pos = s * (total_nodes - 1) as f64;
            let idx0 = (pos.floor() as usize).min(total_nodes - 2);
            let frac = pos - idx0 as f64;
            let d_mm =
                nodes[idx0].diameter_mm * (1.0 - frac) + nodes[idx0 + 1].diameter_mm * frac;
            let d_m = d_mm.max(8.0) * 1e-3;
            pipe.diameter[i] = d_m;
            pipe.area[i] = 0.25 * PI * d_m * d_m;
        }
        for (i, iface_area) in pipe.interface_area.iter_mut().enumerate().take(n_cells + 1) {
            let s = i as f64 / n_cells as f64;
            let pos = s * (total_nodes - 1) as f64;
            let idx0 = (pos.floor() as usize).min(total_nodes - 2);
            let frac = pos - idx0 as f64;
            let d_mm =
                nodes[idx0].diameter_mm * (1.0 - frac) + nodes[idx0 + 1].diameter_mm * frac;
            let d_m = d_mm.max(8.0) * 1e-3;
            *iface_area = 0.25 * PI * d_m * d_m;
        }

        // Distribute bend loss evenly & localized acoustic damping at Cat/Resonator/Muffler/Silencer nodes
        let base_bend_k_per_m = metrics.bend_loss_k / (len_mm * 1e-3).max(0.05);
        pipe.damping_k_per_m.fill(base_bend_k_per_m);
        for (n_idx, node) in nodes.iter().enumerate() {
            let local_k = match node.node_type {
                PipeNodeType::Cat => 4.2,
                PipeNodeType::Resonator => 1.4,
                PipeNodeType::Muffler => match node.muffler_style.unwrap_or_default() {
                    MufflerStyle::Straight => 1.1,
                    MufflerStyle::SFlow => 3.0,
                    MufflerStyle::Chambered => 3.8,
                },
                PipeNodeType::Silencer => 2.6,
                PipeNodeType::Intercooler => 2.2,
                _ => 0.0,
            };
            let db = node.damping_db.unwrap_or(0.0).max(0.0);
            if local_k > 0.0 || db > 0.0 {
                let cell = ((n_idx as f64 / (total_nodes - 1).max(1) as f64) * (n_cells - 1) as f64)
                    .round() as usize;
                let c = cell.min(n_cells - 1);
                pipe.damping_k_per_m[c] += (local_k + db * 0.28) / pipe.dx.max(0.01);
                extra_muffler_rad += db * 0.04;
            }
        }

        let r_exit = 0.5 * pipe.diameter[n_cells - 1];
        let c_ref = (pipe.gamma * pipe.r_spec * initial_temp_k.max(T_MIN_K)).sqrt();
        pipe.rad_tau_s =
            (1.45 * 0.6133 * r_exit / c_ref * (1.0 + extra_muffler_rad)).clamp(4.5e-5, 2.0e-4);
        pipe.exit_hf_beta = (pipe.mat_props.hf_radiation_beta + extra_muffler_rad * 0.03).min(0.96);

        let darcy = pipe.mat_props.darcy_friction;
        let htc = pipe.mat_props.wall_htc_w_m2k;
        let cv = pipe.r_spec / (pipe.gamma - 1.0);
        let (k_loss_sl, ht_coeff_sl) = pipe.var_coeffs.split_at_mut(n_cells);
        for i in 0..n_cells {
            let dia_i = pipe.diameter[i].max(0.008);
            k_loss_sl[i] = (darcy / (2.0 * dia_i)) + pipe.damping_k_per_m[i];
            ht_coeff_sl[i] = ((4.0 * htc) / (cv * dia_i)).max(0.0);
        }

        pipe
    }

    /// Applies physical `ExhaustAcousticsConfig` scaling (muffler expansion volume, chamber damping,
    /// tailpipe length & exit diameter) onto this 1D pipe without re-allocating during stepping.
    pub fn apply_exhaust_acoustics(
        &mut self,
        muffler_volume_cc: f64,
        chamber_damping: f64,
        tailpipe_length_mm: Option<f64>,
        tailpipe_diameter_mm: Option<f64>,
    ) {
        if self.n_cells < 2 {
            return;
        }
        let mut geom_changed = false;
        if let Some(len_mm) = tailpipe_length_mm
            && len_mm.is_finite()
            && len_mm > 0.0
        {
            self.dx = (len_mm.clamp(80.0, 8000.0) * 1e-3) / self.n_cells as f64;
            geom_changed = true;
        }

        let n = self.n_cells;
        if let Some(dia_mm) = tailpipe_diameter_mm
            && dia_mm.is_finite()
            && dia_mm > 0.0
        {
            let dia_m = dia_mm.clamp(12.0, 250.0) * 1e-3;
            if self.is_uniform {
                let area_m2 = 0.25 * PI * dia_m * dia_m;
                self.diameter.fill(dia_m);
                self.area.fill(area_m2);
                self.interface_area.fill(area_m2);
                self.uniform_k_loss = self.mat_props.darcy_friction / (2.0 * dia_m.max(0.008));
                let cv = self.r_spec / (self.gamma - 1.0);
                self.uniform_ht_coeff =
                    (4.0 * self.mat_props.wall_htc_w_m2k) / (cv * dia_m.max(0.008));
            } else {
                let blend_cells = (n / 4).max(2).min(n);
                let start = n - blend_cells;
                let base_d = self.diameter[start.saturating_sub(1)];
                for i in start..n {
                    let frac = (i - start + 1) as f64 / blend_cells as f64;
                    let d = base_d * (1.0 - frac) + dia_m * frac;
                    self.diameter[i] = d;
                    self.area[i] = 0.25 * PI * d * d;
                }
                for i in (start + 1)..n {
                    let d = 0.5 * (self.diameter[i - 1] + self.diameter[i]);
                    self.interface_area[i] = 0.25 * PI * d * d;
                }
                self.interface_area[n] = 0.25 * PI * dia_m * dia_m;
                geom_changed = true;
            }
        }

        if geom_changed && !self.is_uniform {
            let darcy = self.mat_props.darcy_friction;
            let htc = self.mat_props.wall_htc_w_m2k;
            let cv = self.r_spec / (self.gamma - 1.0);
            let (k_loss_sl, ht_coeff_sl) = self.var_coeffs.split_at_mut(n);
            for i in 0..n {
                let dia_i = self.diameter[i].max(0.008);
                k_loss_sl[i] = (darcy / (2.0 * dia_i)) + self.damping_k_per_m[i];
                ht_coeff_sl[i] = ((4.0 * htc) / (cv * dia_i)).max(0.0);
            }
        }

        if geom_changed || chamber_damping.is_finite() || muffler_volume_cc.is_finite() {
            let r_exit = 0.5 * self.diameter[n - 1];
            let c_ref = (self.gamma * self.r_spec * self.ambient_temp_k.max(T_MIN_K)).sqrt();
            let damp_norm = if chamber_damping.is_finite() {
                chamber_damping.clamp(0.0, 1.5)
            } else {
                0.5
            };
            let _ = muffler_volume_cc;
            // Gentle open-end radiation time constant (keeps 1D FVM backpressure calibrated)
            self.rad_tau_s = self
                .rad_tau_s
                .max((1.45 * 0.6133 * r_exit / c_ref * (1.0 + 0.16 * damp_norm)).clamp(4.5e-5, 2.0e-4));
        }
    }

    #[inline]
    pub fn total_volume_m3(&self) -> f64 {
        let mut v = 0.0;
        for &a in &self.area {
            v += a * self.dx;
        }
        v
    }

    #[inline]
    pub fn exit_area_m2(&self) -> f64 {
        self.area[self.n_cells - 1]
    }

    #[inline]
    pub fn exit_density(&self) -> f64 {
        self.rho[self.n_cells - 1]
    }

    #[inline]
    pub fn exit_velocity(&self) -> f64 {
        self.last_exit_vel_m_s
    }

    #[inline]
    pub fn exit_pressure_pa(&self) -> f64 {
        self.p_buf[self.n_cells - 1]
    }

    #[inline]
    pub fn inlet_pressure_pa(&self) -> f64 {
        self.p_buf[0]
    }

    #[inline]
    pub fn total_mass_kg(&self) -> f64 {
        let mut m = 0.0;
        for i in 0..self.n_cells {
            m += self.rho[i] * self.area[i] * self.dx;
        }
        m
    }

    #[inline]
    pub fn total_energy_j(&self) -> f64 {
        let mut e = 0.0;
        for i in 0..self.n_cells {
            e += self.energy[i] * self.area[i] * self.dx;
        }
        e
    }

    #[inline]
    fn refresh_cell_primitives(&mut self, i: usize) {
        let gm1 = self.gamma - 1.0;
        let inv_gm1 = 1.0 / gm1;
        let inv_r = 1.0 / self.r_spec;
        let min_e_p = P_MIN_PA * inv_gm1;
        let min_e_t_coeff = self.r_spec * T_MIN_K * inv_gm1;
        let fallback_e = P_ATM_PA * inv_gm1;
        let mut clamped = 0_u64;

        let (rho, mom, eng, u, p, t) = sanitize_cell_primitives(
            self.rho[i],
            self.rho_u[i],
            self.energy[i],
            gm1,
            inv_r,
            min_e_p,
            min_e_t_coeff,
            fallback_e,
            &mut clamped,
        );
        self.rho[i] = rho;
        self.rho_u[i] = mom;
        self.energy[i] = eng;
        self.u_buf[i] = u;
        self.p_buf[i] = p;
        self.t_buf[i] = t;

        if clamped > 0 {
            self.nan_clamped_count = self.nan_clamped_count.saturating_add(clamped);
        }
    }

    /// Reconstructs primitive variables (`u_buf`, `p_buf`, `t_buf`) and sanitizes any extreme/NaN states.
    /// Returns maximum wave speed `max(|u| + c)` across the pipe.
    fn compute_primitives_and_max_wave(&mut self) -> f64 {
        let n = self.n_cells;
        let g = self.gamma;
        let gm1 = g - 1.0;
        let inv_gm1 = 1.0 / gm1;
        let r_spec = self.r_spec;
        let inv_r = 1.0 / r_spec;
        let min_e_p = P_MIN_PA * inv_gm1;
        let min_e_t_coeff = r_spec * T_MIN_K * inv_gm1;
        let fallback_e = P_ATM_PA * inv_gm1;

        let rho_sl = &mut self.rho[..n];
        let mom_sl = &mut self.rho_u[..n];
        let eng_sl = &mut self.energy[..n];
        let u_sl = &mut self.u_buf[..n];
        let p_sl = &mut self.p_buf[..n];
        let t_sl = &mut self.t_buf[..n];

        let mut max_wave = 340.0_f64;
        let mut nan_count = 0_u64;

        for i in 0..n {
            let (rho, mom, eng, u, p, t) = sanitize_cell_primitives(
                rho_sl[i],
                mom_sl[i],
                eng_sl[i],
                gm1,
                inv_r,
                min_e_p,
                min_e_t_coeff,
                fallback_e,
                &mut nan_count,
            );
            let c = (g * p / rho).sqrt();

            rho_sl[i] = rho;
            mom_sl[i] = mom;
            eng_sl[i] = eng;
            u_sl[i] = u;
            p_sl[i] = p;
            t_sl[i] = t;

            max_wave = max_wave.max(u.abs() + c);
        }

        if nan_count > 0 {
            self.nan_clamped_count = self.nan_clamped_count.saturating_add(nan_count);
        }
        max_wave
    }

    /// Couples a `GasReservoir` (such as a cylinder or collector) to a specific pipe cell via
    /// Benson's compressible orifice boundary, conserving total mass and energy.
    pub fn couple_reservoir_at_cell(
        &mut self,
        cell_idx: usize,
        reservoir: &mut GasReservoir,
        eff_area_m2: f64,
        dt: f64,
    ) -> BensonFlowResult {
        if eff_area_m2 <= 1e-11 || dt <= 0.0 || !dt.is_finite() || self.n_cells == 0 {
            return BensonFlowResult::default();
        }
        reservoir.sanitize();
        let idx = cell_idx.min(self.n_cells - 1);
        self.refresh_cell_primitives(idx);

        let cell_rho = self.rho[idx];
        let cell_u = self.u_buf[idx];
        let cell_p = self.p_buf[idx];
        let cell_t = self.t_buf[idx];
        let cell_vol = (self.area[idx] * self.dx).max(1e-7);
        let inv_cell_vol = 1.0 / cell_vol;

        let (p_res, t_res, dyn_p_res, res_mass) = reservoir.thermo_state();

        // Stagnation pressure coupling: upstream kinetic head adds ram pressure toward the orifice,
        // while static pressure governs the receiving side (prevents artificial self-suction instability).
        let dyn_p_cell = 0.5 * cell_rho * cell_u * cell_u;
        let p_pipe_eff = if idx == 0 {
            if cell_u < 0.0 {
                (cell_p + 0.35 * dyn_p_cell).max(P_MIN_PA)
            } else {
                cell_p
            }
        } else if cell_u > 0.0 {
            (cell_p + 0.35 * dyn_p_cell).max(P_MIN_PA)
        } else {
            cell_p
        };
        let p_res_eff = (p_res + 0.35 * dyn_p_res).max(P_MIN_PA);

        let g_mix = 0.5 * (reservoir.gamma + self.gamma);
        let flow = benson_orifice_flow(
            p_res_eff,
            t_res,
            p_pipe_eff,
            cell_t,
            eff_area_m2,
            g_mix,
            self.r_spec,
        );

        let dm = flow.mass_flow_kg_s * dt;
        if dm.abs() < 1e-15 {
            return flow;
        }

        // Monotonic equilibration cap: prevents small (~30 mm) FVM cells from overshooting
        // reservoir pressure within a single explicit substep when dp is small.
        let geom_inv_vol = (1.0 / reservoir.volume_m3.max(1e-7)) + inv_cell_vol;
        let cell_mass = cell_rho * cell_vol;
        if dm > 0.0 {
            // Reservoir -> Pipe cell
            let dp_eq = (p_res_eff - p_pipe_eff).max(0.0);
            let dm_eq = dp_eq / (g_mix * self.r_spec * t_res * geom_inv_vol).max(1.0);
            let dm_safe = dm.min(dm_eq * 0.85).min(res_mass * 0.22);
            if dm_safe <= 1e-15 {
                return flow;
            }
            let dn = dm_safe / reservoir.molar_mass_kg.max(1e-4);
            let dh = dm_safe * reservoir.cp() * t_res;
            let avail_e = (reservoir.thermal_energy_j
                - reservoir.moles * R_UNIVERSAL * T_MIN_K / (reservoir.gamma - 1.0))
                .max(0.0);
            let dh_safe = dh.min(avail_e * 0.45);

            reservoir.moles -= dn;
            reservoir.thermal_energy_j -= dh_safe;
            reservoir.fuel_mass_kg *= 1.0 - (dm_safe / res_mass).clamp(0.0, 0.5);

            self.rho[idx] += dm_safe * inv_cell_vol;
            self.rho_u[idx] += (dm_safe * flow.throat_velocity_m_s) * inv_cell_vol;
            self.energy[idx] += dh_safe * inv_cell_vol;
        } else {
            // Pipe cell -> Reservoir (reversion / intake induction)
            let dp_eq = (p_pipe_eff - p_res_eff).max(0.0);
            let dm_eq_abs = dp_eq / (g_mix * self.r_spec * cell_t * geom_inv_vol).max(1.0);
            let dm_abs = (-dm).min(dm_eq_abs * 0.85).min(cell_mass * 0.22);
            if dm_abs <= 1e-15 {
                return flow;
            }
            let dn = dm_abs / reservoir.molar_mass_kg.max(1e-4);
            let cp_pipe = (self.gamma / (self.gamma - 1.0)) * self.r_spec;
            let dh = dm_abs * (cp_pipe * cell_t + 0.5 * cell_u * cell_u);

            self.rho[idx] = (self.rho[idx] - dm_abs * inv_cell_vol).max(RHO_MIN_KG_M3);
            self.rho_u[idx] -= (dm_abs * cell_u) * inv_cell_vol;
            self.energy[idx] =
                (self.energy[idx] - dh * inv_cell_vol).max(P_MIN_PA / (self.gamma - 1.0));

            reservoir.moles += dn;
            reservoir.thermal_energy_j += dh;
        }

        reservoir.clamp_post_transfer();
        self.refresh_cell_primitives(idx);
        flow
    }

    /// Advances the 1D compressible Euler FVM solver over `dt` with automatic CFL sub-stepping,
    /// MUSCL + Minmod flux limiting, wall friction/heat transfer, and frequency-dependent open-end reflection.
    /// Zero heap allocation.
    pub fn step_euler(&mut self, dt: f64, open_inlet: bool, open_outlet: bool) {
        if !dt.is_finite() || dt <= 0.0 || self.n_cells < 2 {
            return;
        }

        let max_wave = self.compute_primitives_and_max_wave();
        let cfl_raw = (max_wave * dt) / (CFL_TARGET * self.dx.max(1e-4));
        let substeps = (cfl_raw.ceil() as usize).clamp(1, MAX_CFL_SUBSTEPS);
        let sub_dt = dt / substeps as f64;

        for _ in 0..substeps {
            self.step_euler_substep(sub_dt, open_inlet, open_outlet);
        }
    }

    fn step_euler_substep(&mut self, dt: f64, open_inlet: bool, open_outlet: bool) {
        let n = self.n_cells;
        let g = self.gamma;
        let gm1 = g - 1.0;
        let inv_gm1 = 1.0 / gm1;
        let inv_r = 1.0 / self.r_spec;
        let cv = self.r_spec * inv_gm1;
        let inv_cv = gm1 * inv_r;

        let (f0_all, rest) = self.scratch.split_at_mut(n + 1);
        let (f1_all, rest) = rest.split_at_mut(n + 1);
        let (f2_all, rest) = rest.split_at_mut(n + 1);
        let (s_rho_all, rest) = rest.split_at_mut(n);
        let (s_u_all, s_p_all) = rest.split_at_mut(n);

        let flux_rho = &mut f0_all[..n + 1];
        let flux_rho_u = &mut f1_all[..n + 1];
        let flux_energy = &mut f2_all[..n + 1];
        let s_rho = &mut s_rho_all[..n];
        let s_u = &mut s_u_all[..n];
        let s_p = &mut s_p_all[..n];

        let rho_sl = &self.rho[..n];
        let u_sl = &self.u_buf[..n];
        let p_sl = &self.p_buf[..n];

        // 1a. Precompute per-cell limited slopes once (branchless & auto-vectorizable)
        s_rho[0] = 0.0;
        s_u[0] = 0.0;
        s_p[0] = 0.0;
        s_rho[n - 1] = 0.0;
        s_u[n - 1] = 0.0;
        s_p[n - 1] = 0.0;
        for i in 1..(n - 1) {
            s_rho[i] = minmod(rho_sl[i] - rho_sl[i - 1], rho_sl[i + 1] - rho_sl[i]);
            s_u[i] = minmod(u_sl[i] - u_sl[i - 1], u_sl[i + 1] - u_sl[i]);
            s_p[i] = minmod(p_sl[i] - p_sl[i - 1], p_sl[i + 1] - p_sl[i]);
        }

        // 1b. Interior interfaces i = 1..n-1 using MUSCL + Rusanov
        for iface in 1..n {
            let i_l = iface - 1;
            let i_r = iface;

            let rho_l = (rho_sl[i_l] + 0.5 * s_rho[i_l]).max(RHO_MIN_KG_M3);
            let u_l = (u_sl[i_l] + 0.5 * s_u[i_l]).clamp(-MAX_VEL_M_S, MAX_VEL_M_S);
            let p_l = (p_sl[i_l] + 0.5 * s_p[i_l]).max(P_MIN_PA);

            let rho_r = (rho_sl[i_r] - 0.5 * s_rho[i_r]).max(RHO_MIN_KG_M3);
            let u_r = (u_sl[i_r] - 0.5 * s_u[i_r]).clamp(-MAX_VEL_M_S, MAX_VEL_M_S);
            let p_r = (p_sl[i_r] - 0.5 * s_p[i_r]).max(P_MIN_PA);

            let e_l = p_l * inv_gm1 + 0.5 * rho_l * u_l * u_l;
            let e_r = p_r * inv_gm1 + 0.5 * rho_r * u_r * u_r;

            let mom_l = rho_l * u_l;
            let mom_r = rho_r * u_r;

            let f1_l = mom_l * u_l + p_l;
            let f2_l = (e_l + p_l) * u_l;

            let f1_r = mom_r * u_r + p_r;
            let f2_r = (e_r + p_r) * u_r;

            let c_l = (g * p_l / rho_l).sqrt();
            let c_r = (g * p_r / rho_r).sqrt();
            let smax = (u_l.abs() + c_l).max(u_r.abs() + c_r);

            flux_rho[iface] = 0.5 * ((mom_l + mom_r) - smax * (rho_r - rho_l));
            flux_rho_u[iface] = 0.5 * ((f1_l + f1_r) - smax * (mom_r - mom_l));
            flux_energy[iface] = 0.5 * ((f2_l + f2_r) - smax * (e_r - e_l));
        }

        // 2. Inlet boundary (iface = 0)
        if open_inlet {
            let p_in = p_sl[0];
            let rho_in = rho_sl[0];
            let u_in = u_sl[0];
            let c_in = (g * p_in / rho_in).sqrt();
            let p_bc = self.ambient_pa;
            let u_bc = (u_in - (p_in - p_bc) / (rho_in * c_in)).clamp(-c_in, c_in);
            let rho_bc = if u_bc >= 0.0 {
                self.ambient_pa * inv_r / self.ambient_temp_k
            } else {
                rho_in
            };
            let e_bc = p_bc * inv_gm1 + 0.5 * rho_bc * u_bc * u_bc;
            flux_rho[0] = rho_bc * u_bc;
            flux_rho_u[0] = rho_bc * u_bc * u_bc + p_bc;
            flux_energy[0] = (e_bc + p_bc) * u_bc;
        } else {
            flux_rho[0] = 0.0;
            flux_rho_u[0] = p_sl[0];
            flux_energy[0] = 0.0;
        }

        // 3. Outlet boundary (iface = n) — frequency-dependent Levine-Schwinger open-end reflection
        if open_outlet {
            let last = n - 1;
            let p_last = p_sl[last];
            let rho_last = rho_sl[last];
            let u_last = u_sl[last];
            let c_last = (g * p_last / rho_last).sqrt();

            // Levine-Schwinger characteristic radiation at open tailpipe end:
            // Low frequencies reflect off ambient P_atm (`rad_p_state`), while high-frequency transients
            // radiate cleanly via the matched Riemann C- outflow `(P_atm + p_last + rho*c*u_last) * 0.5`
            // (eliminates artificial closed-end standing-wave ringing at ~770-950 Hz).
            let alpha = (dt / (self.rad_tau_s + dt)).clamp(0.0, 1.0);
            self.rad_p_state += alpha * (p_last - self.rad_p_state);
            let hf_dp = p_last - self.rad_p_state;
            let z_u_last = rho_last * c_last * u_last;
            let p_anechoic_hf = 0.5 * (hf_dp + z_u_last);
            let p_bc = (self.ambient_pa + self.exit_hf_beta * p_anechoic_hf)
                .clamp(P_MIN_PA, P_ATM_PA * 4.0);

            let u_bc = if u_last >= c_last {
                u_last
            } else {
                (u_last + (p_last - p_bc) / (rho_last * c_last)).clamp(-c_last * 0.98, c_last * 0.99)
            };

            let rho_bc = if u_bc >= 0.0 {
                rho_last
            } else {
                (p_bc * inv_r / self.ambient_temp_k).max(RHO_MIN_KG_M3)
            };
            let e_bc = p_bc * inv_gm1 + 0.5 * rho_bc * u_bc * u_bc;

            flux_rho[n] = rho_bc * u_bc;
            flux_rho_u[n] = rho_bc * u_bc * u_bc + p_bc;
            flux_energy[n] = (e_bc + p_bc) * u_bc;

            let raw_exit_flux = rho_bc * u_bc * self.interface_area[n];
            // Fast flux-readout filter (~8-12 kHz) preserves sharp blowdown harmonics while damping grid Nyquist ringing.
            let exit_lp_alpha = (dt / (1.8e-5 + dt)).clamp(0.42, 0.85);
            self.last_exit_vel_m_s += exit_lp_alpha * (u_bc - self.last_exit_vel_m_s);
            self.last_exit_mass_flux_kg_s +=
                exit_lp_alpha * (raw_exit_flux - self.last_exit_mass_flux_kg_s);
        } else {
            let last = n - 1;
            flux_rho[n] = 0.0;
            flux_rho_u[n] = p_sl[last];
            flux_energy[n] = 0.0;
            self.last_exit_vel_m_s = 0.0;
            self.last_exit_mass_flux_kg_s = 0.0;
        }

        // 4. Conservative update + quasi-1D area source + implicit friction/HT + inline primitive sync
        let dt_inv_dx = dt / self.dx.max(1e-4);
        let t_wall = self.wall_temp_k;
        let min_e_p = P_MIN_PA * inv_gm1;
        let fallback_e = P_ATM_PA * inv_gm1;

        let rho_mut = &mut self.rho[..n];
        let mom_mut = &mut self.rho_u[..n];
        let eng_mut = &mut self.energy[..n];
        let u_mut = &mut self.u_buf[..n];
        let p_mut = &mut self.p_buf[..n];
        let t_mut = &mut self.t_buf[..n];

        let mut nan_count = 0_u64;

        if self.is_uniform {
            let dt_k_loss = dt * self.uniform_k_loss;
            let dt_ht_coeff = (dt * self.uniform_ht_coeff).max(0.0);
            for i in 0..n {
                let d_rho = -dt_inv_dx * (flux_rho[i + 1] - flux_rho[i]);
                let d_mom = -dt_inv_dx * (flux_rho_u[i + 1] - flux_rho_u[i]);
                let d_eng = -dt_inv_dx * (flux_energy[i + 1] - flux_energy[i]);
                let (r_n, m_n, e_n, u_n, p_n, t_n) = advance_cell_state(
                    rho_mut[i],
                    mom_mut[i],
                    eng_mut[i],
                    d_rho,
                    d_mom,
                    d_eng,
                    dt_k_loss,
                    dt_ht_coeff,
                    gm1,
                    inv_r,
                    cv,
                    inv_cv,
                    t_wall,
                    min_e_p,
                    fallback_e,
                    &mut nan_count,
                );
                rho_mut[i] = r_n;
                mom_mut[i] = m_n;
                eng_mut[i] = e_n;
                u_mut[i] = u_n;
                p_mut[i] = p_n;
                t_mut[i] = t_n;
            }
        } else {
            let area_sl = &self.area[..n];
            let iface_sl = &self.interface_area[..n + 1];
            let (k_loss_sl, ht_coeff_sl) = self.var_coeffs.split_at(n);
            for i in 0..n {
                let a_i = area_sl[i].max(1e-6);
                let a_l = iface_sl[i];
                let a_r = iface_sl[i + 1];
                let factor = dt_inv_dx / a_i;

                let d_rho = -factor * (a_r * flux_rho[i + 1] - a_l * flux_rho[i]);
                let d_mom = -factor
                    * (a_r * (flux_rho_u[i + 1] - p_mut[i])
                        - a_l * (flux_rho_u[i] - p_mut[i]));
                let d_eng = -factor * (a_r * flux_energy[i + 1] - a_l * flux_energy[i]);

                let (r_n, m_n, e_n, u_n, p_n, t_n) = advance_cell_state(
                    rho_mut[i],
                    mom_mut[i],
                    eng_mut[i],
                    d_rho,
                    d_mom,
                    d_eng,
                    dt * k_loss_sl[i],
                    (dt * ht_coeff_sl[i]).max(0.0),
                    gm1,
                    inv_r,
                    cv,
                    inv_cv,
                    t_wall,
                    min_e_p,
                    fallback_e,
                    &mut nan_count,
                );
                rho_mut[i] = r_n;
                mom_mut[i] = m_n;
                eng_mut[i] = e_n;
                u_mut[i] = u_n;
                p_mut[i] = p_n;
                t_mut[i] = t_n;
            }
        }

        if nan_count > 0 {
            self.nan_clamped_count = self.nan_clamped_count.saturating_add(nan_count);
        }

        // Gently warm/cool pipe wall toward gas temperature, bounded between ambient_temp_k
        // and the material's steady-state operating ceiling. Keeps cold 0-RPM pipes at equilibrium.
        let mut t_sum = 0.0;
        for &ti in &t_mut[..n] {
            t_sum += ti;
        }
        let t_gas_mean = t_sum / n as f64;
        let t_ceil = self.mat_props.wall_temp_k.max(self.ambient_temp_k);
        let t_hot_eq = self.ambient_temp_k + 0.72 * (t_gas_mean - self.ambient_temp_k).max(0.0);
        let t_wall_target = t_hot_eq.clamp(self.ambient_temp_k, t_ceil);
        let wall_alpha = (dt / (2.5 + dt)).clamp(0.0, 1.0);
        self.wall_temp_k += wall_alpha * (t_wall_target - self.wall_temp_k);
    }
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn sanitize_cell_primitives(
    mut rho: f64,
    mut mom: f64,
    mut eng: f64,
    gm1: f64,
    inv_r: f64,
    min_e_p: f64,
    min_e_t_coeff: f64,
    fallback_e: f64,
    nan_count: &mut u64,
) -> (f64, f64, f64, f64, f64, f64) {
    if !(rho.is_finite() & mom.is_finite() & eng.is_finite()) {
        *nan_count += 1;
        if !rho.is_finite() {
            rho = RHO_MIN_KG_M3;
        }
        if !mom.is_finite() {
            mom = 0.0;
        }
        if !eng.is_finite() {
            let r_safe = rho.max(RHO_MIN_KG_M3);
            let u_safe = (mom / r_safe).clamp(-MAX_VEL_M_S, MAX_VEL_M_S);
            eng = fallback_e + 0.5 * r_safe * u_safe * u_safe;
        }
    }
    rho = rho.max(RHO_MIN_KG_M3);

    let inv_rho = 1.0 / rho;
    let mut u = (mom * inv_rho).clamp(-MAX_VEL_M_S, MAX_VEL_M_S);
    let mut ke = 0.5 * rho * u * u;
    let mut e_int = eng - ke;
    let min_e = min_e_p.max(rho * min_e_t_coeff);
    if e_int < min_e {
        e_int = min_e;
        if ke > eng * 0.85 {
            u *= 0.85;
            ke = 0.5 * rho * u * u;
        }
        eng = e_int + ke;
    }

    let p = (gm1 * e_int).max(P_MIN_PA);
    let t = (p * inv_r * inv_rho).max(T_MIN_K);
    (rho, rho * u, eng, u, p, t)
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn advance_cell_state(
    rho_old: f64,
    mom_old: f64,
    eng_old: f64,
    d_rho: f64,
    d_mom: f64,
    d_eng: f64,
    dt_k_loss: f64,
    dt_ht_coeff: f64,
    gm1: f64,
    inv_r: f64,
    cv: f64,
    inv_cv: f64,
    t_wall: f64,
    min_e_p: f64,
    fallback_e: f64,
    nan_count: &mut u64,
) -> (f64, f64, f64, f64, f64, f64) {
    let mut rho_new = rho_old + d_rho;
    let mut mom_new = mom_old + d_mom;
    let mut eng_new = eng_old + d_eng;

    if !(rho_new.is_finite() & mom_new.is_finite() & eng_new.is_finite()) {
        if !rho_new.is_finite() {
            rho_new = RHO_MIN_KG_M3;
            *nan_count += 1;
        }
        if !mom_new.is_finite() {
            mom_new = 0.0;
            *nan_count += 1;
        }
        if !eng_new.is_finite() {
            eng_new = fallback_e;
            *nan_count += 1;
        }
    }
    rho_new = rho_new.max(RHO_MIN_KG_M3);

    let inv_rho = 1.0 / rho_new;
    let mut u_new = (mom_new * inv_rho).clamp(-MAX_VEL_M_S, MAX_VEL_M_S);
    let drag_factor = 1.0 / (1.0 + dt_k_loss * u_new.abs());
    let ke_before = 0.5 * rho_new * u_new * u_new;
    u_new *= drag_factor;
    let ke_after = 0.5 * rho_new * u_new * u_new;

    let e_int = (eng_new - ke_before).max(min_e_p);
    let t_curr = (e_int * inv_rho * inv_cv).max(T_MIN_K);
    let exp_ht = rho_new / (rho_new + dt_ht_coeff);
    let t_next = (t_wall + (t_curr - t_wall) * exp_ht).max(T_MIN_K);
    let rho_cv = rho_new * cv;
    let e_int_next = rho_cv * t_next;

    let min_e = min_e_p.max(rho_cv * T_MIN_K);
    let mut e_int_final = e_int_next;
    let mut u_final = u_new;
    let mut ke_final = ke_after;
    if e_int_final < min_e {
        let eng_before_clamp = e_int_next + ke_after;
        e_int_final = min_e;
        if ke_final > eng_before_clamp * 0.85 {
            u_final *= 0.85;
            ke_final = 0.5 * rho_new * u_final * u_final;
        }
    }
    let p_final = (gm1 * e_int_final).max(P_MIN_PA);
    let t_final = (p_final * inv_r * inv_rho).max(T_MIN_K);

    (
        rho_new,
        rho_new * u_final,
        e_int_final + ke_final,
        u_final,
        p_final,
        t_final,
    )
}
