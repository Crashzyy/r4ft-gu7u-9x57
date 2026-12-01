use super::gas_reservoir::{
    benson_orifice_flow, exchange_reservoirs_conservative, GasReservoir, P_ATM_PA, P_MIN_PA,
    RHO_MIN_KG_M3, R_SPEC_AIR, T_AMB_K, T_MIN_K,
};
use super::pipe_1d::Pipe1DFvm;
use super::pipe_mesh::PipeMesh3DTo1D;
use crate::schema::{
    EngineConfig, EngineLayout, ExhaustMaterial, ExhaustTopology, HeaderStyle, InductionType,
    MufflerStyle, PipeNode3D, PipeNodeType, VehicleType,
};
use crate::types::MAX_CYLS;
use std::f64::consts::PI;

const EXHAUST_GAMMA: f64 = 1.35;
const DEFAULT_EXHAUST_TEMP_K: f64 = T_AMB_K;

#[derive(Debug, Clone)]
pub struct ExhaustExitStats {
    pub total_mass_flux_kg_s: f64,
    pub total_exit_area_m2: f64,
    pub peak_exit_vel_m_s: f64,
    pub peak_valve_vel_m_s: f64,
    pub turbine_mass_flow_kg_s: f64,
    pub turbine_inlet_temp_k: f64,
    pub turbine_inlet_pressure_pa: f64,
}

impl Default for ExhaustExitStats {
    fn default() -> Self {
        Self {
            total_mass_flux_kg_s: 0.0,
            total_exit_area_m2: 0.0,
            peak_exit_vel_m_s: 0.0,
            peak_valve_vel_m_s: 0.0,
            turbine_mass_flow_kg_s: 0.0,
            turbine_inlet_temp_k: T_AMB_K,
            turbine_inlet_pressure_pa: P_ATM_PA,
        }
    }
}

/// Complete 1D compressible exhaust network supporting all 7 `ExhaustTopology` modes,
/// 4 `HeaderStyle` modes (including UEL unequal delays), H/X junctions, and multi-core `rayon`
/// execution with zero heap allocation in `step_substep`.
#[derive(Debug, Clone)]
pub struct ExhaustNetwork {
    pub topology: ExhaustTopology,
    pub header_style: HeaderStyle,
    pub material: ExhaustMaterial,
    pub cyl_count: usize,
    pub cyl_bank_assign: [usize; MAX_CYLS], // 0 or 1 for dual exhaust splitting
    pub primary_runner_lengths_mm: [f64; MAX_CYLS],

    pub primary_runners: Vec<Pipe1DFvm>,
    pub collectors: [GasReservoir; 2],
    pub tri_y_secondaries: [GasReservoir; 4],
    pub x_junction: GasReservoir,
    pub tailpipes: Vec<Pipe1DFvm>,

    pub collector_outlet_area_m2: f64,
    pub turbine_backpressure_pa: f64,
    pub turbine_flow_lp_kg_s: f64,
    pub muffler_volume_cc: f64,
    pub chamber_damping: f64,
    pub muffler_cutoff_hz: f64,
    pub last_stats: ExhaustExitStats,
    pub cyl_exhaust_pulse_pa: [f32; MAX_CYLS],
}

impl ExhaustNetwork {
    pub fn from_config(config: &EngineConfig) -> Self {
        let cyl_count = config.total_cylinders().clamp(1, MAX_CYLS);
        let topology = config.exhaust_topology;
        let header_style = config.header_style;
        let material = config.exhaust_material;

        // Assign each cylinder to bank 0 or 1 for TrueDual / HPipe / XPipe / UEL
        let mut cyl_bank_assign = [0usize; MAX_CYLS];
        if config.banks.len() >= 2 {
            let mut idx = 0usize;
            for (b_i, bank) in config.banks.iter().enumerate() {
                for _ in 0..bank.cyls.max(1) {
                    if idx >= cyl_count {
                        break;
                    }
                    cyl_bank_assign[idx] = b_i % 2;
                    idx += 1;
                }
            }
        } else {
            for (i, slot) in cyl_bank_assign.iter_mut().enumerate().take(cyl_count) {
                *slot = i % 2;
            }
        }

        let avg_bore_mm = if config.banks.is_empty() {
            86.0
        } else {
            let sum: f64 = config
                .banks
                .iter()
                .map(|b| b.bore_mm.max(20.0) * b.cyls.max(1) as f64)
                .sum();
            sum / cyl_count as f64
        };
        let primary_dia_mm = (avg_bore_mm * 0.48).clamp(24.0, 65.0);

        let mut primary_runner_lengths_mm = [450.0; MAX_CYLS];
        for (i, len) in primary_runner_lengths_mm.iter_mut().enumerate().take(cyl_count) {
            *len = match header_style {
                HeaderStyle::Log => 120.0 + (i % 4) as f64 * 35.0,
                HeaderStyle::Equal => 450.0,
                HeaderStyle::Uel => {
                    // Unequal Length Header: e.g. Bank 0 short ~360 mm vs Bank 1 long ~740 mm (Boxer rumble)
                    if cyl_bank_assign[i] == 0 {
                        360.0 + (i % 2) as f64 * 25.0
                    } else {
                        740.0 + (i % 2) as f64 * 30.0
                    }
                }
                HeaderStyle::TriY => 540.0,
            };
        }

        let mut primary_runners = Vec::new();
        if topology != ExhaustTopology::None {
            let runner_len_override = if topology == ExhaustTopology::Zoomies {
                Some(620.0)
            } else {
                None
            };
            primary_runners.reserve_exact(cyl_count);
            for &base_len in primary_runner_lengths_mm.iter().take(cyl_count) {
                let len = runner_len_override.unwrap_or(base_len);
                primary_runners.push(Pipe1DFvm::new_uniform(
                    len,
                    primary_dia_mm,
                    EXHAUST_GAMMA,
                    material,
                    DEFAULT_EXHAUST_TEMP_K,
                ));
            }
        }

        let default_exh_nodes = default_exhaust_nodes(topology, primary_dia_mm);
        let nodes = if config.exhaust_nodes.len() >= 2 {
            &config.exhaust_nodes[..]
        } else {
            &default_exh_nodes[..]
        };

        let derived = config.auto_physics();
        let disp_cc = derived.disp_cc;
        let parallel_pipes = if matches!(
            topology,
            ExhaustTopology::TrueDual | ExhaustTopology::HPipe | ExhaustTopology::XPipe
        ) {
            2
        } else {
            1
        };
        let mesh_metrics = PipeMesh3DTo1D::analyze(nodes, 400.0, parallel_pipes);

        let mut sum_db = 0.0_f64;
        let mut has_chambered = false;
        let mut has_muffler_node = false;
        for node in nodes {
            let default_db = match node.node_type {
                PipeNodeType::Cat => 3.5,
                PipeNodeType::Resonator => 2.5,
                PipeNodeType::Muffler => {
                    has_muffler_node = true;
                    match node.muffler_style.unwrap_or_default() {
                        MufflerStyle::Chambered => {
                            has_chambered = true;
                            10.0
                        }
                        MufflerStyle::SFlow => {
                            has_chambered = true;
                            9.0
                        }
                        MufflerStyle::Straight => 6.0,
                    }
                }
                PipeNodeType::Silencer => {
                    has_muffler_node = true;
                    8.0
                }
                _ => 0.0,
            };
            if matches!(
                node.muffler_style,
                Some(MufflerStyle::Chambered) | Some(MufflerStyle::SFlow)
            ) {
                has_chambered = true;
            }
            sum_db += node.damping_db.unwrap_or(default_db).max(0.0);
        }

        let is_turbo = matches!(
            config.induction.induction_type,
            InductionType::Turbo | InductionType::TwinTurbo | InductionType::Twincharged
        );
        let inferred_damping = match topology {
            ExhaustTopology::None | ExhaustTopology::Zoomies => 0.08,
            ExhaustTopology::OpenDownpipe => (0.20 + sum_db * 0.02).clamp(0.18, 0.48),
            _ => {
                let mut d = if sum_db > 0.0 {
                    (sum_db / 16.0).clamp(0.25, 0.95)
                } else if has_muffler_node {
                    0.62
                } else {
                    0.35
                };
                if has_chambered {
                    d *= 1.12;
                }
                if is_turbo {
                    d += 0.12;
                }
                if config.layout == EngineLayout::Rotary {
                    d *= 0.52;
                }
                d.clamp(0.12, 1.05)
            }
        };
        let chamber_damping = config
            .exhaust_acoustics
            .and_then(|ea| ea.chamber_damping)
            .filter(|v| v.is_finite() && *v >= 0.0)
            .unwrap_or(inferred_damping)
            .clamp(0.0, 1.5);

        let style_vol_mult = if has_chambered { 1.32 } else { 0.88 };
        let inferred_vol_cc = match topology {
            ExhaustTopology::None | ExhaustTopology::Zoomies => 150.0,
            ExhaustTopology::OpenDownpipe => (disp_cc * 0.55).clamp(300.0, 3500.0),
            _ => {
                let raw = if disp_cc < 700.0 || config.vehicle.vehicle_type == VehicleType::Motor {
                    (1200.0 + disp_cc * 1.8) * style_vol_mult
                } else {
                    disp_cc * 3.0 * style_vol_mult
                };
                if config.layout == EngineLayout::Rotary {
                    (raw * 0.58).clamp(700.0, 14_000.0)
                } else {
                    raw.clamp(800.0, 24_000.0)
                }
            }
        };
        let muffler_volume_cc = config
            .exhaust_acoustics
            .and_then(|ea| ea.muffler_volume_cc)
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(inferred_vol_cc)
            .clamp(50.0, 100_000.0);

        let ea_len_mm = config
            .exhaust_acoustics
            .and_then(|ea| ea.tailpipe_length_mm)
            .filter(|v| v.is_finite() && *v > 0.0);
        let ea_dia_mm = config
            .exhaust_acoustics
            .and_then(|ea| ea.tailpipe_diameter_mm)
            .filter(|v| v.is_finite() && *v > 0.0);

        let mut tailpipes = Vec::new();
        match topology {
            ExhaustTopology::None | ExhaustTopology::Zoomies => {}
            ExhaustTopology::SingleMerge => {
                let mut tail = Pipe1DFvm::from_nodes(
                    nodes,
                    400.0,
                    EXHAUST_GAMMA,
                    material,
                    DEFAULT_EXHAUST_TEMP_K,
                );
                tail.apply_exhaust_acoustics(muffler_volume_cc, chamber_damping, ea_len_mm, ea_dia_mm);
                tailpipes.push(tail);
            }
            ExhaustTopology::OpenDownpipe => {
                let downpipe_dia = (primary_dia_mm * 1.45).clamp(48.0, 95.0);
                let mut tail = Pipe1DFvm::new_uniform(
                    580.0,
                    downpipe_dia,
                    EXHAUST_GAMMA,
                    material,
                    DEFAULT_EXHAUST_TEMP_K,
                );
                tail.apply_exhaust_acoustics(muffler_volume_cc, chamber_damping, ea_len_mm, ea_dia_mm);
                tailpipes.push(tail);
            }
            ExhaustTopology::TrueDual | ExhaustTopology::HPipe | ExhaustTopology::XPipe => {
                tailpipes.reserve_exact(2);
                for _ in 0..2 {
                    let mut tail = Pipe1DFvm::from_nodes(
                        nodes,
                        400.0,
                        EXHAUST_GAMMA,
                        material,
                        DEFAULT_EXHAUST_TEMP_K,
                    );
                    tail.apply_exhaust_acoustics(
                        muffler_volume_cc * 0.5,
                        chamber_damping,
                        ea_len_mm,
                        ea_dia_mm,
                    );
                    tailpipes.push(tail);
                }
            }
        }

        // Physical Helmholtz acoustic sizing + main audio low-pass cutoff (6.5-8.5 kHz)
        // preserves combustion blowdown harmonics while reflecting muffler volume and damping.
        let eff_tail_dia_m = ea_dia_mm
            .unwrap_or_else(|| nodes.last().map(|n| n.diameter_mm).unwrap_or(primary_dia_mm * 1.38))
            .clamp(12.0, 250.0)
            * 1e-3;
        let eff_tail_len_m = ea_len_mm
            .unwrap_or(mesh_metrics.total_length_mm.max(450.0))
            .clamp(120.0, 6000.0)
            * 1e-3;
        let tail_area_m2 = 0.25 * PI * eff_tail_dia_m * eff_tail_dia_m;
        let per_pipe_vol_m3 = (muffler_volume_cc / parallel_pipes as f64) * 1e-6;
        let c_exh_ref = 440.0;
        let f_helmholtz =
            (c_exh_ref / (2.0 * PI)) * (tail_area_m2 / (per_pipe_vol_m3 * eff_tail_len_m)).sqrt();
        let muffler_cutoff_hz = match topology {
            ExhaustTopology::None | ExhaustTopology::Zoomies => 8_500.0,
            ExhaustTopology::OpenDownpipe => {
                (7_400.0 + f_helmholtz * 6.0 - chamber_damping * 450.0).clamp(6_800.0, 8_500.0)
            }
            _ => (7_200.0 + f_helmholtz * 8.0 - chamber_damping * 650.0).clamp(6_500.0, 8_500.0),
        };

        let collector_vol = (0.000_35 * cyl_count as f64).clamp(0.0004, 0.012);
        let collectors = [
            GasReservoir::from_ptv(P_ATM_PA, DEFAULT_EXHAUST_TEMP_K, collector_vol, EXHAUST_GAMMA),
            GasReservoir::from_ptv(P_ATM_PA, DEFAULT_EXHAUST_TEMP_K, collector_vol, EXHAUST_GAMMA),
        ];
        let tri_y_secondaries = [
            GasReservoir::from_ptv(P_ATM_PA, DEFAULT_EXHAUST_TEMP_K, collector_vol * 0.45, EXHAUST_GAMMA),
            GasReservoir::from_ptv(P_ATM_PA, DEFAULT_EXHAUST_TEMP_K, collector_vol * 0.45, EXHAUST_GAMMA),
            GasReservoir::from_ptv(P_ATM_PA, DEFAULT_EXHAUST_TEMP_K, collector_vol * 0.45, EXHAUST_GAMMA),
            GasReservoir::from_ptv(P_ATM_PA, DEFAULT_EXHAUST_TEMP_K, collector_vol * 0.45, EXHAUST_GAMMA),
        ];
        let x_junction =
            GasReservoir::from_ptv(P_ATM_PA, DEFAULT_EXHAUST_TEMP_K, collector_vol * 0.65, EXHAUST_GAMMA);

        let collector_outlet_dia = nodes
            .first()
            .map(|n| n.diameter_mm.max(25.0))
            .unwrap_or(primary_dia_mm * 1.35)
            * 1e-3;
        let collector_outlet_area_m2 = 0.25 * PI * collector_outlet_dia * collector_outlet_dia;

        Self {
            topology,
            header_style,
            material,
            cyl_count,
            cyl_bank_assign,
            primary_runner_lengths_mm,
            primary_runners,
            collectors,
            tri_y_secondaries,
            x_junction,
            tailpipes,
            collector_outlet_area_m2,
            turbine_backpressure_pa: P_ATM_PA,
            turbine_flow_lp_kg_s: 0.0,
            muffler_volume_cc,
            chamber_damping,
            muffler_cutoff_hz,
            last_stats: ExhaustExitStats::default(),
            cyl_exhaust_pulse_pa: [0.0; MAX_CYLS],
        }
    }

    #[inline]
    pub fn is_dual_tailpipe(&self) -> bool {
        matches!(
            self.topology,
            ExhaustTopology::TrueDual | ExhaustTopology::HPipe | ExhaustTopology::XPipe
        )
    }

    #[inline]
    pub fn feeds_turbine(&self) -> bool {
        !matches!(
            self.topology,
            ExhaustTopology::None | ExhaustTopology::Zoomies
        )
    }

    /// Executes one fluid sub-step across cylinder exhaust valves -> primary runners ->
    /// collector/header junctions -> tailpipes, with zero heap allocation.
    pub fn step_substep(
        &mut self,
        cylinders: &mut [GasReservoir],
        exhaust_eff_areas_m2: &[f64],
        turbine_backpressure_pa: f64,
        dt: f64,
    ) {
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        let n = self
            .cyl_count
            .min(cylinders.len())
            .min(exhaust_eff_areas_m2.len())
            .min(MAX_CYLS);

        self.turbine_backpressure_pa = if turbine_backpressure_pa.is_finite() {
            turbine_backpressure_pa.max(P_ATM_PA)
        } else {
            P_ATM_PA
        };

        let mut stats = ExhaustExitStats::default();

        // Topology::None -> Cylinders vent directly to ambient atmospheric pressure
        if self.topology == ExhaustTopology::None {
            for i in 0..n {
                let area = exhaust_eff_areas_m2[i];
                if area > 1e-11 {
                    let mut atm = GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, 10.0, EXHAUST_GAMMA);
                    let flow = exchange_reservoirs_conservative(&mut cylinders[i], &mut atm, area, dt);
                    stats.total_mass_flux_kg_s += flow.mass_flow_kg_s;
                    stats.total_exit_area_m2 += area;
                    stats.peak_exit_vel_m_s = stats.peak_exit_vel_m_s.max(flow.throat_velocity_m_s.abs());
                    stats.peak_valve_vel_m_s = stats.peak_valve_vel_m_s.max(flow.throat_velocity_m_s.abs());
                    let pulse_pa = (cylinders[i].pressure_pa() - P_ATM_PA).max(0.0);
                    self.cyl_exhaust_pulse_pa[i] = pulse_pa as f32;
                } else {
                    self.cyl_exhaust_pulse_pa[i] = 0.0;
                }
            }
            // Crucially: zero mass flow goes to turbine when exhaust is removed!
            self.turbine_flow_lp_kg_s = 0.0;
            stats.turbine_mass_flow_kg_s = 0.0;
            self.turbine_flow_lp_kg_s = 0.0;
            stats.turbine_inlet_pressure_pa = P_ATM_PA;
            stats.turbine_inlet_temp_k = T_AMB_K;
            self.last_stats = stats;
            return;
        }

        // 1. Couple each cylinder's exhaust valve to cell 0 of its primary runner & advance primary runners
        let is_zoomies = self.topology == ExhaustTopology::Zoomies;
        let cyls_slice = &mut cylinders[..n];
        let runners_slice = &mut self.primary_runners[..n];
        let areas_slice = &exhaust_eff_areas_m2[..n];
        let pulses_slice = &mut self.cyl_exhaust_pulse_pa[..n];

        let peak_valve_vel = if n >= 24 {
            let mid = n / 2;
            let (r_l, r_r) = runners_slice.split_at_mut(mid);
            let (c_l, c_r) = cyls_slice.split_at_mut(mid);
            let (a_l, a_r) = areas_slice.split_at(mid);
            let (p_l, p_r) = pulses_slice.split_at_mut(mid);
            let (v_l, v_r) = rayon::join(
                || step_runner_range(r_l, c_l, a_l, p_l, is_zoomies, dt),
                || step_runner_range(r_r, c_r, a_r, p_r, is_zoomies, dt),
            );
            v_l.max(v_r)
        } else {
            step_runner_range(
                runners_slice,
                cyls_slice,
                areas_slice,
                pulses_slice,
                is_zoomies,
                dt,
            )
        };
        stats.peak_valve_vel_m_s = peak_valve_vel;

        // If Zoomies, primary runners vent directly to atmosphere -> turbine receives 0 mass flow!
        if is_zoomies {
            for runner in runners_slice.iter() {
                stats.total_mass_flux_kg_s += runner.last_exit_mass_flux_kg_s;
                stats.total_exit_area_m2 += runner.exit_area_m2();
                stats.peak_exit_vel_m_s = stats.peak_exit_vel_m_s.max(runner.last_exit_vel_m_s.abs());
            }
            stats.turbine_mass_flow_kg_s = 0.0;
            self.turbine_flow_lp_kg_s = 0.0;
            stats.turbine_inlet_pressure_pa = P_ATM_PA;
            stats.turbine_inlet_temp_k = T_AMB_K;
            self.last_stats = stats;
            return;
        }

        // 2. Couple primary runner exits into header collectors (with TriY secondary staging if enabled)
        let dual_collectors = self.is_dual_tailpipe();
        if self.header_style == HeaderStyle::TriY && n >= 2 {
            // Pair adjacent cylinders into secondary 2-into-1 vessels before collector(s)
            let sec_count = (n / 2).clamp(1, 4);
            for i in 0..n {
                let runner = &mut self.primary_runners[i];
                let last_cell = runner.n_cells - 1;
                let sec_idx = (i / 2) % sec_count;
                let merge_area = runner.area[last_cell];
                runner.couple_reservoir_at_cell(
                    last_cell,
                    &mut self.tri_y_secondaries[sec_idx],
                    merge_area,
                    dt,
                );
            }
            for sec_idx in 0..sec_count {
                let c_idx = if dual_collectors { sec_idx % 2 } else { 0 };
                let sec_area = self.collector_outlet_area_m2 * 0.6;
                exchange_reservoirs_conservative(
                    &mut self.tri_y_secondaries[sec_idx],
                    &mut self.collectors[c_idx],
                    sec_area,
                    dt,
                );
            }
        } else {
            for i in 0..n {
                let runner = &mut self.primary_runners[i];
                let last_cell = runner.n_cells - 1;
                let c_idx = if dual_collectors {
                    self.cyl_bank_assign[i]
                } else {
                    0
                };
                let merge_area = runner.area[last_cell];
                runner.couple_reservoir_at_cell(
                    last_cell,
                    &mut self.collectors[c_idx],
                    merge_area,
                    dt,
                );
            }
        }

        // 3. Apply turbine backpressure coupling at collector -> tailpipe interface
        let active_tails = self.tailpipes.len().min(2);
        let mut turbine_mdot = 0.0;
        let mut turbine_p_sum = 0.0;
        let mut turbine_t_sum = 0.0;

        for t_idx in 0..active_tails {
            let tail = &mut self.tailpipes[t_idx];
            let collector = &mut self.collectors[t_idx];

            // Apply turbine backpressure elevation smoothly at collector outlet
            let dp_turb = (self.turbine_backpressure_pa - P_ATM_PA).max(0.0);
            let effective_area = if dp_turb > 10.0 {
                // Restricted turbine nozzle area reduces flow until collector builds boost-driving backpressure
                let throttle_ratio = (P_ATM_PA / (P_ATM_PA + dp_turb)).clamp(0.22, 1.0);
                self.collector_outlet_area_m2 * throttle_ratio
            } else {
                self.collector_outlet_area_m2
            };

            let flow = tail.couple_reservoir_at_cell(0, collector, effective_area, dt);
            turbine_mdot += flow.mass_flow_kg_s;
            turbine_p_sum += collector.pressure_pa();
            turbine_t_sum += collector.temperature_k();
        }

        // 4. H-Pipe / X-Pipe crossover coupling between Dual tailpipes
        if active_tails == 2 {
            if self.topology == ExhaustTopology::HPipe {
                let mid0 = self.tailpipes[0].n_cells / 2;
                let mid1 = self.tailpipes[1].n_cells / 2;
                let cross_area = self.tailpipes[0].area[mid0] * 0.55;
                let (left, right) = self.tailpipes.split_at_mut(1);
                couple_pipe_cells_bidirectional(
                    &mut left[0],
                    mid0,
                    &mut right[0],
                    mid1,
                    cross_area,
                    dt,
                );
            } else if self.topology == ExhaustTopology::XPipe {
                let mid0 = self.tailpipes[0].n_cells / 3;
                let mid1 = self.tailpipes[1].n_cells / 3;
                let x_area = self.tailpipes[0].area[mid0] * 0.90;
                self.tailpipes[0].couple_reservoir_at_cell(mid0, &mut self.x_junction, x_area, dt);
                self.tailpipes[1].couple_reservoir_at_cell(mid1, &mut self.x_junction, x_area, dt);
            }
        }

        // 5. Advance tailpipe 1D Euler solvers with frequency-dependent open-end reflection
        for tail in self.tailpipes.iter_mut().take(active_tails) {
            tail.step_euler(dt, false, true);
            stats.total_mass_flux_kg_s += tail.last_exit_mass_flux_kg_s;
            stats.total_exit_area_m2 += tail.exit_area_m2();
            stats.peak_exit_vel_m_s = stats.peak_exit_vel_m_s.max(tail.last_exit_vel_m_s.abs());
        }

        let turb_alpha = (dt / (0.004 + dt)).clamp(0.0, 1.0);
        self.turbine_flow_lp_kg_s += turb_alpha * (turbine_mdot - self.turbine_flow_lp_kg_s);
        stats.turbine_mass_flow_kg_s = self.turbine_flow_lp_kg_s.max(0.0);
        if active_tails > 0 {
            stats.turbine_inlet_pressure_pa = turbine_p_sum / active_tails as f64;
            stats.turbine_inlet_temp_k = turbine_t_sum / active_tails as f64;
        }
        self.last_stats = stats;
    }
}

/// Integrates a contiguous range of primary runners and their exhaust valve couplings.
#[inline]
fn step_runner_range(
    runners: &mut [Pipe1DFvm],
    cyls: &mut [GasReservoir],
    areas: &[f64],
    pulses: &mut [f32],
    is_zoomies: bool,
    dt: f64,
) -> f64 {
    let mut peak_valve_vel = 0.0_f64;
    for i in 0..runners.len() {
        let area = areas[i];
        if area > 1e-11 {
            let flow = runners[i].couple_reservoir_at_cell(0, &mut cyls[i], area, dt);
            peak_valve_vel = peak_valve_vel.max(flow.throat_velocity_m_s.abs());
        }
        runners[i].step_euler(dt, false, is_zoomies);
        pulses[i] = (runners[i].inlet_pressure_pa() - P_ATM_PA) as f32;
    }
    peak_valve_vel
}

/// Conservatively couples cell `idx_a` of pipe A with cell `idx_b` of pipe B (for H-Pipe balance tube).
fn couple_pipe_cells_bidirectional(
    pipe_a: &mut Pipe1DFvm,
    idx_a: usize,
    pipe_b: &mut Pipe1DFvm,
    idx_b: usize,
    eff_area_m2: f64,
    dt: f64,
) {
    if eff_area_m2 <= 1e-11 || dt <= 0.0 || pipe_a.n_cells == 0 || pipe_b.n_cells == 0 {
        return;
    }
    let ia = idx_a.min(pipe_a.n_cells - 1);
    let ib = idx_b.min(pipe_b.n_cells - 1);
    let pa = pipe_a.p_buf[ia];
    let pb = pipe_b.p_buf[ib];
    let ta = pipe_a.t_buf[ia];
    let tb = pipe_b.t_buf[ib];
    let g = 0.5 * (pipe_a.gamma + pipe_b.gamma);
    let flow = benson_orifice_flow(pa, ta, pb, tb, eff_area_m2, g, R_SPEC_AIR);
    let dm = flow.mass_flow_kg_s * dt;
    if dm.abs() < 1e-15 {
        return;
    }

    let va = (pipe_a.area[ia] * pipe_a.dx).max(1e-7);
    let vb = (pipe_b.area[ib] * pipe_b.dx).max(1e-7);
    let ma = pipe_a.rho[ia] * va;
    let mb = pipe_b.rho[ib] * vb;
    let cp = (g / (g - 1.0)) * R_SPEC_AIR;

    if dm > 0.0 {
        let dm_safe = dm.min(ma * 0.15);
        let dh = dm_safe * cp * ta;
        pipe_a.rho[ia] = (pipe_a.rho[ia] - dm_safe / va).max(RHO_MIN_KG_M3);
        pipe_a.energy[ia] = (pipe_a.energy[ia] - dh / va).max(P_MIN_PA / (g - 1.0));
        pipe_b.rho[ib] += dm_safe / vb;
        pipe_b.energy[ib] += dh / vb;
    } else {
        let dm_abs = (-dm).min(mb * 0.15);
        let dh = dm_abs * cp * tb;
        pipe_b.rho[ib] = (pipe_b.rho[ib] - dm_abs / vb).max(RHO_MIN_KG_M3);
        pipe_b.energy[ib] = (pipe_b.energy[ib] - dh / vb).max(P_MIN_PA / (g - 1.0));
        pipe_a.rho[ia] += dm_abs / va;
        pipe_a.energy[ia] += dh / va;
    }
    pipe_a.t_buf[ia] = pipe_a.t_buf[ia].max(T_MIN_K);
    pipe_b.t_buf[ib] = pipe_b.t_buf[ib].max(T_MIN_K);
}

fn default_exhaust_nodes(topology: ExhaustTopology, primary_dia_mm: f64) -> Vec<PipeNode3D> {
    let collector_dia = (primary_dia_mm * 1.38).clamp(42.0, 90.0);
    let mid_len = if topology == ExhaustTopology::OpenDownpipe {
        1.4
    } else {
        4.2
    };
    vec![
        PipeNode3D {
            id: "col".into(),
            node_type: Default::default(),
            label: "Collector".into(),
            x: 0.0,
            y: 0.0,
            z: 0.0,
            diameter_mm: collector_dia,
            muffler_style: None,
            damping_db: None,
        },
        PipeNode3D {
            id: "mid".into(),
            node_type: Default::default(),
            label: "Midpipe".into(),
            x: mid_len * 0.5,
            y: 0.0,
            z: 0.0,
            diameter_mm: collector_dia,
            muffler_style: None,
            damping_db: None,
        },
        PipeNode3D {
            id: "tip".into(),
            node_type: Default::default(),
            label: "Tip".into(),
            x: mid_len,
            y: 0.0,
            z: 0.0,
            diameter_mm: collector_dia * 1.08,
            muffler_style: None,
            damping_db: None,
        },
    ]
}
