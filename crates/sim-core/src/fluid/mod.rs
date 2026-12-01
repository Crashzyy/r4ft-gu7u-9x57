pub mod exhaust_network;
pub mod gas_reservoir;
pub mod pipe_1d;
pub mod pipe_mesh;
pub mod rotary_volume;

pub use exhaust_network::{ExhaustExitStats, ExhaustNetwork};
pub use gas_reservoir::{
    benson_orifice_flow, exchange_reservoirs_conservative, BensonFlowResult, GasReservoir,
    MOLAR_MASS_AIR, P_ATM_PA, P_MIN_PA, RHO_MIN_KG_M3, R_SPEC_AIR, R_UNIVERSAL, T_AMB_K, T_MIN_K,
};
pub use pipe_1d::{MaterialProps, Pipe1DFvm};
pub use pipe_mesh::{PipeMesh3DTo1D, TARGET_CELL_DX_MM};
pub use rotary_volume::{
    rotary_chamber_volumes_and_dv_dt, rotary_chamber_volumes_shoelace, shoelace_area_m2,
};

use crate::schema::EngineConfig;
use crate::types::MAX_CYLS;

/// Sub-stepping orchestrator executing `fluid_simulation_steps` per physics frame
/// across cylinder reservoirs and the exhaust pipe network with zero heap allocation.
#[derive(Debug, Clone)]
pub struct FluidSubstepEngine {
    pub fluid_substeps: usize,
    pub cyl_count: usize,
    pub cylinders: [GasReservoir; MAX_CYLS],
    pub exhaust: ExhaustNetwork,
}

impl FluidSubstepEngine {
    pub fn from_config(config: &EngineConfig) -> Self {
        let derived = config.auto_physics();
        let cyl_count = derived.total_cyls.clamp(1, MAX_CYLS);
        let single_disp_m3 = (derived.disp_cc / cyl_count as f64) * 1e-6;
        let cyl_init_vol = single_disp_m3 * 0.5 + config.chamber_cc.max(5.0) * 1e-6;
        let cylinders = [GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, cyl_init_vol, 1.36); MAX_CYLS];
        let exhaust = ExhaustNetwork::from_config(config);

        Self {
            fluid_substeps: derived.fluid_substeps.clamp(2, 16),
            cyl_count,
            cylinders,
            exhaust,
        }
    }

    /// Runs `fluid_simulation_steps` sub-steps over `dt`, returning aggregate exhaust exit stats.
    /// Zero heap allocation.
    pub fn step_substeps(
        &mut self,
        intake_plenums: &mut [GasReservoir],
        intake_eff_areas_m2: &[f64],
        exhaust_eff_areas_m2: &[f64],
        turbine_backpressure_pa: f64,
        dt: f64,
    ) -> &ExhaustExitStats {
        let steps = self.fluid_substeps.max(1);
        let sub_dt = (if dt.is_finite() { dt.max(0.0) } else { 0.0 }) / steps as f64;
        if sub_dt <= 0.0 {
            return &self.exhaust.last_stats;
        }
        let n = self
            .cyl_count
            .min(MAX_CYLS)
            .min(intake_eff_areas_m2.len())
            .min(exhaust_eff_areas_m2.len());
        let p_count = intake_plenums.len().max(1);

        for _ in 0..steps {
            // Intake valve flow into cylinder
            for i in 0..n {
                let area = intake_eff_areas_m2[i];
                if area > 1e-11 && !intake_plenums.is_empty() {
                    let p_idx = i % p_count;
                    exchange_reservoirs_conservative(
                        &mut intake_plenums[p_idx],
                        &mut self.cylinders[i],
                        area,
                        sub_dt,
                    );
                }
            }
            // Exhaust valve flow & 1D pipe FVM solver
            self.exhaust.step_substep(
                &mut self.cylinders[..n],
                &exhaust_eff_areas_m2[..n],
                turbine_backpressure_pa,
                sub_dt,
            );
        }

        &self.exhaust.last_stats
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::{
        BankConfig, EngineConfig, EngineLayout, ExhaustMaterial, ExhaustTopology, HeaderStyle,
        InductionConfig, PipeNode3D, PipeNodeType, RotaryConfig, ValvetrainConfig, VehicleConfig,
    };
    use std::f64::consts::PI;

    fn node(x: f64, y: f64, z: f64, dia_mm: f64) -> PipeNode3D {
        PipeNode3D {
            id: "n".into(),
            node_type: PipeNodeType::Bend,
            label: "n".into(),
            x,
            y,
            z,
            diameter_mm: dia_mm,
            muffler_style: None,
            damping_db: None,
        }
    }

    fn make_test_engine(topo: ExhaustTopology, style: HeaderStyle, cyls: usize) -> EngineConfig {
        EngineConfig {
            name: "Fluid Test".into(),
            layout: EngineLayout::Piston,
            stroke_mm: 86.0,
            chamber_cc: 46.0,
            redline_rpm: 7500.0,
            idle_rpm: 850.0,
            banks: vec![
                BankConfig {
                    id: "b0".into(),
                    angle_deg: -45.0,
                    bore_mm: 86.0,
                    cyls: (cyls / 2).max(1),
                    rod_journal_offset_deg: None,
                },
                BankConfig {
                    id: "b1".into(),
                    angle_deg: 45.0,
                    bore_mm: 86.0,
                    cyls: cyls - (cyls / 2).max(1),
                    rod_journal_offset_deg: None,
                },
            ]
            .into_iter()
            .filter(|b| b.cyls > 0)
            .collect(),
            firing_order: None,
            crank_plane: Default::default(),
            rotary: None,
            radial: None,
            valvetrain: ValvetrainConfig::default(),
            induction: InductionConfig::default(),
            turbo_pos: Default::default(),
            intake_nodes: vec![],
            exhaust_topology: topo,
            header_style: style,
            header_arch: Default::default(),
            exhaust_material: ExhaustMaterial::Stainless,
            exhaust_nodes: vec![],
            vehicle: VehicleConfig::default(),
            overrides: None,
            flywheel_inertia: None,
            idle_throttle_plate: None,
            target_idle_rpm: None,
            friction_scale: None,
            valvetrain_type: None,
            cam_pattern: None,
            exhaust_acoustics: None,
            ..Default::default()
        }
    }

    #[test]
    fn test_pipe_mesh_3d_to_1d_exact_length_volume_bend_and_cell_count() {
        // L-shaped pipe: (0,0,0) -> (1,0,0) -> (1,1,0) with unit_mm = 300.0, diameter = 60.0 mm
        // Exact length = 300 + 300 = 600 mm
        // Exact cell count (~30 mm/cell) = 20
        // Exact bend angle = 90 deg
        // Exact volume = PI * (30 mm)^2 * 600 mm / 1e6 = 1.69646003 L
        let nodes = vec![
            node(0.0, 0.0, 0.0, 60.0),
            node(1.0, 0.0, 0.0, 60.0),
            node(1.0, 1.0, 0.0, 60.0),
        ];
        let m = PipeMesh3DTo1D::analyze(&nodes, 300.0, 1);
        assert!((m.total_length_mm - 600.0).abs() < 1e-6);
        assert_eq!(m.cell_count_1d, 20);
        assert!((m.max_bend_angle_deg - 90.0).abs() < 1e-6);
        assert!((m.total_bend_angle_deg - 90.0).abs() < 1e-6);
        assert!(m.bend_loss_k > 0.3 && m.bend_loss_k < 0.6);
        let expected_vol = PI * 30.0_f64.powi(2) * 600.0 / 1_000_000.0;
        assert!((m.internal_volume_liters - expected_vol).abs() < 1e-6);

        // Straight pipe has 0 bend angle & 0 K_bend; 2 parallel pipes double volume
        let straight = vec![node(0.0, 0.0, 0.0, 60.0), node(2.0, 0.0, 0.0, 60.0)];
        let m_str = PipeMesh3DTo1D::analyze(&straight, 300.0, 2);
        assert!((m_str.total_length_mm - 600.0).abs() < 1e-6);
        assert_eq!(m_str.max_bend_angle_deg, 0.0);
        assert_eq!(m_str.bend_loss_k, 0.0);
        assert!((m_str.internal_volume_liters - 2.0 * expected_vol).abs() < 1e-6);
    }

    #[test]
    fn test_pipe_1d_fvm_pulse_choked_flow_and_snap_throttle_stability() {
        // 1. Choked flow test (Benson orifice)
        // Upstream 400 kPa vs downstream 100 kPa -> pr = 0.25 < r_crit (~0.53) -> Mach == 1.0, choked == true
        let flow_choked = benson_orifice_flow(400_000.0, 900.0, 100_000.0, 300.0, 2.0e-4, 1.35, R_SPEC_AIR);
        assert!(flow_choked.choked);
        assert!((flow_choked.mach - 1.0).abs() < 1e-6);
        assert!(flow_choked.mass_flow_kg_s > 0.0);

        // Subsonic flow: upstream 130 kPa vs downstream 100 kPa -> pr = 0.769 > r_crit -> Mach < 1.0
        let flow_sub = benson_orifice_flow(130_000.0, 400.0, 100_000.0, 300.0, 2.0e-4, 1.35, R_SPEC_AIR);
        assert!(!flow_sub.choked);
        assert!(flow_sub.mach < 1.0 && flow_sub.mach > 0.0);

        // 2. Pulse propagation & frequency-dependent open-end attenuation in Pipe1DFvm
        let mut pipe = Pipe1DFvm::new_uniform(900.0, 54.0, 1.35, ExhaustMaterial::Titanium, 550.0);
        // Inject high-pressure combustion blowdown spike into cell 0
        let mut cyl = GasReservoir::from_ptv(750_000.0, 1500.0, 0.0005, 1.35);
        for _ in 0..80 {
            pipe.couple_reservoir_at_cell(0, &mut cyl, 3.0e-4, 1.0 / 60_000.0);
            pipe.step_euler(1.0 / 60_000.0, false, true);
        }
        // Pulse should have propagated toward outlet with positive pressure & finite state
        let mid_p = pipe.p_buf[pipe.n_cells / 2];
        assert!(mid_p > P_ATM_PA, "pulse did not reach midpoint: mid_p={mid_p}");

        // 3. Snap-throttle (instant WOT -> 0% extreme pressure drop / closed intake) zero-NaN / positive P/T
        let mut plenum = GasReservoir::from_ptv(260_000.0, 340.0, 0.004, 1.40);
        let mut cfg = make_test_engine(ExhaustTopology::SingleMerge, HeaderStyle::Equal, 4);
        cfg.exhaust_material = ExhaustMaterial::Inconel;
        let mut net = FluidSubstepEngine::from_config(&cfg);
        let mut in_areas = [0.0008; MAX_CYLS];
        let mut ex_areas = [0.0008; MAX_CYLS];
        for step in 0..400 {
            if step == 100 {
                // Instant WOT -> 0% throttle slam: intake area drops to near zero, plenum drops sharply
                in_areas = [1.0e-6; MAX_CYLS];
                plenum.thermal_energy_j *= 0.25;
                plenum.moles *= 0.25;
            }
            let stats = net.step_substeps(
                std::slice::from_mut(&mut plenum),
                &in_areas[..4],
                &ex_areas[..4],
                P_ATM_PA,
                1.0 / 15_000.0,
            );
            assert!(stats.total_mass_flux_kg_s.is_finite());
            assert!(plenum.pressure_pa().is_finite() && plenum.pressure_pa() >= P_MIN_PA);
            for c in &net.cylinders[..4] {
                assert!(c.pressure_pa().is_finite() && c.pressure_pa() > 0.0);
                assert!(c.temperature_k().is_finite() && c.temperature_k() > 0.0);
            }
            for t in &net.exhaust.tailpipes {
                for i in 0..t.n_cells {
                    assert!(t.rho[i].is_finite() && t.rho[i] >= RHO_MIN_KG_M3);
                    assert!(t.p_buf[i].is_finite() && t.p_buf[i] >= P_MIN_PA);
                    assert!(t.t_buf[i].is_finite() && t.t_buf[i] >= T_MIN_K);
                }
            }
            ex_areas[0] = if step % 4 == 0 { 0.0008 } else { 0.0 };
        }
    }

    #[test]
    fn test_kinetic_gas_mass_and_energy_conservation() {
        let mut a = GasReservoir::from_ptv(450_000.0, 900.0, 0.0006, 1.36);
        let mut b = GasReservoir::from_ptv(101_325.0, 350.0, 0.0020, 1.36);
        let init_moles = a.moles + b.moles;
        let init_energy = a.thermal_energy_j + b.thermal_energy_j;

        for _ in 0..1600 {
            exchange_reservoirs_conservative(&mut a, &mut b, 2.5e-4, 2.0e-5);
        }
        let final_moles = a.moles + b.moles;
        let final_energy = a.thermal_energy_j + b.thermal_energy_j;

        assert!((final_moles - init_moles).abs() / init_moles < 1e-10);
        assert!((final_energy - init_energy).abs() / init_energy < 1e-10);
        assert!(
            (a.pressure_pa() - b.pressure_pa()).abs() < 2500.0,
            "pa={}, pb={}",
            a.pressure_pa(),
            b.pressure_pa()
        );
    }

    #[test]
    fn test_rotary_shoelace_3_chambers() {
        let cfg = RotaryConfig::default();
        let v_tdc = rotary_chamber_volumes_shoelace(0.0, &cfg, 45.0);
        let v_bdc = rotary_chamber_volumes_shoelace(270.0_f64.to_radians(), &cfg, 45.0);
        // Chamber 0 is at minimum volume at 0 deg and maximum volume at 270 deg eccentric
        assert!(v_bdc[0] > v_tdc[0] * 3.0, "tdc={:?}, bdc={:?}", v_tdc, v_bdc);
        for &v in &v_tdc {
            assert!(v.is_finite() && v > 0.0);
        }
        // Chambers 1 and 2 are 360 and 720 deg eccentric shifted versions of chamber 0
        let v_360 = rotary_chamber_volumes_shoelace(360.0_f64.to_radians(), &cfg, 45.0);
        assert!((v_360[0] - v_tdc[2]).abs() < 1e-7);
    }

    #[test]
    fn test_uel_headers_all_7_topologies_and_60_cyl_parallel() {
        let uel_cfg = make_test_engine(ExhaustTopology::SingleMerge, HeaderStyle::Uel, 4);
        let uel_net = ExhaustNetwork::from_config(&uel_cfg);
        // Bank 0 (cyl 0, 1) vs Bank 1 (cyl 2, 3) have distinct unequal runner lengths
        assert!(
            (uel_net.primary_runner_lengths_mm[2] - uel_net.primary_runner_lengths_mm[0]).abs()
                > 200.0
        );
        // Inline single-bank UEL also assigns alternating runner delays
        let mut i4_uel = make_test_engine(ExhaustTopology::SingleMerge, HeaderStyle::Uel, 4);
        i4_uel.banks.truncate(1);
        i4_uel.banks[0].cyls = 4;
        let i4_uel_net = ExhaustNetwork::from_config(&i4_uel);
        assert!(
            (i4_uel_net.primary_runner_lengths_mm[1] - i4_uel_net.primary_runner_lengths_mm[0]).abs()
                > 200.0
        );

        // ExhaustMaterial & frequency-dependent open-end reflection attenuation check
        let mat_cast = MaterialProps::from_material(ExhaustMaterial::CastIron);
        let mat_inc = MaterialProps::from_material(ExhaustMaterial::Inconel);
        assert!(mat_cast.darcy_friction > mat_inc.darcy_friction);
        assert!(mat_inc.wall_temp_k > mat_cast.wall_temp_k);

        let mut hf_pipe = Pipe1DFvm::new_uniform(600.0, 54.0, 1.35, ExhaustMaterial::Stainless, 500.0);
        // Inject sharp grid-scale high-frequency pressure checkerboard spike at exit cell
        let last = hf_pipe.n_cells - 1;
        hf_pipe.energy[last] += 60_000.0 / 0.35;
        for _ in 0..120 {
            hf_pipe.step_euler(1.0 / 30_000.0, false, true);
        }
        assert!(
            (hf_pipe.p_buf[last] - P_ATM_PA).abs() < 6000.0,
            "HF spike was not radiated/attenuated: exit_p={}",
            hf_pipe.p_buf[last]
        );

        let all_topos = [
            ExhaustTopology::SingleMerge,
            ExhaustTopology::TrueDual,
            ExhaustTopology::HPipe,
            ExhaustTopology::XPipe,
            ExhaustTopology::Zoomies,
            ExhaustTopology::OpenDownpipe,
            ExhaustTopology::None,
        ];
        for topo in all_topos {
            let cfg = make_test_engine(topo, HeaderStyle::TriY, 8);
            let mut sim = FluidSubstepEngine::from_config(&cfg);
            let mut plenum = GasReservoir::from_ptv(P_ATM_PA, T_AMB_K, 0.004, 1.40);
            let in_a = [2.0e-4; 8];
            let ex_a = [2.0e-4; 8];
            let stats = sim.step_substeps(
                std::slice::from_mut(&mut plenum),
                &in_a,
                &ex_a,
                P_ATM_PA,
                1.0 / 15_000.0,
            );
            assert!(stats.total_mass_flux_kg_s.is_finite());
            if matches!(topo, ExhaustTopology::None | ExhaustTopology::Zoomies) {
                assert_eq!(stats.turbine_mass_flow_kg_s, 0.0);
            }
        }

        // 60-cylinder parallel fluid substepping test (using rayon)
        let cfg60 = make_test_engine(ExhaustTopology::XPipe, HeaderStyle::Equal, 60);
        let mut sim60 = FluidSubstepEngine::from_config(&cfg60);
        let mut plenum60 = GasReservoir::from_ptv(140_000.0, 320.0, 0.025, 1.40);
        let in_60 = [1.5e-4; 60];
        let ex_60 = [1.5e-4; 60];
        let stats60 = sim60.step_substeps(
            std::slice::from_mut(&mut plenum60),
            &in_60,
            &ex_60,
            P_ATM_PA,
            1.0 / 15_000.0,
        );
        assert!(stats60.total_mass_flux_kg_s.is_finite());
    }
}
