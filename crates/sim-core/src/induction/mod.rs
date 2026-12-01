pub mod forced_induction;
pub mod plenum;

pub use forced_induction::{
    CompressorNode, ForcedInductionState, InductionNode, TurbineNode, TurboCompressorNode,
    TurboTurbineNode,
};
pub use plenum::PlenumState;

use crate::schema::EngineConfig;

/// Unified induction subsystem coupling Forced Induction (Turbo / TwinTurbo / Supercharger / Twincharged)
/// with the intake Plenum / Runner Helmholtz dynamics.
#[derive(Debug, Clone)]
pub struct InductionSystem {
    pub forced: ForcedInductionState,
    pub plenum: PlenumState,
}

impl InductionSystem {
    pub fn from_config(config: &EngineConfig) -> Self {
        Self {
            forced: ForcedInductionState::from_config(config),
            plenum: PlenumState::from_config(config),
        }
    }

    /// Steps forced induction and intake plenum over `dt` seconds with zero heap allocation.
    pub fn step(
        &mut self,
        engine_rpm: f64,
        engine_torque_gross_nm: f64,
        throttle_norm: f64,
        exhaust_mass_flow_kg_s: f64,
        exhaust_temp_k: f64,
        dt: f64,
    ) {
        self.forced.step(
            engine_rpm,
            engine_torque_gross_nm,
            throttle_norm,
            exhaust_mass_flow_kg_s,
            exhaust_temp_k,
            dt,
        );
        self.plenum.step_plenum(
            engine_rpm,
            throttle_norm,
            self.forced.charge_pressure_pa,
            self.forced.charge_temp_k,
            dt,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fluid::{FluidSubstepEngine, P_ATM_PA};
    use crate::schema::{
        BankConfig, EngineConfig, EngineLayout, ExhaustMaterial, ExhaustTopology, HeaderStyle,
        InductionConfig, InductionType, PlenumShape, SuperchargerType, ValvetrainConfig,
        VehicleConfig,
    };

    fn make_induction_cfg(
        ind_type: InductionType,
        exh_topo: ExhaustTopology,
        sc_type: SuperchargerType,
    ) -> EngineConfig {
        EngineConfig {
            name: "Boost Test".into(),
            layout: EngineLayout::Piston,
            stroke_mm: 86.0,
            chamber_cc: 46.0,
            redline_rpm: 7500.0,
            idle_rpm: 900.0,
            banks: vec![BankConfig {
                id: "b0".into(),
                angle_deg: 0.0,
                bore_mm: 86.0,
                cyls: 4,
                rod_journal_offset_deg: None,
            }],
            firing_order: None,
            crank_plane: Default::default(),
            rotary: None,
            radial: None,
            valvetrain: ValvetrainConfig::default(),
            induction: InductionConfig {
                induction_type: ind_type,
                turbo_boost_psi: 16.0,
                turbo_ar: 0.64,
                sc_boost_psi: 10.0,
                sc_type,
                intercooler: true,
                plenum_shape: PlenumShape::SinglePlane,
                runner_len_mm: 240.0,
                runner_arch: Default::default(),
                ..Default::default()
            },
            turbo_pos: Default::default(),
            intake_nodes: vec![],
            exhaust_topology: exh_topo,
            header_style: HeaderStyle::Equal,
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
    fn test_turbo_coupling_none_and_zoomies_must_produce_zero_boost() {
        for blocked_topo in [ExhaustTopology::None, ExhaustTopology::Zoomies] {
            let cfg = make_induction_cfg(
                InductionType::Turbo,
                blocked_topo,
                SuperchargerType::Centrifugal,
            );
            let mut ind = InductionSystem::from_config(&cfg);
            let mut fluid = FluidSubstepEngine::from_config(&cfg);
            assert!(!ind.forced.turbo_can_spool);

            let in_areas = [3.0e-4; 4];
            let ex_areas = [3.0e-4; 4];
            for _ in 0..300 {
                let stats = fluid.step_substeps(
                    ind.plenum.active_plenums_mut(),
                    &in_areas,
                    &ex_areas,
                    ind.forced.turbine_backpressure_pa,
                    1.0 / 1000.0,
                );
                // Even if non-zero exhaust mass flow existed in cylinders, turbine flow MUST be 0
                assert_eq!(stats.turbine_mass_flow_kg_s, 0.0);
                ind.step(
                    6500.0,
                    220.0,
                    1.0,
                    stats.turbine_mass_flow_kg_s,
                    stats.turbine_inlet_temp_k,
                    1.0 / 1000.0,
                );
                assert_eq!(ind.forced.boost_psi, 0.0);
                assert_eq!(ind.forced.turbo_rpm, 0.0);
            }
        }

        // SingleMerge and OpenDownpipe MUST spool turbo and build positive boost_psi > 0.0 at WOT
        for open_topo in [ExhaustTopology::SingleMerge, ExhaustTopology::OpenDownpipe] {
            let cfg = make_induction_cfg(
                InductionType::Turbo,
                open_topo,
                SuperchargerType::Centrifugal,
            );
            let mut ind = InductionSystem::from_config(&cfg);
            assert!(ind.forced.turbo_can_spool);

            for _ in 0..800 {
                ind.step(6200.0, 240.0, 1.0, 0.16, 980.0, 0.001);
            }
            assert!(
                ind.forced.boost_psi > 8.0 && ind.forced.turbo_rpm > 50_000.0,
                "topo={open_topo:?}, boost={}, rpm={}",
                ind.forced.boost_psi,
                ind.forced.turbo_rpm
            );
            assert!(ind.forced.turbine_backpressure_pa > P_ATM_PA);
        }
    }

    #[test]
    fn test_turbo_ar_lag_intercooler_and_bov_flutter() {
        let mut small_ar_cfg = make_induction_cfg(
            InductionType::Turbo,
            ExhaustTopology::SingleMerge,
            SuperchargerType::Centrifugal,
        );
        small_ar_cfg.induction.turbo_ar = 0.45;
        let mut big_ar_cfg = small_ar_cfg.clone();
        big_ar_cfg.induction.turbo_ar = 1.05;
        let mut twin_cfg = big_ar_cfg.clone();
        twin_cfg.induction.induction_type = InductionType::TwinTurbo;

        let mut small = InductionSystem::from_config(&small_ar_cfg);
        let mut big = InductionSystem::from_config(&big_ar_cfg);
        let mut twin = InductionSystem::from_config(&twin_cfg);

        for _ in 0..220 {
            small.step(5500.0, 210.0, 1.0, 0.14, 940.0, 0.001);
            big.step(5500.0, 210.0, 1.0, 0.14, 940.0, 0.001);
            twin.step(5500.0, 210.0, 1.0, 0.14, 940.0, 0.001);
        }
        assert!(small.forced.boost_psi > big.forced.boost_psi);
        assert!(twin.forced.boost_psi > big.forced.boost_psi);

        // Intercooler comparison
        let mut no_ic_cfg = small_ar_cfg.clone();
        no_ic_cfg.induction.intercooler = false;
        let mut no_ic = InductionSystem::from_config(&no_ic_cfg);
        for _ in 0..700 {
            small.step(6200.0, 240.0, 1.0, 0.16, 980.0, 0.001);
            no_ic.step(6200.0, 240.0, 1.0, 0.16, 980.0, 0.001);
        }
        assert!(small.forced.charge_temp_k < no_ic.forced.charge_temp_k - 15.0);

        // BOV flutter trigger on snap WOT -> 0% throttle while boost_psi > 4.0
        assert!(small.forced.boost_psi > 4.0);
        let prev_seq = small.forced.bov_flutter_seq;
        small.step(6000.0, 220.0, 0.0, 0.04, 700.0, 0.001);
        assert_eq!(small.forced.bov_flutter_seq, prev_seq + 1);
        assert!(small.forced.bov_flutter_timer_s > 0.0);
    }

    #[test]
    fn test_supercharger_works_without_exhaust_and_applies_parasitic_drag() {
        let cases = [
            (SuperchargerType::Centrifugal, 0.09),
            (SuperchargerType::TwinScrew, 0.12),
            (SuperchargerType::Roots, 0.16),
        ];
        for (sc_type, expected_drag) in cases {
            let cfg = make_induction_cfg(
                InductionType::Supercharger,
                ExhaustTopology::None,
                sc_type,
            );
            let mut ind = InductionSystem::from_config(&cfg);
            // Belt-driven: single step at 6000 RPM gives immediate boost (0 lag) even with ExhaustTopology::None
            ind.step(6000.0, 250.0, 1.0, 0.0, 300.0, 0.001);
            assert!(ind.forced.sc_boost_psi > 5.0);
            assert!(ind.forced.boost_psi > 5.0);
            assert!((ind.forced.sc_parasitic_drag_frac - expected_drag).abs() < 1e-6);
            assert!(ind.forced.sc_parasitic_torque_nm > 10.0);
        }

        // Twincharged with ExhaustTopology::None: only SC boosts, turbo stays 0
        let twin_none = make_induction_cfg(
            InductionType::Twincharged,
            ExhaustTopology::None,
            SuperchargerType::TwinScrew,
        );
        let mut ind_twin = InductionSystem::from_config(&twin_none);
        ind_twin.step(6000.0, 250.0, 1.0, 0.20, 950.0, 0.001);
        assert!(!ind_twin.forced.turbo_can_spool);
        assert_eq!(ind_twin.forced.turbo_boost_psi, 0.0);
        assert!(ind_twin.forced.sc_boost_psi > 5.0);
        assert!(ind_twin.forced.boost_psi > 3.5);
    }

    #[test]
    fn test_plenum_shapes_and_snap_throttle_stability() {
        for shape in [
            PlenumShape::SinglePlane,
            PlenumShape::DualPlane,
            PlenumShape::Itb,
            PlenumShape::ItbPlenum,
        ] {
            let mut cfg = make_induction_cfg(
                InductionType::Na,
                ExhaustTopology::SingleMerge,
                SuperchargerType::Centrifugal,
            );
            cfg.induction.plenum_shape = shape;
            let mut ind = InductionSystem::from_config(&cfg);
            for step in 0..300 {
                let throttle = if step < 150 { 1.0 } else { 0.0 };
                ind.step(5000.0, 180.0, throttle, 0.08, 700.0, 1.0 / 15_000.0);
                assert!(ind.plenum.air_scfm.is_finite());
                assert!(ind.plenum.manifold_pressure_inhg.is_finite() && ind.plenum.manifold_pressure_inhg > 0.0);
                assert!(ind.plenum.volumetric_eff_pct.is_finite());
            }
        }
    }
}
