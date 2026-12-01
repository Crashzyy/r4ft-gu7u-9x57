use serde::{Deserialize, Serialize};
use std::fs;
use std::path::Path;

use super::{
    BankConfig, CamMode, CrankPlane, EngineConfig, EngineLayout, ExhaustAcousticsConfig,
    ExhaustMaterial, ExhaustTopology, FuelConfig, HeaderStyle, InductionConfig, InductionType,
    MAX_ENGINE_CONFIG_JSON_BYTES, PhysicsOverrides, PipeNode3D, PlenumShape, RadialConfig,
    RotaryConfig, SuperchargerType, ValvetrainConfig, ValvetrainType, Vec3Pos, VehicleConfig,
    default_turbo_pos,
};

const PARTS_DIR_NAME: &str = "parts";

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BundleAutoDerived {
    pub displacement_cc: f64,
    pub throw_mm: f64,
    pub chamber_volume_cc: f64,
    pub total_inertia_kg_m2: f64,
    #[serde(default)]
    pub estimated_hp: f64,
    #[serde(default)]
    pub power_to_weight_hp_per_ton: f64,
    #[serde(default)]
    pub rod_journal_angles_deg: Vec<f64>,
    #[serde(default)]
    pub cam_lobe_angles_deg: Vec<f64>,
    #[serde(default)]
    pub ignition_wire_angles_deg: Vec<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BundleEngineFile {
    pub name: String,
    #[serde(default)]
    pub layout: EngineLayout,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub architecture: Option<String>,
    #[serde(default)]
    pub cylinders_or_rotors: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bore_mm: Option<f64>,
    pub stroke_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chamber_cc: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rod_length_mm: Option<f64>,
    #[serde(default = "default_compression_ratio")]
    pub compression_ratio: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flywheel_mass_kg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flywheel_inertia: Option<f64>,
    #[serde(default = "super::default_idle_rpm")]
    pub idle_rpm: f64,
    #[serde(default)]
    pub banks: Vec<BankConfig>,
    #[serde(default)]
    pub firing_order: Option<Vec<usize>>,
    #[serde(default)]
    pub crank_plane: CrankPlane,
    #[serde(default)]
    pub rotary: Option<RotaryConfig>,
    #[serde(default)]
    pub radial: Option<RadialConfig>,
    #[serde(default)]
    pub overrides: Option<PhysicsOverrides>,
    #[serde(default)]
    pub friction_scale: Option<f64>,
    pub auto_derived: BundleAutoDerived,
    #[serde(default = "default_parts_dir")]
    pub parts_dir: String,
}

fn default_compression_ratio() -> f64 { 10.0 }
fn default_parts_dir() -> String { "parts/".to_owned() }

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BundleIgnitionFile {
    pub redline_rpm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_idle_rpm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub idle_profile: Option<String>,
    #[serde(default = "default_limiter_duration_s")]
    pub limiter_duration_s: f64,
    #[serde(default = "super::default_spark_base")]
    pub idle_timing_btdc: f64,
    #[serde(default = "super::default_spark_base")]
    pub spark_advance_base_deg: f64,
    #[serde(default = "super::default_spark_max")]
    pub spark_advance_max_deg: f64,
    #[serde(default = "default_governor_mode")]
    pub governor_mode: String,
    #[serde(default)]
    pub per_cyl_blowby_var: f64,
}

fn default_limiter_duration_s() -> f64 { 0.065 }
fn default_governor_mode() -> String { "idle_stabilizer".to_owned() }

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BundleHeadFile {
    pub valvetrain_type: ValvetrainType,
    pub chamber_volume_cc: f64,
    #[serde(default = "default_one")]
    pub flow_attenuation: f64,
    #[serde(default = "super::default_block_temp_c")]
    pub block_temperature_c: f64,
    #[serde(default = "super::default_htc")]
    pub heat_transfer_coefficient: f64,
}

fn default_one() -> f64 { 1.0 }

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BundleCamshaftFile {
    #[serde(default)]
    pub mode: CamMode,
    #[serde(default = "default_cam_pattern")]
    pub cam_pattern: String,
    #[serde(default = "super::default_true")]
    pub link_intake_exhaust: bool,
    pub intake_duration_deg: f64,
    pub exhaust_duration_deg: f64,
    #[serde(default = "super::default_lift_mm")]
    pub lift_mm: f64,
    #[serde(default = "super::default_lift_mm")]
    pub intake_lift_mm: f64,
    #[serde(default = "super::default_lift_mm")]
    pub exhaust_lift_mm: f64,
    #[serde(default = "super::default_base_radius_mm")]
    pub intake_base_radius_mm: f64,
    #[serde(default = "super::default_base_radius_mm")]
    pub exhaust_base_radius_mm: f64,
    pub lobe_separation_deg: f64,
    #[serde(default = "super::default_vtec_rpm")]
    pub vva_vtec_rpm: f64,
    #[serde(default)]
    pub dual_vvt_enabled: bool,
    #[serde(default)]
    pub intake_cam_advance_deg: f64,
    #[serde(default)]
    pub exhaust_cam_retard_deg: f64,
}

fn default_cam_pattern() -> String { "single".to_owned() }

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BundleIntakeFile {
    pub induction_type: InductionType,
    #[serde(default)]
    pub boost_psi: f64,
    #[serde(default = "super::default_turbo_ar")]
    pub turbo_ar: f64,
    #[serde(default)]
    pub sc_boost_psi: f64,
    #[serde(default)]
    pub sc_type: SuperchargerType,
    #[serde(default)]
    pub intercooler: bool,
    #[serde(default)]
    pub plenum_shape: PlenumShape,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plenum_volume_l: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plenum_diameter_mm: Option<f64>,
    #[serde(default)]
    pub auto_plenum_length_cm: f64,
    pub runner_length_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub runner_diameter_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub carb_flow_cfm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub molecular_afr: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub idle_throttle_plate_pct: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub idle_throttle_plate: Option<f64>,
    #[serde(default = "super::default_runner_arch")]
    pub runner_arch: Vec3Pos,
    #[serde(default = "default_turbo_pos")]
    pub turbo_pos: Vec3Pos,
    #[serde(default)]
    pub nodes: Vec<PipeNode3D>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BundleExhaustFile {
    #[serde(default = "default_synthesis_tag")]
    pub synthesis: String,
    #[serde(default)]
    pub topology: ExhaustTopology,
    #[serde(default)]
    pub header_style: HeaderStyle,
    #[serde(default = "super::default_header_arch")]
    pub header_arch: Vec3Pos,
    #[serde(default)]
    pub material: ExhaustMaterial,
    #[serde(default)]
    pub auto_total_length_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub acoustics: Option<ExhaustAcousticsConfig>,
    #[serde(default)]
    pub nodes: Vec<PipeNode3D>,
}

fn default_synthesis_tag() -> String { "PURE_1D_FVM_MONOPOLE".to_owned() }

/// Complete 8-file modular engine bundle matching `assets/engines/<engine-name>/` and
/// `docs/ui_references/engine_designer_3d_studio.html`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModularEngineBundle {
    pub engine: BundleEngineFile,
    pub ignition: BundleIgnitionFile,
    pub vehicle: VehicleConfig,
    pub head: BundleHeadFile,
    pub camshaft: BundleCamshaftFile,
    pub intake: BundleIntakeFile,
    pub exhaust: BundleExhaustFile,
    pub fuel: FuelConfig,
}

impl EngineConfig {
    /// Exports this `EngineConfig` into an 8-file `ModularEngineBundle` with auto-derived metadata.
    pub fn to_modular_bundle(&self) -> ModularEngineBundle {
        let derived = self.auto_physics();
        let effective_vt = self.effective_valvetrain_type();
        let link_in_ex = self.effective_link_intake_exhaust();
        let cam_pattern = self
            .cam_pattern
            .clone()
            .unwrap_or_else(|| if link_in_ex { "single" } else { "split" }.to_owned());

        let arch_tag = match self.layout {
            EngineLayout::Rotary => "rotary",
            EngineLayout::Radial => "radial",
            EngineLayout::Piston => {
                if self.banks.len() == 2
                    && (self.banks[0].angle_deg - self.banks[1].angle_deg).abs() >= 170.0
                {
                    "boxer"
                } else if self.banks.len() > 1 {
                    "v"
                } else {
                    "inline"
                }
            }
        };

        let avg_bore_mm = if self.banks.is_empty() {
            None
        } else {
            let sum: f64 = self
                .banks
                .iter()
                .map(|b| b.bore_mm * b.cyls.max(1) as f64)
                .sum();
            Some(sum / derived.total_cyls.max(1) as f64)
        };

        let boost_psi = match self.induction.induction_type {
            InductionType::Supercharger => self.induction.sc_boost_psi,
            InductionType::Na => 0.0,
            _ => self.induction.turbo_boost_psi,
        };

        let exh_total_len_mm = compute_polyline_length_mm(&self.exhaust_nodes, 400.0);

        ModularEngineBundle {
            engine: BundleEngineFile {
                name: self.name.clone(),
                layout: self.layout,
                architecture: Some(arch_tag.to_owned()),
                cylinders_or_rotors: derived.total_cyls,
                bore_mm: avg_bore_mm,
                stroke_mm: self.stroke_mm,
                chamber_cc: Some(self.chamber_cc),
                rod_length_mm: self.overrides.as_ref().and_then(|o| o.rod_length_mm),
                compression_ratio: derived.compression_ratio,
                flywheel_mass_kg: self.flywheel_mass_kg,
                flywheel_inertia: self.flywheel_inertia,
                idle_rpm: self.idle_rpm,
                banks: self.banks.clone(),
                firing_order: self.firing_order.clone(),
                crank_plane: self.crank_plane,
                rotary: self.rotary.clone(),
                radial: self.radial.clone(),
                overrides: self.overrides.clone(),
                friction_scale: self.friction_scale,
                auto_derived: BundleAutoDerived {
                    displacement_cc: derived.disp_cc,
                    throw_mm: derived.throw_mm,
                    chamber_volume_cc: derived.chamber_cc,
                    total_inertia_kg_m2: derived.total_inertia_kg_m2,
                    estimated_hp: derived.estimated_hp,
                    power_to_weight_hp_per_ton: derived.power_to_weight_hp_per_ton,
                    rod_journal_angles_deg: derived.rod_journal_angles_deg.clone(),
                    cam_lobe_angles_deg: derived.cam_lobe_angles_deg.clone(),
                    ignition_wire_angles_deg: derived.ignition_wire_angles_deg.clone(),
                },
                parts_dir: default_parts_dir(),
            },
            ignition: BundleIgnitionFile {
                redline_rpm: self.redline_rpm,
                target_idle_rpm: self.target_idle_rpm,
                idle_profile: self.idle_profile.clone(),
                limiter_duration_s: self.limiter_duration_s.unwrap_or_else(default_limiter_duration_s),
                idle_timing_btdc: self.idle_timing_btdc.unwrap_or(self.valvetrain.spark_advance_base_deg),
                spark_advance_base_deg: self.valvetrain.spark_advance_base_deg,
                spark_advance_max_deg: self.valvetrain.spark_advance_max_deg,
                governor_mode: self.governor_mode.clone().unwrap_or_else(default_governor_mode),
                per_cyl_blowby_var: self.per_cyl_blowby_var.unwrap_or(0.001),
            },
            vehicle: self.vehicle.clone(),
            head: BundleHeadFile {
                valvetrain_type: effective_vt,
                chamber_volume_cc: self.chamber_cc,
                flow_attenuation: self.valvetrain.flow_attenuation,
                block_temperature_c: self.valvetrain.block_temperature_c,
                heat_transfer_coefficient: self.valvetrain.heat_transfer_coefficient,
            },
            camshaft: BundleCamshaftFile {
                mode: self.valvetrain.mode,
                cam_pattern,
                link_intake_exhaust: link_in_ex,
                intake_duration_deg: self.valvetrain.intake_duration_deg,
                exhaust_duration_deg: if link_in_ex {
                    self.valvetrain.intake_duration_deg
                } else {
                    self.valvetrain.exhaust_duration_deg
                },
                lift_mm: self.valvetrain.intake_lift_mm,
                intake_lift_mm: self.valvetrain.intake_lift_mm,
                exhaust_lift_mm: if link_in_ex {
                    self.valvetrain.intake_lift_mm
                } else {
                    self.valvetrain.exhaust_lift_mm
                },
                intake_base_radius_mm: self.valvetrain.intake_base_radius_mm,
                exhaust_base_radius_mm: self.valvetrain.exhaust_base_radius_mm,
                lobe_separation_deg: self.valvetrain.lsa_deg,
                vva_vtec_rpm: self.valvetrain.vtec_rpm,
                dual_vvt_enabled: self.valvetrain.dual_vvt_enabled,
                intake_cam_advance_deg: self.valvetrain.intake_cam_advance_deg,
                exhaust_cam_retard_deg: self.valvetrain.exhaust_cam_retard_deg,
            },
            intake: BundleIntakeFile {
                induction_type: self.induction.induction_type,
                boost_psi,
                turbo_ar: self.induction.turbo_ar,
                sc_boost_psi: self.induction.sc_boost_psi,
                sc_type: self.induction.sc_type,
                intercooler: self.induction.intercooler,
                plenum_shape: self.induction.plenum_shape,
                plenum_volume_l: self.induction.plenum_volume_l,
                plenum_diameter_mm: self.induction.plenum_diameter_mm,
                auto_plenum_length_cm: derived.plenum_length_cm,
                runner_length_mm: self.induction.runner_len_mm,
                runner_diameter_mm: self.induction.runner_diameter_mm,
                carb_flow_cfm: self.induction.carb_flow_cfm,
                molecular_afr: self.induction.molecular_afr,
                idle_throttle_plate_pct: self.idle_throttle_plate.map(|v| v * 100.0),
                idle_throttle_plate: self.idle_throttle_plate,
                runner_arch: self.induction.runner_arch,
                turbo_pos: self.turbo_pos,
                nodes: self.intake_nodes.clone(),
            },
            exhaust: BundleExhaustFile {
                synthesis: default_synthesis_tag(),
                topology: self.exhaust_topology,
                header_style: self.header_style,
                header_arch: self.header_arch,
                material: self.exhaust_material,
                auto_total_length_mm: exh_total_len_mm,
                acoustics: self.exhaust_acoustics,
                nodes: self.exhaust_nodes.clone(),
            },
            fuel: self.fuel.clone().unwrap_or_default(),
        }
    }

    /// Loads and validates an `EngineConfig` from a modular bundle directory (`assets/engines/<name>/`).
    pub fn load_from_bundle_dir(dir: &Path) -> Result<Self, String> {
        ModularEngineBundle::load_from_dir(dir)?.into_engine_config()
    }
}

impl ModularEngineBundle {
    /// Reconstructs and validates a runnable `EngineConfig` from the 8 modular JSON files.
    pub fn into_engine_config(&self) -> Result<EngineConfig, String> {
        self.fuel.validate()?;

        let layout = match self.engine.architecture.as_deref().map(str::trim) {
            Some(a) if a.eq_ignore_ascii_case("rotary") => EngineLayout::Rotary,
            Some(a) if a.eq_ignore_ascii_case("radial") => EngineLayout::Radial,
            _ => self.engine.layout,
        };

        let cyls = self.engine.cylinders_or_rotors.max(1);
        let bore_mm = self.engine.bore_mm.unwrap_or(86.0).max(20.0);
        let banks = if !self.engine.banks.is_empty() || layout == EngineLayout::Rotary {
            self.engine.banks.clone()
        } else {
            match self.engine.architecture.as_deref().map(str::trim) {
                Some(a) if a.eq_ignore_ascii_case("boxer") => {
                    let half = (cyls / 2).max(1);
                    let rem = cyls.saturating_sub(half).max(1);
                    vec![
                        BankConfig {
                            id: "b0".to_owned(),
                            angle_deg: 90.0,
                            bore_mm,
                            cyls: half,
                            rod_journal_offset_deg: Some(0.0),
                        },
                        BankConfig {
                            id: "b1".to_owned(),
                            angle_deg: -90.0,
                            bore_mm,
                            cyls: rem,
                            rod_journal_offset_deg: Some(180.0),
                        },
                    ]
                }
                Some(a) if a.eq_ignore_ascii_case("v") => {
                    let half = (cyls / 2).max(1);
                    let rem = cyls.saturating_sub(half).max(1);
                    vec![
                        BankConfig {
                            id: "b0".to_owned(),
                            angle_deg: -45.0,
                            bore_mm,
                            cyls: half,
                            rod_journal_offset_deg: None,
                        },
                        BankConfig {
                            id: "b1".to_owned(),
                            angle_deg: 45.0,
                            bore_mm,
                            cyls: rem,
                            rod_journal_offset_deg: None,
                        },
                    ]
                }
                _ => vec![BankConfig {
                    id: "b0".to_owned(),
                    angle_deg: 0.0,
                    bore_mm,
                    cyls,
                    rod_journal_offset_deg: None,
                }],
            }
        };

        let rotary = if layout == EngineLayout::Rotary {
            Some(self.engine.rotary.clone().unwrap_or(RotaryConfig {
                rotor_count: cyls,
                ..Default::default()
            }))
        } else {
            self.engine.rotary.clone()
        };

        let mut overrides = self.engine.overrides.clone();
        if let Some(rod_mm) = self.engine.rod_length_mm {
            overrides.get_or_insert_with(PhysicsOverrides::default).rod_length_mm = Some(rod_mm);
        }

        let link_in_ex = match self.camshaft.cam_pattern.trim() {
            p if p.eq_ignore_ascii_case("single") => true,
            p if p.eq_ignore_ascii_case("split") => false,
            _ => self.camshaft.link_intake_exhaust,
        };

        let in_lift = if self.camshaft.intake_lift_mm > 0.0 {
            self.camshaft.intake_lift_mm
        } else {
            self.camshaft.lift_mm
        };
        let ex_lift = if link_in_ex {
            in_lift
        } else if self.camshaft.exhaust_lift_mm > 0.0 {
            self.camshaft.exhaust_lift_mm
        } else {
            self.camshaft.lift_mm
        };

        let (turbo_boost_psi, sc_boost_psi) = match self.intake.induction_type {
            InductionType::Supercharger => (
                0.0,
                if self.intake.sc_boost_psi > 0.0 {
                    self.intake.sc_boost_psi
                } else {
                    self.intake.boost_psi
                },
            ),
            InductionType::Na => (0.0, 0.0),
            _ => (self.intake.boost_psi, self.intake.sc_boost_psi),
        };

        let idle_plate = self
            .intake
            .idle_throttle_plate
            .or_else(|| self.intake.idle_throttle_plate_pct.map(|pct| pct * 0.01));

        let mut cfg = EngineConfig {
            name: self.engine.name.clone(),
            layout,
            stroke_mm: self.engine.stroke_mm,
            chamber_cc: self
                .engine
                .chamber_cc
                .unwrap_or(self.head.chamber_volume_cc)
                .max(1.0),
            redline_rpm: self.ignition.redline_rpm,
            idle_rpm: self.engine.idle_rpm,
            banks,
            firing_order: self.engine.firing_order.clone(),
            crank_plane: self.engine.crank_plane,
            rotary,
            radial: self.engine.radial.clone(),
            valvetrain: ValvetrainConfig {
                architecture: self.head.valvetrain_type,
                mode: self.camshaft.mode,
                vtec_rpm: self.camshaft.vva_vtec_rpm,
                link_intake_exhaust: link_in_ex,
                intake_duration_deg: self.camshaft.intake_duration_deg,
                intake_lift_mm: in_lift,
                intake_base_radius_mm: self.camshaft.intake_base_radius_mm,
                exhaust_duration_deg: if link_in_ex {
                    self.camshaft.intake_duration_deg
                } else {
                    self.camshaft.exhaust_duration_deg
                },
                exhaust_lift_mm: ex_lift,
                exhaust_base_radius_mm: self.camshaft.exhaust_base_radius_mm,
                lsa_deg: self.camshaft.lobe_separation_deg,
                dual_vvt_enabled: self.camshaft.dual_vvt_enabled,
                intake_cam_advance_deg: self.camshaft.intake_cam_advance_deg,
                exhaust_cam_retard_deg: self.camshaft.exhaust_cam_retard_deg,
                spark_advance_base_deg: self.ignition.spark_advance_base_deg,
                spark_advance_max_deg: self.ignition.spark_advance_max_deg,
                block_temperature_c: self.head.block_temperature_c,
                heat_transfer_coefficient: self.head.heat_transfer_coefficient,
                flow_attenuation: self.head.flow_attenuation.clamp(0.2, 2.5),
            },
            induction: InductionConfig {
                induction_type: self.intake.induction_type,
                turbo_boost_psi,
                turbo_ar: self.intake.turbo_ar,
                sc_boost_psi,
                sc_type: self.intake.sc_type,
                intercooler: self.intake.intercooler,
                plenum_shape: self.intake.plenum_shape,
                runner_len_mm: self.intake.runner_length_mm,
                runner_arch: self.intake.runner_arch,
                plenum_volume_l: self.intake.plenum_volume_l,
                plenum_diameter_mm: self.intake.plenum_diameter_mm,
                runner_diameter_mm: self.intake.runner_diameter_mm,
                carb_flow_cfm: self.intake.carb_flow_cfm,
                molecular_afr: self.intake.molecular_afr,
            },
            turbo_pos: self.intake.turbo_pos,
            intake_nodes: self.intake.nodes.clone(),
            exhaust_topology: self.exhaust.topology,
            header_style: self.exhaust.header_style,
            header_arch: self.exhaust.header_arch,
            exhaust_material: self.exhaust.material,
            exhaust_nodes: self.exhaust.nodes.clone(),
            vehicle: self.vehicle.clone(),
            overrides,
            flywheel_inertia: self.engine.flywheel_inertia,
            idle_throttle_plate: idle_plate,
            target_idle_rpm: self.ignition.target_idle_rpm,
            friction_scale: self.engine.friction_scale,
            valvetrain_type: Some(self.head.valvetrain_type),
            cam_pattern: Some(self.camshaft.cam_pattern.clone()),
            exhaust_acoustics: self.exhaust.acoustics,
            fuel: if self.fuel == FuelConfig::default() {
                None
            } else {
                Some(self.fuel.clone())
            },
            flywheel_mass_kg: self.engine.flywheel_mass_kg,
            idle_profile: self.ignition.idle_profile.clone(),
            limiter_duration_s: Some(self.ignition.limiter_duration_s),
            idle_timing_btdc: Some(self.ignition.idle_timing_btdc),
            governor_mode: Some(self.ignition.governor_mode.clone()),
            per_cyl_blowby_var: Some(self.ignition.per_cyl_blowby_var),
        };

        if self.engine.chamber_cc.is_none() && self.head.chamber_volume_cc <= 0.5 {
            cfg.chamber_cc = cfg.chamber_cc_from_compression_ratio(self.engine.compression_ratio);
        }

        cfg.validate()?;
        Ok(cfg)
    }

    /// Serializes all 8 bundle files as `(relative_path, pretty_json)` pairs.
    pub fn to_json_files(&self) -> Result<[(&'static str, String); 8], String> {
        let ser = |label: &str, s: Result<String, serde_json::Error>| -> Result<String, String> {
            let mut txt = s.map_err(|e| format!("Failed serializing {label}: {e}"))?;
            txt.push('\n');
            Ok(txt)
        };
        Ok([
            ("engine.json", ser("engine.json", serde_json::to_string_pretty(&self.engine))?),
            ("ignition.json", ser("ignition.json", serde_json::to_string_pretty(&self.ignition))?),
            ("vehicle.json", ser("vehicle.json", serde_json::to_string_pretty(&self.vehicle))?),
            ("parts/head.json", ser("parts/head.json", serde_json::to_string_pretty(&self.head))?),
            ("parts/camshaft.json", ser("parts/camshaft.json", serde_json::to_string_pretty(&self.camshaft))?),
            ("parts/intake.json", ser("parts/intake.json", serde_json::to_string_pretty(&self.intake))?),
            ("parts/exhaust.json", ser("parts/exhaust.json", serde_json::to_string_pretty(&self.exhaust))?),
            ("parts/fuel.json", ser("parts/fuel.json", serde_json::to_string_pretty(&self.fuel))?),
        ])
    }

    /// Writes the 8-file modular bundle inside `dir` (creating `dir/parts/` if needed).
    pub fn save_to_dir(&self, dir: &Path) -> Result<(), String> {
        if dir.as_os_str().is_empty() {
            return Err("Bundle directory path cannot be empty".into());
        }
        let parts_dir = dir.join(PARTS_DIR_NAME);
        fs::create_dir_all(&parts_dir)
            .map_err(|e| format!("Failed creating bundle directory '{}': {e}", parts_dir.display()))?;

        let files = self.to_json_files()?;
        for (rel_path, content) in files {
            let target = dir.join(rel_path);
            if let Ok(meta) = fs::symlink_metadata(&target)
                && (meta.file_type().is_symlink() || !meta.file_type().is_file())
            {
                return Err(format!("Refusing symlink or non-file target '{}'", target.display()));
            }
            fs::write(&target, content)
                .map_err(|e| format!("Failed writing bundle file '{}': {e}", target.display()))?;
        }
        Ok(())
    }

    /// Loads an 8-file modular bundle from `dir`.
    pub fn load_from_dir(dir: &Path) -> Result<Self, String> {
        if !dir.is_dir() {
            return Err(format!("Bundle directory '{}' does not exist", dir.display()));
        }
        let read_json = |rel_path: &str| -> Result<String, String> {
            let path = dir.join(rel_path);
            let meta = fs::symlink_metadata(&path)
                .map_err(|e| format!("Missing bundle file '{}': {e}", path.display()))?;
            if meta.file_type().is_symlink() || !meta.file_type().is_file() {
                return Err(format!("Refusing symlink or non-file '{}'", path.display()));
            }
            if meta.len() as usize > MAX_ENGINE_CONFIG_JSON_BYTES {
                return Err(format!("Bundle file '{}' exceeds max size", path.display()));
            }
            fs::read_to_string(&path)
                .map_err(|e| format!("Failed reading bundle file '{}': {e}", path.display()))
        };

        let parse = |rel: &str| -> Result<String, String> { read_json(rel) };
        let engine: BundleEngineFile = serde_json::from_str(&parse("engine.json")?)
            .map_err(|e| format!("Parse error in engine.json: {e}"))?;
        let ignition: BundleIgnitionFile = serde_json::from_str(&parse("ignition.json")?)
            .map_err(|e| format!("Parse error in ignition.json: {e}"))?;
        let vehicle: VehicleConfig = serde_json::from_str(&parse("vehicle.json")?)
            .map_err(|e| format!("Parse error in vehicle.json: {e}"))?;
        let head: BundleHeadFile = serde_json::from_str(&parse("parts/head.json")?)
            .map_err(|e| format!("Parse error in parts/head.json: {e}"))?;
        let camshaft: BundleCamshaftFile = serde_json::from_str(&parse("parts/camshaft.json")?)
            .map_err(|e| format!("Parse error in parts/camshaft.json: {e}"))?;
        let intake: BundleIntakeFile = serde_json::from_str(&parse("parts/intake.json")?)
            .map_err(|e| format!("Parse error in parts/intake.json: {e}"))?;
        let exhaust: BundleExhaustFile = serde_json::from_str(&parse("parts/exhaust.json")?)
            .map_err(|e| format!("Parse error in parts/exhaust.json: {e}"))?;
        let fuel: FuelConfig = serde_json::from_str(&parse("parts/fuel.json")?)
            .map_err(|e| format!("Parse error in parts/fuel.json: {e}"))?;

        Ok(Self {
            engine,
            ignition,
            vehicle,
            head,
            camshaft,
            intake,
            exhaust,
            fuel,
        })
    }
}

fn compute_polyline_length_mm(nodes: &[PipeNode3D], unit_mm: f64) -> f64 {
    if nodes.len() < 2 {
        return 0.0;
    }
    let mut len = 0.0;
    for w in nodes.windows(2) {
        let dx = w[1].x - w[0].x;
        let dy = w[1].y - w[0].y;
        let dz = w[1].z - w[0].z;
        let seg = (dx * dx + dy * dy + dz * dz).sqrt() * unit_mm;
        if seg.is_finite() && seg > 0.0 {
            len += seg;
        }
    }
    len
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn load_preset(filename: &str) -> EngineConfig {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("assets")
            .join("engines")
            .join(filename);
        let raw = fs::read_to_string(&path).unwrap();
        EngineConfig::from_json_str(&raw).unwrap()
    }

    #[test]
    fn modular_bundle_roundtrips_all_8_presets_and_disk_folder() {
        let presets = [
            "moto_155_sohc_vva.json",
            "moto_250_single_dohc.json",
            "moto_1000_i4_superbike.json",
            "car_v8_xpipe.json",
            "car_boxer_ej25_turbo.json",
            "car_v8_twinturbo_dct.json",
            "car_rotary_2rotor.json",
            "car_60cyl_stress.json",
        ];

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let tmp_root = std::env::temp_dir().join(format!("engine_sim_bundle_test_{nanos}"));

        for name in presets {
            let cfg = load_preset(name);
            let bundle = cfg.to_modular_bundle();
            let files = bundle.to_json_files().expect("serialize 8 bundle files");
            assert_eq!(files.len(), 8);
            for (rel, content) in &files {
                assert!(!content.trim().is_empty(), "{name}: empty {rel}");
            }

            let folder = tmp_root.join(name.trim_end_matches(".json"));
            bundle.save_to_dir(&folder).expect("save modular bundle folder");
            let loaded_bundle = ModularEngineBundle::load_from_dir(&folder)
                .expect("load modular bundle folder");
            let restored = loaded_bundle
                .into_engine_config()
                .expect("convert modular bundle back to EngineConfig");

            assert_eq!(restored.name, cfg.name);
            assert_eq!(restored.layout, cfg.layout);
            assert_eq!(restored.total_cylinders(), cfg.total_cylinders());
            assert!((restored.stroke_mm - cfg.stroke_mm).abs() < 1e-9);
            assert!((restored.chamber_cc - cfg.chamber_cc).abs() < 1e-9);
            assert!((restored.redline_rpm - cfg.redline_rpm).abs() < 1e-9);
            assert_eq!(restored.exhaust_topology, cfg.exhaust_topology);
            assert_eq!(restored.header_style, cfg.header_style);
            assert_eq!(restored.exhaust_nodes.len(), cfg.exhaust_nodes.len());
            assert_eq!(restored.intake_nodes.len(), cfg.intake_nodes.len());

            let orig_d = cfg.auto_physics();
            let rest_d = restored.auto_physics();
            assert!((orig_d.disp_cc - rest_d.disp_cc).abs() < 1e-6);
            assert!((orig_d.compression_ratio - rest_d.compression_ratio).abs() < 1e-6);
            assert_eq!(orig_d.ignition_wire_angles_deg, rest_d.ignition_wire_angles_deg);
        }

        let _ = fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn modular_bundle_synthesizes_minimal_designer_schema() {
        let mut cfg = load_preset("car_boxer_ej25_turbo.json");
        let mut bundle = cfg.to_modular_bundle();
        // Simulate minimal Designer JSON where banks & raw chamber_cc are omitted
        bundle.engine.banks.clear();
        bundle.engine.chamber_cc = None;
        bundle.head.chamber_volume_cc = 0.0;
        bundle.engine.compression_ratio = 10.5;
        bundle.fuel = FuelConfig::from_preset_id("e85");

        cfg = bundle.into_engine_config().expect("minimal bundle must convert");
        assert_eq!(cfg.banks.len(), 2);
        assert_eq!(cfg.total_cylinders(), 4);
        assert!((cfg.auto_physics().compression_ratio - 10.5).abs() < 0.05);
    }

    #[test]
    fn dyno_off_forces_zero_torque_and_power_in_snapshot() {
        use crate::engine::SimulationEngine;
        use crate::types::{ControlCommand, TelemetrySnapshot};

        let cfg = load_preset("moto_155_sohc_vva.json");
        let mut sim = SimulationEngine::new(cfg);
        sim.apply_command(ControlCommand::SetIgnition(true));
        sim.apply_command(ControlCommand::SetStarter(true));
        sim.apply_command(ControlCommand::SetThrottle(85.0));

        for _ in 0..100 {
            sim.step_frame(0.005, |_, _| {});
        }
        sim.apply_command(ControlCommand::SetStarter(false));

        // Verify dyno ON with hold produces measurable positive dyno torque & power
        sim.apply_command(ControlCommand::SetDyno(true));
        sim.apply_command(ControlCommand::SetDynoHold(true));
        sim.apply_command(ControlCommand::SetDynoHoldRpm(4500.0));
        for _ in 0..80 {
            sim.step_frame(0.005, |_, _| {});
        }
        let mut snap_on = TelemetrySnapshot::default();
        sim.build_snapshot(&mut snap_on);
        assert!(snap_on.dyno_on);
        assert!(
            snap_on.rpm > 1500.0 && snap_on.power_hp.abs() > 0.1,
            "expected active dyno ON load above 0.1 HP, got rpm={} hp={}",
            snap_on.rpm,
            snap_on.power_hp
        );

        // Switching dyno OFF must strictly zero torque and power readings in telemetry snapshot
        sim.apply_command(ControlCommand::SetDyno(false));
        for _ in 0..10 {
            sim.step_frame(0.005, |_, _| {});
        }
        let mut snap_off = TelemetrySnapshot::default();
        sim.build_snapshot(&mut snap_off);
        assert!(!snap_off.dyno_on);
        assert_eq!(snap_off.torque_nm, 0.0);
        assert_eq!(snap_off.torque_lbft, 0.0);
        assert_eq!(snap_off.power_hp, 0.0);
        assert_eq!(snap_off.power_kw, 0.0);
    }

    #[test]
    fn optional_fuel_flow_attenuation_and_idle_timing_apply_at_runtime() {
        use crate::engine::SimulationEngine;

        let mut cfg = load_preset("moto_155_sohc_vva.json");
        cfg.fuel = Some(FuelConfig::from_preset_id("e85"));
        cfg.valvetrain.flow_attenuation = 0.72;
        cfg.idle_timing_btdc = Some(14.0);
        cfg.limiter_duration_s = Some(0.08);

        let sim = SimulationEngine::new(cfg);
        assert!(
            (sim.valvetrain.combustion.stoich_afr - 9.8).abs() < 0.2,
            "expected E85 stoich AFR ~9.8, got {}",
            sim.valvetrain.combustion.stoich_afr
        );
        assert!((sim.valvetrain.controller.flow_attenuation - 0.72).abs() < 1e-6);
        assert!((sim.valvetrain.spark.spark_advance_base_deg - 14.0).abs() < 1e-6);
    }
}
