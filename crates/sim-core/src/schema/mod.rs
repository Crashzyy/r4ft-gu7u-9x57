pub mod bundle;

use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

use crate::types::MAX_CYLS;

const MAX_ENGINE_CONFIG_JSON_BYTES: usize = 4 * 1024 * 1024;
const MAX_PIPE_NODES_PER_SIDE: usize = 256;
const MAX_VEHICLE_GEARS: usize = 12;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum EngineLayout {
    #[default]
    Piston,
    Radial,
    Rotary,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum CrankPlane {
    #[default]
    EvenFire,
    CrossPlane,
    FlatPlane,
    RadialMaster,
    Rotary2to3,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum ValvetrainType {
    #[serde(alias = "SOHC_2V")]
    Sohc2V,
    #[serde(alias = "SOHC_4V_VVA")]
    Sohc4V,
    #[default]
    #[serde(alias = "DOHC_4V_VVT")]
    Dohc4V,
    #[serde(alias = "ROTARY_PORT")]
    RotaryPort,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum CamMode {
    #[default]
    Standard,
    #[serde(alias = "vtec")]
    VtecVva,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum RotaryPorting {
    #[default]
    SidePort,
    PeripheralPort,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum InductionType {
    #[default]
    Na,
    Turbo,
    TwinTurbo,
    Supercharger,
    Twincharged,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum SuperchargerType {
    Roots,
    TwinScrew,
    #[default]
    Centrifugal,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum PlenumShape {
    #[default]
    SinglePlane,
    DualPlane,
    Itb,
    ItbPlenum,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum ExhaustTopology {
    #[default]
    SingleMerge,
    TrueDual,
    HPipe,
    XPipe,
    Zoomies,
    OpenDownpipe,
    None,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum HeaderStyle {
    Log,
    #[default]
    Equal,
    Uel,
    TriY,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum ExhaustMaterial {
    CastIron,
    #[default]
    Stainless,
    Titanium,
    Inconel,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum PipeNodeType {
    Filter,
    Intercooler,
    Supercharger,
    Plenum,
    Collector,
    #[default]
    Bend,
    Cat,
    Resonator,
    Muffler,
    Silencer,
    Tip,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum MufflerStyle {
    #[default]
    Chambered,
    Straight,
    SFlow,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum VehicleType {
    #[default]
    Mobil,
    Motor,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum DriveType {
    #[default]
    Rwd,
    Fwd,
    Awd,
    Chain,
    Belt,
    Shaft,
    Cvt,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum TransmissionType {
    #[default]
    Manual,
    Dct,
    Auto,
    Cvt,
    Sequential,
    Quickshifter,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct Vec3Pos {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BankConfig {
    pub id: String,
    pub angle_deg: f64,
    pub bore_mm: f64,
    pub cyls: usize,
    #[serde(default)]
    pub rod_journal_offset_deg: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RotaryConfig {
    #[serde(default = "default_rotors")]
    pub rotor_count: usize,
    #[serde(default = "default_eccentricity_mm")]
    pub eccentricity_mm: f64,
    #[serde(default = "default_generating_radius_mm")]
    pub generating_radius_mm: f64,
    #[serde(default = "default_rotor_width_mm")]
    pub rotor_width_mm: f64,
    #[serde(default)]
    pub porting: RotaryPorting,
}

fn default_rotors() -> usize { 2 }
fn default_eccentricity_mm() -> f64 { 15.0 }
fn default_generating_radius_mm() -> f64 { 105.0 }
fn default_rotor_width_mm() -> f64 { 80.0 }

impl Default for RotaryConfig {
    fn default() -> Self {
        Self {
            rotor_count: 2,
            eccentricity_mm: 15.0,
            generating_radius_mm: 105.0,
            rotor_width_mm: 80.0,
            porting: RotaryPorting::PeripheralPort,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RadialConfig {
    #[serde(default)]
    pub master_rod_cyl: usize,
    #[serde(default = "default_link_pin_mm")]
    pub link_pin_radius_mm: f64,
}

fn default_link_pin_mm() -> f64 { 32.0 }

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ValvetrainConfig {
    #[serde(default)]
    pub architecture: ValvetrainType,
    #[serde(default)]
    pub mode: CamMode,
    #[serde(default = "default_vtec_rpm")]
    pub vtec_rpm: f64,
    #[serde(default = "default_true")]
    pub link_intake_exhaust: bool,
    #[serde(default = "default_duration_deg")]
    pub intake_duration_deg: f64,
    #[serde(default = "default_lift_mm")]
    pub intake_lift_mm: f64,
    #[serde(default = "default_base_radius_mm")]
    pub intake_base_radius_mm: f64,
    #[serde(default = "default_duration_deg")]
    pub exhaust_duration_deg: f64,
    #[serde(default = "default_lift_mm")]
    pub exhaust_lift_mm: f64,
    #[serde(default = "default_base_radius_mm")]
    pub exhaust_base_radius_mm: f64,
    #[serde(default = "default_lsa_deg")]
    pub lsa_deg: f64,
    #[serde(default)]
    pub dual_vvt_enabled: bool,
    #[serde(default)]
    pub intake_cam_advance_deg: f64,
    #[serde(default)]
    pub exhaust_cam_retard_deg: f64,
    #[serde(default = "default_spark_base")]
    pub spark_advance_base_deg: f64,
    #[serde(default = "default_spark_max")]
    pub spark_advance_max_deg: f64,
    #[serde(default = "default_block_temp_c")]
    pub block_temperature_c: f64,
    #[serde(default = "default_htc")]
    pub heat_transfer_coefficient: f64,
    #[serde(default = "default_flow_attenuation")]
    pub flow_attenuation: f64,
}

fn default_true() -> bool { true }
fn default_vtec_rpm() -> f64 { 6500.0 }
fn default_duration_deg() -> f64 { 244.0 }
fn default_lift_mm() -> f64 { 10.0 }
fn default_base_radius_mm() -> f64 { 16.0 }
fn default_lsa_deg() -> f64 { 110.0 }
fn default_spark_base() -> f64 { 12.0 }
fn default_spark_max() -> f64 { 34.0 }
fn default_block_temp_c() -> f64 { 92.0 }
fn default_htc() -> f64 { 185.0 }
fn default_flow_attenuation() -> f64 { 1.0 }

impl Default for ValvetrainConfig {
    fn default() -> Self {
        Self {
            architecture: ValvetrainType::Dohc4V,
            mode: CamMode::Standard,
            vtec_rpm: default_vtec_rpm(),
            link_intake_exhaust: true,
            intake_duration_deg: default_duration_deg(),
            intake_lift_mm: default_lift_mm(),
            intake_base_radius_mm: default_base_radius_mm(),
            exhaust_duration_deg: default_duration_deg(),
            exhaust_lift_mm: default_lift_mm(),
            exhaust_base_radius_mm: default_base_radius_mm(),
            lsa_deg: default_lsa_deg(),
            dual_vvt_enabled: false,
            intake_cam_advance_deg: 0.0,
            exhaust_cam_retard_deg: 0.0,
            spark_advance_base_deg: default_spark_base(),
            spark_advance_max_deg: default_spark_max(),
            block_temperature_c: default_block_temp_c(),
            heat_transfer_coefficient: default_htc(),
            flow_attenuation: default_flow_attenuation(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InductionConfig {
    #[serde(rename = "type", default)]
    pub induction_type: InductionType,
    #[serde(default = "default_turbo_boost")]
    pub turbo_boost_psi: f64,
    #[serde(default = "default_turbo_ar")]
    pub turbo_ar: f64,
    #[serde(default = "default_sc_boost")]
    pub sc_boost_psi: f64,
    #[serde(default)]
    pub sc_type: SuperchargerType,
    #[serde(default = "default_true")]
    pub intercooler: bool,
    #[serde(default)]
    pub plenum_shape: PlenumShape,
    #[serde(default = "default_runner_len")]
    pub runner_len_mm: f64,
    #[serde(default = "default_runner_arch")]
    pub runner_arch: Vec3Pos,
    #[serde(default)]
    pub plenum_volume_l: Option<f64>,
    #[serde(default)]
    pub plenum_diameter_mm: Option<f64>,
    #[serde(default)]
    pub runner_diameter_mm: Option<f64>,
    #[serde(default)]
    pub carb_flow_cfm: Option<f64>,
    #[serde(default)]
    pub molecular_afr: Option<f64>,
}

fn default_turbo_boost() -> f64 { 14.0 }
fn default_turbo_ar() -> f64 { 0.68 }
fn default_sc_boost() -> f64 { 9.0 }
fn default_runner_len() -> f64 { 220.0 }
fn default_runner_arch() -> Vec3Pos { Vec3Pos { x: -0.22, y: 0.68, z: 0.0 } }

impl Default for InductionConfig {
    fn default() -> Self {
        Self {
            induction_type: InductionType::Na,
            turbo_boost_psi: default_turbo_boost(),
            turbo_ar: default_turbo_ar(),
            sc_boost_psi: default_sc_boost(),
            sc_type: SuperchargerType::Centrifugal,
            intercooler: true,
            plenum_shape: PlenumShape::SinglePlane,
            runner_len_mm: default_runner_len(),
            runner_arch: default_runner_arch(),
            plenum_volume_l: None,
            plenum_diameter_mm: None,
            runner_diameter_mm: None,
            carb_flow_cfm: None,
            molecular_afr: None,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PipeNode3D {
    pub id: String,
    #[serde(rename = "type")]
    pub node_type: PipeNodeType,
    pub label: String,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub diameter_mm: f64,
    #[serde(default)]
    pub muffler_style: Option<MufflerStyle>,
    #[serde(default)]
    pub damping_db: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VehicleConfig {
    #[serde(rename = "type", default)]
    pub vehicle_type: VehicleType,
    #[serde(default = "default_mass_kg")]
    pub mass_kg: f64,
    #[serde(default = "default_rider_kg")]
    pub rider_kg: f64,
    #[serde(default)]
    pub drive: DriveType,
    #[serde(default)]
    pub trans_type: TransmissionType,
    #[serde(default = "default_front_sprocket")]
    pub front_sprocket: u16,
    #[serde(default = "default_rear_sprocket")]
    pub rear_sprocket: u16,
    #[serde(default = "default_wheel_in")]
    pub wheel_in: f64,
    #[serde(default = "default_diff_ratio")]
    pub diff_ratio: f64,
    #[serde(default = "default_gears")]
    pub gears: Vec<f64>,
    #[serde(default)]
    pub flex_stiffness_nm_rad: Option<f64>,
    #[serde(default)]
    pub flex_damping: Option<f64>,
}

fn default_mass_kg() -> f64 { 1350.0 }
fn default_rider_kg() -> f64 { 75.0 }
fn default_front_sprocket() -> u16 { 16 }
fn default_rear_sprocket() -> u16 { 42 }
fn default_wheel_in() -> f64 { 17.0 }
fn default_diff_ratio() -> f64 { 3.73 }
fn default_gears() -> Vec<f64> { vec![3.1, 2.1, 1.5, 1.15, 0.92, 0.74] }

impl Default for VehicleConfig {
    fn default() -> Self {
        Self {
            vehicle_type: VehicleType::Mobil,
            mass_kg: default_mass_kg(),
            rider_kg: default_rider_kg(),
            drive: DriveType::Rwd,
            trans_type: TransmissionType::Manual,
            front_sprocket: default_front_sprocket(),
            rear_sprocket: default_rear_sprocket(),
            wheel_in: default_wheel_in(),
            diff_ratio: default_diff_ratio(),
            gears: default_gears(),
            flex_stiffness_nm_rad: None,
            flex_damping: None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct ExhaustAcousticsConfig {
    #[serde(default)]
    pub muffler_volume_cc: Option<f64>,
    #[serde(default)]
    pub chamber_damping: Option<f64>,
    #[serde(default)]
    pub tailpipe_length_mm: Option<f64>,
    #[serde(default)]
    pub tailpipe_diameter_mm: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct PhysicsOverrides {
    pub crank_inertia_kg_m2: Option<f64>,
    pub flywheel_inertia_kg_m2: Option<f64>,
    pub rod_length_mm: Option<f64>,
    pub simulation_freq_hz: Option<f64>,
    pub fluid_substeps: Option<usize>,
    pub max_sle_solver_steps: Option<usize>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EngineConfig {
    pub name: String,
    #[serde(default)]
    pub layout: EngineLayout,
    pub stroke_mm: f64,
    pub chamber_cc: f64,
    pub redline_rpm: f64,
    #[serde(default = "default_idle_rpm")]
    pub idle_rpm: f64,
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
    pub valvetrain: ValvetrainConfig,
    #[serde(default)]
    pub induction: InductionConfig,
    #[serde(default = "default_turbo_pos")]
    pub turbo_pos: Vec3Pos,
    #[serde(default)]
    pub intake_nodes: Vec<PipeNode3D>,
    #[serde(default)]
    pub exhaust_topology: ExhaustTopology,
    #[serde(default)]
    pub header_style: HeaderStyle,
    #[serde(default = "default_header_arch")]
    pub header_arch: Vec3Pos,
    #[serde(default)]
    pub exhaust_material: ExhaustMaterial,
    #[serde(default)]
    pub exhaust_nodes: Vec<PipeNode3D>,
    #[serde(default)]
    pub vehicle: VehicleConfig,
    #[serde(default)]
    pub overrides: Option<PhysicsOverrides>,
    #[serde(default)]
    pub flywheel_inertia: Option<f64>,
    #[serde(default)]
    pub idle_throttle_plate: Option<f64>,
    #[serde(default)]
    pub target_idle_rpm: Option<f64>,
    #[serde(default)]
    pub friction_scale: Option<f64>,
    #[serde(default)]
    pub valvetrain_type: Option<ValvetrainType>,
    #[serde(default)]
    pub cam_pattern: Option<String>,
    #[serde(default)]
    pub exhaust_acoustics: Option<ExhaustAcousticsConfig>,
    #[serde(default)]
    pub fuel: Option<FuelConfig>,
    #[serde(default)]
    pub flywheel_mass_kg: Option<f64>,
    #[serde(default)]
    pub idle_profile: Option<String>,
    #[serde(default)]
    pub limiter_duration_s: Option<f64>,
    #[serde(default)]
    pub idle_timing_btdc: Option<f64>,
    #[serde(default)]
    pub governor_mode: Option<String>,
    #[serde(default)]
    pub per_cyl_blowby_var: Option<f64>,
}

impl Default for EngineConfig {
    fn default() -> Self {
        Self {
            name: "Default Engine".to_owned(),
            layout: EngineLayout::Piston,
            stroke_mm: 86.0,
            chamber_cc: 48.0,
            redline_rpm: 7_000.0,
            idle_rpm: default_idle_rpm(),
            banks: vec![BankConfig {
                id: "b0".to_owned(),
                angle_deg: 0.0,
                bore_mm: 86.0,
                cyls: 4,
                rod_journal_offset_deg: None,
            }],
            firing_order: Some(vec![0, 2, 3, 1]),
            crank_plane: CrankPlane::EvenFire,
            rotary: None,
            radial: None,
            valvetrain: ValvetrainConfig::default(),
            induction: InductionConfig::default(),
            turbo_pos: default_turbo_pos(),
            intake_nodes: Vec::new(),
            exhaust_topology: ExhaustTopology::SingleMerge,
            header_style: HeaderStyle::Equal,
            header_arch: default_header_arch(),
            exhaust_material: ExhaustMaterial::Stainless,
            exhaust_nodes: Vec::new(),
            vehicle: VehicleConfig::default(),
            overrides: None,
            flywheel_inertia: None,
            idle_throttle_plate: None,
            target_idle_rpm: None,
            friction_scale: None,
            valvetrain_type: None,
            cam_pattern: None,
            exhaust_acoustics: None,
            fuel: None,
            flywheel_mass_kg: None,
            idle_profile: None,
            limiter_duration_s: None,
            idle_timing_btdc: None,
            governor_mode: None,
            per_cyl_blowby_var: None,
        }
    }
}

fn default_idle_rpm() -> f64 { 900.0 }
fn default_turbo_pos() -> Vec3Pos { Vec3Pos { x: 0.96, y: -0.06, z: -0.48 } }
fn default_header_arch() -> Vec3Pos { Vec3Pos { x: 0.55, y: -0.46, z: 0.35 } }

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FuelConfig {
    #[serde(default = "default_fuel_preset_id")]
    pub preset_id: String,
    #[serde(default = "default_fuel_label")]
    pub label: String,
    #[serde(default = "default_fuel_energy_kj_g")]
    pub energy_density_kj_g: f64,
    #[serde(default = "default_fuel_stoich_afr")]
    pub stoich_afr: f64,
    #[serde(default = "default_fuel_max_eff")]
    pub max_burning_efficiency: f64,
    #[serde(default = "default_fuel_rand")]
    pub burning_efficiency_randomness: f64,
    #[serde(default = "default_fuel_dilution")]
    pub max_dilution_effect: f64,
}

fn default_fuel_preset_id() -> String { "ron92".to_owned() }
fn default_fuel_label() -> String { "Bensin RON 92".to_owned() }
fn default_fuel_energy_kj_g() -> f64 { 46.4 }
fn default_fuel_stoich_afr() -> f64 { 14.7 }
fn default_fuel_max_eff() -> f64 { 0.76 }
fn default_fuel_rand() -> f64 { 0.14 }
fn default_fuel_dilution() -> f64 { 7.0 }

impl Default for FuelConfig {
    fn default() -> Self {
        Self::from_preset_id("ron92")
    }
}

impl FuelConfig {
    /// Returns a calibrated `FuelConfig` preset for `"ron92"`, `"ron98"`, `"e85"`, `"meth"`, or `"nitro"`.
    pub fn from_preset_id(id: &str) -> Self {
        match id.trim().to_ascii_lowercase().as_str() {
            "ron98" | "ron_98" | "98" => Self {
                preset_id: "ron98".to_owned(),
                label: "Bensin RON 98".to_owned(),
                energy_density_kj_g: 48.1,
                stoich_afr: 14.2,
                max_burning_efficiency: 0.80,
                burning_efficiency_randomness: 0.16,
                max_dilution_effect: 8.2,
            },
            "e85" => Self {
                preset_id: "e85".to_owned(),
                label: "E85 Ethanol".to_owned(),
                energy_density_kj_g: 32.8,
                stoich_afr: 9.8,
                max_burning_efficiency: 0.86,
                burning_efficiency_randomness: 0.18,
                max_dilution_effect: 9.0,
            },
            "meth" | "methanol" => Self {
                preset_id: "meth".to_owned(),
                label: "Methanol Race".to_owned(),
                energy_density_kj_g: 22.7,
                stoich_afr: 6.4,
                max_burning_efficiency: 0.89,
                burning_efficiency_randomness: 0.22,
                max_dilution_effect: 10.5,
            },
            "nitro" | "nitromethane" => Self {
                preset_id: "nitro".to_owned(),
                label: "Nitromethane".to_owned(),
                energy_density_kj_g: 11.3,
                stoich_afr: 1.7,
                max_burning_efficiency: 0.93,
                burning_efficiency_randomness: 0.30,
                max_dilution_effect: 12.0,
            },
            _ => Self {
                preset_id: "ron92".to_owned(),
                label: "Bensin RON 92".to_owned(),
                energy_density_kj_g: 46.4,
                stoich_afr: 14.7,
                max_burning_efficiency: 0.76,
                burning_efficiency_randomness: 0.14,
                max_dilution_effect: 7.0,
            },
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        if !self.energy_density_kj_g.is_finite()
            || self.energy_density_kj_g <= 1.0
            || self.energy_density_kj_g > 150.0
        {
            return Err("fuel.energy_density_kj_g must be finite and in (1.0, 150.0]".into());
        }
        if !self.stoich_afr.is_finite() || self.stoich_afr < 1.0 || self.stoich_afr > 35.0 {
            return Err("fuel.stoich_afr must be finite and in [1.0, 35.0]".into());
        }
        if !self.max_burning_efficiency.is_finite()
            || self.max_burning_efficiency <= 0.1
            || self.max_burning_efficiency > 1.0
        {
            return Err("fuel.max_burning_efficiency must be finite and in (0.1, 1.0]".into());
        }
        if !self.burning_efficiency_randomness.is_finite()
            || self.burning_efficiency_randomness < 0.0
            || self.burning_efficiency_randomness > 1.0
        {
            return Err(
                "fuel.burning_efficiency_randomness must be finite and in [0.0, 1.0]".into(),
            );
        }
        if !self.max_dilution_effect.is_finite()
            || self.max_dilution_effect < 0.0
            || self.max_dilution_effect > 50.0
        {
            return Err("fuel.max_dilution_effect must be finite and in [0.0, 50.0]".into());
        }
        Ok(())
    }
}

#[derive(Debug, Clone)]
pub struct DerivedPhysics {
    pub total_cyls: usize,
    pub disp_cc: f64,
    pub disp_ci: f64,
    pub compression_ratio: f64,
    pub crank_radius_m: f64,
    pub rod_length_m: f64,
    pub deck_height_m: f64,
    pub crank_flywheel_inertia: f64,
    pub conrod_inertia: f64,
    pub conrod_mass_kg: f64,
    pub piston_mass_kg: f64,
    pub starter_torque_nm: f64,
    pub starter_target_rpm: f64,
    pub sim_freq_hz: f64,
    pub fluid_substeps: usize,
    pub max_sle_solver_steps: usize,
    pub intake_valve_area_m2: f64,
    pub exhaust_valve_area_m2: f64,
    pub valvetrain_friction_coeff: f64,
    pub friction_scale: f64,
    pub valve_float_rpm: f64,
    pub target_idle_rpm: f64,
    pub idle_throttle_plate: f64,
    pub max_clutch_torque_nm: f64,
    pub rolling_resistance_n: f64,
    pub effective_final_drive: f64,
    pub flex_stiffness_nm_rad: f64,
    pub flex_damping: f64,
    pub throw_mm: f64,
    pub chamber_cc: f64,
    pub plenum_length_cm: f64,
    pub runner_area_m2: f64,
    pub flywheel_inertia_kg_m2: f64,
    pub total_inertia_kg_m2: f64,
    pub estimated_hp: f64,
    pub power_to_weight_hp_per_ton: f64,
    pub rod_journal_angles_deg: Vec<f64>,
    pub cam_lobe_angles_deg: Vec<f64>,
    pub ignition_wire_angles_deg: Vec<f64>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct PipeMeshMetrics {
    pub total_length_mm: f64,
    pub internal_volume_liters: f64,
    pub max_bend_angle_deg: f64,
    pub total_bend_angle_deg: f64,
    pub bend_loss_k: f64,
    pub cell_count_1d: usize,
    pub helmholtz_ram_rpm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamProfileEntry {
    pub id: String,
    pub name: String,
    pub architecture: ValvetrainType,
    pub intake_duration_deg: f64,
    pub intake_lift_mm: f64,
    pub exhaust_duration_deg: f64,
    pub exhaust_lift_mm: f64,
    pub lsa_deg: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HeadFlowCurve {
    pub id: String,
    pub architecture: ValvetrainType,
    pub lift_mm: Vec<f64>,
    pub intake_cfm: Vec<f64>,
    pub exhaust_cfm: Vec<f64>,
}

#[inline]
fn finite_or(v: f64, fallback: f64) -> f64 {
    if v.is_finite() { v } else { fallback }
}

fn validate_pipe_nodes(nodes: &[PipeNode3D], label: &str) -> Result<(), String> {
    if nodes.len() > MAX_PIPE_NODES_PER_SIDE {
        return Err(format!(
            "{label} exceeds maximum {MAX_PIPE_NODES_PER_SIDE} nodes"
        ));
    }
    for (idx, n) in nodes.iter().enumerate() {
        if !n.x.is_finite() || !n.y.is_finite() || !n.z.is_finite() {
            return Err(format!(
                "Invalid {label} node[{idx}] '{}': non-finite coordinates",
                n.id
            ));
        }
        if !n.diameter_mm.is_finite() || n.diameter_mm <= 0.0 || n.diameter_mm > 2000.0 {
            return Err(format!(
                "Invalid {label} node[{idx}] '{}': diameter_mm must be finite and in (0, 2000]",
                n.id
            ));
        }
        if let Some(db) = n.damping_db
            && (!db.is_finite() || db < 0.0)
        {
            return Err(format!(
                "Invalid {label} node[{idx}] '{}': damping_db must be finite and >= 0",
                n.id
            ));
        }
    }
    Ok(())
}

impl EngineConfig {
    pub fn from_json_str(json: &str) -> Result<Self, String> {
        if json.len() > MAX_ENGINE_CONFIG_JSON_BYTES {
            return Err(format!(
                "JSON payload too large ({} bytes > max {MAX_ENGINE_CONFIG_JSON_BYTES})",
                json.len()
            ));
        }
        let cfg: Self = serde_json::from_str(json).map_err(|e| format!("JSON parse error: {e}"))?;
        cfg.validate()?;
        Ok(cfg)
    }

    pub fn to_json_pretty(&self) -> Result<String, String> {
        serde_json::to_string_pretty(self).map_err(|e| format!("JSON serialize error: {e}"))
    }

    pub fn total_cylinders(&self) -> usize {
        if self.layout == EngineLayout::Rotary {
            self.rotary
                .as_ref()
                .map(|r| r.rotor_count.clamp(1, MAX_CYLS))
                .unwrap_or(2)
        } else {
            self.banks
                .iter()
                .fold(0usize, |acc, b| acc.saturating_add(b.cyls.max(1)))
                .clamp(1, MAX_CYLS)
        }
    }

    #[inline]
    pub fn effective_valvetrain_type(&self) -> ValvetrainType {
        if self.layout == EngineLayout::Rotary {
            ValvetrainType::RotaryPort
        } else {
            self.valvetrain_type.unwrap_or(self.valvetrain.architecture)
        }
    }

    #[inline]
    pub fn effective_idle_rpm(&self) -> f64 {
        self.target_idle_rpm
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(self.idle_rpm)
    }

    #[inline]
    pub fn effective_link_intake_exhaust(&self) -> bool {
        match self.cam_pattern.as_deref().map(str::trim) {
            Some(p) if p.eq_ignore_ascii_case("single") => true,
            Some(p) if p.eq_ignore_ascii_case("split") => false,
            _ => self.valvetrain.link_intake_exhaust,
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.name.trim().is_empty() {
            return Err("Engine name cannot be empty".into());
        }
        if !self.stroke_mm.is_finite() || self.stroke_mm <= 1.0 || self.stroke_mm > 1000.0 {
            return Err("stroke_mm must be finite and in (1.0, 1000.0]".into());
        }
        if !self.chamber_cc.is_finite() || self.chamber_cc <= 0.5 || self.chamber_cc > 100_000.0 {
            return Err("chamber_cc must be finite and in (0.5, 100000.0]".into());
        }
        if !self.redline_rpm.is_finite()
            || self.redline_rpm < 500.0
            || self.redline_rpm > 35_000.0
        {
            return Err("redline_rpm must be finite and in [500, 35000]".into());
        }
        if !self.idle_rpm.is_finite() || self.idle_rpm < 100.0 || self.idle_rpm > 20_000.0 {
            return Err("idle_rpm must be finite and in [100, 20000]".into());
        }

        if self.layout == EngineLayout::Rotary {
            let Some(ref r) = self.rotary else {
                return Err("Rotary layout requires rotary configuration".into());
            };
            if r.rotor_count == 0 || r.rotor_count > MAX_CYLS {
                return Err(format!(
                    "rotary.rotor_count must be in 1..={MAX_CYLS}, got {}",
                    r.rotor_count
                ));
            }
            if !r.eccentricity_mm.is_finite()
                || r.eccentricity_mm <= 0.0
                || !r.generating_radius_mm.is_finite()
                || r.generating_radius_mm <= 0.0
                || !r.rotor_width_mm.is_finite()
                || r.rotor_width_mm <= 0.0
            {
                return Err("Rotary geometry dimensions must be finite and > 0".into());
            }
        } else {
            if self.banks.is_empty() {
                return Err("At least 1 cylinder bank is required".into());
            }
            let mut total_cyls = 0usize;
            for b in &self.banks {
                if !b.angle_deg.is_finite() {
                    return Err(format!("Invalid bank '{}': angle_deg must be finite", b.id));
                }
                if !b.bore_mm.is_finite() || b.bore_mm <= 5.0 || b.bore_mm > 1000.0 {
                    return Err(format!(
                        "Invalid bank '{}': bore_mm must be finite and in (5.0, 1000.0]",
                        b.id
                    ));
                }
                if b.cyls == 0 || b.cyls > MAX_CYLS {
                    return Err(format!(
                        "Invalid bank '{}': cyls must be in 1..={MAX_CYLS}",
                        b.id
                    ));
                }
                if let Some(off) = b.rod_journal_offset_deg
                    && !off.is_finite()
                {
                    return Err(format!(
                        "Invalid bank '{}': rod_journal_offset_deg must be finite",
                        b.id
                    ));
                }
                total_cyls = total_cyls
                    .checked_add(b.cyls)
                    .ok_or_else(|| "Total cylinder count overflow".to_owned())?;
            }
            if total_cyls == 0 || total_cyls > MAX_CYLS {
                return Err(format!(
                    "Total cylinders {total_cyls} must be in 1..={MAX_CYLS}"
                ));
            }
            if self.layout == EngineLayout::Radial
                && let Some(ref rad) = self.radial
                && (!rad.link_pin_radius_mm.is_finite() || rad.link_pin_radius_mm <= 0.0)
            {
                return Err("radial.link_pin_radius_mm must be finite and > 0".into());
            }
        }

        if let Some(ref order) = self.firing_order
            && order.len() > MAX_CYLS
        {
            return Err(format!(
                "firing_order length {} exceeds MAX_CYLS ({MAX_CYLS})",
                order.len()
            ));
        }

        let vt = &self.valvetrain;
        if !vt.vtec_rpm.is_finite()
            || vt.vtec_rpm <= 0.0
            || !vt.intake_duration_deg.is_finite()
            || vt.intake_duration_deg <= 0.0
            || !vt.intake_lift_mm.is_finite()
            || vt.intake_lift_mm <= 0.0
            || !vt.intake_base_radius_mm.is_finite()
            || vt.intake_base_radius_mm <= 0.0
            || !vt.exhaust_duration_deg.is_finite()
            || vt.exhaust_duration_deg <= 0.0
            || !vt.exhaust_lift_mm.is_finite()
            || vt.exhaust_lift_mm <= 0.0
            || !vt.exhaust_base_radius_mm.is_finite()
            || vt.exhaust_base_radius_mm <= 0.0
            || !vt.lsa_deg.is_finite()
            || vt.lsa_deg <= 0.0
            || !vt.intake_cam_advance_deg.is_finite()
            || !vt.exhaust_cam_retard_deg.is_finite()
            || !vt.spark_advance_base_deg.is_finite()
            || !vt.spark_advance_max_deg.is_finite()
            || !vt.block_temperature_c.is_finite()
            || !vt.heat_transfer_coefficient.is_finite()
            || vt.heat_transfer_coefficient <= 0.0
            || !vt.flow_attenuation.is_finite()
            || vt.flow_attenuation <= 0.05
            || vt.flow_attenuation > 3.0
        {
            return Err("Valvetrain numeric parameters must be finite and positive".into());
        }
        if let Some(ref fuel) = self.fuel {
            fuel.validate()?;
        }

        let ind = &self.induction;
        if !ind.turbo_boost_psi.is_finite()
            || ind.turbo_boost_psi < 0.0
            || !ind.turbo_ar.is_finite()
            || ind.turbo_ar <= 0.0
            || !ind.sc_boost_psi.is_finite()
            || ind.sc_boost_psi < 0.0
            || !ind.runner_len_mm.is_finite()
            || ind.runner_len_mm <= 0.0
            || !ind.runner_arch.x.is_finite()
            || !ind.runner_arch.y.is_finite()
            || !ind.runner_arch.z.is_finite()
        {
            return Err("Induction parameters must be finite and non-negative/positive".into());
        }
        if !self.turbo_pos.x.is_finite()
            || !self.turbo_pos.y.is_finite()
            || !self.turbo_pos.z.is_finite()
            || !self.header_arch.x.is_finite()
            || !self.header_arch.y.is_finite()
            || !self.header_arch.z.is_finite()
        {
            return Err("3D arch/turbo positions must be finite".into());
        }

        validate_pipe_nodes(&self.intake_nodes, "intake")?;
        validate_pipe_nodes(&self.exhaust_nodes, "exhaust")?;

        let veh = &self.vehicle;
        if !veh.mass_kg.is_finite() || veh.mass_kg <= 0.0 {
            return Err("vehicle.mass_kg must be finite and > 0".into());
        }
        if !veh.rider_kg.is_finite() || veh.rider_kg < 0.0 {
            return Err("vehicle.rider_kg must be finite and >= 0".into());
        }
        if !veh.wheel_in.is_finite() || veh.wheel_in <= 0.0 {
            return Err("vehicle.wheel_in must be finite and > 0".into());
        }
        if !veh.diff_ratio.is_finite() || veh.diff_ratio <= 0.0 {
            return Err("vehicle.diff_ratio must be finite and > 0".into());
        }
        if veh.front_sprocket == 0 || veh.rear_sprocket == 0 {
            return Err("vehicle sprockets must be > 0".into());
        }
        if veh.gears.is_empty() || veh.gears.len() > MAX_VEHICLE_GEARS {
            return Err(format!(
                "vehicle.gears must contain 1..={MAX_VEHICLE_GEARS} forward ratios"
            ));
        }
        for (i, &g) in veh.gears.iter().enumerate() {
            if !g.is_finite() || g <= 0.0 {
                return Err(format!(
                    "vehicle.gears[{i}] must be finite and > 0.0, got {g}"
                ));
            }
        }
        if let Some(stiff) = veh.flex_stiffness_nm_rad
            && (!stiff.is_finite() || stiff <= 0.0)
        {
            return Err("vehicle.flex_stiffness_nm_rad must be finite and > 0".into());
        }
        if let Some(damp) = veh.flex_damping
            && (!damp.is_finite() || damp < 0.0)
        {
            return Err("vehicle.flex_damping must be finite and >= 0".into());
        }

        if let Some(ref ov) = self.overrides {
            if let Some(v) = ov.crank_inertia_kg_m2
                && (!v.is_finite() || v <= 0.0)
            {
                return Err("overrides.crank_inertia_kg_m2 must be finite and > 0".into());
            }
            if let Some(v) = ov.flywheel_inertia_kg_m2
                && (!v.is_finite() || v <= 0.0)
            {
                return Err("overrides.flywheel_inertia_kg_m2 must be finite and > 0".into());
            }
            if let Some(v) = ov.rod_length_mm
                && (!v.is_finite() || v <= 0.0)
            {
                return Err("overrides.rod_length_mm must be finite and > 0".into());
            }
            if let Some(v) = ov.simulation_freq_hz
                && (!v.is_finite() || v <= 0.0)
            {
                return Err("overrides.simulation_freq_hz must be finite and > 0".into());
            }
        }

        if let Some(v) = self.flywheel_inertia
            && (!v.is_finite() || v <= 0.0)
        {
            return Err("flywheel_inertia must be finite and > 0".into());
        }
        if let Some(v) = self.idle_throttle_plate
            && (!v.is_finite() || v <= 0.0 || v > 1.0)
        {
            return Err("idle_throttle_plate must be finite and in (0.0, 1.0]".into());
        }
        if let Some(v) = self.target_idle_rpm
            && (!v.is_finite() || v < 100.0 || v > 20_000.0)
        {
            return Err("target_idle_rpm must be finite and in [100, 20000]".into());
        }
        if let Some(v) = self.friction_scale
            && (!v.is_finite() || v <= 0.0)
        {
            return Err("friction_scale must be finite and > 0".into());
        }
        if let Some(ref pat) = self.cam_pattern {
            let trimmed = pat.trim();
            if !trimmed.eq_ignore_ascii_case("single") && !trimmed.eq_ignore_ascii_case("split") {
                return Err("cam_pattern must be \"single\" or \"split\"".into());
            }
        }
        if let Some(ref ea) = self.exhaust_acoustics {
            if let Some(v) = ea.muffler_volume_cc
                && (!v.is_finite() || v <= 0.0)
            {
                return Err("exhaust_acoustics.muffler_volume_cc must be finite and > 0".into());
            }
            if let Some(v) = ea.chamber_damping
                && (!v.is_finite() || v < 0.0)
            {
                return Err("exhaust_acoustics.chamber_damping must be finite and >= 0".into());
            }
            if let Some(v) = ea.tailpipe_length_mm
                && (!v.is_finite() || v <= 0.0)
            {
                return Err("exhaust_acoustics.tailpipe_length_mm must be finite and > 0".into());
            }
            if let Some(v) = ea.tailpipe_diameter_mm
                && (!v.is_finite() || v <= 0.0 || v > 2000.0)
            {
                return Err(
                    "exhaust_acoustics.tailpipe_diameter_mm must be finite and in (0, 2000]".into(),
                );
            }
        }

        Ok(())
    }

    pub fn auto_physics(&self) -> DerivedPhysics {
        let total_cyls = self.total_cylinders();
        let stroke_mm = finite_or(self.stroke_mm, 86.0).clamp(10.0, 1000.0);
        let stroke_m = stroke_mm * 1e-3;
        let crank_radius_m = stroke_m * 0.5;
        let avg_bore_mm = if self.banks.is_empty() {
            80.0
        } else {
            let sum: f64 = self
                .banks
                .iter()
                .map(|b| finite_or(b.bore_mm, 80.0).clamp(20.0, 1000.0) * b.cyls.max(1) as f64)
                .sum();
            sum / total_cyls.max(1) as f64
        };
        let avg_bore_m = avg_bore_mm * 1e-3;

        let disp_cc = if self.layout == EngineLayout::Rotary {
            let r = self.rotary.clone().unwrap_or_default();
            let e = finite_or(r.eccentricity_mm, 15.0).clamp(4.0, 60.0);
            let rad = finite_or(r.generating_radius_mm, 105.0).clamp(20.0, 400.0);
            let width = finite_or(r.rotor_width_mm, 80.0).clamp(15.0, 250.0);
            // Wankel swept chamber volume: 3 * sqrt(3) * e * R * width
            let single_cc = 3.0_f64.sqrt() * 3.0 * (e * 0.1) * (rad * 0.1) * (width * 0.1);
            (single_cc * r.rotor_count.clamp(1, MAX_CYLS) as f64).max(300.0)
        } else {
            self.banks
                .iter()
                .map(|b| {
                    let bore = finite_or(b.bore_mm, 80.0).clamp(5.0, 1000.0);
                    let area_cm2 = PI * (bore * 0.05).powi(2);
                    area_cm2 * (stroke_mm * 0.1) * b.cyls.clamp(1, MAX_CYLS) as f64
                })
                .sum::<f64>()
                .max(25.0)
        };
        let disp_ci = disp_cc * 0.061_023_744;
        let cyl_disp_cc = disp_cc / total_cyls as f64;
        let chamber_cc = finite_or(self.chamber_cc, 48.0).clamp(1.0, 100_000.0);
        let compression_ratio = ((cyl_disp_cc + chamber_cc) / chamber_cc).clamp(5.0, 22.0);

        let ov = self.overrides.as_ref();
        let rod_length_m = ov
            .and_then(|o| o.rod_length_mm)
            .filter(|mm| mm.is_finite() && *mm > 0.0)
            .map(|mm| (mm * 1e-3).max(crank_radius_m * 2.1))
            .unwrap_or(stroke_m * 1.75);

        let compression_height_m = avg_bore_m * 0.34;
        let deck_height_m = crank_radius_m + rod_length_m + compression_height_m;

        // Equivalent mass & inertia scaled realistically from bore, stroke & cylinder count
        let piston_mass_kg = (0.14 + 0.000_045 * avg_bore_mm.powi(2)).clamp(0.12, 1.4);
        let conrod_mass_kg = (0.18 + 0.000_050 * avg_bore_mm * stroke_mm).clamp(0.16, 1.8);
        let eq_mass = (piston_mass_kg + conrod_mass_kg * 0.65) * total_cyls as f64;
        // Fewer cylinders mean longer dead-time between firing impulses; singles/twins carry higher flywheel mass.
        let cyl_flywheel_mult = (4.0 / total_cyls as f64).clamp(1.0, 3.0);
        let flywheel_disp_coeff = match self.vehicle.vehicle_type {
            VehicleType::Mobil => 0.036,
            VehicleType::Motor => 0.015,
        };
        let base_crank_inertia = ((0.5 * eq_mass * crank_radius_m.powi(2) * 3.8
            + flywheel_disp_coeff * (disp_cc / 1000.0))
            * cyl_flywheel_mult)
            .max(if total_cyls <= 2 { 0.028 } else { 0.014 });
        let fw_mass_inertia = self
            .flywheel_mass_kg
            .filter(|m| m.is_finite() && *m > 0.0)
            .map(|m| {
                let fw_r = (0.14 * (disp_cc / 2000.0).clamp(0.4, 2.2).sqrt()).clamp(0.08, 0.24);
                0.5 * m * fw_r * fw_r
            });
        let crank_flywheel_inertia = ov
            .and_then(|o| {
                o.crank_inertia_kg_m2
                    .filter(|v| v.is_finite() && *v > 0.0)
                    .or_else(|| o.flywheel_inertia_kg_m2.filter(|v| v.is_finite() && *v > 0.0))
            })
            .or_else(|| self.flywheel_inertia.filter(|v| v.is_finite() && *v > 0.0))
            .or(fw_mass_inertia)
            .unwrap_or(base_crank_inertia)
            .clamp(0.005, 50.0);
        let conrod_inertia = (conrod_mass_kg * rod_length_m.powi(2)) / 12.0;

        let redline_rpm = finite_or(self.redline_rpm, 7_000.0).clamp(500.0, 35_000.0);
        let sim_freq_hz = ov
            .and_then(|o| o.simulation_freq_hz)
            .filter(|f| f.is_finite())
            .map(|f| f.clamp(10_000.0, 48_000.0))
            .unwrap_or_else(|| {
                // Default 16-20 kHz simulation rate with fluid_substeps=2 maintains
                // 1.00x real-time RT/DT ratio while keeping anti-aliasing up to 8-10 kHz.
                let cyl_scale = if total_cyls >= 24 {
                    (20.0 / total_cyls as f64).powf(0.30).clamp(0.72, 0.92)
                } else {
                    1.0
                };
                (redline_rpm * 2.1 * cyl_scale).clamp(16_000.0, 20_000.0)
            });
        let fluid_substeps = ov.and_then(|o| o.fluid_substeps).unwrap_or(2).clamp(2, 16);
        let max_sle_solver_steps = ov.and_then(|o| o.max_sle_solver_steps).unwrap_or(128).clamp(32, 256);

        let est_peak_torque_nm = (disp_cc / 1000.0) * 102.0 * (compression_ratio / 10.0).clamp(0.75, 1.35);
        let min_starter_torque_nm = if total_cyls == 1 { 34.0 } else { 20.0 };
        let starter_torque_nm = (est_peak_torque_nm
            * if self.layout == EngineLayout::Rotary { 0.85 } else { 0.58 }
            + total_cyls as f64 * 1.6)
            .clamp(min_starter_torque_nm, 4000.0);
        let starter_target_rpm = if self.layout == EngineLayout::Rotary || (total_cyls <= 2 && disp_cc < 700.0) {
            480.0
        } else {
            280.0
        };

        let effective_arch = self.effective_valvetrain_type();
        let (n_in_valves, n_ex_valves, in_dia_ratio, ex_dia_ratio, float_base_rpm, fric): (f64, f64, f64, f64, f64, f64) =
            match effective_arch {
                ValvetrainType::Sohc2V => (1.0, 1.0, 0.44, 0.37, 9_200.0, 0.72),
                ValvetrainType::Sohc4V => (2.0, 2.0, 0.36, 0.31, 11_400.0, 0.85),
                ValvetrainType::Dohc4V => (2.0, 2.0, 0.39, 0.33, 16_800.0, 0.94),
                ValvetrainType::RotaryPort => (1.0, 1.0, 0.42, 0.42, 20_000.0, 0.65),
            };
        let in_lift_m = finite_or(self.valvetrain.intake_lift_mm, 10.0).clamp(1.0, 50.0) * 1e-3;
        let ex_lift_m = if self.effective_link_intake_exhaust() {
            in_lift_m
        } else {
            finite_or(self.valvetrain.exhaust_lift_mm, 10.0).clamp(1.0, 50.0) * 1e-3
        };
        let intake_valve_area_m2 = n_in_valves * PI * (avg_bore_m * in_dia_ratio) * in_lift_m;
        let exhaust_valve_area_m2 = n_ex_valves * PI * (avg_bore_m * ex_dia_ratio) * ex_lift_m;
        let valve_float_rpm = float_base_rpm.max(redline_rpm * 1.05);

        let target_idle_rpm = finite_or(self.effective_idle_rpm(), 900.0).clamp(100.0, 20_000.0);
        let default_idle_plate = if self.layout == EngineLayout::Rotary {
            (0.0012 + (target_idle_rpm - 1800.0).max(0.0) * 0.000_002).clamp(0.0010, 0.010)
        } else {
            (0.0052 + (target_idle_rpm - 1800.0).max(0.0) * 0.000_004).clamp(0.0050, 0.014)
        };
        let idle_throttle_plate = self
            .idle_throttle_plate
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(default_idle_plate)
            .clamp(0.001, 0.25);
        let friction_scale = self
            .friction_scale
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(1.0)
            .clamp(0.05, 10.0);
        let boost_psi = match self.induction.induction_type {
            InductionType::Na => 0.0,
            InductionType::Turbo | InductionType::TwinTurbo => {
                finite_or(self.induction.turbo_boost_psi, 14.0).max(0.0)
            }
            InductionType::Supercharger => finite_or(self.induction.sc_boost_psi, 9.0).max(0.0),
            InductionType::Twincharged => {
                finite_or(self.induction.turbo_boost_psi, 14.0).max(0.0)
                    + finite_or(self.induction.sc_boost_psi, 9.0).max(0.0) * 0.5
            }
        };
        let fuel_energy_per_air_mult = if let Some(ref f) = self.fuel {
            let e = finite_or(f.energy_density_kj_g, 46.4).clamp(5.0, 120.0);
            let afr = finite_or(f.stoich_afr, 14.7).clamp(1.0, 35.0);
            let eff = finite_or(f.max_burning_efficiency, 0.76).clamp(0.2, 1.0);
            let ref_per_air = (46.4 / 14.7) * 0.76;
            ((e / afr) * eff / ref_per_air).clamp(0.75, 3.0)
        } else {
            1.0
        };
        let clutch_boost_scale = (1.0 + (boost_psi / 14.7) * 0.85).clamp(1.0, 6.0);
        let max_clutch_torque_nm =
            (est_peak_torque_nm * clutch_boost_scale * fuel_energy_per_air_mult * 2.4).max(80.0);
        let total_mass = finite_or(self.vehicle.mass_kg, 1350.0).clamp(50.0, 50_000.0)
            + if self.vehicle.vehicle_type == VehicleType::Motor {
                finite_or(self.vehicle.rider_kg, 75.0).clamp(30.0, 500.0)
            } else {
                75.0
            };
        let rolling_resistance_n = total_mass * 9.81 * 0.015;
        let effective_final_drive = if self.vehicle.vehicle_type == VehicleType::Motor {
            (self.vehicle.rear_sprocket.max(1) as f64) / (self.vehicle.front_sprocket.max(1) as f64)
        } else {
            finite_or(self.vehicle.diff_ratio, 3.73).clamp(0.5, 25.0)
        };
        let flex_stiffness_nm_rad = self
            .vehicle
            .flex_stiffness_nm_rad
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or_else(|| (est_peak_torque_nm * 14.0).clamp(450.0, 18_000.0));
        let flex_damping = self
            .vehicle
            .flex_damping
            .filter(|v| v.is_finite() && *v >= 0.0)
            .unwrap_or_else(|| (flex_stiffness_nm_rad * 0.028).clamp(12.0, 420.0));

        // B.2 Auto-derived geometric, induction, inertial, performance & phase values
        let throw_mm = stroke_mm * 0.5;
        let derived_chamber_cc = (cyl_disp_cc / (compression_ratio - 1.0).max(0.5)).clamp(1.0, 100_000.0);

        let disp_liters = (disp_cc / 1000.0).max(0.1);
        let default_plenum_vol_l = match self.induction.plenum_shape {
            PlenumShape::SinglePlane => (disp_liters * 1.15).clamp(0.45, 25.0),
            PlenumShape::DualPlane => (disp_liters * 0.65).clamp(0.35, 15.0),
            PlenumShape::Itb => (disp_liters * 0.25).clamp(0.25, 8.0),
            PlenumShape::ItbPlenum => (disp_liters * 0.85).clamp(0.40, 20.0),
        };
        let plenum_vol_l = self
            .induction
            .plenum_volume_l
            .filter(|v| v.is_finite() && *v > 0.05)
            .unwrap_or(default_plenum_vol_l)
            .clamp(0.05, 50.0);
        let plenum_dia_mm = self
            .induction
            .plenum_diameter_mm
            .filter(|v| v.is_finite() && *v > 5.0)
            .or_else(|| {
                self.intake_nodes
                    .last()
                    .map(|n| finite_or(n.diameter_mm, 54.0).clamp(16.0, 200.0))
            })
            .unwrap_or_else(|| (44.0 * (disp_liters / 1.8).powf(0.42)).clamp(26.0, 140.0))
            .clamp(12.0, 300.0);
        let plenum_area_cm2 = PI * (plenum_dia_mm * 0.05).powi(2);
        let plenum_length_cm = (plenum_vol_l * 1000.0) / plenum_area_cm2.max(0.5);

        let runner_dia_mm = self
            .induction
            .runner_diameter_mm
            .filter(|v| v.is_finite() && *v > 5.0)
            .unwrap_or_else(|| (avg_bore_mm * 0.45).clamp(20.0, 90.0))
            .clamp(10.0, 150.0);
        let runner_area_m2 = PI * (0.5 * runner_dia_mm * 1e-3).powi(2);

        let crank_only_inertia =
            (0.5 * eq_mass * crank_radius_m.powi(2) * 3.8 * cyl_flywheel_mult).max(0.004);
        let flywheel_inertia_kg_m2 = ov
            .and_then(|o| o.flywheel_inertia_kg_m2.filter(|v| v.is_finite() && *v > 0.0))
            .unwrap_or_else(|| (crank_flywheel_inertia - crank_only_inertia).max(crank_flywheel_inertia * 0.55));
        let total_inertia_kg_m2 = crank_flywheel_inertia + conrod_inertia * total_cyls as f64;

        let boost_mult = 1.0 + (boost_psi / 14.7) * 0.68;
        let arch_mult = match effective_arch {
            ValvetrainType::Sohc2V => 0.78,
            ValvetrainType::Sohc4V => 0.88,
            ValvetrainType::Dohc4V => 1.00,
            ValvetrainType::RotaryPort => 1.18,
        };
        let estimated_hp = ((disp_cc / 1000.0)
            * (redline_rpm / 72.0)
            * (compression_ratio / 10.2)
            * boost_mult
            * fuel_energy_per_air_mult
            * arch_mult)
            .max(5.0);
        let power_to_weight_hp_per_ton = (estimated_hp / total_mass.max(50.0)) * 1000.0;

        let (rod_journal_angles_deg, cam_lobe_angles_deg, ignition_wire_angles_deg) =
            self.compute_derived_angles(total_cyls);

        DerivedPhysics {
            total_cyls,
            disp_cc,
            disp_ci,
            compression_ratio,
            crank_radius_m,
            rod_length_m,
            deck_height_m,
            crank_flywheel_inertia,
            conrod_inertia,
            conrod_mass_kg,
            piston_mass_kg,
            starter_torque_nm,
            starter_target_rpm,
            sim_freq_hz,
            fluid_substeps,
            max_sle_solver_steps,
            intake_valve_area_m2,
            exhaust_valve_area_m2,
            valvetrain_friction_coeff: fric,
            friction_scale,
            valve_float_rpm,
            target_idle_rpm,
            idle_throttle_plate,
            max_clutch_torque_nm,
            rolling_resistance_n,
            effective_final_drive,
            flex_stiffness_nm_rad,
            flex_damping,
            throw_mm,
            chamber_cc: derived_chamber_cc,
            plenum_length_cm,
            runner_area_m2,
            flywheel_inertia_kg_m2,
            total_inertia_kg_m2,
            estimated_hp,
            power_to_weight_hp_per_ton,
            rod_journal_angles_deg,
            cam_lobe_angles_deg,
            ignition_wire_angles_deg,
        }
    }

    /// Computes swept displacement (cc) and derives `chamber_cc` from a target compression ratio.
    pub fn chamber_cc_from_compression_ratio(&self, compression_ratio: f64) -> f64 {
        let total_cyls = self.total_cylinders().max(1);
        let stroke_mm = finite_or(self.stroke_mm, 86.0).clamp(10.0, 1000.0);
        let disp_cc = if self.layout == EngineLayout::Rotary {
            let r = self.rotary.clone().unwrap_or_default();
            let e = finite_or(r.eccentricity_mm, 15.0).clamp(4.0, 60.0);
            let rad = finite_or(r.generating_radius_mm, 105.0).clamp(20.0, 400.0);
            let width = finite_or(r.rotor_width_mm, 80.0).clamp(15.0, 250.0);
            let single_cc = 3.0_f64.sqrt() * 3.0 * (e * 0.1) * (rad * 0.1) * (width * 0.1);
            (single_cc * r.rotor_count.clamp(1, MAX_CYLS) as f64).max(300.0)
        } else {
            self.banks
                .iter()
                .map(|b| {
                    let bore = finite_or(b.bore_mm, 80.0).clamp(5.0, 1000.0);
                    let area_cm2 = PI * (bore * 0.05).powi(2);
                    area_cm2 * (stroke_mm * 0.1) * b.cyls.clamp(1, MAX_CYLS) as f64
                })
                .sum::<f64>()
                .max(25.0)
        };
        let cyl_disp_cc = disp_cc / total_cyls as f64;
        let cr = finite_or(compression_ratio, 10.0).clamp(5.0, 22.0);
        (cyl_disp_cc / (cr - 1.0)).clamp(1.0, 100_000.0)
    }

    fn compute_derived_angles(&self, total_cyls: usize) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
        let n = total_cyls.clamp(1, MAX_CYLS);
        let lsa_deg = finite_or(self.valvetrain.lsa_deg, 110.0).clamp(90.0, 130.0);
        let order = resolve_firing_order_vec(self, n);

        if self.layout == EngineLayout::Rotary {
            let mut journals = Vec::with_capacity(n);
            let mut ign = vec![0.0; n];
            let step = 360.0 / n as f64;
            for i in 0..n {
                journals.push(((i as f64) * step).rem_euclid(360.0));
            }
            for (slot, &rotor_idx) in order.iter().enumerate() {
                if rotor_idx < n {
                    ign[rotor_idx] = ((slot as f64) * step).rem_euclid(1080.0);
                }
            }
            let cams = ign
                .iter()
                .map(|&a| ((a / 3.0) + lsa_deg).rem_euclid(360.0))
                .collect();
            return (journals, cams, ign);
        }

        let mut journals = Vec::with_capacity(n);
        let mut bank_angles = Vec::with_capacity(n);
        for bank in &self.banks {
            let b_cyls = bank.cyls.max(1);
            for c in 0..b_cyls {
                if journals.len() >= n {
                    break;
                }
                let cyl_ang = if self.layout == EngineLayout::Radial && b_cyls > 1 {
                    bank.angle_deg + (c as f64) * (360.0 / b_cyls as f64)
                } else {
                    bank.angle_deg
                };
                let throw_deg = compute_bank_throw_deg_schema(self.crank_plane, b_cyls, c);
                let explicit = bank.rod_journal_offset_deg.unwrap_or(0.0);
                let j_deg = finite_or(throw_deg + explicit, 0.0).rem_euclid(360.0);
                journals.push(j_deg);
                bank_angles.push(finite_or(cyl_ang, 0.0));
            }
        }
        while journals.len() < n {
            journals.push(0.0);
            bank_angles.push(0.0);
        }

        let mut assigned = vec![false; n];
        let mut ign = vec![0.0; n];
        let anchor_theta = {
            let c0 = order[0].min(n - 1);
            let t0 = (bank_angles[c0] - journals[c0]).rem_euclid(720.0);
            let t1 = (t0 + 360.0).rem_euclid(720.0);
            t0.min(t1)
        };
        let slot_step = 720.0 / n as f64;

        let pick_tdc = |cyl: usize,
                        assigned: &[bool],
                        ign: &[f64],
                        target: Option<f64>|
         -> f64 {
            let t0 = (bank_angles[cyl] - journals[cyl]).rem_euclid(720.0);
            let t1 = (t0 + 360.0).rem_euclid(720.0);
            let dist = |a: f64, b: f64| {
                let d = (a - b).rem_euclid(720.0);
                d.min(720.0 - d)
            };
            let mut c0 = 0usize;
            let mut c1 = 0usize;
            for j in 0..n {
                if !assigned[j] {
                    continue;
                }
                if dist(t0, ign[j]) < 5.0 {
                    c0 += 1;
                }
                if dist(t1, ign[j]) < 5.0 {
                    c1 += 1;
                }
            }
            if c0 != c1 {
                if c1 < c0 { t1 } else { t0 }
            } else if let Some(tgt) = target {
                if dist(t1, tgt) + 1e-6 < dist(t0, tgt) {
                    t1
                } else {
                    t0
                }
            } else {
                t0.min(t1)
            }
        };

        for (slot, &cyl) in order.iter().enumerate() {
            if cyl >= n || assigned[cyl] {
                continue;
            }
            let target = (anchor_theta + (slot as f64) * slot_step).rem_euclid(720.0);
            ign[cyl] = pick_tdc(cyl, &assigned, &ign, Some(target));
            assigned[cyl] = true;
        }
        for cyl in 0..n {
            if !assigned[cyl] {
                ign[cyl] = pick_tdc(cyl, &assigned, &ign, None);
                assigned[cyl] = true;
            }
        }

        let cams = ign
            .iter()
            .map(|&a| (a * 0.5 + lsa_deg).rem_euclid(360.0))
            .collect();
        (journals, cams, ign)
    }
}

fn compute_bank_throw_deg_schema(crank_plane: CrankPlane, bank_cyls: usize, cyl_in_bank: usize) -> f64 {
    match crank_plane {
        CrankPlane::RadialMaster | CrankPlane::Rotary2to3 => 0.0,
        CrankPlane::FlatPlane => {
            if bank_cyls == 4 {
                [0.0, 180.0, 180.0, 0.0][cyl_in_bank]
            } else if bank_cyls.is_multiple_of(2) {
                (cyl_in_bank % 2) as f64 * 180.0
            } else {
                (cyl_in_bank as f64) * 360.0 / (bank_cyls as f64)
            }
        }
        CrankPlane::CrossPlane => {
            if bank_cyls == 4 {
                [0.0, 90.0, 270.0, 180.0][cyl_in_bank]
            } else if bank_cyls == 2 {
                [0.0, 90.0][cyl_in_bank]
            } else {
                (cyl_in_bank as f64) * 360.0 / (bank_cyls as f64)
            }
        }
        CrankPlane::EvenFire => {
            if bank_cyls == 1 {
                0.0
            } else if bank_cyls == 4 {
                [0.0, 180.0, 180.0, 0.0][cyl_in_bank]
            } else if bank_cyls == 6 {
                [0.0, 240.0, 120.0, 120.0, 240.0, 0.0][cyl_in_bank]
            } else {
                (cyl_in_bank as f64) * 360.0 / (bank_cyls as f64)
            }
        }
    }
}

fn resolve_firing_order_vec(config: &EngineConfig, cyl_count: usize) -> Vec<usize> {
    let n = cyl_count.clamp(1, MAX_CYLS);
    if let Some(ref raw) = config.firing_order
        && raw.len() == n
        && !raw.is_empty()
    {
        let has_zero = raw.contains(&0);
        let all_1_based = !has_zero && raw.iter().all(|&c| c >= 1 && c <= n);
        let all_0_based = has_zero && raw.iter().all(|&c| c < n);
        if all_1_based || all_0_based {
            let mut seen = vec![false; n];
            let mut valid = true;
            let mut tmp = Vec::with_capacity(n);
            for &c in raw {
                let norm = if all_1_based { c - 1 } else { c };
                if seen[norm] {
                    valid = false;
                    break;
                }
                seen[norm] = true;
                tmp.push(norm);
            }
            if valid {
                return tmp;
            }
        }
    }

    if config.layout != EngineLayout::Rotary && config.banks.len() > 1 {
        let mut bank_starts = Vec::with_capacity(config.banks.len());
        let mut bank_lens = Vec::with_capacity(config.banks.len());
        let mut cursor = 0usize;
        let mut max_bank_cyls = 0usize;
        for bank in &config.banks {
            let len = bank.cyls.max(1).min(n.saturating_sub(cursor));
            bank_starts.push(cursor);
            bank_lens.push(len);
            max_bank_cyls = max_bank_cyls.max(len);
            cursor += len;
        }
        let mut out = Vec::with_capacity(n);
        for local_c in 0..max_bank_cyls {
            for b_i in 0..config.banks.len() {
                if local_c < bank_lens[b_i] && out.len() < n {
                    out.push(bank_starts[b_i] + local_c);
                }
            }
        }
        if out.len() == n {
            return out;
        }
    }

    (0..n).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{ControlCommand, SimulationEngine, TelemetrySnapshot};
    use std::fs;
    use std::path::PathBuf;

    fn load_preset(filename: &str) -> EngineConfig {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("assets")
            .join("engines")
            .join(filename);
        let raw = fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("failed reading preset {}: {e}", path.display()));
        EngineConfig::from_json_str(&raw)
            .unwrap_or_else(|e| panic!("preset {} invalid: {e}", path.display()))
    }

    #[test]
    fn default_sim_freq_calibration_across_presets_and_cyl_counts() {
        let v8 = load_preset("car_v8_xpipe.json");
        assert!((v8.auto_physics().sim_freq_hz - 16_000.0).abs() < 1e-6);
        assert_eq!(v8.auto_physics().fluid_substeps, 2);

        let v8_tt = load_preset("car_v8_twinturbo_dct.json");
        assert!((v8_tt.auto_physics().sim_freq_hz - 17_850.0).abs() < 1e-6);

        let boxer = load_preset("car_boxer_ej25_turbo.json");
        assert!((boxer.auto_physics().sim_freq_hz - 16_000.0).abs() < 1e-6);

        let rotary = load_preset("car_rotary_2rotor.json");
        assert!((rotary.auto_physics().sim_freq_hz - 19_950.0).abs() < 1e-6);

        let moto_sbk = load_preset("moto_1000_i4_superbike.json");
        let sbk_freq = moto_sbk.auto_physics().sim_freq_hz;
        assert!((sbk_freq - 20_000.0).abs() < 1e-6, "got {sbk_freq}");

        let stress60 = load_preset("car_60cyl_stress.json");
        assert!((stress60.auto_physics().sim_freq_hz - 16_000.0).abs() < 1e-6);

        for name in [
            "moto_155_sohc_vva.json",
            "moto_250_single_dohc.json",
            "moto_1000_i4_superbike.json",
            "car_v8_xpipe.json",
            "car_boxer_ej25_turbo.json",
            "car_v8_twinturbo_dct.json",
            "car_rotary_2rotor.json",
            "car_60cyl_stress.json",
        ] {
            let derived = load_preset(name).auto_physics();
            let f = derived.sim_freq_hz;
            assert!(
                (16_000.0..=20_000.0).contains(&f),
                "{name}: default sim_freq_hz {f} outside calibrated 16-20 kHz window"
            );
            assert_eq!(derived.fluid_substeps, 2);
        }

        // 24+ cylinders scale slightly lower than 4 cylinders at equal redline RPM.
        let mut cfg_4 = v8.clone();
        cfg_4.redline_rpm = 9_200.0;
        cfg_4.banks = vec![BankConfig {
            id: "b0".into(),
            angle_deg: 0.0,
            bore_mm: 86.0,
            cyls: 4,
            rod_journal_offset_deg: None,
        }];
        let mut cfg_24 = cfg_4.clone();
        cfg_24.banks[0].cyls = 24;
        let mut cfg_60 = cfg_4.clone();
        cfg_60.banks[0].cyls = 60;

        let f4 = cfg_4.auto_physics().sim_freq_hz;
        let f24 = cfg_24.auto_physics().sim_freq_hz;
        let f60 = cfg_60.auto_physics().sim_freq_hz;
        assert!(f24 < f4 && f60 < f24, "expected f60({f60}) < f24({f24}) < f4({f4})");
        assert!((16_000.0..=20_000.0).contains(&f60));
        assert!((16_000.0..=20_000.0).contains(&f4));

        // Manual overrides retain full 10-48 kHz official spec and guard non-finite values.
        let mut cfg_ov = v8;
        cfg_ov.overrides = Some(PhysicsOverrides {
            simulation_freq_hz: Some(48_000.0),
            ..Default::default()
        });
        assert!((cfg_ov.auto_physics().sim_freq_hz - 48_000.0).abs() < 1e-6);

        cfg_ov.overrides = Some(PhysicsOverrides {
            simulation_freq_hz: Some(10_000.0),
            ..Default::default()
        });
        assert!((cfg_ov.auto_physics().sim_freq_hz - 10_000.0).abs() < 1e-6);

        cfg_ov.overrides = Some(PhysicsOverrides {
            simulation_freq_hz: Some(f64::NAN),
            ..Default::default()
        });
        assert!((cfg_ov.auto_physics().sim_freq_hz - 16_000.0).abs() < 1e-6);
    }

    #[test]
    fn default_sim_freq_runs_stable_at_derived_dt_up_to_12000_rpm() {
        for name in [
            "car_boxer_ej25_turbo.json",
            "car_v8_xpipe.json",
            "car_rotary_2rotor.json",
            "car_60cyl_stress.json",
        ] {
            let cfg = load_preset(name);
            let mut eng = SimulationEngine::new(cfg);
            let dt = eng.timestep.dt();
            eng.apply_command(ControlCommand::SetIgnition(true));
            eng.apply_command(ControlCommand::SetStarter(true));
            let steps_crank = (0.35 / dt).round() as usize;
            for _ in 0..steps_crank {
                let s = eng.step_substep(dt);
                assert!(s.mixed_sample.is_finite());
            }
            eng.apply_command(ControlCommand::SetStarter(false));
            eng.apply_command(ControlCommand::SetThrottle(50.0));
            let steps_run = (0.35 / dt).round() as usize;
            for _ in 0..steps_run {
                let s = eng.step_substep(dt);
                assert!(s.mixed_sample.is_finite());
            }
            let mut snap = TelemetrySnapshot::default();
            eng.build_snapshot(&mut snap);
            assert_eq!(snap.warning_nan_clamped, 0, "{name}: unexpected NaN clamp");
            assert!(snap.rpm.is_finite() && snap.rpm > 200.0, "{name}: rpm={}", snap.rpm);
        }

        // High-RPM 12,000 RPM stability check at calibrated default frequency
        let sbk = load_preset("moto_1000_i4_superbike.json");
        let mut eng = SimulationEngine::new(sbk);
        let dt = eng.timestep.dt();
        let w_12k = 12_000.0 * 2.0 * PI / 60.0;
        eng.physics.project_kinematics_from_crank(0.0, w_12k);
        eng.drivetrain.input_shaft_omega_rad_s = w_12k;
        eng.apply_command(ControlCommand::SetIgnition(true));
        eng.apply_command(ControlCommand::SetThrottle(75.0));
        let steps = (0.15 / dt).round() as usize;
        for _ in 0..steps {
            let s = eng.step_substep(dt);
            assert!(s.mixed_sample.is_finite());
        }
        let mut snap = TelemetrySnapshot::default();
        eng.build_snapshot(&mut snap);
        assert_eq!(snap.warning_nan_clamped, 0);
        assert!(snap.rpm.is_finite() && snap.rpm > 9_000.0);
    }

    #[test]
    fn phase3_schema_overrides_and_legacy_backwards_compatibility() {
        // 1. Legacy JSON without any Phase-3 fields parses & derives defaults cleanly
        let legacy = load_preset("car_v8_xpipe.json");
        let legacy_derived = legacy.auto_physics();
        assert!((legacy_derived.friction_scale - 1.0).abs() < 1e-9);
        assert!((legacy_derived.target_idle_rpm - legacy.idle_rpm).abs() < 1e-9);
        assert!(legacy.exhaust_acoustics.is_none());

        // 2. JSON with all 7 Phase-3 optional fields + uppercase ValvetrainType aliases
        let phase3_json = r#"{
            "name": "Phase3 Test Single",
            "layout": "piston",
            "stroke_mm": 55.0,
            "chamber_cc": 24.0,
            "redline_rpm": 11000.0,
            "idle_rpm": 1450.0,
            "banks": [{ "id": "b0", "angle_deg": 0.0, "bore_mm": 76.0, "cyls": 1 }],
            "valvetrain_type": "SOHC_4V_VVA",
            "flywheel_inertia": 0.042,
            "idle_throttle_plate": 0.006,
            "target_idle_rpm": 1380.0,
            "friction_scale": 1.15,
            "cam_pattern": "split",
            "exhaust_acoustics": {
                "muffler_volume_cc": 2400.0,
                "chamber_damping": 0.72,
                "tailpipe_length_mm": 820.0,
                "tailpipe_diameter_mm": 44.0
            }
        }"#;
        let cfg = EngineConfig::from_json_str(phase3_json).expect("Phase-3 JSON must parse and validate");
        assert_eq!(cfg.valvetrain_type, Some(ValvetrainType::Sohc4V));
        assert_eq!(cfg.effective_valvetrain_type(), ValvetrainType::Sohc4V);
        assert!(!cfg.effective_link_intake_exhaust());

        let derived = cfg.auto_physics();
        assert!((derived.crank_flywheel_inertia - 0.042).abs() < 1e-9);
        assert!((derived.idle_throttle_plate - 0.006).abs() < 1e-9);
        assert!((derived.target_idle_rpm - 1380.0).abs() < 1e-9);
        assert!((derived.friction_scale - 1.15).abs() < 1e-9);

        let sim = SimulationEngine::new(cfg.clone());
        assert_eq!(sim.valvetrain.controller.architecture, ValvetrainType::Sohc4V);
        assert!((sim.derived.friction_scale - 1.15).abs() < 1e-9);

        // Verify all 4 uppercase ValvetrainType serde aliases parse
        for (raw, expected) in [
            ("\"SOHC_2V\"", ValvetrainType::Sohc2V),
            ("\"SOHC_4V_VVA\"", ValvetrainType::Sohc4V),
            ("\"DOHC_4V_VVT\"", ValvetrainType::Dohc4V),
            ("\"ROTARY_PORT\"", ValvetrainType::RotaryPort),
        ] {
            let parsed: ValvetrainType = serde_json::from_str(raw).unwrap();
            assert_eq!(parsed, expected);
        }

        // 3. Invalid Phase-3 override bounds must be rejected by validate()
        let mut bad = cfg.clone();
        bad.friction_scale = Some(0.0);
        assert!(bad.validate().is_err());

        let mut bad2 = cfg.clone();
        bad2.flywheel_inertia = Some(-0.01);
        assert!(bad2.validate().is_err());

        let mut bad3 = cfg.clone();
        bad3.idle_throttle_plate = Some(1.5);
        assert!(bad3.validate().is_err());

        let mut bad4 = cfg.clone();
        bad4.target_idle_rpm = Some(50.0);
        assert!(bad4.validate().is_err());

        let mut bad5 = cfg.clone();
        bad5.cam_pattern = Some("dual_weird".to_owned());
        assert!(bad5.validate().is_err());

        let mut bad6 = cfg;
        bad6.exhaust_acoustics.as_mut().unwrap().chamber_damping = Some(-0.1);
        assert!(bad6.validate().is_err());
    }

    #[test]
    fn b2_auto_derived_physics_and_fuel_presets() {
        for id in ["ron92", "ron98", "e85", "meth", "nitro"] {
            let fuel = FuelConfig::from_preset_id(id);
            assert_eq!(fuel.preset_id, id);
            assert!(fuel.validate().is_ok());
        }
        assert!((FuelConfig::from_preset_id("e85").stoich_afr - 9.8).abs() < 1e-6);
        assert!((FuelConfig::from_preset_id("nitro").stoich_afr - 1.7).abs() < 1e-6);

        let ej25 = load_preset("car_boxer_ej25_turbo.json");
        let d = ej25.auto_physics();
        assert!((d.throw_mm - ej25.stroke_mm * 0.5).abs() < 1e-6);
        assert!((d.chamber_cc - ej25.chamber_cc).abs() < 0.1);
        assert!(d.plenum_length_cm > 5.0 && d.plenum_length_cm.is_finite());
        assert!(d.runner_area_m2 > 1e-4 && d.runner_area_m2.is_finite());
        assert!(d.flywheel_inertia_kg_m2 > 0.0 && d.total_inertia_kg_m2 >= d.crank_flywheel_inertia);
        assert!(d.estimated_hp > 150.0 && d.power_to_weight_hp_per_ton > 50.0);
        assert_eq!(d.rod_journal_angles_deg.len(), 4);
        assert_eq!(d.cam_lobe_angles_deg.len(), 4);
        assert_eq!(d.ignition_wire_angles_deg.len(), 4);
        assert_eq!(d.ignition_wire_angles_deg, vec![90.0, 270.0, 450.0, 630.0]);

        let rotary = load_preset("car_rotary_2rotor.json");
        let dr = rotary.auto_physics();
        assert_eq!(dr.rod_journal_angles_deg, vec![0.0, 180.0]);
        assert_eq!(dr.cam_lobe_angles_deg.len(), 2);
        assert_eq!(dr.ignition_wire_angles_deg, vec![0.0, 180.0]);
    }

    #[test]
    fn boosted_and_nitro_clutch_torque_scales_preserving_na_baseline() {
        let v8_na = load_preset("car_v8_xpipe.json");
        assert_eq!(v8_na.induction.induction_type, InductionType::Na);
        let d_na = v8_na.auto_physics();

        let mut v8_plain_fuel = v8_na.clone();
        v8_plain_fuel.fuel = None;
        let d_plain = v8_plain_fuel.auto_physics();
        assert!(
            (d_na.max_clutch_torque_nm - d_plain.max_clutch_torque_nm).abs() < 1e-6,
            "NA gasoline clutch baseline changed: {} vs {}",
            d_na.max_clutch_torque_nm,
            d_plain.max_clutch_torque_nm
        );
        assert!(
            d_na.max_clutch_torque_nm < 2_000.0,
            "unexpected NA V8 clutch capacity: {}",
            d_na.max_clutch_torque_nm
        );

        let drag_bundle_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("assets")
            .join("engines")
            .join("pro-mod-v8-nitro-600");
        let drag_cfg = EngineConfig::load_from_bundle_dir(&drag_bundle_dir)
            .expect("pro-mod-v8-nitro-600 bundle should load");
        drag_cfg.validate().expect("drag bundle should validate");
        let d_drag = drag_cfg.auto_physics();
        assert!(
            d_drag.max_clutch_torque_nm.is_finite() && d_drag.max_clutch_torque_nm > 20_000.0,
            "expected boosted nitro clutch > 20000 Nm, got {}",
            d_drag.max_clutch_torque_nm
        );
        assert!(
            d_drag.estimated_hp > 3_500.0,
            "expected boosted nitro estimated HP > 3500, got {}",
            d_drag.estimated_hp
        );
    }
}
