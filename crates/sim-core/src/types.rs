use crate::schema::{EngineLayout, ValvetrainType};

pub const MAX_CYLS: usize = 64;
pub const WAVEFORM_LEN: usize = 256;
pub const SUB_WAVE_LEN: usize = 128;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ShiftSfxKind {
    #[default]
    None,
    ManualClunk,
    DctPop,
    QuickshifterCut,
    SequentialClunk,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct SfxTriggerState {
    pub ignition_click_seq: u64,
    pub shift_clunk_seq: u64,
    pub bov_flutter_seq: u64,
    pub last_shift_kind: ShiftSfxKind,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct CylinderTelemetry {
    pub bank_idx: u16,
    pub bank_angle_rad: f32,
    pub crank_pin_x: f32,
    pub crank_pin_y: f32,
    pub wrist_y: f32,
    pub intake_lift_mm: f32,
    pub exhaust_lift_mm: f32,
    pub cam_angle_rad: f32,
    pub intake_cam_angle_rad: f32,
    pub exhaust_cam_angle_rad: f32,
    pub chamber_pressure_bar: f32,
    pub chamber_temp_k: f32,
    pub combustion_glow: f32,
    pub firing_active: bool,
    pub afr: f32,
    pub exhaust_pulse_pa: f32,
}

#[derive(Debug, Clone)]
pub struct TelemetrySnapshot {
    pub engine_name: [u8; 64],
    pub engine_name_len: u8,
    pub disp_cc: f64,
    pub disp_ci: f64,
    pub cyl_count: usize,
    pub cyls: [CylinderTelemetry; MAX_CYLS],
    pub rpm: f64,
    pub redline_rpm: f64,
    pub max_gauge_rpm: f64,
    pub crank_angle_rad: f64,
    pub rotary_rotor_angle_rad: f64,
    pub vehicle_speed_mph: f64,
    pub vehicle_speed_kmh: f64,
    pub torque_nm: f64,
    pub torque_lbft: f64,
    pub power_hp: f64,
    pub power_kw: f64,
    pub clutch_pct: f32,
    pub gear_index: i8, // -1 = R, 0 = N, 1.. = Gear
    pub shift_in_progress: bool,
    pub throttle_pct: f32,
    pub brake_pct: f32,
    pub ignition_on: bool,
    pub starter_on: bool,
    pub dyno_on: bool,
    pub dyno_hold_on: bool,
    pub dyno_hold_rpm: f32,
    pub manifold_pressure_inhg: f32,
    pub boost_psi: f32,
    pub turbo_rpm: f32,
    pub max_turbo_rpm: f32,
    pub sc_boost_psi: f32,
    pub turbo_can_spool: bool,
    pub has_turbo: bool,
    pub has_supercharger: bool,
    pub air_scfm: f32,
    pub volumetric_eff_pct: f32,
    pub in_afr: f32,
    pub ex_o2_pct: f32,
    pub fuel_liters: f64,
    pub fuel_mpg: f32,
    pub fuel_l_per_100km: f32,
    pub sim_freq_hz: f32,
    pub rt_dt_ratio: f32,
    pub time_warp: f32,
    pub output_shaft_rpm: f32,
    pub engine_load_norm: f32,
    pub vtec_engaged: bool,
    pub valvetrain_type: ValvetrainType,
    pub engine_layout: EngineLayout,
    pub main_waveform: [f32; WAVEFORM_LEN],
    pub sub_waveforms: [[f32; SUB_WAVE_LEN]; 6],
    pub sfx: SfxTriggerState,
    pub warning_nan_clamped: u64,
}

impl Default for TelemetrySnapshot {
    fn default() -> Self {
        Self {
            engine_name: [0; 64],
            engine_name_len: 0,
            disp_cc: 0.0,
            disp_ci: 0.0,
            cyl_count: 1,
            cyls: [CylinderTelemetry::default(); MAX_CYLS],
            rpm: 0.0,
            redline_rpm: 7000.0,
            max_gauge_rpm: 9000.0,
            crank_angle_rad: 0.0,
            rotary_rotor_angle_rad: 0.0,
            vehicle_speed_mph: 0.0,
            vehicle_speed_kmh: 0.0,
            torque_nm: 0.0,
            torque_lbft: 0.0,
            power_hp: 0.0,
            power_kw: 0.0,
            clutch_pct: 100.0,
            gear_index: 0,
            shift_in_progress: false,
            throttle_pct: 0.0,
            brake_pct: 0.0,
            ignition_on: false,
            starter_on: false,
            dyno_on: false,
            dyno_hold_on: false,
            dyno_hold_rpm: 2000.0,
            manifold_pressure_inhg: 0.0,
            boost_psi: 0.0,
            turbo_rpm: 0.0,
            max_turbo_rpm: 160_000.0,
            sc_boost_psi: 0.0,
            turbo_can_spool: false,
            has_turbo: false,
            has_supercharger: false,
            air_scfm: 0.0,
            volumetric_eff_pct: 0.0,
            in_afr: 14.7,
            ex_o2_pct: 0.0,
            fuel_liters: 0.0,
            fuel_mpg: 0.0,
            fuel_l_per_100km: 0.0,
            sim_freq_hz: 24_000.0,
            rt_dt_ratio: 1.0,
            time_warp: 1.0,
            output_shaft_rpm: 0.0,
            engine_load_norm: 0.0,
            vtec_engaged: false,
            valvetrain_type: ValvetrainType::Dohc4V,
            engine_layout: EngineLayout::Piston,
            main_waveform: [0.0; WAVEFORM_LEN],
            sub_waveforms: [[0.0; SUB_WAVE_LEN]; 6],
            sfx: SfxTriggerState::default(),
            warning_nan_clamped: 0,
        }
    }
}

impl TelemetrySnapshot {
    pub fn set_engine_name(&mut self, name: &str) {
        let bytes = name.as_bytes();
        let len = bytes.len().min(self.engine_name.len());
        self.engine_name.fill(0);
        self.engine_name[..len].copy_from_slice(&bytes[..len]);
        self.engine_name_len = len as u8;
    }

    pub fn engine_name_str(&self) -> &str {
        let len = (self.engine_name_len as usize).min(self.engine_name.len());
        std::str::from_utf8(&self.engine_name[..len]).unwrap_or("ENGINE")
    }

    pub fn gear_label(&self) -> &'static str {
        match self.gear_index {
            -1 => "R",
            0 => "N",
            1 => "1",
            2 => "2",
            3 => "3",
            4 => "4",
            5 => "5",
            6 => "6",
            7 => "7",
            8 => "8",
            9 => "9",
            10 => "10",
            _ => "G",
        }
    }
}

#[derive(Debug, Clone)]
pub enum ControlCommand {
    SetIgnition(bool),
    ToggleIgnition,
    SetStarter(bool),
    SetThrottle(f32),     // 0.0..=100.0
    SetBrake(f32),        // 0.0..=1.0
    SetClutch(f32),       // 0.0 (disengaged) ..= 100.0 (engaged)
    ShiftUp,
    ShiftDown,
    SetGear(i8),
    SetDyno(bool),
    ToggleDyno,
    SetDynoHold(bool),
    ToggleDynoHold,
    SetDynoHoldRpm(f32),
    SetTimeWarp(f32),     // 0.05..=1.0
    SetSimFrequency(f32), // 400.0..=400_000.0
    ResetSimulation,
    HotReloadConfig(Box<crate::schema::EngineConfig>),
}

#[derive(Debug, Clone, Copy, Default)]
pub struct AcousticSampleFrame {
    pub exhaust_sample: f32,
    pub intake_sample: f32,
    pub mechanical_sample: f32,
    pub mixed_sample: f32,
}
