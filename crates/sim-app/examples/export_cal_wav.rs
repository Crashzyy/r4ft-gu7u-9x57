use hound::{SampleFormat, WavSpec, WavWriter};
use rtrb::RingBuffer;
use sim_app::assets::{load_engine_config, resolve_assets_dir};
use sim_app::audio::{AudioControlState, AudioDspProcessor, EnvIrPreset};
use sim_core::{AcousticSampleFrame, ControlCommand, EngineConfig, SimulationEngine, TelemetrySnapshot};
use std::fs;
use std::path::{Path, PathBuf};

const SAMPLE_RATE_HZ: u32 = 48_000;
const BLOCK_FRAMES: usize = 800; // 1/60s at 48 kHz
const RENDER_BLOCKS: usize = 180; // 3.000 seconds
const RING_CAP: usize = 32_768;

fn alias_for_preset(preset_arg: &str) -> String {
    if let Some((alias, _)) = preset_arg.split_once('=') {
        return alias.to_owned();
    }
    let stem = Path::new(preset_arg)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or(preset_arg);
    match stem {
        "car_boxer_ej25_turbo" => "car_4cyl".to_owned(),
        "moto_1000_i4_superbike" => "i4_flatplane".to_owned(),
        "moto_155_sohc_vva" => "moto155".to_owned(),
        "moto_250_single_dohc" => "moto250".to_owned(),
        "car_rotary_2rotor" => "rotary_2rotor".to_owned(),
        other => other.to_owned(),
    }
}

fn preset_path_for_arg(assets_dir: &Path, preset_arg: &str) -> PathBuf {
    let raw = preset_arg
        .split_once('=')
        .map_or(preset_arg, |(_, path)| path);
    let p = Path::new(raw);
    if p.is_file() {
        p.to_path_buf()
    } else {
        assets_dir.join("engines").join(raw)
    }
}

fn setup_dsp(
    assets_dir: &Path,
    cfg: &EngineConfig,
) -> (
    AudioDspProcessor,
    AudioControlState,
    rtrb::Producer<AcousticSampleFrame>,
    rtrb::Consumer<AcousticSampleFrame>,
) {
    let dsp = AudioDspProcessor::try_new(assets_dir, SAMPLE_RATE_HZ)
        .expect("audio assets should load for calibration export");
    let ctrl = AudioControlState::new();
    ctrl.set_env_ir(EnvIrPreset::Dry);
    ctrl.set_convolution_mix(0.0);
    ctrl.set_master_volume(0.90);
    ctrl.set_muted(false);
    ctrl.set_sim_freq_hz(cfg.auto_physics().sim_freq_hz as f32);
    let (prod, cons) = RingBuffer::<AcousticSampleFrame>::new(RING_CAP);
    (dsp, ctrl, prod, cons)
}

fn write_mono_wav(path: &Path, samples: &[f32]) {
    let spec = WavSpec {
        channels: 1,
        sample_rate: SAMPLE_RATE_HZ,
        bits_per_sample: 16,
        sample_format: SampleFormat::Int,
    };
    let mut writer = WavWriter::create(path, spec)
        .unwrap_or_else(|e| panic!("failed creating {}: {e}", path.display()));
    for &s in samples {
        let clamped = if s.is_finite() {
            s.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        let q = (clamped * 32767.0).round() as i16;
        writer.write_sample(q).expect("write wav sample");
    }
    writer.finalize().expect("finalize wav");
}

fn render_mode(
    assets_dir: &Path,
    cfg: &EngineConfig,
    mode: &str,
    out_path: &Path,
) {
    let mut sim = Box::new(SimulationEngine::new(cfg.clone()));
    let (mut dsp, ctrl, mut prod, mut cons) = setup_dsp(assets_dir, cfg);
    let mut snap = TelemetrySnapshot::default();

    if mode != "zero_rpm" {
        sim.apply_command(ControlCommand::SetIgnition(true));
        sim.apply_command(ControlCommand::SetStarter(true));
        sim.apply_command(ControlCommand::SetThrottle(15.0));
        // Crank up to 1.5s until engine catches cleanly above starter speed
        for _ in 0..90 {
            sim.step_frame(1.0 / 60.0, |_, _| {});
            sim.build_snapshot(&mut snap);
            if snap.rpm > (cfg.idle_rpm * 0.75).max(750.0) {
                break;
            }
        }
        sim.apply_command(ControlCommand::SetStarter(false));
        sim.apply_command(ControlCommand::SetThrottle(0.0));
        // Settle into steady idle before capturing
        for _ in 0..48 {
            sim.step_frame(1.0 / 60.0, |_, _| {});
        }
    }

    // Prime ~50 ms (3 ticks at 60 Hz) so DcResampler starts with zero underruns
    for _ in 0..3 {
        sim.step_frame(1.0 / 60.0, |frame, _| {
            let _ = prod.push(frame);
        });
    }
    sim.build_snapshot(&mut snap);
    ctrl.update_from_snapshot(&snap, sim.drivetrain.transmission.gear_whine_level);

    let mut stereo = vec![0.0_f32; BLOCK_FRAMES * 2];
    let mut mono = Vec::with_capacity(RENDER_BLOCKS * BLOCK_FRAMES);
    let mut underruns = 0u64;
    let mut max_peak = 0.0_f32;

    for blk in 0..RENDER_BLOCKS {
        if mode == "rev" {
            let thr = if blk < 18 {
                0.0
            } else if blk < 110 {
                let t = (blk - 18) as f32 / 92.0;
                (t * 95.0).clamp(0.0, 95.0)
            } else {
                0.0
            };
            sim.apply_command(ControlCommand::SetThrottle(thr));
        }

        sim.step_frame(1.0 / 60.0, |frame, _| {
            let _ = prod.push(frame);
        });
        sim.build_snapshot(&mut snap);
        ctrl.update_from_snapshot(&snap, sim.drivetrain.transmission.gear_whine_level);

        let stats = dsp.process_interleaved_stereo(&mut cons, &ctrl, &mut stereo);
        if stats.underrun_occurred {
            underruns += 1;
        }
        if stats.peak_linear > max_peak {
            max_peak = stats.peak_linear;
        }
        for pair in stereo.as_chunks::<2>().0 {
            mono.push(0.5 * (pair[0] + pair[1]));
        }
    }

    write_mono_wav(out_path, &mono);
    let rms = (mono.iter().map(|&x| (x as f64) * (x as f64)).sum::<f64>()
        / mono.len().max(1) as f64)
        .sqrt() as f32;
    let rms_db = if rms > 1e-6 { 20.0 * rms.log10() } else { -120.0 };
    let peak_db = if max_peak > 1e-6 {
        20.0 * max_peak.log10()
    } else {
        -120.0
    };
    println!(
        "wrote {} | end_rpm={:.1} sim_freq={:.0}Hz env_ir={:?} conv={:.0}% rms={:.1}dBFS peak={:.1}dBFS ur={}",
        out_path.display(),
        snap.rpm,
        snap.sim_freq_hz,
        ctrl.env_ir(),
        ctrl.convolution_mix() * 100.0,
        rms_db,
        peak_db,
        underruns
    );
}

fn main() {
    let assets_dir = resolve_assets_dir();
    let out_dir = PathBuf::from("/tmp/cal_wavs");
    fs::create_dir_all(&out_dir).expect("create /tmp/cal_wavs");

    let args: Vec<String> = std::env::args().skip(1).collect();
    let targets: Vec<String> = if args.is_empty() {
        vec![
            "car_boxer_ej25_turbo.json".to_owned(),
            "moto_1000_i4_superbike.json".to_owned(),
            "moto_155_sohc_vva.json".to_owned(),
            "moto_250_single_dohc.json".to_owned(),
            "car_rotary_2rotor.json".to_owned(),
        ]
    } else {
        args
    };

    for preset_arg in targets {
        let alias = alias_for_preset(&preset_arg);
        let path = preset_path_for_arg(&assets_dir, &preset_arg);
        let cfg = load_engine_config(&path)
            .unwrap_or_else(|e| panic!("failed loading {}: {e}", path.display()));

        for mode in ["zero_rpm", "idle", "rev"] {
            let out_file = out_dir.join(format!("{alias}_{mode}.wav"));
            render_mode(&assets_dir, &cfg, mode, &out_file);
        }
    }
}
