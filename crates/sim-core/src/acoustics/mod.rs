pub mod radiator;

pub use radiator::{AcousticRadiatorInput, MonopoleRadiator};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::{EngineConfig, InductionType, ValvetrainType};
    use crate::{ControlCommand, SimulationEngine};
    use std::f64::consts::PI;
    use std::fs;
    use std::path::PathBuf;

    fn load_engine_preset(filename: &str) -> EngineConfig {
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
    fn test_monopole_radiator_finite_non_nan_and_physics() {
        let mut rad = MonopoleRadiator::new();
        let dt = 1.0 / 15_000.0;
        let mut peak_exh = 0.0_f32;
        let mut sum_dc = 0.0_f64;

        // 1. Oscillating exhaust pulse train at ~200 Hz (6000 RPM 4-cyl)
        for step in 0..1500 {
            let t = step as f64 * dt;
            let pulse = (2.0 * PI * 200.0 * t).sin();
            let input = AcousticRadiatorInput {
                exh_mass_flux_kg_s: 0.14 + 0.08 * pulse,
                int_mass_flux_kg_s: 0.12 - 0.05 * pulse,
                exh_exit_vel_m_s: 120.0 + 40.0 * pulse,
                int_exit_vel_m_s: 60.0,
                exh_valve_vel_m_s: 180.0,
                int_valve_vel_m_s: 90.0,
                total_valve_lift_vel_m_s: 12.0,
                dp_dt_sharpness: 1.35,
                engine_rpm: 6000.0,
                crank_angle_rad: 2.0 * PI * 100.0 * t,
                valvetrain_type: ValvetrainType::Dohc4V,
                cyl_count: 4,
                is_itb: false,
                dt,
                ..Default::default()
            };
            let frame = rad.process_step(&input);
            assert!(frame.exhaust_sample.is_finite() && !frame.exhaust_sample.is_nan());
            assert!(frame.intake_sample.is_finite() && !frame.intake_sample.is_nan());
            assert!(frame.mechanical_sample.is_finite() && !frame.mechanical_sample.is_nan());
            assert!(frame.mixed_sample.is_finite() && !frame.mixed_sample.is_nan());

            peak_exh = peak_exh.max(frame.exhaust_sample.abs());
            sum_dc += frame.exhaust_sample as f64;
        }
        assert!(peak_exh > 0.05, "monopole derivative failed to generate signal");
        assert!((sum_dc / 1500.0).abs() < 0.05, "DC offset too high");

        // 2. Compare SOHC rocker bed vs DOHC dual-cam bed
        let mut rad_sohc = MonopoleRadiator::new();
        let mut rad_dohc = MonopoleRadiator::new();
        let mut diff_mech = 0.0_f64;
        for _step in 0..200 {
            let base = AcousticRadiatorInput {
                engine_rpm: 4500.0,
                total_valve_lift_vel_m_s: 8.0,
                valvetrain_type: ValvetrainType::Sohc4V,
                dt,
                ..Default::default()
            };
            let f_s = rad_sohc.process_step(&base);
            let mut dohc_in = base;
            dohc_in.valvetrain_type = ValvetrainType::Dohc4V;
            let f_d = rad_dohc.process_step(&dohc_in);
            diff_mech += (f_s.mechanical_sample - f_d.mechanical_sample).abs() as f64;
        }
        assert!(diff_mech > 0.01);

        // 3. Stress test with NaN / Inf / zero dt inputs — MUST remain strictly finite
        let bad = AcousticRadiatorInput {
            exh_mass_flux_kg_s: f64::NAN,
            int_mass_flux_kg_s: f64::INFINITY,
            exh_exit_vel_m_s: f64::NEG_INFINITY,
            int_exit_vel_m_s: f64::NAN,
            exh_valve_vel_m_s: f64::NAN,
            int_valve_vel_m_s: f64::INFINITY,
            total_valve_lift_vel_m_s: f64::NAN,
            dp_dt_sharpness: f64::NAN,
            engine_rpm: f64::INFINITY,
            crank_angle_rad: f64::NAN,
            valvetrain_type: ValvetrainType::Dohc4V,
            cyl_count: 60,
            is_itb: true,
            dt,
            ..Default::default()
        };
        let safe_frame = rad.process_step(&bad);
        assert!(!safe_frame.exhaust_sample.is_nan() && safe_frame.exhaust_sample.is_finite());
        assert!(!safe_frame.intake_sample.is_nan() && safe_frame.intake_sample.is_finite());
        assert!(!safe_frame.mechanical_sample.is_nan() && safe_frame.mechanical_sample.is_finite());
        assert!(!safe_frame.mixed_sample.is_nan() && safe_frame.mixed_sample.is_finite());
    }

    #[test]
    fn test_zero_rpm_silence_and_zero_boost_across_presets() {
        let ej25_turbo = load_engine_preset("car_boxer_ej25_turbo.json");
        let mut boxer_na = ej25_turbo.clone();
        boxer_na.name = "Boxer-4 NA".into();
        boxer_na.induction.induction_type = InductionType::Na;
        boxer_na.induction.turbo_boost_psi = 0.0;

        let rotary = load_engine_preset("car_rotary_2rotor.json");
        let v8 = load_engine_preset("car_v8_xpipe.json");
        let moto155 = load_engine_preset("moto_155_sohc_vva.json");

        // 1. Standalone ExhaustNetwork + MonopoleRadiator at 0 RPM stays calm & decays < -90 dBFS
        {
            let mut ex = crate::fluid::ExhaustNetwork::from_config(&ej25_turbo);
            let mut rad = MonopoleRadiator::new();
            let mut cyls =
                [crate::fluid::GasReservoir::from_ptv(101_325.0, 298.15, 0.0005, 1.36); 4];
            let areas = [0.0, 0.0, 1.1e-3, 0.0];
            let dt = 1.0 / 24_000.0;
            let mut sum_sq = 0.0_f64;
            for _ in 0..24_000 {
                ex.step_substep(&mut cyls, &areas, 101_325.0, dt);
                let frame = rad.process_step(&AcousticRadiatorInput {
                    exh_mass_flux_kg_s: ex.last_stats.total_mass_flux_kg_s,
                    exh_exit_vel_m_s: ex.last_stats.peak_exit_vel_m_s,
                    exh_valve_vel_m_s: ex.last_stats.peak_valve_vel_m_s,
                    engine_rpm: 0.0,
                    cyl_count: 4,
                    dt,
                    ..Default::default()
                });
                sum_sq += (frame.mixed_sample as f64).powi(2);
                assert_eq!(ex.last_stats.turbine_mass_flow_kg_s, 0.0);
                assert_eq!(frame.exhaust_sample, 0.0);
                assert_eq!(frame.mixed_sample, 0.0);
            }
            assert!(sum_sq / 24_000.0 < 1e-9);
        }

        let configs = [
            ("EJ25 Turbo", ej25_turbo),
            ("Boxer NA", boxer_na),
            ("Rotary 2-Rotor", rotary),
            ("V8 X-Pipe", v8),
            ("Moto 155cc", moto155),
        ];

        // 10^((-90)/10) = 1e-9 mean square threshold for RMS < -90 dBFS
        let rms_sq_limit = 1e-9_f64;

        for (label, cfg) in configs {
            let mut sim = SimulationEngine::new(cfg);
            assert!(!sim.ignition_on);
            assert!(!sim.starter_on);

            let dt = sim.timestep.dt();
            let steps = (1.0 / dt).round() as usize;
            let mut sum_exh_sq = 0.0_f64;
            let mut sum_mix_sq = 0.0_f64;
            let mut max_turbo_rpm = 0.0_f64;
            let mut max_boost_psi = 0.0_f64;
            let mut max_sc_boost_psi = 0.0_f64;
            let mut max_air_scfm = 0.0_f64;

            for _ in 0..steps {
                let frame = sim.step_substep(dt);
                assert!(frame.exhaust_sample.is_finite());
                assert!(frame.mixed_sample.is_finite());
                sum_exh_sq += (frame.exhaust_sample as f64).powi(2);
                sum_mix_sq += (frame.mixed_sample as f64).powi(2);
                max_turbo_rpm = max_turbo_rpm.max(sim.induction.forced.turbo_rpm.abs());
                max_boost_psi = max_boost_psi.max(sim.induction.forced.boost_psi.abs());
                max_sc_boost_psi = max_sc_boost_psi.max(sim.induction.forced.sc_boost_psi.abs());
                max_air_scfm = max_air_scfm.max(sim.induction.plenum.air_scfm.abs());
            }

            let exh_rms_sq = sum_exh_sq / steps as f64;
            let mix_rms_sq = sum_mix_sq / steps as f64;
            let exh_dbfs = if exh_rms_sq > 0.0 {
                10.0 * exh_rms_sq.log10()
            } else {
                -180.0
            };
            let mix_dbfs = if mix_rms_sq > 0.0 {
                10.0 * mix_rms_sq.log10()
            } else {
                -180.0
            };

            assert!(
                exh_rms_sq < rms_sq_limit,
                "{label}: exhaust RMS {exh_dbfs:.2} dBFS >= -90 dBFS (last_exh_flux={:.6e}, rpm={:.3})",
                sim.fluid.exhaust.last_stats.total_mass_flux_kg_s,
                sim.physics.rpm()
            );
            assert!(
                mix_rms_sq < rms_sq_limit,
                "{label}: mixed RMS {mix_dbfs:.2} dBFS >= -90 dBFS"
            );
            assert_eq!(max_turbo_rpm, 0.0, "{label}: turbo_rpm spun at 0 RPM");
            assert_eq!(max_boost_psi, 0.0, "{label}: boost_psi non-zero at 0 RPM");
            assert_eq!(max_sc_boost_psi, 0.0, "{label}: sc_boost_psi non-zero at 0 RPM");
            assert_eq!(max_air_scfm, 0.0, "{label}: air_scfm non-zero at 0 RPM");
            assert!(
                (sim.induction.plenum.manifold_pressure_inhg - 29.92125).abs() < 0.01,
                "{label}: manifold_pressure_inhg={} != 29.92",
                sim.induction.plenum.manifold_pressure_inhg
            );
        }
    }

    #[derive(Debug, Clone, Copy)]
    struct BandStats {
        rms_db: f64,
        peak_db: f64,
        low_pct: f64,
        mid_pct: f64,
        hi_pct: f64,
        dom_hz: f64,
    }

    fn radix2_fft(re: &mut [f64], im: &mut [f64]) {
        let n = re.len();
        let mut j = 0usize;
        for i in 1..n {
            let mut bit = n >> 1;
            while j & bit != 0 {
                j ^= bit;
                bit >>= 1;
            }
            j ^= bit;
            if i < j {
                re.swap(i, j);
                im.swap(i, j);
            }
        }
        let mut len = 2usize;
        while len <= n {
            let ang = -2.0 * PI / len as f64;
            let wlen_r = ang.cos();
            let wlen_i = ang.sin();
            let half = len >> 1;
            for i in (0..n).step_by(len) {
                let mut wr = 1.0_f64;
                let mut wi = 0.0_f64;
                for k in 0..half {
                    let u_r = re[i + k];
                    let u_i = im[i + k];
                    let v_r = re[i + k + half] * wr - im[i + k + half] * wi;
                    let v_i = re[i + k + half] * wi + im[i + k + half] * wr;
                    re[i + k] = u_r + v_r;
                    im[i + k] = u_i + v_i;
                    re[i + k + half] = u_r - v_r;
                    im[i + k + half] = u_i - v_i;
                    let next_wr = wr * wlen_r - wi * wlen_i;
                    wi = wr * wlen_i + wi * wlen_r;
                    wr = next_wr;
                }
            }
            len <<= 1;
        }
    }

    fn analyze_welch_spectrum(samples: &[f64], fs_hz: f64) -> BandStats {
        let nseg = 2048usize;
        let hop = nseg / 2;
        let bins = nseg / 2 + 1;
        let mut psd = vec![0.0_f64; bins];
        let mut win = vec![0.0_f64; nseg];
        for (i, w) in win.iter_mut().enumerate() {
            *w = 0.5 * (1.0 - (2.0 * PI * i as f64 / (nseg - 1) as f64).cos());
        }

        let mut re = vec![0.0_f64; nseg];
        let mut im = vec![0.0_f64; nseg];
        let mut count = 0usize;
        let mut start = 0usize;
        while start + nseg <= samples.len() {
            for i in 0..nseg {
                re[i] = samples[start + i] * win[i];
                im[i] = 0.0;
            }
            radix2_fft(&mut re, &mut im);
            for k in 0..bins {
                let scale = if k == 0 || k == nseg / 2 { 1.0 } else { 2.0 };
                psd[k] += scale * (re[k] * re[k] + im[k] * im[k]);
            }
            count += 1;
            start += hop;
        }
        if count > 0 {
            for p in &mut psd {
                *p /= count as f64;
            }
        }

        let df = fs_hz / nseg as f64;
        let total: f64 = psd.iter().sum::<f64>().max(1e-18);
        let mut low = 0.0;
        let mut mid = 0.0;
        let mut hi = 0.0;
        let mut max_p = -1.0_f64;
        let mut dom_hz = 0.0_f64;
        for (k, &p) in psd.iter().enumerate() {
            let f = k as f64 * df;
            if (10.0..=2000.0).contains(&f) && p > max_p {
                max_p = p;
                dom_hz = f;
            }
            if (30.0..=250.0).contains(&f) {
                low += p;
            } else if (250.0..=1500.0).contains(&f) {
                mid += p;
            } else if (1500.0..=8000.0).contains(&f) {
                hi += p;
            }
        }

        let rms = (samples.iter().map(|&x| x * x).sum::<f64>() / samples.len().max(1) as f64)
            .sqrt()
            .max(1e-12);
        let peak = samples
            .iter()
            .fold(0.0_f64, |acc, &x| acc.max(x.abs()))
            .max(1e-12);

        BandStats {
            rms_db: 20.0 * rms.log10(),
            peak_db: 20.0 * peak.log10(),
            low_pct: (low / total) * 100.0,
            mid_pct: (mid / total) * 100.0,
            hi_pct: (hi / total) * 100.0,
            dom_hz,
        }
    }

    #[test]
    fn test_anti_dynamo_spectrum_targets_across_4_engines() {
        let targets = [
            ("4-cyl EJ25", "car_boxer_ej25_turbo.json"),
            ("1-cyl 150cc", "moto_155_sohc_vva.json"),
            ("1-cyl 250cc", "moto_250_single_dohc.json"),
            ("rotary 2-rotor", "car_rotary_2rotor.json"),
        ];

        let mut failures = Vec::new();
        for (label, filename) in targets {
            let cfg = load_engine_preset(filename);
            let mut sim = SimulationEngine::new(cfg.clone());
            let dt = sim.timestep.dt();
            let fs = 1.0 / dt;

            // Crank & settle into idle
            sim.apply_command(ControlCommand::SetIgnition(true));
            sim.apply_command(ControlCommand::SetStarter(true));
            sim.apply_command(ControlCommand::SetThrottle(15.0));
            for _ in 0..((1.1 / dt).round() as usize) {
                sim.step_substep(dt);
                if sim.physics.rpm() > (cfg.idle_rpm * 0.80).max(750.0) {
                    break;
                }
            }
            sim.apply_command(ControlCommand::SetStarter(false));
            sim.apply_command(ControlCommand::SetThrottle(0.0));
            for _ in 0..((1.0 / dt).round() as usize) {
                sim.step_substep(dt);
            }

            // Capture 0.8s steady idle
            let idle_rpm = sim.physics.rpm();
            let idle_steps = (0.8 / dt).round() as usize;
            let mut idle_buf = Vec::with_capacity(idle_steps);
            let mut idle_exh = Vec::with_capacity(idle_steps);
            let mut idle_int = Vec::with_capacity(idle_steps);
            for _ in 0..idle_steps {
                let frame = sim.step_substep(dt);
                idle_buf.push(frame.mixed_sample as f64);
                idle_exh.push(frame.exhaust_sample as f64);
                idle_int.push(frame.intake_sample as f64);
            }
            let idle_spec = analyze_welch_spectrum(&idle_buf, fs);
            let idle_exh_spec = analyze_welch_spectrum(&idle_exh, fs);
            let idle_int_spec = analyze_welch_spectrum(&idle_int, fs);

            // Ramp throttle for rev capture (0.8s)
            let rev_steps = (0.8 / dt).round() as usize;
            let mut rev_buf = Vec::with_capacity(rev_steps);
            for s in 0..rev_steps {
                let frac = (s as f64 / (rev_steps as f64 * 0.6)).min(1.0);
                sim.apply_command(ControlCommand::SetThrottle((frac * 95.0) as f32));
                let frame = sim.step_substep(dt);
                rev_buf.push(frame.mixed_sample as f64);
            }
            let rev_rpm = sim.physics.rpm();
            let rev_spec = analyze_welch_spectrum(&rev_buf, fs);

            println!(
                "[RAW-SIM {label}] IDLE({idle_rpm:.0}rpm dom={:.0}Hz): rms={:.1}dB peak={:.1}dB Low={:.1}% Mid={:.1}% Hi={:.1}% (exh={:.1}/{:.1}/{:.1} rms={:.1}, int={:.1}/{:.1}/{:.1} rms={:.1}) | REV({rev_rpm:.0}rpm dom={:.0}Hz): rms={:.1}dB peak={:.1}dB Low={:.1}% Mid={:.1}% Hi={:.1}%",
                idle_spec.dom_hz,
                idle_spec.rms_db,
                idle_spec.peak_db,
                idle_spec.low_pct,
                idle_spec.mid_pct,
                idle_spec.hi_pct,
                idle_exh_spec.low_pct,
                idle_exh_spec.mid_pct,
                idle_exh_spec.hi_pct,
                idle_exh_spec.rms_db,
                idle_int_spec.low_pct,
                idle_int_spec.mid_pct,
                idle_int_spec.hi_pct,
                idle_int_spec.rms_db,
                rev_spec.dom_hz,
                rev_spec.rms_db,
                rev_spec.peak_db,
                rev_spec.low_pct,
                rev_spec.mid_pct,
                rev_spec.hi_pct,
            );

            if !(15.0..=40.0).contains(&idle_spec.mid_pct) {
                failures.push(format!("{label} idle Mid={:.1}% outside 15..=40%", idle_spec.mid_pct));
            }
            if !(4.0..=18.0).contains(&idle_spec.hi_pct) {
                failures.push(format!("{label} idle Hi={:.1}% outside 4..=18%", idle_spec.hi_pct));
            }
            if !(25.0..=50.0).contains(&rev_spec.mid_pct) {
                failures.push(format!("{label} rev Mid={:.1}% outside 25..=50%", rev_spec.mid_pct));
            }
            if !(8.0..=28.0).contains(&rev_spec.hi_pct) {
                failures.push(format!("{label} rev Hi={:.1}% outside 8..=28%", rev_spec.hi_pct));
            }
            if rev_spec.peak_db >= -0.5 {
                failures.push(format!("{label} rev Peak={:.2} dBFS >= -0.5 dBFS", rev_spec.peak_db));
            }
        }
        assert!(failures.is_empty(), "Spectrum failures: {failures:?}");
    }
}
