#!/usr/bin/env python3
"""
Pure-Physics Audio Calibration & Real-Sample Spectral Comparator for engine-sim-rust.
Membandingkan suara hasil simulasi 1D FVM murni (tanpa sampel suara / tanpa IR knalpot)
terhadap rekaman kendaraan asli di dev_refs/real_recordings/ dan/atau batas fisik di calibration_targets.json.

Usage:
  python3 dev_refs/calibrate_audio.py --sim <sim.wav> --mode zero_rpm
  python3 dev_refs/calibrate_audio.py --sim <sim.wav> --real <real.wav> --mode idle|rev [--preset car_boxer_ej25_turbo]
  python3 dev_refs/calibrate_audio.py --sim <sim.wav> --mode idle|rev --preset moto_155_sohc_vva
"""
import argparse
import json
import sys
import wave
from pathlib import Path
import numpy as np
from scipy import signal


def read_mono_wav(path: str):
    with wave.open(path, "rb") as wf:
        sr = wf.getframerate()
        ch = wf.getnchannels()
        n = wf.getnframes()
        sw = wf.getsampwidth()
        raw = wf.readframes(n)
    if sw == 2:
        y = np.frombuffer(raw, dtype=np.int16).astype(np.float64) / 32768.0
    elif sw == 4:
        y = np.frombuffer(raw, dtype=np.int32).astype(np.float64) / 2147483648.0
    else:
        raise ValueError(f"Unsupported sample width: {sw}")
    if ch > 1:
        y = y.reshape(-1, ch).mean(axis=1)
    return sr, y


def extract_steady_window(sr: int, y: np.ndarray, win_sec: float = 1.5):
    """Pilih jendela 1.5 detik paling stabil (aktif & variansi RMS terendah) agar noise jalanan/diam tidak memicu false FAIL."""
    win = int(sr * win_sec)
    if len(y) <= win:
        return y
    hop = max(1, win // 4)
    best_seg = y[:win]
    best_score = float("inf")
    for start in range(0, len(y) - win + 1, hop):
        seg = y[start : start + win]
        rms = float(np.sqrt(np.mean(seg ** 2)) + 1e-12)
        rms_db = 20.0 * np.log10(rms)
        if rms_db < -42.0:
            continue
        # Hitung kestabilan amplop dalam 6 sub-blok
        blocks = np.array_split(seg, 6)
        b_rms = np.array([np.sqrt(np.mean(b ** 2)) + 1e-12 for b in blocks])
        cv = float(np.std(b_rms) / np.mean(b_rms))
        if cv < best_score:
            best_score = cv
            best_seg = seg
    return best_seg


def analyze(path: str, use_steady_window: bool = False):
    sr, y = read_mono_wav(path)
    if use_steady_window:
        y = extract_steady_window(sr, y)
    rms = np.sqrt(np.mean(y ** 2)) + 1e-12
    peak = np.max(np.abs(y)) + 1e-12
    rms_db = 20.0 * np.log10(rms)
    peak_db = 20.0 * np.log10(peak)
    clip_pct = float(np.mean(np.abs(y) >= 0.995) * 100.0)

    f, psd = signal.welch(y, fs=sr, nperseg=min(4096, len(y)))
    tot = np.trapezoid(psd, f) + 1e-18

    def band(lo, hi):
        m = (f >= lo) & (f <= hi)
        return float(np.trapezoid(psd[m], f[m]) / tot * 100.0)

    centroid = float(np.sum(f * psd) / (np.sum(psd) + 1e-18))
    # Peak frequency in 10..600 Hz (firing fundamental / primary harmonic)
    fm = (f >= 10.0) & (f <= 600.0)
    dom_hz = float(f[fm][np.argmax(psd[fm])]) if np.any(fm) else 0.0
    return {
        "sr": sr, "dur_s": len(y) / sr,
        "rms_db": rms_db, "peak_db": peak_db, "clip_pct": clip_pct,
        "low_pct": band(30, 250), "mid_pct": band(250, 1500), "hi_pct": band(1500, 8000),
        "centroid_hz": centroid, "dom_hz": dom_hz,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", required=True, help="WAV exported from sim-core / sim-app")
    ap.add_argument("--real", help="Optional real vehicle WAV from dev_refs/real_recordings/")
    ap.add_argument("--preset", help="Optional preset key from dev_refs/calibration_targets.json")
    ap.add_argument("--mode", choices=["zero_rpm", "idle", "rev"], default="idle")
    args = ap.parse_args()

    s = analyze(args.sim, use_steady_window=False)
    print(f"[SIM ] {args.sim}")
    print(f"       RMS={s['rms_db']:.1f} dBFS | Peak={s['peak_db']:.1f} dBFS | Clip={s['clip_pct']:.2f}% | Dom={s['dom_hz']:.1f} Hz | Centroid={s['centroid_hz']:.0f} Hz")
    print(f"       Bands: Low(30-250Hz)={s['low_pct']:.1f}% | Mid(250-1.5k)={s['mid_pct']:.1f}% | High(1.5-8k)={s['hi_pct']:.1f}%")

    if args.mode == "zero_rpm":
        ok = s["rms_db"] < -90.0
        print("RESULT:", "PASS (Silent at 0 RPM)" if ok else "FAIL (Noise/Oscillation detected at 0 RPM! Must be < -90 dBFS)")
        sys.exit(0 if ok else 1)

    issues = []
    if s["clip_pct"] > 0.5 or s["peak_db"] > -0.3:
        issues.append(f"CLIPPING (Peak {s['peak_db']:.1f} dBFS, Clip {s['clip_pct']:.2f}%): kurangi gain Monopole 1D sebelum soft saturator tanh.")
    if s["rms_db"] < -36.0:
        issues.append(f"TERLALU SENYAP (RMS {s['rms_db']:.1f} dBFS): naikkan gain Monopole 1D.")

    # Fallback / physical preset check via calibration_targets.json
    targets_path = Path(__file__).parent / "calibration_targets.json"
    if args.preset and targets_path.exists():
        cfg = json.loads(targets_path.read_text(encoding="utf-8"))
        p = cfg.get("presets", {}).get(args.preset)
        if p:
            max_hi = p.get("max_hi_pct_idle", 35.0) if args.mode == "idle" else p.get("max_hi_pct_rev", 50.0)
            min_low = p.get("min_low_pct_idle", 18.0) if args.mode == "idle" else p.get("min_low_pct_rev", 10.0)
            if s["hi_pct"] > max_hi:
                issues.append(f"HF BERLEBIH ({s['hi_pct']:.1f}% > {max_hi:.1f}%): tingkatkan redaman muffler/chamber 1D, kurangi refleksi HF open-end, atau naikkan sim_freq >= 24 kHz.")
            if s["low_pct"] < min_low:
                issues.append(f"BASS KURANG ({s['low_pct']:.1f}% < {min_low:.1f}%): perbesar volume chamber muffler / panjang pipa 1D atau turunkan high-pass cutoff.")

    # Compare against steady window of real recording (with realistic mic-distance tolerance)
    if args.real:
        r = analyze(args.real, use_steady_window=True)
        print(f"[REAL] {args.real} (steady 1.5s window)")
        print(f"       RMS={r['rms_db']:.1f} dBFS | Dom={r['dom_hz']:.1f} Hz | Centroid={r['centroid_hz']:.0f} Hz")
        print(f"       Bands: Low(30-250Hz)={r['low_pct']:.1f}% | Mid(250-1.5k)={r['mid_pct']:.1f}% | High(1.5-8k)={r['hi_pct']:.1f}%")

        d_hi = s["hi_pct"] - r["hi_pct"]
        d_low = s["low_pct"] - r["low_pct"]
        if d_hi > 20.0:
            issues.append(f"HF TERLALU TAJAM/BUZZER (+{d_hi:.1f}% vs rekaman asli): tambah redaman chamber muffler 1D, turunkan ~HF turbulence, dan pastikan sim_freq >= 24 kHz.")
        if d_low < -22.0:
            issues.append(f"BASS KURANG ({d_low:.1f}% vs rekaman asli): perbesar volume chamber muffler / panjang header-tailpipe 1D.")

    if not issues:
        print("RESULT: PASS — Spektrum 1D FVM murni & headroom cocok dengan target kalibrasi.")
        sys.exit(0)
    else:
        print("RESULT: NEEDS TUNING (Sesuaikan parameter fisik 1D FVM, tanpa sampel suara):")
        for it in issues:
            print("  -", it)
        sys.exit(1)


if __name__ == "__main__":
    main()
