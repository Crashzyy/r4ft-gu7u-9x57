# ARCHITECTURE.md — Arsitektur Teknis Rust (Cargo Workspace)

## 1. Struktur Cargo Workspace
Pisahkan logika simulasi murni dari layer grafis/OS agar iterasi dan pengujian sangat cepat:

```text
engine-sim-2d/
├── Cargo.toml                  # Workspace root + opt-level=3 untuk sim-core di mode dev
├── AGENTS.md                   # Aturan global AI Agent
├── PRD.md                      # Spesifikasi produk & roadmap
├── DESIGN.md                   # Sistem desain UI Flat Modern
├── ARCHITECTURE.md             # Dokumen ini
├── .agents/agents/             # Custom agents Antigravity CLI
├── assets/
│   ├── engines/                # Preset JSON terbuka (ch750, i4, v8, v16, w60, rotary)
│   └── impulse_responses/      # File WAV Impulse Response (exhaust & intake)
└── crates/
    ├── sim-core/               # ZERO UI dependencies (murni fisika, fluida, DSP, JSON)
    │   └── src/
    │       ├── core/           # FixedTimestep, ContinuityManager, TelemetrySnapshot
    │       ├── physics/        # RigidBody2D, RK4, JacobianSolver, CrankSlider, Rotary
    │       ├── thermo/         # EngineController, RotationSensor, VTEC, Spark, Combustion
    │       ├── fluid/          # GasReservoir (KineticGas), BulkVelocity, Pipe1D, ForcedInduction
    │       ├── audio/          # FftConvolver, Resampler, DynamicGain, NoiseGen, Mixer
    │       ├── drivetrain/     # Clutch, Transmission, FlexCoupling, Brakes, DynoPID
    │       └── schema/         # Open JSON schema (serde) + validator
    └── sim-app/                # Binary desktop (eframe + egui + wgpu + cpal)
        └── src/
            ├── audio_io.rs     # cpal output stream membaca lock-free dari rtrb::Consumer
            ├── sim_thread.rs   # Dedicated sim thread + rayon pool + triple_buffer producer
            ├── renderer_2d.rs  # egui::Painter / wgpu renderer potongan mesin 2D flat
            └── ui/             # Topbar, FiringOrder, ControlDock, TelemetryRail, Console
```

## 2. Stack Crate Rust yang Direkomendasikan
- **UI & Grafis 2D**: `eframe` + `egui` (backend `wgpu`), `egui_plot` (opsional untuk grafik dyno lanjutan), `rfd` (dialog file native).
- **Audio I/O & DSP**: `cpal` (low-level audio callback), `rtrb` (lock-free SPSC ring buffer), `rustfft` (*partitioned overlap-add convolution*), `hound` (pembaca `.wav` IR).
- **Matematika & Concurrency**: `glam` (vektor/matriks 2D SIMD), `rayon` (paralelisasi *bank* silinder hingga 60 silinder), `triple_buffer` (snapshot telemetri ke UI tanpa *mutex*).
- **Data & Hot-Reload**: `serde`, `serde_json`, `notify` (auto *hot-reload* file JSON).

### Konfigurasi `Cargo.toml` Penting
Tambahkan profil berikut di root `Cargo.toml` agar simulasi 10–40 kHz tetap mulus saat *debugging* UI:
```toml
[profile.dev.package.sim-core]
opt-level = 3
```

## 3. Model Threading & Aliran Data
1. **Simulation Thread (`10–40 kHz`)**:
   - Menjalankan `RK4 + JacobianSolver` -> `EngineController/VTEC` -> `Fluid Sub-steps (8x)` (paralel per *bank* memakai `rayon` untuk mesin besar) -> `Drivetrain/Dyno`.
   - Menulis sampel tekanan mentah (*exhaust* + *intake*) ke `rtrb::Producer<f32>`.
   - Menulis `TelemetrySnapshot` (posisi piston/rotor, sudut *cam*, *array* status *firing* hingga 60 silinder, RPM, torsi, daya, *waveform* ringkas) ke `triple_buffer::Input`.
2. **Audio Thread (`44.1 / 48 kHz` — `cpal`)**:
   - Membaca sampel dari `rtrb::Consumer<f32>` tanpa alokasi dan tanpa *lock*.
   - Menjalankan *DC-blocker* -> *resampler/low-pass* -> `FftConvolver` (IR knalpot & *intake*) -> *dynamic gain* + *noise* + *soft-clipper*.
3. **UI/Render Thread (`60–144 FPS` — `eframe/wgpu`)**:
   - Membaca `triple_buffer::Output<TelemetrySnapshot>` terbaru.
   - Mengirim perintah kontrol pengguna (*ignition*, *starter*, *throttle*, *gear*, *dyno*, *live edit JSON*) ke *Simulation Thread* melalui kanal perintah *bounded non-blocking*.

## 4. Kontrak Skema JSON Terbuka
Semua mesin (dari 1 hingga 60 silinder maupun Rotary) disimpan dalam format JSON terbuka yang ramah manusia dan kompatibel dengan *external engine generator*:
- `simulation`: `frequency_hz`, `threads`, `fluid_simulation_steps`, `max_sle_solver_steps`.
- `components`: array node modular (`engine_block`, `crankshaft`, `rotation_sensor`, `engine_controller`, `gas_reservoir`, `exhaust_system`, `forced_induction`).
- `connections`: daftar koneksi port (`from`, `to`) untuk *wiring* sensor, katup, dan pipa.
- `drivetrain`: `flex_stiffness_nm_rad`, `flex_damping`, `gear_ratios`, `final_drive`.
