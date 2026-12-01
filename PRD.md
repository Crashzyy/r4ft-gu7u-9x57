# PRD.md — Product Requirements Document: Engine Simulator 2D (Rust)

## 1. Ringkasan Produk
**Engine Simulator 2D** adalah game simulasi dan *sandbox* mesin pembakaran dalam (*internal combustion engine*) *real-time* yang dibangun dengan **Rust**. Terinspirasi dari *Engine Simulator* karya Ange Yaghi (era 2D/Community Edition dan arsitektur modular Pre-Alpha), game ini menghasilkan **respons mekanis/RPM yang realistis** dan **audio mesin prosedural murni dari dinamika gas** tanpa menggunakan rekaman suara mesin.

### Tujuan Utama
- **Bukan alat CAD/CFD ilmiah**, melainkan simulator *real-time* berlatensi rendah yang memprioritaskan karakter suara, respons *throttle/engine braking*, dan kemudahan eksperimen konfigurasi mesin (dari 1 silinder, V-Twin, I4, V8, Radial, Rotary Wankel, hingga **60 silinder**).
- **UI/UX Modern & Ringkas**: Menyederhanakan kepadatan puluhan *gauge* klasik menjadi tampilan *Flat Modern* tanpa gradiasi yang nyaman dipakai, dengan fokus penuh pada visualisasi potongan melintang mesin 2D.

## 2. Target Pengguna & Alur Utama
1. **Pemain / Enthusiast Otomotif**: Memilih preset mesin (JSON), menyalakan *ignition* (`A`) + *starter* (`S`), memainkan *throttle* (`Q/W/E/R` atau slider), berpindah gigi (`↑/↓`), menguji kurva torsi/HP pada *Virtual Dyno* (`D`/`H`), dan berpindah 3 mode layar (`Tab`).
2. **Modder / Pembuat Mesin**: Mengedit file JSON terbuka di luar aplikasi (*hot-reload*) atau membuat *external engine generator* untuk menghasilkan mesin kustom (termasuk mesin ekstrem hingga 60 silinder).

## 3. Kebutuhan Fungsional (Core Scope — 7 Fase)

### Fase 1: Core Loop, Multi-Threading, & State Continuity
- *Fixed-timestep simulation loop* frekuensi tinggi (`10.000`–`40.000 Hz`, dapat disesuaikan dinamis) dengan *time-warp* (`1.0x`, `0.5x`, `0.25x`, `0.1x`).
- *Multi-threading* (jumlah *thread* dapat diatur) dan *State Continuity Manager* agar *reload/live edit* tidak membuat simulasi meledak.

### Fase 2: Mekanika Rigid-Body 2D (RK4 + Jacobian Solver)
- Integrator **RK4** dan **Jacobian Constraint Solver** ($J W J^T \lambda = b$, `max_sle_solver_steps` default `128`).
- Mendukung konfigurasi **Inline, V, Boxer, Radial** (*master connecting rod*), dan **Rotary/Wankel** (geometri *housing* polar rasio gir 2:3, profil rotor *virtual CNC*, *rotation constraint* 1:3).

### Fase 3: Kontrol Digital, Valvetrain, Pembakaran, & Termal
- Komponen modular: `RotationSensor`, `EngineController` (*digital valvetrain*), `SparkSource`.
- Dukungan **VTEC** (peralihan *cam lobe* dinamis), *cam advance/retard*, **peripheral porting** untuk Rotary, kurva pembakaran *flame propagation / Wiebe*, serta model perpindahan panas (`heat_transfer_coefficient`, `block_temperature`).

### Fase 4: Dinamika Fluida Gas (Teori Kinetik Gas + Bulk Velocity)
- Komponen `GasReservoir` menggunakan **Teori Kinetik Gas** (menyimpan jumlah molekul dan total energi kinetik per *vessel* agar konservasi energi otomatis terjaga).
- Pelacakan **bulk velocity** (*ram effect* & *exhaust scavenging*), *compressible orifice flow* dengan batas *choked flow*, **Unequal Length Headers (UEL)**, *sub-stepping* (`fluid_simulation_steps` default `8`), dan **Shoelace Algorithm** untuk volume ruang bakar Rotary.

### Fase 5: Sintesis Audio Real-Time (Exhaust + Intake)
- Streaming sampel tekanan *exhaust* dan *intake* melalui *lock-free SPSC ring buffer* (`rtrb`) ke *audio callback* `cpal` (`44.1 / 48 kHz`).
- *DC-blocker* (`20 Hz`), *anti-aliasing low-pass*, konvolusi *Impulse Response* (`.wav`) via *partitioned FFT overlap-add* (`rustfft`), *dynamic gain adjustment*, EQ `+HF`, *LF/HF turbulence noise*, dan *soft-clipper*.

### Fase 6: Drivetrain Fleksibel & Virtual Dynamometer
- `Clutch`, `Transmission` (R, N, 1–6 + *final drive*), `VehicleLoad` (*rolling resistance*, *air drag*, *vehicle brakes*).
- **Drivetrain, Wheel, & Suspension Flex** agar perpindahan gigi (*power shift*) dan hentakan *throttle* terasa organik.
- **Virtual Dynamometer** dengan PID *RPM Hold* yang menghitung Torsi (`LB-FT` / `Nm`) dan Daya (`HP`).

### Fase 7: Format JSON Terbuka & Antarmuka Flat Modern 2D
- Parser & serializer JSON terbuka dengan validasi skema dan *hot-reload*.
- 3 mode tampilan (`DASHBOARD`, `ENGINE ONLY`, `SPLIT`) via tombol **`Tab`**, panel **`FIRING ORDER`** di atas `ENGINE SPEED` & `VEHICLE SPEED` yang mendukung **1 hingga 60 silinder**, *bottom control dock*, dan 3 tab telemetri (`TELEMETRY`, `AUDIO DSP`, `SYSTEM`).

## 4. Roadmap Penyelesaian Batas Teknis (Fase 8+ / Target Peningkatan)
Enam keterbatasan dari Engine Simulator versi referensi yang wajib disiapkan *hook*-nya sejak awal dan diselesaikan pada fase lanjutan:
1. **Forced Induction (Turbocharger & Supercharger)**: `CompressorNode`, `TurbineNode`, *intercooler*, *wastegate*, dan *blow-off valve* (termasuk audio *spool/flutter*).
2. **Skalabilitas CPU hingga 60 Silinder**: Layout memori *Structure of Arrays (SoA)*, optimasi SIMD, paralelisasi per-*bank* (`rayon`), dan *adaptive sub-stepping*.
3. **Model Pipa 1D, Pipe Junctions Konservatif, & Rasp Frekuensi Tinggi**: Peningkatan saluran knalpot menjadi *waveguide / finite volume 1D* dengan *pipe junction* akurat dan redaman refleksi ujung pipa.
4. **Eliminasi Artefak Audio (*Scratchy Noise* & *Live-Edit Click*)**: *Crossfade* audio 2–5 ms saat *state rebuild* dan jalur konvolusi IR khusus *intake*.
5. **Rigid Attachment & In-Game Part Editor**: *Snap* kaku pipa/katup ke blok mesin dan editor *crankshaft/cam* langsung di UI.
6. **Instrumentasi Dyno Lanjutan**: Overlay perbandingan 2 kurva dyno dan diagnostik koneksi *wiring* otomatis.

## 5. Kriteria Penerimaan (Acceptance Criteria)
- Simulasi berjalan stabil `100%` *real-time* untuk mesin 4-silinder, 8-silinder, dan 2-rotor pada CPU konsumen, serta tetap stabil (dengan *dynamic frequency scaling* jika perlu) hingga 60 silinder.
- Nol alokasi heap dan nol *mutex lock* di *audio callback*.
- Seluruh *unit test* `sim-core` lulus tanpa nilai `NaN` atau *DC offset* audio berlebih.
- Seluruh 3 mode layar (`Tab`), 3 tema *flat*, dan kontrol *keyboard* berfungsi penuh sesuai `DESIGN.md`.
