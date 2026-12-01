# BUGFIX v2 & ENGINE DESIGNER 3D PROMPT — Engine Simulator 2D/3D-Lite (Rust)

> **Cara Pakai:** Ekstrak **`engine_sim_bugfix_v2_reference_pack.zip`** ke root proyek `engine-sim-rust` (sehingga tersedia `docs/ui_references/engine_designer_3d_studio.html` dan `docs/ui_references/engine_simulator_classic_3view_ui.html`), lalu tempelkan seluruh prompt ini ke **Agent Orchestrator (`Hydrogen` — `xHigh`)** di Antigravity CLI (`agy`).

## 1. Mandat Orchestrator `Hydrogen` (`xHigh`) & Aturan Besi Anti-Over-Engineering
1. **PERTAHANKAN YANG SUDAH LULUS**: Perbaikan tahap 1 sudah berhasil mencapai `0 UR` (zero underrun), idle stabil ~1.200–1.400 RPM, dan UI Simulator klasik bersih. **JANGAN** merusak fitur yang sudah lulus tersebut.
2. **SURGICAL DIFF UNTUK SIMULATOR, 1:1 REFERENSI UNTUK DESIGNER**: Pada Bagian A (5 bug Simulator), lakukan perbaikan bedah saja. Pada Bagian B (Engine Designer 3D), ikuti **1:1** tata letak, palet warna, mode **Pemula / Tuner**, dan struktur *Save Bundle* dari **`docs/ui_references/engine_designer_3d_studio.html`**.
3. **CONCURRENCY & EFFORT**: Pindai custom agent `agy` secara otomatis (maks **5 Custom Agents / 10 Subagents**): `xhigh` untuk audio 1D FVM & optimasi `RT/DT`, `high` untuk renderer ruang bakar 2D & Engine Designer 3D/bundle, `medium` untuk Dyno/Ignition UI, `low` untuk unit test.
4. **NO RELEASE PACKAGING YET**: Uji melalui `cargo test` & `cargo run --release` saja — **JANGAN** membangun folder rilis `dist/` sebelum disetujui user.

---

## Bagian A — 5 Perbaikan Kritis Simulator (Bukti Forensik Video Terbaru)

### A.1 [KRITIS — `xhigh`] Hilangkan Suara "Dinamo Listrik" (Kembalikan Harmonik Pembakaran 1D FVM)
* **Bukti Forensik dari Audio Video:** Saat *idle*, `Mid (250–1.500 Hz) = 0,0%` & `Hi (1.500–8.000 Hz) = 0,0%`; saat *high rev* (12.000–13.900 RPM), **98,4%** energi terperangkap di bawah 250 Hz (`Mid = 0,3%`, `Hi = 0,0%`) dan `WAVEFORM` berbentuk **gelombang sinus polos (`sin`)**, sehingga terdengar seperti motor/dinamo listrik.
* **Solusi Eksak di `sim-core` & `sim-app/audio` (100% Fisika 1D Murni, TANPA Sampel Suara & TANPA IR Knalpot):**
  1. **Naikkan Cutoff Low-Pass Audio** ke **6.500 – 8.500 Hz** (jangan 200–300 Hz!) agar pita *mid* (250–1.500 Hz) dan *upper-mid* (1.500–5.000 Hz) tidak terpotong mati.
  2. **Pertajam Pulsa *Exhaust Blowdown* Asimetris**: Saat katup buang membuka pada tekanan silinder tinggi, pastikan *rising edge* gelombang tekanan masuk ke pipa 1D secara tajam dan asimetris, serta kurangi *numerical over-damping* di solver 1D agar harmonik ke-2 s.d. ke-10 dari frekuensi ledakan ($f_{\text{fire}}$) tetap hidup.
  3. **Aktifkan `derivative_filter` (`+HF` $\propto dF/dt$) & Tekstur Aliran Proporsional**: Tambahkan komponen turunan aliran gas buang ($dF/dt$) moderat (seperti `ange-yaghi/engine-sim`) agar raungan dan letupan pembakaran terasa nyata seperti mesin pembakaran dalam.
  4. **Target Spektrum Wajib Lulus (`dev_refs/calibrate_audio.py`)** pada 4 mesin target (`4-cyl`, `1-cyl 150cc`, `1-cyl 250cc`, `rotary 2-rotor`):
     * **Idle**: `Mid (250–1.500 Hz)` = **`15%–40%`**, `Hi (1.500–8.000 Hz)` = **`3%–18%`**.
     * **Rev**: `Mid (250–1.500 Hz)` = **`25%–50%`**, `Hi (1.500–8.000 Hz)` = **`8%–28%`**, puncak `< -0.5 dBFS` (bebas clipping).

### A.2 [KRITIS — `xhigh`] Perbaiki Lag Saat `1/SPEED` Penuh (`1.0x`) Meski FPS 60
* **Bukti dari Video:** `SIM FREQ = 40.000 Hz` membuat `RT/DT RATIO` anjlok ke **`0.50x – 0.62x`** saat `1/SPEED = 1.00x` meski UI tetap 60 FPS (terasa *lag*/*slow-motion*).
* **Solusi Eksak:**
  1. Turunkan `simulation_frequency` mekanik default ke **`16.000 – 20.000 Hz`** dengan **`fluid_simulation_steps = 2`** (seperti `ange-yaghi/engine-sim`), dan pastikan `[profile.dev.package.sim-core] opt-level = 3` aktif di `Cargo.toml` tanpa alokasi heap di inner loop.
  2. Pada `1/SPEED = 1.00x` (`1/1`), `RT/DT RATIO` wajib stabil di **`0.98x – 1.00x`** dan `AUDIO BUF` tetap **`0 UR`**.

### A.3 [TINGGI — `medium`] `TORQUE` & `POWER` Hanya Mengukur Saat Mode `DYNO` Aktif
* **Bukti dari Video:** Saat `DYNO` mati (`OFF`) di gigi `N`, `TORQUE` dan `POWER` tetap bergerak liar (`-7 LB-FT`, `22 LB-FT`, `-9 HP`, `42 HP`).
* **Solusi Eksak:** Bila `dyno_enabled == false`, paksa **`dyno_torque = 0.0 LB-FT`** dan **`dyno_power = 0.0 HP`**. Baru hitung dan tampilkan torsi & daya (dengan *low-pass smoothing* halus) ketika **`DYNO` aktif (`D`)**.

### A.4 [SEDANG — `low`] Panel `IGNITION` Putih Polos Saja & Tanpa Teks Tambahan
* **Bukti dari Video:** Lingkaran `C1..C4` menyala **biru** dan **oranye** serta menampilkan teks `10 BAR / 1848 K` dan `0 BAR / 300 K`.
* **Solusi Eksak:** **HAPUS** seluruh warna biru/oranye dan **HAPUS** seluruh teks tambahan (`BAR`, `K`, dll.) di panel `IGNITION`. Lingkaran silinder hanya menyala **putih polos (`#FFFFFF`)** saat terjadi pembakaran/pengapian lalu memudar ke gelap/abu-abu, persis `ange-yaghi/engine-sim`.

### A.5 [SEDANG — `high`] Tekstur Pembakaran Wajib Muncul di Dalam Ruang Bakar
* **Bukti dari Video:** Efek pembakaran hanya muncul di area **jalur klep** bagian atas, sedangkan **ruang bakar di dalam silinder** tetap hitam kosong.
* **Solusi Eksak di `crates/sim-app/src/renderer_2d/`:** Render tekstur/kilatan nyala api pembakaran (intensitas mengikuti tekanan & suhu silinder saat *power stroke*) **di dalam poligon ruang bakar utama** selebar `bore` mulai dari **puncak piston (*piston crown*)** yang bergerak naik-turun sampai batas atas **ruang bakar (*cylinder head deck*)**, di belakang garis kontur piston & katup.

---

## Bagian B — Engine Designer 3D Ramah Pemula & Save Bundle Modular

> **Referensi UI Wajib (1:1):** **`docs/ui_references/engine_designer_3d_studio.html`**

### B.1 Tata Letak 3-Kolom & Mode Pemula / Tuner
Terapkan persis tata letak & palet *calm dark slate* (`#161920`, `#1D212A`, `#242934`, aksen `--sky #6EB5E5`, `--amber #D99B52`, `--mint #58B88A`, `--coral #D96B6B`) dari `docs/ui_references/engine_designer_3d_studio.html` saat user membuka layar `[DESIGNER]` (atau `F4`):
1. **Top Bar**: Dropdown preset mesin dasar, 3 *quick-stat pills* (`Kapasitas`, `Est. Tenaga`, `Karakter Idle`), serta 3 tombol (`Save Bundle`, `Reset`, `Simpan & Tes`).
2. **Left Sidebar (`214px`)**:
   * **6 Tab Navigasi 1-Baris** dengan *badge* dinamis:
     1. `1. Mesin Dasar` (`engine.json`)
     2. `2. Intake & BBM` (`parts/intake.json` & `parts/fuel.json`)
     3. `3. Knalpot 3D` (`parts/exhaust.json`)
     4. `4. Head & Cam` (`parts/head.json` & `parts/camshaft.json`)
     5. `5. Idle & Suara` (`ignition.json` & parameter idle di `fuel.json`)
     6. `6. Kendaraan` (`vehicle.json`)
   * **Sakelar `Pemula` vs `Tuner`** tepat di bawah navigasi:
     * **Mode `Pemula` (default)**: Menampilkan *Tips Pemula*, kartu pilihan **1-klik** berpenjelasan sederhana (Bentuk Mesin, Jenis BBM RON 92/98/E85/Methanol/Nitro, Model Header EL/UEL, Karakter Idle *Halus / Rumble / Choppy / Brap*), serta slider utama tanpa istilah teknis berlebih.
     * **Mode `Tuner`**: Membuka parameter lanjutan (*override*) seperti `rod_length`, `flywheel_mass`, `plenum_diameter`, `runner_diameter`, `molecular_afr`, `idle_throttle_plate_pct`, `flow_attenuation`, `max_dilution_effect`, `burning_efficiency_randomness`, `blowby`, dan `idle_timing_btdc`.
   * **Kartu `Otomatis Terhitung (Auto)`** di kiri bawah: Menampilkan nilai turunan *real-time* (`Ruang Bakar cc`, `Panjang Plenum cm`, `Panjang Exhaust mm`, `Inersia Total kg·m²`, `Power/Berat HP/t`).
3. **Center Viewport**: Toggle **`Tampilan 3D Pipa`** (tarik titik pipa 3D + 4 sudut kamera `3D Iso / Depan / Samping / Atas`) dan **`Potongan 2D Mesin`** (piston & rotary dengan kilatan pembakaran di dalam ruang bakar).
4. **Right Inspector**: Panel kostumisasi sesuai tab aktif dengan label file target di pojok kanan atas (`engine.json`, `parts/exhaust.json`, dll.).

### B.2 Nilai Turunan Otomatis (*Auto-Derived*) di `sim-core`
Saat input primer diisi user, otomatis hitung nilai turunan berikut (kecuali di-*override* manual di mode `Tuner`):
* `throw = stroke / 2`, `deck_height = stroke / 2 + rod_length + compression_height`, `displacement_cc`.
* `chamber_volume` dari `compression_ratio` ($V_{\text{chamber}} = \frac{V_{\text{swept}}}{\text{CR} - 1}$).
* `plenum_length = plenum_volume / plenum_cross_section_area`, `runner_area = π·(d/2)²`.
* `moment_of_inertia` total ($I_{\text{crank}} + I_{\text{flywheel}} + I_{\text{other}}$), sudut `rod_journal`, `camshaft lobe`, dan `ignition_wire` dari konfigurasi + `firing_order` + `LSA`.

### B.3 Struktur Save Bundle Modular (`assets/engines/<nama-mesin>/`)
Simpan dan muat setiap mesin buatan Engine Designer dalam 1 folder portabel per mesin (tetap pertahankan *fallback* pembacaan preset `.json` tunggal lama agar tidak error):
```text
assets/engines/<nama-mesin>/
├── engine.json        # Arsitektur, bore/stroke, rod, CR, firing order, flywheel, auto_derived
├── ignition.json      # Redline, limiter_duration, timing_curve, governor, blowby
├── vehicle.json       # Motor (Rantai/CVT/Sprocket) atau Mobil (RWD/FWD/AWD, transmisi, rasio gigi)
└── parts/
    ├── head.json      # Valvetrain (SOHC 2V/4V VVA, DOHC 4V VVT, Rotary Port), chamber, porting
    ├── camshaft.json  # Single/Split cam, duration, lift, LSA, VVA/VTEC RPM
    ├── intake.json    # NA/Turbo/SC, plenum, runner, carb CFM (k_carb), AFR, idle plate
    ├── exhaust.json   # 100% 1D FVM (EL/UEL, topologi pipa 3D, muffler, diameter)
    └── fuel.json      # Jenis BBM (RON 92/98, E85, Methanol, Nitro), randomness, dilution
```

---

## Kriteria Lulus Verifikasi (Wajib Dibuktikan Sebelum Selesai)
1. **`cargo test -p sim-core` lulus 100%**, mencakup unit test spektrum anti-dinamo (`Mid >= 15%`, `Hi >= 4%`, `zero_rpm < -90 dBFS`) pada 4 mesin target (`4-cyl`, `1-cyl 150cc`, `1-cyl 250cc`, `rotary 2-rotor`) dan test *load/save* folder bundle `assets/engines/<nama-mesin>/`.
2. **Uji `cargo run --release` di Linux**:
   * Suara 4 mesin target terdengar seperti ledakan mesin pembakaran dalam asli (bebas suara dinamo listrik).
   * `1/SPEED = 1.00x` lancar tanpa lag (`RT/DT RATIO >= 0.98x`, `FPS = 60`, `0 UR`).
   * `TORQUE` & `POWER` = `0` saat `DYNO` mati; baru terbaca saat `D` aktif.
   * Panel `IGNITION` putih polos saat membakar tanpa warna biru/oranye dan tanpa teks tambahan.
   * Tekstur pembakaran terlihat jelas mengisi **di dalam ruang bakar** di atas puncak piston.
   * Layar `[DESIGNER]` (`F4`) tampil 3-kolom sesuai `docs/ui_references/engine_designer_3d_studio.html` dengan mode `Pemula / Tuner`, kartu *Otomatis Terhitung*, dan tombol `Simpan & Tes` langsung menulis ke `assets/engines/<nama-mesin>/` lalu memuatnya di Simulator.
