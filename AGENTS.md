# AGENTS.md — Instruksi Global Proyek Engine Simulator 2D (Rust)

Dokumen ini adalah aturan induk yang wajib dibaca dan dipatuhi oleh semua agent (default maupun custom subagent di `.agents/agents/`) saat mengembangkan **Engine Simulator 2D (Rust Edition)**.

## 1. Dokumen Referensi Wajib
Sebelum menulis kode, baca dokumen yang relevan dengan tugasmu:
- `PRD.md`: Spesifikasi produk, target fitur, 7 fase inti, dan daftar 6 batas teknis yang harus diselesaikan.
- `DESIGN.md`: Sistem desain UI/UX *Flat Modern* (tanpa gradiasi), palet warna hex, tipografi, 3 mode layar (`Tab`), dan aturan panel Firing Order hingga 60 silinder.
- `ARCHITECTURE.md`: Struktur Cargo Workspace (`sim-core` & `sim-app`), stack crate Rust, model *threading*, dan skema JSON terbuka.

## 2. Guardrails Wajib (Dilarang Dilanggar)
1. **Pemisahan Crate Ketat**:
   - `crates/sim-core` wajib **100% bebas dependensi grafis/UI** (`eframe`/`egui`/`wgpu` dilarang masuk ke `sim-core`). Semua logika fisika, fluida, audio DSP, dan parser JSON berada di sini agar bisa diuji cepat lewat `cargo test`.
2. **Real-Time Audio & Inner-Loop Safety**:
   - **Dilarang** melakukan alokasi heap (`Vec::push`, `Box::new`, `String`), *mutex lock*, logging, atau I/O file di dalam *audio callback* (`cpal`) maupun *inner simulation loop* (10–40 kHz).
   - Gunakan `rtrb` (*lock-free SPSC ring buffer*) untuk mengirim sampel tekanan ke *audio thread*, dan `triple_buffer` untuk mengirim `TelemetrySnapshot` ke UI.
3. **Stabilitas Numerik & State Continuity**:
   - Setiap langkah fluida wajib menerapkan batas *choked flow* (Mach <= 1), konservasi energi (Teori Kinetik Gas), dan validasi anti-`NaN`/`Inf`.
   - Perubahan komponen secara *live* wajib menjaga *state* komponen lama melalui `StateContinuityManager` dan menerapkan *crossfade* 2–5 ms pada audio untuk mencegah *clicking*.
4. **Data-Driven dengan JSON Terbuka**:
   - **Dilarang** melakukan *hardcode* spesifikasi mesin (bore, stroke, firing order, cam profile) di kode sumber. Semua konfigurasi dimuat dari berkas JSON terbuka dengan *hot-reload*.
5. **Kepatuhan Desain Flat Modern**:
   - UI wajib memakai warna **flat solid tanpa gradiasi** (`linear-gradient`/`radial-gradient` dilarang), 3 mode layar via `Tab`, dan panel `FIRING ORDER` menyatu di atas `ENGINE SPEED` & `VEHICLE SPEED` dengan dukungan hingga **60 silinder**.
6. **Verifikasi Wajib**:
   - Setiap perubahan di `sim-core` harus lulus `cargo test -p sim-core` dan `cargo clippy --workspace -- -D warnings`.

## 3. Daftar Custom Agent Spesialis (`.agents/agents/`)
Gunakan perintah `/agents` di Antigravity CLI untuk berpindah antar spesialis:
- `physics-dev`: Mekanika 2D (RK4, Jacobian SLE solver, Piston/Radial/Rotary, *drivetrain flex*).
- `fluid-thermo-dev`: Teori Kinetik Gas, *bulk velocity*, UEL headers, VTEC, *Shoelace volume*, dan *Forced Induction*.
- `audio-dsp-dev`: `cpal`, `rtrb`, *resampling*, `rustfft` konvolusi IR, *dynamic gain*, suara *intake*, dan anti-click.
- `ui-ux-dev`: `eframe`/`egui` (`wgpu`), tema *Flat Modern*, kanvas mesin 2D, 3 mode layar, dan panel Firing Order 60 silinder.
