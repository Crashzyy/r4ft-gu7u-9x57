# DESIGN.md — Sistem Desain UI/UX Flat Modern (Engine Simulator 2D)

Dokumen ini menjadi acuan visual dan interaksi tunggal bagi `ui-ux-dev` untuk mengimplementasikan antarmuka di `egui` (`eframe` + `wgpu`).

## 1. Filosofi Visual: Flat Modern Telemetry
- **Tanpa Gradiasi (Strict No-Gradient Rule)**: Dilarang menggunakan *linear gradient*, *radial gradient*, *drop-shadow blur* berat, atau *neon glow* berlebih. Kedalaman antarmuka dibentuk semata-mata melalui **kontras permukaan matte solid** dan **garis *border* 1 px yang tajam**.
- **Fokus pada Mesin 2D**: Area visualisasi potongan melintang mesin menjadi pusat perhatian utama, sementara instrumen sekunder dirapikan ke dalam tab agar layar tidak penuh sesak.
- **Keterbacaan Angka**: Seluruh angka live (`RPM`, `MPH`, `LB-FT`, `HP`, `L`, `HZ`) wajib menggunakan font *monospace* dengan angka tabular (*fixed-width*) agar tidak bergetar saat berubah cepat.

## 2. Token Warna (3 Tema Flat)

### Tema Utama: `FLAT DARK` (Default)
| Token | Hex | Penggunaan |
| :--- | :--- | :--- |
| `--bg` | `#0B0C0F` | Latar belakang utama kanvas mesin, kartu dial, dan *waveform* |
| `--surface` | `#121419` | Panel *topbar*, *dock* kontrol bawah, dan kolom kanan |
| `--surface-2` | `#191C23` | Tombol, *pill* kontrol, *dropdown* mesin, dan *input* |
| `--surface-hover` | `#21252E` | Status *hover* tombol dan kontrol aktif |
| `--border` | `#232730` | Garis pemisah antar panel dan kartu (1 px solid) |
| `--border-strong` | `#323846` | Garis tepi tombol, *slider track*, dan cincin silinder mati |
| `--fg` | `#F1F3F5` | Teks utama, angka telemetri, dan piston |
| `--fg-dim` | `#8A919E` | Label sekunder, satuan, dan *tick* minor dial |
| `--accent` | `#4CC2FF` | Tab aktif, garis *waveform* knalpot, *slider thumb*, dan *intake* |
| `--needle` / `--red` | `#E5484D` | Jarum dial, zona *redline*, LED `IGNITION` & `STARTER` |
| `--orange` | `#E89B3C` | Cincin silinder menyala (*firing*), zona peringatan, dan *exhaust* |
| `--green` | `#30B878` | Indikator mesin menyala, LED `DYNO` & `HOLD`, dan bar *VE* |

### Tema Alternatif
- **`FLAT AMBER`**: `--bg #0E0B08`, `--surface #16120C`, `--surface-2 #211B12`, `--border #302619`, `--fg #F7EBD4`, `--accent #E89B3C`.
- **`FLAT EMERALD`**: `--bg #080D0A`, `--surface #0F1712`, `--surface-2 #16231B`, `--border #1D3326`, `--fg #DFF5E8`, `--accent #38C982`.

### Kode Warna Potongan Melintang Mesin 2D (Flat Solid)
- **Dinding Silinder & Kepala Silinder (Block/Head)**: `#E87EB0`
- **Piston**: `#F1F3F5` dengan alur cincin & *wrist pin* `#0B0C0F`
- **Connecting Rod & Crankshaft**: `#CFD5DF` (web), `#9AA3B2` (*counterweight*), `#4E5664` (*center journal*)
- **Katup & Cam Lobe Intake**: `#4CC2FF`
- **Katup & Cam Lobe Exhaust**: `#E89B3C`
- **Kilatan Pembakaran**: Solid transparan `rgba(232, 155, 60, 0.45)` (tanpa gradiasi)

## 3. Tipografi
- **UI & Label**: `Chakra Petch` (SemiBold 600 / Bold 700, huruf kapital dengan *letter-spacing* `0.06em`–`0.12em`).
- **Angka & Konsol**: `JetBrains Mono` (Medium 500 / Bold 700, *tabular numerals*).

## 4. Tata Letak & 3 Mode Layar (`Tab`)

### Struktur Utama (`DASHBOARD` — Mode 1/3)
1. **Top Bar (`46 px`)**:
   - Kiri: Logo `A` + `ENGINE SIMULATOR` + tombol *pill* pemilih mesin (`KOHLER CH750 · 747 CC ▾` dengan indikator titik hijau saat menyala).
   - Tengah: *Segmented switcher* 3 mode (`DASHBOARD` | `ENGINE ONLY` | `SPLIT`).
   - Kanan: Tombol `RELOAD`, `LOAD THEME`, `CONSOLE [F5]`, `EXIT`.
2. **Workspace 2 Kolom (`1fr | 368px`)**:
   - **Kolom Kiri (Hero Viewport)**:
     - *Status toast* ringkas di pojok kiri atas.
     - Kanvas mesin 2D penuh di tengah (latar `#0B0C0F` polos).
     - **Control Dock 1 Baris di Bawah**: `IGNITION [A]`, `STARTER [S]`, slider `THROTTLE` dengan ikon *butterfly plate* berputar, pemindah gigi `- N +`, `DYNO [D]`, dan `HOLD [H]`.
   - **Kolom Kanan (Unified Telemetry Rail — `368 px`)** dari atas ke bawah:
     1. **Section `FIRING ORDER` (Tepat di atas Engine Speed & Vehicle Speed)**:
        - Header `FIRING ORDER` + *badge* jumlah silinder (`2 CYL` .. `60 CYL`).
        - Hanya menampilkan cincin lingkaran murni seperti Engine Sim (tanpa angka di dalam cincin) yang menyala solid `#E89B3C` saat silinder memicu pengapian.
        - **Aturan Skala Adaptif (1–60 Silinder)**:
          - `1–4 silinder`: Flex tengah, cincin `48 px`, jarak `20 px`.
          - `5–16 silinder`: Grid 8 kolom, cincin `28 px`, jarak `8 px`.
          - `17–60 silinder`: Grid 10 kolom (maks. 6 baris untuk 60 silinder), cincin `22 px`, jarak `7 px`, *max-height* `176 px` dengan scroll vertikal halus jika perlu.
     2. **Primary Gauges & KPI**: 2 dial berdampingan (`ENGINE SPEED` & `VEHICLE SPEED`), diikuti 3 kartu KPI (`TORQUE`, `POWER`, `CLUTCH`).
     3. **Exhaust Waveform**: 1 osiloskop garis solid `#4CC2FF` (`80 px` tinggi) + *badge* frekuensi simulasi.
     4. **Panel Tab Sekunder**: 3 tab (`TELEMETRY`, `AUDIO DSP`, `SYSTEM`) berisi bar meter dan slider tanpa memenuhi layar.

### Mode Layar Lainnya
- **`ENGINE ONLY` (Mode 2/3)**: Menyembunyikan *topbar*, *dock* kontrol, dan kolom kanan; menampilkan kanvas mesin 2D layar penuh `100vw × 100vh` dengan tombol mengambang `EXIT FULLSCREEN [TAB]` di pojok kanan atas.
- **`SPLIT` (Mode 3/3)**: Menampilkan kanvas mesin + *dock* di kiri, serta kolom kanan ringkas (hanya `FIRING ORDER`, `ENGINE SPEED`, `VEHICLE SPEED`, KPI, dan `EXHAUST WAVEFORM`—tanpa panel tab sekunder).

## 5. Peta Pintasan Keyboard
| Tombol | Aksi |
| :--- | :--- |
| `Tab` | Berpindah antar 3 mode layar (`DASHBOARD` -> `ENGINE ONLY` -> `SPLIT`) |
| `A` | Toggle `IGNITION` |
| `S` | Tahan/Toggle `STARTER` |
| `Q` / `W` / `E` / `R` | Preset `THROTTLE` (`0%` / `30%` / `65%` / `100%`) |
| `↑` / `↓` | Naik / turun gigi (`R, N, 1..6`) |
| `D` / `H` | Toggle `DYNO` / `RPM HOLD` |
| `F5` | Buka / tutup overlay `CONSOLE` |
