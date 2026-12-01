# Paket Kalibrasi 4 Mesin Uji Utama (`dev_refs/`)

> **Prinsip Mutlak:** Suara mesin dihasilkan **100% murni dari fisika 1D FVM + Monopole Sound Radiation** (tanpa sampel suara mesin & tanpa IR knalpot). Folder `dev_refs/` ini hanya alat ukur & referensi spektrogram saat *development* untuk **4 mesin uji utama: `4-cyl`, `1-cyl 150cc`, `1-cyl 250cc`, dan `rotary 2-rotor`**.

## 1. Unduh Rekaman Asli
```bash
bash dev_refs/download_real_samples.sh
```
Skrip otomatis mengunduh & mengonversi 5 rekaman Wikimedia Commons (`4-cyl` & `rotary 2-rotor`) ke WAV 48 kHz, serta mencetak tautan Freesound untuk rekaman studio `1-cyl 150cc` dan `1-cyl 250cc`.

## 2. Daftar Sampel Referensi Internet (4 Mesin Uji)

| Kategori Uji | Kendaraan & Mesin | Knalpot / Perspektif | Sumber Resmi |
| :--- | :--- | :--- | :--- |
| **4-Cyl** | **Honda S2000** (2.0L I4 DOHC VTEC, 9.000 RPM) | Sport/Stock S2000 Exhaust | https://commons.wikimedia.org/wiki/File:Honda_S2000_-_engine_and_exhaust_sound_(YouTube_aTd8viYxxnU).opus |
| **4-Cyl** | **Honda Brio** (1.2L I4 SOHC i-VTEC) | Aftermarket HKS Exhaust | https://commons.wikimedia.org/wiki/File:Honda_Brio_with_HKS_exhaust_-_engine_and_exhaust_sound_(YouTube_wvLSAIZfZnI).opus |
| **4-Cyl** | **Subaru WRX STI** (2.5L Boxer-4 Turbo EJ25) | Boxer UEL Turbo Exhaust | https://commons.wikimedia.org/wiki/File:Subaru_WRX_STI_-_engine_and_exhaust_sound_(YouTube--bynUdphkbc).opus |
| **4-Cyl** | **1991 Subaru Liberty** (2.2L Boxer-4 SOHC NA) | Stock OEM Muffler (40 cm) | https://freesound.org/s/21764/ |
| **1-Cyl 150cc** | **Suzuki Gixxer 150cc** (155cc 4-Tak SOHC) | Stock Exhaust (Close Idle + Acc, MixPre-3) | https://freesound.org/people/Singular_Estudio/ |
| **1-Cyl 150cc** | **Honda 125cc** (4-Tak SOHC pembanding cc kecil) | Stock OEM Muffler | https://freesound.org/people/3bagbrew/sounds/574325/ |
| **1-Cyl 250cc** | **Yamaha Tenere 250cc** (249cc 4-Tak SOHC) | Enduro Exhaust (Close + Idle, MixPre-3 96 kHz) | https://freesound.org/people/Singular_Estudio/ |
| **1-Cyl 250cc** | **250cc On/Off-Road** (OWSFX Pack) | Start/Idle, Revving, & Konstan 5.000 RPM | https://freesound.org/people/A.Warner/packs/42105/ |
| **Rotary 2-Rotor** | **Mazda RX-7** (1.3L 13B 2-Rotor) | Sport Rotary Exhaust | https://commons.wikimedia.org/wiki/File:Mazda_RX-7_-_engine_and_exhaust_sound_(YouTube_4z0y1H2REvE).opus |
| **Rotary 2-Rotor** | **Mazda RX-8** (1.3L 13B-MSP 2-Rotor NA) | Sport Exhaust (Full Gas) | https://commons.wikimedia.org/wiki/File:Mazda_RX-8_-_engine_and_exhaust_sound_(YouTube_u-Lc2Nt3OR8).opus |

## 3. Perintah Kalibrasi Otomatis (`calibrate_audio.py`)
```bash
python3 dev_refs/calibrate_audio.py --sim sim_zero.wav --mode zero_rpm
python3 dev_refs/calibrate_audio.py --sim sim_4cyl_idle.wav --real dev_refs/real_recordings/real_4cyl_honda_s2000.wav --preset car_4cyl --mode idle
python3 dev_refs/calibrate_audio.py --sim sim_150cc_idle.wav --preset moto_1cyl_150cc --mode idle
python3 dev_refs/calibrate_audio.py --sim sim_250cc_idle.wav --preset moto_1cyl_250cc --mode idle
python3 dev_refs/calibrate_audio.py --sim sim_rotary_idle.wav --real dev_refs/real_recordings/real_rotary_rx7_13b.wav --preset car_rotary_2rotor --mode idle
```
