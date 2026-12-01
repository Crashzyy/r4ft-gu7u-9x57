#!/usr/bin/env bash
set -euo pipefail
mkdir -p dev_refs/real_recordings
cd dev_refs/real_recordings

dl_conv() {
  local name="$1"
  local url="$2"
  echo "[*] Mengunduh ${name}..."
  curl -fsSL -A "engine-sim-rust-calibration/1.0" -o "${name}.opus" "$url"
  if command -v ffmpeg >/dev/null 2>&1; then
    ffmpeg -y -loglevel error -i "${name}.opus" -ac 1 -ar 48000 -sample_fmt s16 "${name}.wav"
    rm -f "${name}.opus"
    echo "    -> OK: dev_refs/real_recordings/${name}.wav"
  else
    echo "    -> PERINGATAN: ffmpeg belum terpasang; tersimpan sebagai ${name}.opus"
  fi
}

# === 4-CYL (Wikimedia Commons CC BY 3.0) ===
dl_conv "real_4cyl_honda_s2000" "https://commons.wikimedia.org/wiki/Special:FilePath/Honda_S2000_-_engine_and_exhaust_sound_(YouTube_aTd8viYxxnU).opus"
dl_conv "real_4cyl_honda_brio_hks" "https://commons.wikimedia.org/wiki/Special:FilePath/Honda_Brio_with_HKS_exhaust_-_engine_and_exhaust_sound_(YouTube_wvLSAIZfZnI).opus"
dl_conv "real_4cyl_subaru_wrx_sti" "https://commons.wikimedia.org/wiki/Special:FilePath/Subaru_WRX_STI_-_engine_and_exhaust_sound_(YouTube--bynUdphkbc).opus"

# === ROTARY 2-ROTOR (Wikimedia Commons CC BY 3.0) ===
dl_conv "real_rotary_rx7_13b" "https://commons.wikimedia.org/wiki/Special:FilePath/Mazda_RX-7_-_engine_and_exhaust_sound_(YouTube_4z0y1H2REvE).opus"
dl_conv "real_rotary_rx8_13b" "https://commons.wikimedia.org/wiki/Special:FilePath/Mazda_RX-8_-_engine_and_exhaust_sound_(YouTube_u-Lc2Nt3OR8).opus"

echo ""
echo "======================================================================"
echo "Unduh manual (gratis, butuh login Freesound) untuk 1-CYL 150cc & 250cc"
echo "lalu simpan sebagai WAV 48 kHz di dev_refs/real_recordings/:"
echo "  1) 1-Cyl 150cc (Suzuki Gixxer 150cc Idle+Acc, MixPre-3):"
echo "     https://freesound.org/people/Singular_Estudio/"
echo "     -> simpan sebagai: real_1cyl_150cc_gixxer.wav"
echo "  2) 1-Cyl 250cc (Yamaha Tenere 250cc Exhaust & Idle, MixPre-3 96kHz):"
echo "     https://freesound.org/people/Singular_Estudio/"
echo "     -> simpan sebagai: real_1cyl_250cc_tenere.wav"
echo "  3) 1-Cyl 250cc (Idle, Revving & 5000 RPM, OWSFX Pack):"
echo "     https://freesound.org/people/A.Warner/packs/42105/"
echo "     -> simpan sebagai: real_1cyl_250cc_5000rpm.wav"
echo "  4) 4-Cyl Boxer OEM (1991 Subaru Liberty 2.2L Stock Muffler):"
echo "     https://freesound.org/s/21764/"
echo "======================================================================"
