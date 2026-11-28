#!/bin/bash
# RAM bekcisi: kullanilabilir bellek ESIK MB altina inerse simulasyonu durdurur (WSL kilitlenmesin).
# En dusuk kullanilabilir bellegi ve zirve kullanimi <cikti> dosyasina yazar.
# Kullanim: mem_guard.sh <cikti_dosyasi> [ESIK_MB=400]
OUT=$1; LIM=${2:-400}
min=999999
while true; do
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    total=$(awk '/MemTotal/ {print int($2/1024)}' /proc/meminfo)
    swap=$(awk '/SwapTotal/ {t=$2} /SwapFree/ {f=$2} END {print int((t-f)/1024)}' /proc/meminfo)
    [ "$avail" -lt "$min" ] && min=$avail
    echo "en_dusuk_kullanilabilir_MB=$min zirve_kullanim_MB=$((total - min)) toplam_MB=$total swap_kullanim_MB=$swap" > "$OUT"
    if [ "$avail" -lt "$LIM" ]; then
        echo "RAM_SINIRI: kullanilabilir bellek ${avail} MB < ${LIM} MB, simulasyon durduruldu ($(date +%T))" >> "$OUT"
        ${BIYOBOT_WS:-$HOME/biyobot_ws}/stop_sim.sh > /dev/null 2>&1
        exit 0
    fi
    sleep 2
done
