#!/usr/bin/env bash
# ------------------------------------------------------------------
# Q2 - Modele roofline de cov_downdate sur le Cortex-A9
#
#   ./run_roofline_arm.sh                 plafonds sur la carte, puis figure
#   STAGES="plot" ./run_roofline_arm.sh   seulement la figure
#   STAGES : ceil plot
#
# ceil : compile bench_roofline_arm.c avec arm-none-eabi-gcc + BSP (sans Vitis IDE),
#        le lance sur la carte (../xsdb_run.tcl) et lit l'UART (../serial_log.py)
#        -> ceilings_arm.txt
# plot : plot_roofline_arm.py dans WSL Ubuntu-22.04 (pandas, matplotlib)
#        -> ../figures/fig4_q2_roofline.png
# Les points (temps de cov_downdate) viennent de ../resultado_completo_O*.txt
# et le travail (sum dim^2) de la Q1 : la trajectoire du filtre est identique.
#
# A lancer depuis Git Bash. Prerequis (etape ceil) : Vitis IDE ferme, carte allumee.
# ------------------------------------------------------------------
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
Q2="$(cd "$HERE/.." && pwd)"
WS="$(cd "$Q2/../Vitis" && pwd)"
BSP="$WS/zybo_ps_platform/export/zybo_ps_platform/sw/standalone_ps7_cortexa9_0"
LSCRIPT="$WS/ekf_slam_arm/src/lscript.ld"
PS7="$WS/ekf_slam_arm/_ide/psinit/ps7_init.tcl"
VITIS_BIN="${VITIS_BIN:-/d/Programas/AMD/2026.1/Vitis/bin}"
GCC="${GCC:-/d/Programas/AMD/2026.1/Vitis/gnu/aarch32/nt/gcc-arm-none-eabi/bin/arm-none-eabi-gcc.exe}"
COM="${COM:-COM7}"
PY="${PY:-python}"
STAGES="${STAGES:-ceil plot}"
ELF="$HERE/bin/bench_roofline_arm.elf"
OUT="$HERE/ceilings_arm.txt"

mkdir -p "$HERE/bin" "$HERE/logs"
m() { cygpath -m "$1"; }

if [[ " $STAGES " == *" ceil "* ]]; then
  if tasklist //FI "IMAGENAME eq vitis-ide.exe" 2>/dev/null | grep -qi vitis-ide; then
    echo "ERREUR : fermer Vitis IDE (il bloque $COM et le JTAG)."; exit 1
  fi
  echo "== compilation"
  "$GCC" -O3 -mcpu=cortex-a9 -mfpu=vfpv3 -mfloat-abi=hard -Wall -Wextra \
    -specs="$(m "$BSP/Xilinx.spec")" -I"$(m "$BSP/include")" \
    "$(m "$HERE/bench_roofline_arm.c")" -o "$(m "$ELF")" \
    -Wl,-T,"$(m "$LSCRIPT")" -L"$(m "$BSP/lib")" \
    -Wl,--start-group,-lxilstandalone,-lxiltimer,-lxil,-lgcc,-lc,-lm -Wl,--end-group

  echo "== execution sur la carte"
  raw="$HERE/logs/bench_uart.txt"
  rm -f "$raw"
  "$PY" "$Q2/serial_log.py" "$COM" "$raw" 600 300 &
  pid=$!
  for _ in $(seq 20); do [ -f "$raw" ] && break; sleep 0.5; done
  [ -f "$raw" ] || { kill "$pid" 2>/dev/null; echo "ERREUR : impossible d'ouvrir $COM"; exit 1; }
  ELF="$(m "$ELF")" PS7_INIT="$(m "$PS7")" \
    "$VITIS_BIN/xsdb.bat" "$(m "$Q2/xsdb_run.tcl")" >"$HERE/logs/xsdb.log" 2>&1 \
    || { kill "$pid" 2>/dev/null; echo "ERREUR : xsdb (voir logs/xsdb.log)"; exit 1; }
  wait "$pid"
  grep -E '^(platform|cpu_hz|peak_|bw_)' "$raw" | tee "$OUT"
fi

if [[ " $STAGES " == *" plot "* ]]; then
  echo "== figure"
  MSYS_NO_PATHCONV=1 wsl.exe -d Ubuntu-22.04 --cd "$(cygpath -w "$HERE")" \
    -e python3 plot_roofline_arm.py
fi
