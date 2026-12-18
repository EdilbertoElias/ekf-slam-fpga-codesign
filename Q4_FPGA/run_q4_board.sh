#!/usr/bin/env bash
# ------------------------------------------------------------------
# Q4 - Execution sur la carte : bitstream d'une configuration + programme ARM, sortie UART.
#
#   ./run_q4_board.sh bench ii1_10ns                micro-benchmark sur une configuration
#   ./run_q4_board.sh bench all                     micro-benchmark sur toutes les configurations construites
#   ./run_q4_board.sh ekf ii1_10ns                  EKF complet (Forest01 + Forest02, ~10 min ou plus)
#
# Prerequis : hw/b/<cfg>/system.bit (run_q4_hw.py), sw/bin/*.elf (sw/build_sw.sh),
#             carte allumee (JP5 = JTAG), Vitis IDE ferme (il bloque COM7 et le JTAG).
# Sortie : results/<app>_<cfg>.txt
# A lancer depuis Git Bash.
# ------------------------------------------------------------------
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
Q2="$HERE/../Q2_ARM"
VITIS_BIN="${VITIS_BIN:-/d/Programas/AMD/2026.1/Vitis/bin}"
COM="${COM:-COM7}"
PY="${PY:-python}"
APP="${1:?usage : ./run_q4_board.sh <bench|ekf> <cfg|all>}"
CFG="${2:?usage : ./run_q4_board.sh <bench|ekf> <cfg|all>}"

case "$APP" in
  bench) TOTAL=900;  IDLE=300 ;;
  ekf)   TOTAL=14400; IDLE=900 ;;
  *) echo "application inconnue : $APP (bench ou ekf)"; exit 1 ;;
esac
ELF="$HERE/sw/bin/${APP}_q4.elf"
[ -f "$ELF" ] || { echo "ERREUR : $ELF absent (lancer sw/build_sw.sh)"; exit 1; }

if tasklist //FI "IMAGENAME eq vitis-ide.exe" 2>/dev/null | grep -qi vitis-ide; then
  echo "ERREUR : fermer Vitis IDE (il bloque $COM et le JTAG)."; exit 1
fi

if [ "$CFG" = all ]; then
  CFGS=$(cd "$HERE/hw/b" && ls -d */ 2>/dev/null | tr -d / )
else
  CFGS="$CFG"
fi
mkdir -p "$HERE/results"
m() { cygpath -m "$1"; }

for c in $CFGS; do
  D="$HERE/hw/b/$c"
  [ -f "$D/system.bit" ] || { echo "-- $c : pas de system.bit, ignore"; continue; }
  out="$HERE/results/${APP}_${c}.txt"
  echo "== $APP sur $c -> results/$(basename "$out")"
  rm -f "$out"
  "$PY" "$Q2/serial_log.py" "$COM" "$out" "$TOTAL" "$IDLE" &
  pid=$!
  for _ in $(seq 20); do [ -f "$out" ] && break; sleep 0.5; done
  [ -f "$out" ] || { kill "$pid" 2>/dev/null; echo "ERREUR : impossible d'ouvrir $COM"; exit 1; }
  BIT="$(m "$D/system.bit")" PS7_INIT="$(m "$D/ps7_init.tcl")" ELF="$(m "$ELF")" \
    "$VITIS_BIN/xsdb.bat" "$(m "$HERE/xsdb_q4.tcl")" >"$HERE/results/xsdb_${APP}_${c}.log" 2>&1 \
    || { kill "$pid" 2>/dev/null; echo "ERREUR : xsdb (voir results/xsdb_${APP}_${c}.log)"; exit 1; }
  wait "$pid" || echo "   attention : serial_log a fini par timeout"
done
