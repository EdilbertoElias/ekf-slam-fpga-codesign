#!/usr/bin/env bash
# ------------------------------------------------------------------
# Q2 - Campagne sur la Zybo Z7-20 (Cortex-A9 bare-metal), variante V2
#
#   ./campanha_q2.sh                          -O1 -O2 -O3 -Ofast, jeux complets
#   QUICK=5 OPT_LIST="-O3" ./campanha_q2.sh   test rapide (5 pas par jeu)
#   OPT_LIST="-O2 -O3" ./campanha_q2.sh       sous-ensemble
#
# A lancer depuis Git Bash. Prerequis :
#   - Vitis IDE ferme (COM et JTAG libres) ;
#   - carte allumee, JP5 = JTAG, cable sur PROG/UART ;
#   - pip install pyserial.
#
# Pour chaque niveau : modifie UserConfig.cmake, compile (vitis -s),
# lance sur la carte (xsdb) et enregistre l'UART (serial_log.py).
# UserConfig.cmake est restaure a la fin, meme en cas d'erreur ou de Ctrl+C.
# Resultats : resultado_completo_<Ox>.txt, bin/, logs/, resumo_V2.csv
# ------------------------------------------------------------------
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$HERE/../Vitis" && pwd)"
APP="$WS/ekf_slam_arm"
CFG="$APP/src/UserConfig.cmake"
ELF="$APP/build/ekf_slam_arm.elf"
PS7="$APP/_ide/psinit/ps7_init.tcl"
VITIS_BIN="${VITIS_BIN:-/d/Programas/AMD/2026.1/Vitis/bin}"
COM="${COM:-COM7}"
PY="${PY:-python}"
QUICK="${QUICK:-0}"
OPT_LIST=(${OPT_LIST:--O1 -O2 -O3 -Ofast})

TAG=""; LIMIT=0
if [ "$QUICK" != 0 ]; then TAG="_quick$QUICK"; LIMIT="$QUICK"; fi
CSV="$HERE/resumo_V2$TAG.csv"
REF_RMSE_F01="1.628125596"   # Q1 (PC) et Q2 -O0, jeux complets
REF_RMSE_F02="3.965173791"

mkdir -p "$HERE/bin" "$HERE/logs"

# --- verifications ---
if tasklist //FI "IMAGENAME eq vitis-ide.exe" 2>/dev/null | grep -qi vitis-ide; then
  echo "ERREUR : fermer Vitis IDE (il bloque $COM et le JTAG)."; exit 1
fi
"$PY" -c "import serial" 2>/dev/null || { echo "ERREUR : pip install pyserial"; exit 1; }

set_cfg() {  # opt limite  (-b : garde les fins de ligne CRLF du fichier)
  sed -b -i -E "s/^set\(USER_COMPILE_OPTIMIZATION_LEVEL [^)]*\)/set(USER_COMPILE_OPTIMIZATION_LEVEL \"$1\")/" "$CFG"
  sed -b -i -E "s/\"SLAM_RUN_LIMIT=[0-9]+\"/\"SLAM_RUN_LIMIT=$2\"/" "$CFG"
}

# --- une seule campagne a la fois (mkdir est atomique) ---
LOCK="$HERE/.campanha.lock"
mkdir "$LOCK" 2>/dev/null || {
  echo "ERREUR : campagne deja en cours (sinon, supprimer $LOCK)."; exit 1
}

# --- restauration de UserConfig.cmake : on remet les valeurs d'origine ---
ORIG_OPT="$(sed -n -E 's/^set\(USER_COMPILE_OPTIMIZATION_LEVEL "?([^")]*)"?\).*/\1/p' "$CFG" | tr -d '\r')"
ORIG_LIMIT="$(grep -oE '"SLAM_RUN_LIMIT=[0-9]+"' "$CFG" | grep -oE '[0-9]+')"
[ -n "$ORIG_OPT" ] && [ -n "$ORIG_LIMIT" ] || {
  rm -rf "$LOCK"; echo "ERREUR : lecture de $CFG"; exit 1
}
LOGGER_PID=""
cleanup() {
  [ -n "$LOGGER_PID" ] && kill "$LOGGER_PID" 2>/dev/null || true
  set_cfg "$ORIG_OPT" "$ORIG_LIMIT"
  rm -rf "$LOCK"  # rmdir echoue si Windows y a cree un desktop.ini
  echo "UserConfig.cmake restaure ($ORIG_OPT, SLAM_RUN_LIMIT=$ORIG_LIMIT)."
}
trap cleanup EXIT

# Vitis remet le dossier export en lecture seule a chaque build de la plateforme
unlock_export() {
  MSYS_NO_PATHCONV=1 MSYS2_ARG_CONV_EXCL='*' \
    attrib -R "$(cygpath -w "$WS/zybo_ps_platform/export")\\*" /S /D >/dev/null
}

build() {  # opt log
  unlock_export
  # chcp 65001 : le setupEnv de Vitis affiche un message Windows en portugais ;
  # sans console UTF-8, vitis.create_client() echoue en le decodant ("byte 0xc6").
  WORKSPACE="$(cygpath -m "$WS")" MSYS_NO_PATHCONV=1 \
    cmd.exe /c "chcp 65001 >nul && $(cygpath -w "$VITIS_BIN")\\vitis.bat -s $(cygpath -m "$HERE/vitis_build.py")" \
    >"$2" 2>&1 || true
  local cc="$APP/build/compile_commands.json"
  grep -q -- "ekf_arm.c" "$cc" \
    && grep -q -- " $1 " "$cc" \
    && grep -q -- "SLAM_RUN_LIMIT=$LIMIT" "$cc" \
    && [ -f "$ELF" ] \
    || { echo "ERREUR : build $1 (voir $2)"; return 1; }
}

run() {  # sortie log
  rm -f "$1"
  "$PY" "$HERE/serial_log.py" "$COM" "$1" &
  LOGGER_PID=$!
  for _ in $(seq 20); do [ -f "$1" ] && break; sleep 0.5; done
  [ -f "$1" ] || { echo "ERREUR : impossible d'ouvrir $COM"; return 1; }
  unlock_export
  ELF="$(cygpath -m "$ELF")" PS7_INIT="$(cygpath -m "$PS7")" \
    "$VITIS_BIN/xsdb.bat" "$(cygpath -m "$HERE/xsdb_run.tcl")" >>"$2" 2>&1 \
    || { echo "ERREUR : xsdb (voir $2)"; return 1; }
  local rc=0
  wait "$LOGGER_PID" || rc=$?
  LOGGER_PID=""
  return "$rc"
}

check() {  # sortie
  local ok=1
  [ "$(grep -c '_STATUS=PASS' "$1")" = 2 ] || { echo "  ! statut different de PASS"; ok=0; }
  if [ "$QUICK" = 0 ]; then
    [ "$(grep -c '^benchmark_complete=YES' "$1")" = 2 ] || { echo "  ! benchmark incomplet"; ok=0; }
    grep -q "^rmse_position_2d_m=$REF_RMSE_F01" "$1" || echo "  ! RMSE Forest01 different de la reference"
    grep -q "^rmse_position_2d_m=$REF_RMSE_F02" "$1" || echo "  ! RMSE Forest02 different de la reference"
  fi
  [ "$ok" = 1 ]
}

to_csv() {  # opt sortie
  awk -F= -v o="$1" '
    /^dataset_name=/       {d=$2}
    /^executed_steps=/     {s=$2}
    /^profile_sections=/   {p=$2}
    /^algorithm_s=/        {a=$2}
    /^ms_per_step=/        {m=$2}
    /^rmse_position_2d_m=/ {rp=$2}
    /^rmse_yaw_rad=/       {ry=$2}
    /^build_time=/         {b=$2}
    /^status=/             {print o","d","s","p","a","m","rp","ry","b","$2}
  ' "$2" >>"$CSV"
}

if [ ! -f "$CSV" ]; then
  echo "opt,dataset,steps,profile,algorithm_s,ms_per_step,rmse_pos_m,rmse_yaw_rad,build_time,status" >"$CSV"
  # point -O0 deja mesure a la main (profiling ON)
  [ "$QUICK" = 0 ] && [ -f "$HERE/resultado_completo_O0.txt" ] && to_csv "-O0" "$HERE/resultado_completo_O0.txt"
fi

for opt in "${OPT_LIST[@]}"; do
  name="${opt#-}$TAG"
  out="$HERE/resultado_completo_$name.txt"
  log="$HERE/logs/$name.log"
  echo "=== $opt : $(date +%H:%M:%S) build ==="
  set_cfg "$opt" "$LIMIT"
  build "$opt" "$log"
  cp "$ELF" "$HERE/bin/ekf_V2_$name.elf"
  echo "=== $opt : $(date +%H:%M:%S) execution sur la carte ==="
  run "$out" "$log" || { echo "ERREUR : execution $opt (sortie partielle : $out)"; exit 1; }
  if check "$out"; then echo "=== $opt : OK ==="; else echo "=== $opt : A VERIFIER ==="; fi
  to_csv "$opt" "$out"
done

echo
echo "Campagne terminee : $CSV"
column -s, -t "$CSV" 2>/dev/null || cat "$CSV"
