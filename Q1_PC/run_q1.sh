#!/usr/bin/env bash
# ------------------------------------------------------------------
# Q1 - Evaluation de performances sur PC (EKF-SLAM 2D, Forest01+Forest02)
#
#   ./run_q1.sh                 campagne complete (jeux de donnees entiers)
#   QUICK=150 ./run_q1.sh       campagne rapide (150 pas par jeu de donnees)
#   REPS=3 ./run_q1.sh          3 repetitions par configuration (mediane)
#   THREADS_LIST="1 2 4 8 16" ./run_q1.sh
#
# Reprise / sous-ensemble (meme dossier OUT, le CSV est complete) :
#   OUT=results_xxx STAGES="flags" FLAGS_IDX="0 1" VARIANTS_SEL="0" ./run_q1.sh
#   STAGES : profile flags omp   | FLAGS_IDX : indices dans FLAGS_LIST (0..5)
#
# A lancer sous Linux ou WSL, PC branche sur secteur, mode performance.
# Resultats : results_<machine>_<date>/ (CSV, logs, machine_info.txt),
# puis : python3 plot_q1.py <dossier_resultats>
# ------------------------------------------------------------------
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
SRC_DIR="$HERE/../EKF_SLAM"
REPS="${REPS:-1}"
QUICK="${QUICK:-0}"
TAG="${TAG:-$(hostname)}"
OUT="${OUT:-$HERE/results_${TAG}_$(date +%Y%m%d_%H%M)}"

NPROC="$(nproc)"
if [ -z "${THREADS_LIST:-}" ]; then
  THREADS_LIST=""; t=1
  while [ "$t" -le "$NPROC" ]; do THREADS_LIST="$THREADS_LIST $t"; t=$((t*2)); done
fi

FLAGS_LIST=("-O0" "-O1" "-O2" "-O3" "-Ofast" "-O3 -march=native")
BEST_FLAGS="-O3 -march=native"
VARIANTS=(${VARIANTS_SEL:-0 1 2})
STAGES="${STAGES:-profile flags omp}"
FLAGS_IDX="${FLAGS_IDX:-0 1 2 3 4 5}"

mkdir -p "$OUT/bin" "$OUT/logs" "$OUT/results"

# --- configuration materielle et logicielle (demandee par l'enonce) ---
[ -f "$OUT/machine_info.txt" ] || {
  echo "date=$(date -Iseconds)"
  echo "hostname=$(hostname)"
  echo "quick_steps=$QUICK (0 = jeux complets)"
  echo "reps=$REPS"
  echo; uname -a
  echo; cat /etc/os-release 2>/dev/null | head -4
  echo; gcc --version | head -1
  echo; lscpu
  echo; free -h
  if grep -qi microsoft /proc/version 2>/dev/null; then echo; echo "environnement=WSL"; fi
} > "$OUT/machine_info.txt"

CSV="$OUT/q1_results.csv"
[ -f "$CSV" ] || echo "variant,flags,threads,rep,dataset,steps,algorithm_s,ms_per_step,rmse_pos_m,rmse_yaw_rad,peak_state_dim,final_pose" > "$CSV"

compile() {  # variant flags omp profile out
  local extra=""; [ "$3" = 1 ] && extra="-fopenmp"
  # shellcheck disable=SC2086
  gcc $2 $extra -std=gnu11 -I"$SRC_DIR" \
      -DSLAM_DOWNDATE_VARIANT="$1" -DSLAM_PROFILE_SECTIONS="$4" \
      -DSLAM_PROGRESS_ENABLE=0 -DSLAM_RUN_LIMIT="$QUICK" \
      "$HERE/ekf_pc_q1.c" -o "$5" -lm
}

parse() {  # log variant flags threads rep
  awk -F= -v V="$2" -v FL="$3" -v T="$4" -v R="$5" '
    /^dataset_name=/          {d=$2}
    /^executed_steps=/        {s=$2}
    /^algorithm_s=/           {a=$2}
    /^ms_per_step=/           {m=$2}
    /^rmse_position_2d_m=/    {rp=$2}
    /^rmse_yaw_rad=/          {ry=$2}
    /^peak_state_dimension=/  {pd=$2}
    /^final_pose_xy_yaw=/     {fp=$2; gsub(",",";",fp)}
    /^AUTO_DATASET_END=/      {printf "%s,\"%s\",%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n",V,FL,T,R,d,s,a,m,rp,ry,pd,fp}
  ' "$1"
}

run_cfg() {  # variant flags threads bin
  local name; name="V$1_$(echo "$2" | tr -d '-' | tr ' =' '__')_T$3"
  for r in $(seq 1 "$REPS"); do
    local log="$OUT/logs/${name}_r$r.txt"
    ( cd "$OUT" && OMP_NUM_THREADS="$3" OMP_PROC_BIND=close "$4" > "$log" )
    parse "$log" "$1" "$2" "$3" "$r" >> "$CSV"
    echo "  $name rep $r : $(awk -F= '/^algorithm_s=/{t+=$2} END{printf "%.2f", t}' "$log") s"
  done
}

echo "== Sortie : $OUT"

# 1) profilage de la reference (identifie le point chaud)
if [[ " $STAGES " == *" profile "* ]]; then
  echo "== Profilage : V0 -O2"
  compile 0 "-O2" 0 1 "$OUT/bin/profile_V0_O2"
  ( cd "$OUT" && "$OUT/bin/profile_V0_O2" > "$OUT/logs/profile_V0_O2.txt" )
  grep -h '^PROFILE|' "$OUT/logs/profile_V0_O2.txt" > "$OUT/hotspots_raw.txt" || true
fi

# 2) options de compilation x variantes algorithmiques (1 thread)
if [[ " $STAGES " == *" flags "* ]]; then
for idx in $FLAGS_IDX; do
  fl="${FLAGS_LIST[$idx]}"
  for v in "${VARIANTS[@]}"; do
    echo "== V$v  $fl"
    b="$OUT/bin/V${v}_$(echo "$fl" | tr -d '-' | tr ' =' '__')"
    compile "$v" "$fl" 0 0 "$b"
    run_cfg "$v" "$fl" 1 "$b"
  done
done
fi

# 3) OpenMP (variante 3) avec les meilleures options
if [[ " $STAGES " == *" omp "* ]]; then
  echo "== V3 OpenMP  $BEST_FLAGS  threads:$THREADS_LIST"
  b="$OUT/bin/V3_omp"
  compile 3 "$BEST_FLAGS" 1 0 "$b"
  for t in $THREADS_LIST; do run_cfg 3 "$BEST_FLAGS" "$t" "$b"; done
fi

echo "== Termine. Graphiques : python3 \"$HERE/plot_q1.py\" \"$OUT\""
