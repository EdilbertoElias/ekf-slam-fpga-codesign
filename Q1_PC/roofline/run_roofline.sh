#!/usr/bin/env bash
# ------------------------------------------------------------------
# Q1 - Modele roofline de la mise a jour de covariance (cov_downdate)
#
#   ./run_roofline.sh <dossier_results>            tout
#   STAGES="ceil" ./run_roofline.sh <dossier>      seulement les plafonds
#   STAGES : ceil count points
#
# ceil   : plafonds mesures (bench_roofline.c), 1 thread et 8 threads (1 par coeur)
# count  : nombre d'elements traites par cov_downdate (somme de dim^2), via une
#          copie instrumentee temporaire de ekf_pc_q1.c (le source n'est pas modifie)
# points : temps de cov_downdate seul (profilage) pour chaque configuration
# Puis : python3 plot_roofline.py <dossier_results>
# ------------------------------------------------------------------
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
Q1="$HERE/.."
SRC_DIR="$Q1/../EKF_SLAM"
OUT="$(cd "${1:?usage: ./run_roofline.sh <dossier_results>}" && pwd)"
R="$OUT/roofline"
STAGES="${STAGES:-ceil count points}"
mkdir -p "$R/bin" "$R/logs" "$R/results"

# 1) plafonds de la machine
if [[ " $STAGES " == *" ceil "* ]]; then
  gcc -O3 -march=native -fopenmp "$HERE/bench_roofline.c" -o "$R/bin/bench" -lm
  for t in 1 8; do
    echo "== plafonds, $t thread(s)"
    OMP_NUM_THREADS=$t OMP_PLACES=cores OMP_PROC_BIND=close "$R/bin/bench" | tee "$R/ceilings_T$t.txt"
  done
fi

# 2) travail de cov_downdate : somme de dim^2 sur tous les appels (Forest01 + Forest02)
#    La trajectoire du filtre est identique pour toutes les variantes (RMSE identiques),
#    donc un seul comptage suffit.
if [[ " $STAGES " == *" count "* ]]; then
  echo "== comptage de sum(dim^2)"
  sed -e '/^static void cov_downdate(int dim)$/i\
#include <stdlib.h>\
static double g_dd_elems = 0.0;\
static unsigned long g_dd_calls = 0;\
static void dd_report(void) { printf("dd_calls=%lu\\ndd_sum_dim2=%.0f\\n", g_dd_calls, g_dd_elems); }' \
      -e '/^static void cov_downdate(int dim)$/{n;a\
    { static int reg = 0; if (!reg) { reg = 1; atexit(dd_report); } }\
    g_dd_calls++; g_dd_elems += (double)dim * (double)dim;
}' "$Q1/ekf_pc_q1.c" > "$R/bin/ekf_count.c"
  gcc -O3 -march=native -std=gnu11 -I"$SRC_DIR" -DSLAM_DOWNDATE_VARIANT=2 \
      -DSLAM_PROGRESS_ENABLE=0 -DSLAM_RUN_LIMIT=0 "$R/bin/ekf_count.c" -o "$R/bin/ekf_count" -lm
  ( cd "$R" && "$R/bin/ekf_count" > "$R/logs/count.txt" )
  grep -E '^dd_' "$R/logs/count.txt" | tee "$R/work.txt"
fi

# 3) temps de cov_downdate par configuration (profilage active)
#    format : nom|variante|flags|threads|placement
POINTS=(
  "V0_O0|0|-O0|1|-"
  "V0_O3n|0|-O3 -march=native|1|-"
  "V1_O3n|1|-O3 -march=native|1|-"
  "V2_O2|2|-O2|1|-"
  "V2_O3|2|-O3|1|-"
  "V2_O3n|2|-O3 -march=native|1|-"
  "V3_O3n_T8_campagne|3|-O3 -march=native|8|campagne"
  "V3_O3n_T8_coeurs|3|-O3 -march=native|8|cores"
)
if [[ " $STAGES " == *" points "* ]]; then
  CSV="$R/roofline_points.csv"
  echo "name,variant,flags,threads,places,downdate_s,total_s" > "$CSV"
  for p in "${POINTS[@]}"; do
    IFS='|' read -r name v fl t pl <<< "$p"
    extra=""; [ "$v" = 3 ] && extra="-fopenmp"
    echo "== $name"
    # shellcheck disable=SC2086
    gcc $fl $extra -std=gnu11 -I"$SRC_DIR" -DSLAM_DOWNDATE_VARIANT="$v" -DSLAM_PROFILE_SECTIONS=1 \
        -DSLAM_PROGRESS_ENABLE=0 -DSLAM_RUN_LIMIT=0 "$Q1/ekf_pc_q1.c" -o "$R/bin/$name" -lm
    log="$R/logs/$name.txt"
    if [ "$pl" = "-" ]; then
      ( cd "$R" && "$R/bin/$name" > "$log" )
    else
      # "campagne" = placement de run_q1.sh (OMP_PROC_BIND=close sans OMP_PLACES)
      places=(); [ "$pl" != "campagne" ] && places=(OMP_PLACES="$pl")
      ( cd "$R" && env "${places[@]}" OMP_NUM_THREADS="$t" OMP_PROC_BIND=close \
          OMP_DISPLAY_AFFINITY=true OMP_AFFINITY_FORMAT='affinity|thread=%n|cpus=%A' \
          "$R/bin/$name" > "$log" 2>&1 )
    fi
    dd=$(grep -h 'block=covariance_rank2_downdate' "$log" | sed 's/.*time_s=\([0-9.]*\).*/\1/' | awk '{s+=$1} END{printf "%.6f", s}')
    tot=$(awk -F= '/^algorithm_s=/{s+=$2} END{printf "%.6f", s}' "$log")
    echo "$name,$v,\"$fl\",$t,$pl,$dd,$tot" >> "$CSV"
    echo "   downdate=${dd}s  total=${tot}s"
  done
fi

echo "== Termine. Graphique : python3 \"$HERE/plot_roofline.py\" \"$OUT\""
