#!/usr/bin/env bash
# ------------------------------------------------------------------
# Q4 - Compile les deux programmes ARM (sans Vitis IDE) :
#   bin/bench_q4.elf : micro-benchmark de l'accelerateur (HW contre SW, plusieurs n)
#   bin/ekf_q4.elf   : EKF-SLAM complet, downdate sur l'accelerateur (variante 4)
#
#   ./build_sw.sh                         adresse de l'accelerateur par defaut (0x40000000)
#   ACC_BASEADDR=0x43C00000 ./build_sw.sh si l'Address Editor de Vivado en donne une autre
#
# Meme compilateur, memes options (-O3) et meme BSP que la Q2 : le BSP standalone ne depend
# pas de la logique programmable, le pilote de l'accelerateur est compile a part (driver/).
# A lancer depuis Git Bash.
# ------------------------------------------------------------------
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
WS="$ROOT/Vitis"
BSP="$WS/zybo_ps_platform/export/zybo_ps_platform/sw/standalone_ps7_cortexa9_0"
LSCRIPT="$WS/ekf_slam_arm/src/lscript.ld"
SLAM_SRC="$WS/ekf_slam_arm/src"                 # en-tetes du SLAM et jeux de donnees
GCC="${GCC:-/d/Programas/AMD/2026.1/Vitis/gnu/aarch32/nt/gcc-arm-none-eabi/bin/arm-none-eabi-gcc.exe}"
ACC_BASEADDR="${ACC_BASEADDR:-0x40000000}"

m() { cygpath -m "$1"; }
mkdir -p "$HERE/bin"

CFLAGS=(-O3 -mcpu=cortex-a9 -mfpu=vfpv3 -mfloat-abi=hard -Wall -Wextra -DSDT
        "-DACC_BASEADDR=${ACC_BASEADDR}u"
        -specs="$(m "$BSP/Xilinx.spec")" -I"$(m "$BSP/include")"
        -I"$(m "$HERE")" -I"$(m "$HERE/driver")")
LDFLAGS=(-Wl,-T,"$(m "$LSCRIPT")" -L"$(m "$BSP/lib")"
         -Wl,--start-group,-lxilstandalone,-lxiltimer,-lxil,-lgcc,-lc,-lm -Wl,--end-group)
COMMON=("$(m "$HERE/acc_hw.c")" "$(m "$HERE/driver/xdowndate_accel.c")")

echo "== bench_q4.elf"
"$GCC" "${CFLAGS[@]}" "$(m "$HERE/bench_q4.c")" "${COMMON[@]}" \
    -o "$(m "$HERE/bin/bench_q4.elf")" "${LDFLAGS[@]}"

echo "== ekf_q4.elf"
"$GCC" "${CFLAGS[@]}" -I"$(m "$SLAM_SRC")" \
    -DSLAM_DOWNDATE_VARIANT=4 -DSLAM_PROFILE_SECTIONS=1 -DSLAM_PROGRESS_ENABLE=1 -DSLAM_RUN_LIMIT=0 \
    "$(m "$HERE/ekf_q4.c")" "${COMMON[@]}" \
    -o "$(m "$HERE/bin/ekf_q4.elf")" "${LDFLAGS[@]}"

ls -l "$HERE/bin"/*.elf
