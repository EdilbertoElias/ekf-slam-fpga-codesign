# Hardware/Software Co-Design of a 2D EKF-SLAM on Zynq

Course project for CSC_5RO06_TA (Hardware Accelerators for AI and Robotics), ENSTA Paris, 2026.

We run the same 2D EKF-SLAM application (Forest01 and Forest02 datasets) on three targets and compare them:

- an Intel Core i7-11800H PC,
- the ARM Cortex-A9 of a Zybo Z7-20 board,
- an HLS accelerator on the Zynq XC7Z020 FPGA.

## Results

| Target | Time for both datasets | Notes |
|---|---|---|
| PC, baseline | 412.8 s | profiling: the rank-2 covariance update takes 97.5 % of the time |
| PC, gcc options + algorithm variants + OpenMP | 7.5 s | speedup of 55, same numerical result |
| ARM Cortex-A9 (V2, `-O3`) | 1904 s | kernel reaches 65 % of the measured DDR bandwidth |
| ARM + FPGA accelerator | 1254 s | bit-exact, speedup of 1.52 |

A measured roofline shows the kernel is memory-bound on every target. On the FPGA the gain is limited by DDR bandwidth and by software cache coherence.

The full report is in [`Rapport/rapport_en.pdf`](Rapport/rapport_en.pdf).

## Repository layout

```
EKF_SLAM/     reference C code and embedded datasets (slam_dataset_forest0*.h)
Q1_PC/        PC version, compiler/OpenMP campaign (run_q1.sh), roofline, results
Q2_ARM/       bare-metal runs on the Cortex-A9, serial logs, roofline, figures
Q3_HLS/       HLS kernel (src/), design-space exploration script, Pareto front
Q4_FPGA/      Vivado build script, accelerator driver and benchmark, board results
Vitis/        Vitis application for the ARM (sources only)
Rapport/      report (LaTeX, French and English) and figures
```

Build outputs (`.elf`, `.bit`, `.xsa`, Vivado/Vitis build folders) are not included. The scripts regenerate them.

## Tools

gcc and OpenMP on Linux, AMD Vivado / Vitis / Vitis HLS, Python (numpy, matplotlib) for the plots.

## Authors

Edilberto ELIAS XAVIER JUNIOR, Gustavo DE MACENA BARRETO, João Victor FERRO AMOROSINI, Luiza GONCALVES SOARES
