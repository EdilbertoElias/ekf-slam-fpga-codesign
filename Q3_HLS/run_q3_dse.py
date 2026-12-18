#!/usr/bin/env python3
"""Q3 - Exploration des directives HLS du downdate (Vitis HLS 2026.1, sans IDE).

Pour chaque configuration de CONFIGS : ecrit un hls_config.cfg dans runs/<nom>/, lance la
synthese C (v++ -c --mode hls), lit runs/<nom>/w/hls/syn/report/csynth.xml et ajoute une ligne
a resultats_q3.csv. Les syntheses tournent en parallele (JOBS a la fois).

    python run_q3_dse.py                 toutes les configurations
    python run_q3_dse.py ii1_10ns f32    seulement celles-ci
    JOBS=2 python run_q3_dse.py          2 syntheses a la fois (defaut 4)

A lancer depuis Git Bash ou PowerShell, dans le dossier Q3_HLS.
"""
import csv
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE / "src" / "downdate_accel.cpp"
VPP = os.environ.get("VPP", r"D:\Programas\AMD\2026.1\Vitis\bin\v++.bat")
PART = "xc7z020clg400-1"          # Zybo Z7-20 (pas le clg484 de la Zedboard)
JOBS = int(os.environ.get("JOBS", "4"))
OUT = HERE / "resultats_q3.csv"

N = 835                            # dimension maximale de l'etat (tripcount max)
SUM_N2 = 8.31e10                   # sum n^2 sur Forest01 + Forest02 (compte en Q1)
ARM_DOWNDATE_S = 1820.2            # temps du downdate sur Cortex-A9, V2 -O3 (Q2)

# nom : (periode d'horloge en ns, options du compilateur, directives du .cfg)
CONFIGS = {
    "naive_inplace": (10.0, "-DACC_INPLACE", []),
    "nopipe_10ns":   (10.0, "", ["syn.compile.pipeline_loops=0"]),
    "ii8_10ns":      (10.0, "", ["syn.directive.pipeline=downdate_accel/COL II=8"]),
    "ii4_10ns":      (10.0, "", ["syn.directive.pipeline=downdate_accel/COL II=4"]),
    "ii2_10ns":      (10.0, "", ["syn.directive.pipeline=downdate_accel/COL II=2"]),
    "ii1_10ns":      (10.0, "", ["syn.directive.pipeline=downdate_accel/COL II=1"]),
    "ii1_6.67ns":    (6.67, "", ["syn.directive.pipeline=downdate_accel/COL II=1"]),
    "ii1_5ns":       (5.0,  "", ["syn.directive.pipeline=downdate_accel/COL II=1"]),
    "unroll2_10ns":  (10.0, "", ["syn.directive.pipeline=downdate_accel/COL II=1",
                                 "syn.directive.unroll=downdate_accel/COL factor=2",
                                 "syn.directive.array_partition=downdate_accel ph0 type=cyclic factor=2 dim=1",
                                 "syn.directive.array_partition=downdate_accel ph1 type=cyclic factor=2 dim=1"]),
    "f32_ii1_10ns":  (10.0, "-DACC_FLOAT", ["syn.directive.pipeline=downdate_accel/COL II=1"]),
}

FIELDS = ["config", "clock_ns", "est_clock_ns", "latency_cycles", "latency_ms",
          "throughput_Melem_s", "throughput_GBs", "proj_downdate_s", "speedup_vs_arm",
          "LUT", "FF", "DSP", "BRAM_18K", "logic_cells",
          "LUT_pct", "FF_pct", "DSP_pct", "BRAM_pct", "LC_pct", "max_pct", "status"]


def write_cfg(name, clock, cflags, directives):
    d = HERE / "runs" / name
    d.mkdir(parents=True, exist_ok=True)
    lines = [f"part={PART}", "", "[hls]",
             "package.output.format=ip_catalog", "package.output.syn=false",
             "syn.top=downdate_accel", f"syn.file={SRC.as_posix()}",
             f"clock={clock}ns"]
    if cflags:
        lines.append(f"syn.cflags={cflags}")
    lines += directives
    (d / "hls_config.cfg").write_text("\n".join(lines) + "\n")
    return d


def synth(name):
    clock, cflags, directives = CONFIGS[name]
    d = write_cfg(name, clock, cflags, directives)
    t0 = time.time()
    with open(d / "synth.log", "w") as log:
        rc = subprocess.call([VPP, "-c", "--mode", "hls", "--config", "hls_config.cfg",
                              "--work_dir", "w"], cwd=d, stdout=log, stderr=subprocess.STDOUT)
    print(f"  {name:<15} {'ok' if rc == 0 else 'ECHEC (voir synth.log)'}  {time.time() - t0:.0f} s",
          flush=True)
    return name, rc


def parse(name):
    clock = CONFIGS[name][0]
    xml = HERE / "runs" / name / "w" / "hls" / "syn" / "report" / "csynth.xml"
    if not xml.exists():
        return {"config": name, "clock_ns": clock, "status": "no_report"}
    r = ET.parse(xml).getroot()
    g = lambda path: r.findtext(path)
    est = float(g("PerformanceEstimates/SummaryOfTimingAnalysis/EstimatedClockPeriod"))
    cyc = int(g("PerformanceEstimates/SummaryOfOverallLatency/Worst-caseLatency"))
    res = {k: int(g(f"AreaEstimates/Resources/{k}")) for k in ("LUT", "FF", "DSP", "BRAM_18K")}
    avail = {k: int(g(f"AreaEstimates/AvailableResources/{k}")) for k in res}
    period = max(clock, est)                     # si l'estimation depasse la cible, on la retient
    lat_s = cyc * period * 1e-9
    pct = {k: 100.0 * res[k] / avail[k] for k in res}
    lc = 1.6 * res["LUT"]                        # 7-series : 1 LUT6 = 1,6 logic cell (85 120 au total)
    proj = SUM_N2 * (cyc / N**2) * period * 1e-9  # temps du downdate sur toute la sequence
    return {
        "config": name, "clock_ns": clock, "est_clock_ns": est, "latency_cycles": cyc,
        "latency_ms": round(lat_s * 1e3, 3),
        "throughput_Melem_s": round(N**2 / lat_s / 1e6, 2),
        "throughput_GBs": round(16 * N**2 / lat_s / 1e9, 3),
        "proj_downdate_s": round(proj, 1), "speedup_vs_arm": round(ARM_DOWNDATE_S / proj, 2),
        **res, "logic_cells": int(lc),
        "LUT_pct": round(pct["LUT"], 2), "FF_pct": round(pct["FF"], 2),
        "DSP_pct": round(pct["DSP"], 2), "BRAM_pct": round(pct["BRAM_18K"], 2),
        "LC_pct": round(100 * lc / 85120, 2),
        "max_pct": round(max(pct.values()), 2), "status": "ok",
    }


def main():
    names = sys.argv[1:] or list(CONFIGS)
    unknown = [n for n in names if n not in CONFIGS]
    if unknown:
        sys.exit(f"configuration inconnue : {unknown}  (choix : {list(CONFIGS)})")
    print(f"{len(names)} synthese(s), {JOBS} en parallele")
    with ThreadPoolExecutor(JOBS) as ex:
        list(ex.map(synth, names))

    rows = {}
    if OUT.exists():                             # garde les resultats des autres configurations
        with open(OUT, newline="") as f:
            rows = {row["config"]: row for row in csv.DictReader(f)}
    for n in names:
        rows[n] = parse(n)
    with open(OUT, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        for n in CONFIGS:
            if n in rows:
                w.writerow(rows[n])
    print(f"-> {OUT.name}")


if __name__ == "__main__":
    main()
