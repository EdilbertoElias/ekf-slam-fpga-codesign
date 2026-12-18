#!/usr/bin/env python3
"""Q4 - Construit le systeme complet (PS7 + accelerateur) pour chaque configuration HLS.

Pour chaque configuration de CONFIGS : lance Vivado en mode batch (hw/build_hw.tcl), puis lit
les rapports d'implementation (ressources du circuit complet, timing, puissance) et ecrit
hw_q4.csv. Les constructions tournent en parallele (JOBS a la fois, ~10 min chacune).

    python run_q4_hw.py                      toutes les configurations
    python run_q4_hw.py ii1_10ns ii2_10ns    seulement celles-ci
    JOBS=1 python run_q4_hw.py               une a la fois (PC avec peu de memoire)
    python run_q4_hw.py --parse              relit seulement les rapports existants

Prerequis : IP empaquetees en Q3 (Q3_HLS/runs/<cfg>/w/hls/impl/ip, voir guide Q3, partie F).
Les projets Vivado sont crees dans BUILD_ROOT (defaut D:/q4_build), hors du dossier synchronise
par Google Drive : Drive marque les dossiers ReadOnly et Vivado refuse alors d'y ecrire.
"""
import csv
import os
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
Q3_RUNS = HERE.parent / "Q3_HLS" / "runs"
VIVADO = os.environ.get("VIVADO", r"D:\Programas\AMD\2026.1\Vivado\bin\vivado.bat")
BUILD_ROOT = Path(os.environ.get("BUILD_ROOT", "D:/q4_build"))
JOBS = int(os.environ.get("JOBS", "2"))
OUT = HERE / "hw_q4.csv"

# configuration (nom de la Q3) : horloge de la PL en MHz (= horloge de la synthese HLS)
CONFIGS = {
    "naive_inplace": 100,
    "nopipe_10ns":   100,
    "ii4_10ns":      100,
    "ii2_10ns":      100,
    "ii1_10ns":      100,
    "ii1_6.67ns":    150,
}

FIELDS = ["config", "fclk_req_MHz", "fclk_MHz", "wns_ns", "timing_ok",
          "LUT", "FF", "DSP", "BRAM_tiles", "LUT_pct", "FF_pct", "DSP_pct", "BRAM_pct",
          "logic_cells", "LC_pct", "power_total_W", "power_dynamic_W", "power_PS7_W", "status"]


def build(name):
    ip = Q3_RUNS / name / "w" / "hls" / "impl" / "ip"
    if not (ip / "component.xml").exists():
        print(f"  {name:<14} IP absente ({ip}) : empaqueter en Q3 d'abord", flush=True)
        return
    out = HERE / "hw" / "b" / name
    prj = BUILD_ROOT / name
    out.mkdir(parents=True, exist_ok=True)
    BUILD_ROOT.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    with open(BUILD_ROOT / f"{name}.stdout", "w") as log:
        rc = subprocess.call([VIVADO, "-mode", "batch", "-nojournal",
                              "-log", str(BUILD_ROOT / f"{name}.log"),
                              "-source", str(HERE / "hw" / "build_hw.tcl"),
                              "-tclargs", str(ip), str(CONFIGS[name]), str(out), str(prj)],
                             cwd=BUILD_ROOT, stdout=log, stderr=subprocess.STDOUT)
    ok = rc == 0 and (out / "system.bit").exists()
    print(f"  {name:<14} {'ok' if ok else 'ECHEC (voir ' + str(BUILD_ROOT / (name + '.stdout')) + ')'}"
          f"  {(time.time() - t0) / 60:.1f} min", flush=True)


def util_row(txt, label):
    m = re.search(r"^\|\s*" + re.escape(label) + r"\s*\|\s*([\d.]+)\s*\|.*?\|\s*([\d.]+)\s*\|\s*([\d.]+)\s*\|\s*$",
                  txt, re.M)
    return (float(m.group(1)), float(m.group(3))) if m else (None, None)


def parse(name):
    d = HERE / "hw" / "b" / name
    row = {"config": name, "fclk_req_MHz": CONFIGS[name]}
    try:
        util = (d / "util.rpt").read_text()
        tim = (d / "timing.rpt").read_text()
        pwr = (d / "power.rpt").read_text()
    except FileNotFoundError:
        row["status"] = "no_report"
        return row
    for key, label in (("LUT", "Slice LUTs"), ("FF", "Slice Registers"),
                       ("DSP", "DSPs"), ("BRAM_tiles", "Block RAM Tile")):
        used, pct = util_row(util, label)
        row[key], row[key.split("_")[0] + "_pct"] = used, pct
    row["logic_cells"] = int(1.6 * row["LUT"])
    row["LC_pct"] = round(100 * row["logic_cells"] / 85120, 2)
    m = re.search(r"WNS\(ns\).*?\n\s*-+.*?\n\s*(-?[\d.]+)", tim)
    row["wns_ns"] = float(m.group(1)) if m else None
    row["timing_ok"] = row["wns_ns"] is not None and row["wns_ns"] >= 0
    m = re.search(r"^clk_fpga_0\s+\{[^}]*\}\s+([\d.]+)\s+([\d.]+)", tim, re.M)
    row["fclk_MHz"] = float(m.group(2)) if m else None
    for key, label in (("power_total_W", "Total On-Chip Power (W)"), ("power_dynamic_W", "Dynamic (W)")):
        m = re.search(re.escape(label) + r"\s*\|\s*([\d.]+)", pwr)
        row[key] = float(m.group(1)) if m else None
    m = re.search(r"^\|\s*PS7\s*\|\s*([\d.]+)", pwr, re.M)
    row["power_PS7_W"] = float(m.group(1)) if m else None
    row["status"] = "ok" if row["timing_ok"] else "timing_fail"
    return row


def main():
    args = [a for a in sys.argv[1:] if a != "--parse"]
    names = args or list(CONFIGS)
    unknown = [n for n in names if n not in CONFIGS]
    if unknown:
        sys.exit(f"configuration inconnue : {unknown}  (choix : {list(CONFIGS)})")
    if "--parse" not in sys.argv:
        print(f"{len(names)} construction(s), {JOBS} en parallele, projets dans {BUILD_ROOT}")
        with ThreadPoolExecutor(JOBS) as ex:
            list(ex.map(build, names))
    with open(OUT, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        for n in CONFIGS:
            if (HERE / "hw" / "b" / n / "util.rpt").exists():
                w.writerow(parse(n))
    print(f"-> {OUT.name}")


if __name__ == "__main__":
    main()
