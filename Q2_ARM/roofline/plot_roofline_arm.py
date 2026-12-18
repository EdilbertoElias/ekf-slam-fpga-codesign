#!/usr/bin/env python3
"""Q2 - modele roofline de cov_downdate sur le Cortex-A9, meme style que la fig4 de la Q1.

Usage : python3 plot_roofline_arm.py
Entrees : ceilings_arm.txt (run_roofline_arm.sh), ../resultado_completo_O*.txt (temps de
cov_downdate, profilage actif), work.txt de la Q1 (sum dim^2 : meme trajectoire, RMSE identiques).
Sorties : ../figures/fig4_q2_roofline.png, roofline_summary_arm.csv.

Modele de comptage (V2, comme la Q1) : 4 flop et 16 octets par element de P traite
(P lu et ecrit une fois), soit une intensite arithmetique de 0,25 flop/octet.
"""
import pathlib
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

HERE = pathlib.Path(__file__).resolve().parent
Q2 = HERE.parent
Q1R = Q2.parent / "Q1_PC" / "results_i7-11800H_20260928_2157" / "roofline"
FIG = Q2 / "figures"
FIG.mkdir(exist_ok=True)

FLOP, BYTES = 4.0, 16.0
AI = FLOP / BYTES
OPTS = ["-O0", "-O1", "-O2", "-O3", "-Ofast"]
COL = "#eb6834"
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"

plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK,
    "xtick.color": INK2, "ytick.color": INK2, "axes.spines.top": False,
    "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.6, "figure.facecolor": "white", "axes.facecolor": "white",
})

def kv(path):
    d = {}
    for line in path.read_text().splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            try:
                d[k.strip()] = float(v)
            except ValueError:
                pass
    return d

c = kv(HERE / "ceilings_arm.txt")
sum_dim2 = kv(Q1R / "work.txt")["dd_sum_dim2"]

rows = []
for o in OPTS:
    f = Q2 / f"resultado_completo_{o.lstrip('-')}.txt"
    dd = tot = 0.0
    for line in f.read_text().splitlines():
        if "block=covariance_rank2_downdate|" in line:
            dd += float(line.split("time_s=")[1].split("|")[0])
        elif line.startswith("algorithm_s="):
            tot += float(line.split("=", 1)[1])
    rows.append({"flags": o, "downdate_s": dd, "total_s": tot})
pts = pd.DataFrame(rows)
pts["ai"] = AI
pts["gflops"] = FLOP * sum_dim2 * 1e-9 / pts["downdate_s"]
pts["gbs"] = pts["gflops"] / AI
pts["pct_bw_DRAM"] = 100 * pts["gbs"] / c["bw_DRAM_gbs"]
pts["pct_downdate"] = 100 * pts["downdate_s"] / pts["total_s"]
pts.to_csv(HERE / "roofline_summary_arm.csv", index=False, float_format="%.6g")
print(pts.to_string(index=False))

# ------------------------------------------------------------------ figure
fig, ax = plt.subplots(figsize=(7.4, 5.0))
x = np.logspace(np.log10(0.02), np.log10(20), 400)
peak = c["peak_scalar_gflops"]

for key, label in (("bw_L1_gbs", "L1"), ("bw_L2_gbs", "L2"), ("bw_DRAM_gbs", "DDR")):
    y = np.minimum(c[key] * x, peak)
    msk = c[key] * x <= peak
    ax.plot(x[msk], y[msk], ls="-", lw=1.4, color=INK2)
    x0 = 0.023
    ax.annotate(f"{label} {c[key]:.2f} GB/s", (x0, c[key] * x0), xytext=(0, 3),
                textcoords="offset points", ha="left", va="bottom", fontsize=7, color=INK2,
                bbox=dict(boxstyle="square,pad=0.15", fc="white", ec="none", alpha=0.85))
ax.plot([peak / c["bw_L1_gbs"], x[-1]], [peak, peak], ls="-", lw=1.4, color=INK2)
ax.annotate(f"VFPv3 double, 1 coeur {peak:.2f} GFLOP/s", (x[-1], peak), xytext=(0, 4),
            textcoords="offset points", ha="right", fontsize=7, color=INK2)

ax.axvline(AI, color=GRID, lw=0.8, zorder=0)
for _, p in pts.iterrows():
    ax.plot(p.ai, p.gflops, marker="o", ms=8, color=COL, mec="white", mew=1.0,
            ls="none", zorder=5)
for o, (dx, ha) in {"-O0": (9, "left"), "-O3": (9, "left"), "-O2": (-9, "right")}.items():
    p = pts[pts["flags"] == o].iloc[0]
    ax.annotate(f"V2 {o}" + (" / -Ofast" if o == "-O3" else "") + (" / -O1" if o == "-O2" else ""),
                (p.ai, p.gflops), xytext=(dx, 0), textcoords="offset points", va="center",
                ha=ha, fontsize=7, color=INK,
                bbox=dict(boxstyle="square,pad=0.15", fc="white", ec="none", alpha=0.85))

ax.set_xscale("log"); ax.set_yscale("log")
ax.set_xlim(x[0], x[-1]); ax.set_ylim(0.01, 3)
ax.set_xlabel("Intensite arithmetique (flop / octet)")
ax.set_ylabel("Performance de cov_downdate (GFLOP/s)")
handles = [
    Line2D([], [], color=COL, marker="o", ls="none", ms=7, label="V2 passe unique par lignes"),
    Line2D([], [], color=INK2, ls="-", lw=1.4, label="plafonds Cortex-A9 (mesures)"),
]
ax.legend(handles=handles, frameon=False, fontsize=7.5, loc="lower right")
ax.set_title("Q2 - Roofline de la mise a jour de covariance (cov_downdate) sur Cortex-A9",
             loc="left", color=INK, fontsize=10)
fig.tight_layout()
fig.savefig(FIG / "fig4_q2_roofline.png", dpi=300)
print("->", FIG / "fig4_q2_roofline.png")
