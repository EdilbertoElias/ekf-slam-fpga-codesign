#!/usr/bin/env python3
"""Q1 - modele roofline de cov_downdate a partir de <dossier_resultats>/roofline/.

Usage : python3 plot_roofline.py <dossier_resultats> ["sous-titre"]
Entrees (produites par run_roofline.sh) : ceilings_T1.txt, ceilings_T8.txt, work.txt,
roofline_points.csv. Sorties : fig4_roofline.png, roofline/roofline_summary.csv.

Modele de comptage, par element de P traite (dim^2 elements par appel) :
  V0    : 6 flop (4 mise a jour + 2 symetrisation), 40 octets
          (lecture P, ecriture scratch, 2 lectures scratch, ecriture P)
  V1    : 5 flop (10 par paire i<j), 16 octets (chaque element lu et ecrit une fois)
  V2/V3 : 4 flop, 16 octets (P lu et ecrit une fois)
Octets = trafic minimal ecrit dans le code (sans write-allocate ni reutilisation de cache).
"""
import sys, pathlib
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

OUT = pathlib.Path(sys.argv[1])
SUB = sys.argv[2] if len(sys.argv) > 2 else ""
R = OUT / "roofline"

FLOP = {0: 6.0, 1: 5.0, 2: 4.0, 3: 4.0}
BYTES = {0: 40.0, 1: 16.0, 2: 16.0, 3: 16.0}
COL = {0: "#2a78d6", 1: "#eb6834", 2: "#1baf7a", 3: "#1baf7a"}
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8983", "#e4e3df"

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
            d[k.strip()] = float(v)
    return d

c1, c8 = kv(R / "ceilings_T1.txt"), kv(R / "ceilings_T8.txt")
sum_dim2 = kv(R / "work.txt")["dd_sum_dim2"]

pts = pd.read_csv(R / "roofline_points.csv")
pts["flags"] = pts["flags"].astype(str)
pts["ai"] = pts["variant"].map(FLOP) / pts["variant"].map(BYTES)
pts["gflop"] = pts["variant"].map(FLOP) * sum_dim2 * 1e-9
pts["gflops"] = pts["gflop"] / pts["downdate_s"]
pts["gbs"] = pts["gflops"] / pts["ai"]
pts["pct_downdate"] = 100 * pts["downdate_s"] / pts["total_s"]

def roof(c, ai, mem):
    return np.minimum(c["peak_avx2_fma_gflops"], c[mem] * ai)

pts["toit_L3_gflops"] = [roof(c8 if t > 1 else c1, a, "bw_L3_gbs") for a, t in zip(pts.ai, pts.threads)]
pts["pct_toit_L3"] = 100 * pts["gflops"] / pts["toit_L3_gflops"]
pts.to_csv(R / "roofline_summary.csv", index=False, float_format="%.6g")
print(pts[["name", "ai", "downdate_s", "gflops", "gbs", "pct_toit_L3", "pct_downdate"]]
      .to_string(index=False))

# ------------------------------------------------------------------ figure
fig, ax = plt.subplots(figsize=(7.4, 5.0))
x = np.logspace(np.log10(0.05), np.log10(20), 400)

def ceiling(c, key, label, ls, lw, color):
    """plafond memoire : diagonale jusqu'au pic AVX2 ; label a gauche, juste au-dessus"""
    peak = c["peak_avx2_fma_gflops"]
    y = np.minimum(c[key] * x, peak)
    m = c[key] * x <= peak
    ax.plot(x[m], y[m], ls=ls, lw=lw, color=color)
    x0 = 0.056
    ax.annotate(f"{label} {c[key]:.0f} GB/s", (x0, c[key] * x0), xytext=(0, 3),
                textcoords="offset points", ha="left", va="bottom", fontsize=7, color=color)

def peak(c, key, label, ls, lw, color, bw_key="bw_L2_gbs"):
    p = c[key]
    xr = p / c[bw_key]                        # commence au coude du plafond L2
    ax.plot([xr, x[-1]], [p, p], ls=ls, lw=lw, color=color)
    ax.annotate(f"{label} {p:.0f} GFLOP/s", (x[-1], p), xytext=(0, 4),
                textcoords="offset points", ha="right", fontsize=7, color=color)

# 8 coeurs : tirets, plus clairs
ceiling(c8, "bw_L2_gbs", "L2 8c", "--", 1.0, MUTED)
ceiling(c8, "bw_L3_gbs", "L3 8c", "--", 1.0, MUTED)
peak(c8, "peak_avx2_fma_gflops", "AVX2+FMA 8 coeurs", "--", 1.0, MUTED)
# 1 coeur : traits pleins
ceiling(c1, "bw_L2_gbs", "L2", "-", 1.4, INK2)
ceiling(c1, "bw_L3_gbs", "L3", "-", 1.4, INK2)
ceiling(c1, "bw_DRAM_gbs", "DRAM", "-", 1.4, INK2)
peak(c1, "peak_avx2_fma_gflops", "AVX2+FMA 1 coeur", "-", 1.4, INK2)
ax.plot([c1["peak_scalar_fma_gflops"] / c1["bw_L2_gbs"], x[-1]],
        [c1["peak_scalar_fma_gflops"]] * 2, ls=":", lw=1.2, color=INK2)
ax.annotate(f"scalaire 1 coeur {c1['peak_scalar_fma_gflops']:.0f} GFLOP/s",
            (x[-1], c1["peak_scalar_fma_gflops"]), xytext=(0, 4),
            textcoords="offset points", ha="right", fontsize=7, color=INK2)

# points mesures
# decalage des etiquettes (points) pour eviter les collisions
OFFSET = {"V2_O3": (-9, 0, "right"), "V1_O3n": (9, -7, "left")}
SHORT = {"-O0": "-O0", "-O2": "-O2", "-O3": "-O3", "-O3 -march=native": "-O3 native"}
# le placement de la campagne (8 threads sur CPU 0-7) donne le meme temps que 1 thread
# par coeur (voir roofline_summary.csv) : un seul point V3 est trace
for _, p in pts[~pts["name"].str.contains("campagne")].iterrows():
    v = int(p.variant)
    ax.plot(p.ai, p.gflops, marker="D" if v == 3 else "o", ms=8, color=COL[v],
            mec="white", mew=1.0, ls="none", zorder=5)
    fl = p['flags']
    lab = f"V{v} {SHORT.get(fl, fl)}" + (" 8 threads" if v == 3 else "")
    dx, dy, ha = OFFSET.get(p["name"], (9, 0, "left"))
    ax.annotate(lab, (p.ai, p.gflops), xytext=(dx, dy), textcoords="offset points",
                va="center", ha=ha, fontsize=7, color=INK,
                bbox=dict(boxstyle="square,pad=0.15", fc="white", ec="none", alpha=0.85))

ax.set_xscale("log"); ax.set_yscale("log")
ax.set_xlim(x[0], x[-1]); ax.set_ylim(0.5, 1000)
ax.set_xlabel("Intensite arithmetique (flop / octet)")
ax.set_ylabel("Performance de cov_downdate (GFLOP/s)")
for a, name in ((0.15, "V0"), (0.25, "V2/V3"), (0.3125, "V1")):
    ax.axvline(a, color=GRID, lw=0.8, zorder=0)

handles = [
    Line2D([], [], color=COL[0], marker="o", ls="none", ms=7, label="V0 reference"),
    Line2D([], [], color=COL[1], marker="o", ls="none", ms=7, label="V1 triangle + miroir"),
    Line2D([], [], color=COL[2], marker="o", ls="none", ms=7, label="V2 passe unique par lignes"),
    Line2D([], [], color=COL[3], marker="D", ls="none", ms=7, label="V3 = V2 + OpenMP"),
    Line2D([], [], color=INK2, ls="-", lw=1.4, label="plafonds 1 coeur (mesures)"),
    Line2D([], [], color=MUTED, ls="--", lw=1.0, label="plafonds 8 coeurs (mesures)"),
]
ax.legend(handles=handles, frameon=False, fontsize=7.5, loc="lower right")
ax.set_title("Q1 - Roofline de la mise a jour de covariance (cov_downdate)"
             + (f"\n{SUB}" if SUB else ""), loc="left", color=INK, fontsize=10)
fig.tight_layout()
fig.savefig(OUT / "fig4_roofline.png", dpi=300)
print("->", OUT / "fig4_roofline.png")
