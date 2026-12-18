#!/usr/bin/env python3
"""Q2 - graphiques de comparaison ARM (Zybo) / PC (Q1), meme style que plot_q1.py.

Usage : python3 plot_q2.py [dossier_resultats_Q1]
Lit resumo_V2.csv et resultado_completo_O3.txt (Q2) et q1_summary.csv (Q1).
Produit dans figures/ (PNG 300 dpi) : fig1_q2_temps_arm_pc.png,
fig2_q2_acceleration_options.png, fig3_q2_points_chauds.png, et q2_summary.csv.
"""
import sys, pathlib
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = pathlib.Path(__file__).resolve().parent
Q1 = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else \
    HERE.parent / "Q1_PC" / "results_i7-11800H_20260928_2157"
OUT = HERE / "figures"
OUT.mkdir(exist_ok=True)

FLAGS_ORDER = ["-O0", "-O1", "-O2", "-O3", "-Ofast"]
PLAT = {"PC": "PC i7-11800H (Q1)", "ARM": "Zynq Cortex-A9 666 MHz (Q2)"}
COL = {"PC": "#2a78d6", "ARM": "#eb6834"}
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"

plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK,
    "xtick.color": INK2, "ytick.color": INK2, "axes.spines.top": False,
    "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.6, "figure.facecolor": "white", "axes.facecolor": "white",
})

# ---- donnees : temps total = Forest01 + Forest02, variante V2 ----
arm = pd.read_csv(HERE / "resumo_V2.csv")
arm = arm.groupby("opt").agg(total_s=("algorithm_s", "sum"),
                             rmse_f01=("rmse_pos_m", "first"),
                             rmse_f02=("rmse_pos_m", "last"),
                             profile=("profile", "first"))
pc = pd.read_csv(Q1 / "q1_summary.csv")
pc["flags"] = pc["flags"].astype(str)
pc = pc[(pc["variant"] == 2) & (pc["threads"] == 1)].set_index("flags")

summ = pd.DataFrame(index=FLAGS_ORDER)
summ.index.name = "flags"
summ["arm_total_s"] = arm["total_s"]
summ["pc_total_s"] = pc["total_s"]
summ["arm_speedup_vs_O0"] = summ.arm_total_s["-O0"] / summ.arm_total_s
summ["pc_speedup_vs_O0"] = summ.pc_total_s["-O0"] / summ.pc_total_s
summ["ratio_arm_pc"] = summ.arm_total_s / summ.pc_total_s
summ["arm_rmse_Forest01"] = arm["rmse_f01"]
summ["arm_rmse_Forest02"] = arm["rmse_f02"]
summ["arm_profile"] = arm["profile"]
summ.to_csv(OUT / "q2_summary.csv", float_format="%.6g")
print(summ.to_string())

def finish(fig, ax, title, name):
    ax.set_title(title, loc="left", color=INK, fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT / name, dpi=300)
    plt.close(fig)
    print("->", OUT / name)

x = range(len(FLAGS_ORDER))

# ---- Figure 1 : temps vs options, ARM et PC (V2, 1 coeur) ----
fig, ax = plt.subplots(figsize=(7.0, 4.2))
for p, col in (("ARM", "arm_total_s"), ("PC", "pc_total_s")):
    ax.plot(x, summ[col], color=COL[p], lw=2, marker="o", ms=5, label=PLAT[p])
    for i in (0, len(FLAGS_ORDER) - 1):
        ax.annotate(f"{summ[col].iloc[i]:.0f} s" if p == "ARM" else f"{summ[col].iloc[i]:.1f} s",
                    (i, summ[col].iloc[i]), xytext=(0, 8), textcoords="offset points",
                    ha="center", color=INK2, fontsize=8)
for i, f in enumerate(FLAGS_ORDER):
    mid = (summ.arm_total_s[f] * summ.pc_total_s[f]) ** 0.5
    ax.annotate(f"x{summ.ratio_arm_pc[f]:.0f}", (i, mid), ha="center", va="center",
                color=INK2, fontsize=7)
ax.set_yscale("log")
ax.set_xticks(list(x)); ax.set_xticklabels(FLAGS_ORDER)
ax.set_xlabel("Options de compilation (gcc)")
ax.set_ylabel("Temps d'execution Forest01 + Forest02 (s, echelle log)")
ax.legend(frameon=False, fontsize=8, loc="upper right")
ax.set_xlim(-0.3, len(FLAGS_ORDER) - 0.7)
finish(fig, ax, "Q2 - V2 sur 1 coeur : ARM Cortex-A9 et PC "
                "(xN = ARM / PC)", "fig1_q2_temps_arm_pc.png")

# ---- Figure 2 : acceleration par rapport a -O0 sur chaque plateforme ----
fig, ax = plt.subplots(figsize=(6.4, 4.0))
for p, col in (("PC", "pc_speedup_vs_O0"), ("ARM", "arm_speedup_vs_O0")):
    ax.plot(x, summ[col], color=COL[p], lw=2, marker="o", ms=5, label=PLAT[p])
    ax.annotate(f"x{summ[col].iloc[-1]:.2f}", (len(FLAGS_ORDER) - 1, summ[col].iloc[-1]),
                xytext=(6, 0), textcoords="offset points", va="center",
                color=INK2, fontsize=8)
ax.set_xticks(list(x)); ax.set_xticklabels(FLAGS_ORDER)
ax.set_xlabel("Options de compilation (gcc)")
ax.set_ylabel("Acceleration par rapport a -O0 (meme plateforme)")
ax.set_ylim(0, summ[["pc_speedup_vs_O0", "arm_speedup_vs_O0"]].max().max() * 1.15)
ax.set_xlim(-0.3, len(FLAGS_ORDER) - 0.4)
ax.legend(frameon=False, fontsize=8, loc="upper left")
finish(fig, ax, "Q2 - Gain des options de compilation, V2", "fig2_q2_acceleration_options.png")

# ---- Figure 3 : points chauds sur ARM (V2 -O3, Forest01 + Forest02) ----
rows = []
for line in (HERE / "resultado_completo_O3.txt").read_text().splitlines():
    if line.startswith("PROFILE|"):
        rows.append(dict(kv.split("=", 1) for kv in line.split("|")[1:] if "=" in kv))
h = pd.DataFrame(rows)
h["time_s"] = h["time_s"].astype(float)
h = h[h["group"].isin(["PREDICTION_DETAIL", "INIT_DETAIL", "UPDATE_DETAIL"])]
h = h.groupby("block")["time_s"].sum().sort_values()
pct = 100 * h / h.sum()
fig, ax = plt.subplots(figsize=(6.4, 3.8))
ax.barh(pct.index, pct.values, color=COL["ARM"], height=0.6)
for i, p in enumerate(pct.values):
    ax.annotate(f"{p:.2f} %", (p, i), xytext=(4, 0), textcoords="offset points",
                va="center", color=INK2, fontsize=7)
ax.set_xlabel("Part du temps d'execution (%)")
ax.grid(axis="y", visible=False)
ax.set_xlim(0, 110)
finish(fig, ax, "Q2 - Profilage V2 (-O3) sur Cortex-A9", "fig3_q2_points_chauds.png")
