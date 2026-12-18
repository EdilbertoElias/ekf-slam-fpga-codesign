#!/usr/bin/env python3
"""Q1 - graphiques et tableau de synthese a partir d'un dossier results_*.

Usage : python3 plot_q1.py <dossier_resultats> ["sous-titre des figures"]
Produit (PNG 300 dpi) : fig1_temps_options_variantes.png, fig2_openmp.png,
fig3_points_chauds.png, et q1_summary.csv.
"""
import sys, pathlib
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = pathlib.Path(sys.argv[1])
SUB = sys.argv[2] if len(sys.argv) > 2 else ""
FLAGS_ORDER = ["-O0", "-O1", "-O2", "-O3", "-Ofast", "-O3 -march=native"]
VAR_NAME = {0: "V0 reference (scratch + symetrisation)",
            1: "V1 en place, triangle + miroir",
            2: "V2 en place, passe unique par lignes",
            3: "V3 = V2 + OpenMP"}
COL = {0: "#2a78d6", 1: "#eb6834", 2: "#1baf7a", 3: "#2a78d6"}
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"

plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK,
    "xtick.color": INK2, "ytick.color": INK2, "axes.spines.top": False,
    "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.6, "figure.facecolor": "white", "axes.facecolor": "white",
})

df = pd.read_csv(OUT / "q1_results.csv")
df["flags"] = df["flags"].astype(str)
# temps total = Forest01 + Forest02, puis mediane sur les repetitions
tot = (df.groupby(["variant", "flags", "threads", "rep"])["algorithm_s"].sum()
         .groupby(["variant", "flags", "threads"]).median().reset_index(name="total_s"))
rm = df.pivot_table(index=["variant", "flags", "threads"], columns="dataset",
                    values="rmse_pos_m", aggfunc="median").reset_index()
summ = tot.merge(rm, on=["variant", "flags", "threads"])

ref = summ[(summ["variant"] == 0) & (summ["flags"] == "-O0") & (summ["threads"] == 1)]
t_ref = float(ref.total_s.iloc[0]) if len(ref) else float("nan")
summ["speedup_vs_V0_O0"] = t_ref / summ.total_s
v0 = summ[(summ["variant"] == 0) & (summ["threads"] == 1)].set_index("flags")["total_s"]
summ["speedup_vs_V0_memes_options"] = summ.apply(
    lambda r: v0.get(r["flags"], float("nan")) / r["total_s"], axis=1)
ds_cols = [c for c in summ.columns if str(c).startswith("Forest")]
if len(ref):
    for c in ds_cols:
        summ[f"ecart_rmse_{c}"] = (summ[c] - float(ref[c].iloc[0])).abs()
summ["flag_order"] = summ["flags"].map({f: i for i, f in enumerate(FLAGS_ORDER)})
summ = summ.sort_values(["variant", "threads", "flag_order"]).drop(columns="flag_order")
summ.to_csv(OUT / "q1_summary.csv", index=False, float_format="%.6g")
print(summ.to_string(index=False))

def finish(fig, ax, title, name):
    ax.set_title(title + (f"\n{SUB}" if SUB else ""), loc="left", color=INK, fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT / name, dpi=300)
    plt.close(fig)
    print("->", OUT / name)

# ---- Figure 1 : temps vs options de compilation, une courbe par variante ----
fig, ax = plt.subplots(figsize=(7.0, 4.2))
x = range(len(FLAGS_ORDER))
for v in (0, 1, 2):
    d = summ[(summ["variant"] == v) & (summ["threads"] == 1)].set_index("flags").reindex(FLAGS_ORDER)
    ax.plot(x, d.total_s, color=COL[v], lw=2, marker="o", ms=5, label=VAR_NAME[v])
    last = d.total_s.dropna()
    if len(last):
        ax.annotate(f"{last.iloc[-1]:.1f} s", (len(FLAGS_ORDER) - 1, last.iloc[-1]),
                    xytext=(6, 0), textcoords="offset points", va="center",
                    color=INK2, fontsize=8)
ax.set_yscale("log")
ax.set_xticks(list(x)); ax.set_xticklabels(FLAGS_ORDER)
ax.set_xlabel("Options de compilation (gcc)")
ax.set_ylabel("Temps d'execution Forest01 + Forest02 (s, echelle log)")
ax.legend(frameon=False, fontsize=8, loc="upper right")
ax.set_xlim(-0.3, len(FLAGS_ORDER) - 0.3)
finish(fig, ax, "Q1 - EKF-SLAM 2D sur PC : temps d'execution par configuration",
       "fig1_temps_options_variantes.png")

# ---- Figure 2 : acceleration OpenMP ----
om = summ[summ["variant"] == 3].sort_values("threads")
if len(om):
    t1 = float(om[om["threads"] == 1]["total_s"].iloc[0]) if (om["threads"] == 1).any() else float(om["total_s"].iloc[0])
    fig, ax = plt.subplots(figsize=(5.6, 4.0))
    th = om["threads"].tolist()
    ax.plot(th, th, color=INK2, lw=1, ls="--")
    ax.annotate("ideal", (th[-1], th[-1]), xytext=(-4, 4), textcoords="offset points",
                ha="right", color=INK2, fontsize=8)
    sp = (t1 / om["total_s"]).tolist()
    ax.plot(th, sp, color=COL[3], lw=2, marker="o", ms=5)
    for t, s, ts in zip(th, sp, om["total_s"]):
        ax.annotate(f"x{s:.2f}\n({ts:.1f} s)", (t, s), xytext=(0, -22),
                    textcoords="offset points", ha="center", color=INK2, fontsize=7)
    ax.set_xscale("log", base=2); ax.set_xticks(th); ax.set_xticklabels([str(t) for t in th])
    ax.set_xlabel("Nombre de threads OpenMP")
    ax.set_ylabel("Acceleration par rapport a 1 thread")
    ax.set_ylim(0, max(th) * 1.1)
    finish(fig, ax, "Q1 - V3 (OpenMP), options -O3 -march=native", "fig2_openmp.png")

# ---- Figure 3 : points chauds (profilage V0 -O2) ----
hp = OUT / "hotspots_raw.txt"
if hp.exists() and hp.stat().st_size:
    rows = []
    for line in hp.read_text().splitlines():
        f = dict(kv.split("=", 1) for kv in line.split("|")[1:] if "=" in kv)
        rows.append(f)
    h = pd.DataFrame(rows)
    h["time_s"] = h["time_s"].astype(float)
    h = h[h["group"].isin(["PREDICTION_DETAIL", "INIT_DETAIL", "UPDATE_DETAIL"])]
    h = h.groupby("block")["time_s"].sum().sort_values()
    pct = 100 * h / h.sum()
    fig, ax = plt.subplots(figsize=(6.4, 3.8))
    ax.barh(pct.index, pct.values, color=COL[0], height=0.6)
    for i, p in enumerate(pct.values):
        ax.annotate(f"{p:.2f} %", (p, i), xytext=(4, 0), textcoords="offset points",
                    va="center", color=INK2, fontsize=7)
    ax.set_xlabel("Part du temps d'execution (%)")
    ax.grid(axis="y", visible=False)
    ax.set_xlim(0, 110)
    finish(fig, ax, "Q1 - Profilage de la reference V0 (-O2)", "fig3_points_chauds.png")
