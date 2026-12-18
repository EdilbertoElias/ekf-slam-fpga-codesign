#!/usr/bin/env python3
"""Q3 - courbes latence / ressources des configurations HLS et front de Pareto.

Usage : python plot_q3.py      (lit resultats_q3.csv, ecrit figures/fig5_q3_pareto.png)
Meme style que plot_q1.py / plot_q2.py. N'a besoin que de matplotlib.

Front de Pareto (deux objectifs a minimiser : latence, ressource en abscisse) :
une configuration est retenue si aucune autre n'est a la fois plus rapide (ou egale)
et moins couteuse (ou egale), avec au moins une inegalite stricte.
Les configurations en simple precision (f32_*) sont tracees a part : leur resultat
numerique differe du logiciel, elles ne concourent pas au front.
"""
import csv
import pathlib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE / "figures"
OUT.mkdir(exist_ok=True)

FRONT, DOMINATED, F32 = "#eb6834", "#a3a29e", "#2a78d6"
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"
BELOW = {"ii1_5ns"}                 # etiquettes placees sous le point
plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK,
    "xtick.color": INK2, "ytick.color": INK2, "axes.spines.top": False,
    "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.6, "figure.facecolor": "white", "axes.facecolor": "white",
})

with open(HERE / "resultats_q3.csv", newline="") as f:
    rows = [r for r in csv.DictReader(f) if r["status"] == "ok"]
for r in rows:
    for k in ("latency_ms", "LC_pct", "DSP_pct", "max_pct"):
        r[k] = float(r[k])


def pareto(points, x):
    """Configurations non dominees pour (x, latence)."""
    return [p for p in points
            if not any(q[x] <= p[x] and q["latency_ms"] <= p["latency_ms"]
                       and (q[x] < p[x] or q["latency_ms"] < p["latency_ms"])
                       for q in points)]


def panel(ax, x, xlabel):
    dbl = [r for r in rows if not r["config"].startswith("f32")]
    f32 = [r for r in rows if r["config"].startswith("f32")]
    front = sorted(pareto(dbl, x), key=lambda r: r[x])
    others = [r for r in dbl if r not in front]

    ax.plot([r[x] for r in front], [r["latency_ms"] for r in front], color=FRONT, lw=2,
            marker="o", ms=7, mec="white", mew=1.5, label="front de Pareto (double)", zorder=3)
    ax.scatter([r[x] for r in others], [r["latency_ms"] for r in others], s=50, color=DOMINATED,
               edgecolor="white", linewidth=1.5, label="configuration dominee (double)", zorder=2)
    if f32:
        ax.scatter([r[x] for r in f32], [r["latency_ms"] for r in f32], s=55, marker="s",
                   color=F32, edgecolor="white", linewidth=1.5,
                   label="simple precision (resultat different)", zorder=2)
    for r in dbl + f32:
        dy = -11 if r["config"] in BELOW else 2     # evite la superposition des etiquettes
        ax.annotate(r["config"], (r[x], r["latency_ms"]), xytext=(6, dy),
                    textcoords="offset points", fontsize=7, color=INK2)
    ax.set_yscale("log")
    ax.margins(y=0.12)
    ax.set_xlabel(xlabel)
    ax.set_ylabel("Latence d'un appel, n = 835 (ms, echelle log)")


fig, axes = plt.subplots(1, 2, figsize=(10.0, 4.4), sharey=True)
panel(axes[0], "LC_pct", "Logic cells (% de 85 120)")
panel(axes[1], "DSP_pct", "DSP (% de 220)")
axes[1].set_ylabel("")
handles, labels = axes[0].get_legend_handles_labels()
fig.legend(handles, labels, loc="lower center", ncol=3, fontsize=8, frameon=False)
fig.suptitle("Q3 - Estimations HLS du downdate (XC7Z020) : latence et ressources",
             x=0.01, ha="left", color=INK, fontsize=10)
fig.tight_layout(rect=(0, 0.07, 1, 1))
fig.savefig(OUT / "fig5_q3_pareto.png", dpi=300)
print("->", OUT / "fig5_q3_pareto.png")

for x in ("LC_pct", "DSP_pct", "max_pct"):
    print(f"front ({x}) :", ", ".join(r["config"] for r in sorted(
        pareto([r for r in rows if not r["config"].startswith("f32")], x), key=lambda r: r[x])))
