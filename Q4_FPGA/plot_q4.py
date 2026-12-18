#!/usr/bin/env python3
"""Q4 - temps mesures sur la carte / ressources du circuit complet, et front de Pareto.

Usage : python plot_q4.py
Lit hw_q4.csv (run_q4_hw.py) et results/bench_<cfg>.txt (run_q4_board.sh bench ...).
Ecrit :
  results_q4.csv          une ligne par configuration (n = 835) + ressources du circuit complet
  bench_q4_all.csv        toutes les lignes BENCH (toutes les dimensions n)
  figures/fig6_q4_pareto.png
    gauche : temps mesure d'un appel (n = 835, cache compris) en fonction des logic cells
             du circuit complet, avec le front de Pareto ;
    droite : part de chaque phase dans ce temps (flush cache / calcul FPGA / invalidation),
             temps total au bout de chaque barre.
N'a besoin que de matplotlib.
"""
import csv
import pathlib
import re
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE / "figures"
OUT.mkdir(exist_ok=True)
N = 835

FRONT, DOMINATED, SW = "#eb6834", "#a3a29e", "#2a78d6"
PH_COMPUTE, PH_FLUSH, PH_INVAL = "#eb6834", "#2a78d6", "#a3a29e"
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"
plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK,
    "xtick.color": INK2, "ytick.color": INK2, "axes.spines.top": False,
    "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.6, "figure.facecolor": "white", "axes.facecolor": "white",
})

with open(HERE / "hw_q4.csv", newline="") as f:
    hw = {r["config"]: r for r in csv.DictReader(f)}

bench_all, rows = [], []
for cfg, h in hw.items():
    path = HERE / "results" / f"bench_{cfg}.txt"
    if not path.exists():
        print(f"-- {cfg} : pas de results/bench_{cfg}.txt (lancer run_q4_board.sh bench {cfg})")
        continue
    lines = [dict(kv.split("=") for kv in l.strip().split("|")[1:])
             for l in path.read_text(errors="ignore").splitlines() if l.startswith("BENCH|")]
    status = re.search(r"BENCH_STATUS=(\w+)", path.read_text(errors="ignore"))
    for l in lines:
        bench_all.append({"config": cfg, **l})
    big = next((l for l in lines if int(l["n"]) == N), None)
    if big is None:
        continue
    rows.append({
        "config": cfg, "fclk_MHz": h["fclk_MHz"],
        "hw_ms": float(big["hw_us"]) / 1e3, "compute_ms": float(big["compute_us"]) / 1e3,
        "flush_ms": float(big["flush_us"]) / 1e3, "inval_ms": float(big["inval_us"]) / 1e3,
        "sw_ms": float(big["sw_us"]) / 1e3, "speedup": float(big["speedup"]),
        "compute_GBs": float(big["compute_GBs"]),
        "LUT": h["LUT"], "FF": h["FF"], "DSP": h["DSP"], "BRAM_tiles": h["BRAM_tiles"],
        "LC_pct": float(h["LC_pct"]), "DSP_pct": float(h["DSP_pct"]),
        "power_W": h["power_total_W"], "wns_ns": h["wns_ns"],
        "bit_exact": status.group(1) if status else "?",
    })

if not rows:
    raise SystemExit("aucune mesure : lancer d'abord run_q4_board.sh bench <cfg>")

with open(HERE / "results_q4.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
with open(HERE / "bench_q4_all.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(bench_all[0]))
    w.writeheader()
    w.writerows(bench_all)


def pareto(points, x, y):
    return [p for p in points
            if not any(q[x] <= p[x] and q[y] <= p[y] and (q[x] < p[x] or q[y] < p[y])
                       for q in points)]


fig, (ax, bx) = plt.subplots(1, 2, figsize=(10.0, 4.4))

front = sorted(pareto(rows, "LC_pct", "hw_ms"), key=lambda r: r["LC_pct"])
others = [r for r in rows if r not in front]
ax.plot([r["LC_pct"] for r in front], [r["hw_ms"] for r in front], color=FRONT, lw=2, marker="o",
        ms=7, mec="white", mew=1.5, label="front de Pareto", zorder=3)
ax.scatter([r["LC_pct"] for r in others], [r["hw_ms"] for r in others], s=50, color=DOMINATED,
           edgecolor="white", linewidth=1.5, label="configuration dominee", zorder=2)
for r in rows:
    dy = -11 if r["config"] == "ii1_6.67ns" else 2           # evite la superposition avec ii1_10ns
    ax.annotate(r["config"], (r["LC_pct"], r["hw_ms"]), xytext=(6, dy),
                textcoords="offset points", fontsize=7, color=INK2)
sw_ms = sum(r["sw_ms"] for r in rows) / len(rows)
ax.axhline(sw_ms, color=SW, lw=1.5, ls="--", label=f"logiciel ARM (V2 -O3) : {sw_ms:.1f} ms")
ax.set_yscale("log")
ax.margins(y=0.12)
ax.set_xlabel("Logic cells du circuit complet (% de 85 120)")
ax.set_ylabel("Temps mesure d'un appel, n = 835 (ms, echelle log)")
ax.legend(loc="upper right", fontsize=7, frameon=False)

order = sorted(rows, key=lambda r: r["hw_ms"])
y = range(len(order))
left = [0.0] * len(order)
for key, col, lab in (("flush_ms", PH_FLUSH, "flush cache (ARM)"),
                      ("compute_ms", PH_COMPUTE, "calcul FPGA"),
                      ("inval_ms", PH_INVAL, "invalidation cache (ARM)")):
    vals = [100.0 * r[key] / r["hw_ms"] for r in order]     # part de chaque phase (%)
    bx.barh(list(y), vals, left=left, color=col, edgecolor="white", linewidth=2, label=lab)
    left = [a + b for a, b in zip(left, vals)]
for i, r in enumerate(order):                                 # temps total au bout de la barre
    bx.annotate(f"{r['hw_ms']:.1f} ms", (100, i), xytext=(4, 0), textcoords="offset points",
                va="center", fontsize=7, color=INK2)
bx.set_yticks(list(y))
bx.set_yticklabels([r["config"] for r in order])
bx.invert_yaxis()
bx.set_xlim(0, 100)
bx.set_xlabel(f"Part du temps d'un appel, n = 835 (%)  -  logiciel ARM : {sw_ms:.1f} ms")
bx.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=3, fontsize=7, frameon=False)
bx.grid(axis="y", visible=False)

fig.suptitle("Q4 - Accelerateur du downdate mesure sur la Zybo Z7-20 (systeme complet)",
             x=0.01, ha="left", color=INK, fontsize=10)
fig.tight_layout()
fig.savefig(OUT / "fig6_q4_pareto.png", dpi=300)
print("->", OUT / "fig6_q4_pareto.png")
print("front :", ", ".join(r["config"] for r in front))
for r in order:
    print(f"  {r['config']:<14} hw {r['hw_ms']:8.2f} ms (calcul {r['compute_ms']:7.2f}, "
          f"cache {r['flush_ms'] + r['inval_ms']:6.2f})  sw {r['sw_ms']:7.2f} ms  "
          f"x{r['speedup']:.2f}  bit-exact {r['bit_exact']}")
