# Slide figures from the planner benchmark (bench_amd64.csv) and one worked example.
import csv, sys, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
sys.path.insert(0, sys.argv[1] + "/slam_bot")
from slam_bot.bench import load_map
from slam_bot.planners import PLANNERS, path_length
matplotlib.rcParams.update({"font.size": 17, "axes.titlesize": 19})
N, MAP = sys.argv[1], sys.argv[2]
ORDER = ["bfs", "dfs", "dijkstra", "greedy", "astar"]
NAME = {"bfs": "BFS", "dfs": "DFS", "dijkstra": "Dijkstra", "greedy": "Greedy", "astar": "A*"}
COL = {"bfs": "#7F8C8D", "dfs": "#C0392B", "dijkstra": "#8E6BB8", "greedy": "#D68910", "astar": "#1F4E99"}

rows = list(csv.DictReader(open(N + "/out/bench_amd64.csv")))
opt = {r["pair"]: float(r["length_m"]) for r in rows if r["algorithm"] == "dijkstra"}
S = {}
for a in ORDER:
    R = [r for r in rows if r["algorithm"] == a]
    S[a] = dict(ms=np.array([float(r["plan_ms"]) for r in R]), ex=np.array([int(r["expanded"]) for r in R]),
                ratio=np.array([float(r["length_m"]) / opt[r["pair"]] for r in R]))

fig, ax = plt.subplots(1, 3, figsize=(18, 5.4))
x = np.arange(len(ORDER)); c = [COL[a] for a in ORDER]; lab = [NAME[a] for a in ORDER]
med = [np.median(S[a]["ms"]) for a in ORDER]; p90 = [np.percentile(S[a]["ms"], 90) for a in ORDER]
ax[0].bar(x, med, color=c); ax[0].errorbar(x, med, yerr=[np.zeros(5), np.array(p90) - med], fmt="none", ecolor="k", capsize=6)
ax[0].set_yscale("log"); ax[0].set_title("Planning time (ms)")
for i, (v, top) in enumerate(zip(med, p90)): ax[0].text(i, top * 1.15, f"{v:.1f}" if v >= 1 else f"{v:.2f}", ha="center", va="bottom", fontsize=15)
exm = [np.median(S[a]["ex"]) for a in ORDER]
ax[1].bar(x, exm, color=c); ax[1].set_yscale("log"); ax[1].set_title("Cells expanded")
for i, v in enumerate(exm): ax[1].text(i, v * 1.1, f"{v:.0f}", ha="center", va="bottom", fontsize=15)
rm = [S[a]["ratio"].mean() for a in ORDER]
ax[2].bar(x, rm, color=c); ax[2].set_yscale("log"); ax[2].set_title("Path length / shortest")
for i, v in enumerate(rm): ax[2].text(i, v * 1.1, f"{v:.2f}" if v < 10 else f"{v:.0f}×", ha="center", va="bottom", fontsize=15)
for a_ in ax:
    a_.set_xticks(x); a_.set_xticklabels(lab); a_.spines[["top", "right"]].set_visible(False)
    lo, hi = a_.get_ylim(); a_.set_ylim(lo, hi * 3)
ax[0].text(0.02, 0.97, "bar = median, line = 90th percentile", transform=ax[0].transAxes, va="top", fontsize=13)
ax[2].text(0.02, 0.97, "mean over 200 pairs", transform=ax[2].transAxes, va="top", fontsize=13)
fig.tight_layout(); fig.savefig(N + "/figs/bench_bars.png", dpi=110); plt.close(fig)

# worked example: a pair whose shortest path goes around the pillars
free, res, (ox, oy) = load_map(MAP, 0.2)
s = (int(round((-1.2 - oy) / res)), int(round((0.6 - ox) / res)))
g = (int(round((2.3 - oy) / res)), int(round((2.55 - ox) / res)))
assert free[s] and free[g], (free[s], free[g])
fig, ax = plt.subplots(1, 5, figsize=(19, 4.6))
base = np.where(free, 1.0, 0.25)
for a_, a in zip(ax, ORDER):
    tr = []
    path, ex = PLANNERS[a](free, s, g, trace=tr)
    img = np.dstack([base] * 3)
    for r, cc in tr:
        img[r, cc] = (0.80, 0.86, 0.95)
    a_.imshow(img, origin="lower", extent=(ox, ox + free.shape[1] * res, oy, oy + free.shape[0] * res))
    P = np.array([(ox + cc * res, oy + r * res) for r, cc in path])
    a_.plot(P[:, 0], P[:, 1], color=COL[a], lw=2.2)
    a_.plot(*P[0], "o", color="#2E8B57", ms=9); a_.plot(*P[-1], "*", color="#2E8B57", ms=15)
    a_.set_title(f"{NAME[a]}\n{ex} cells · {path_length(path, res):.1f} m", fontsize=17)
    a_.set_xticks([]); a_.set_yticks([])
fig.tight_layout(); fig.savefig(N + "/figs/explored.png", dpi=110); plt.close(fig)
print("ok")
