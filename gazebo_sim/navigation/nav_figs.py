# Gazebo navigation figure: tracks of the five planners on the SLAM map.
import csv, re, sys, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
matplotlib.rcParams.update({"font.size": 17, "axes.titlesize": 19, "legend.fontsize": 15})
N, MAP = sys.argv[1], sys.argv[2]
NAME = {"bfs": "BFS", "dfs": "DFS", "dijkstra": "Dijkstra", "greedy": "Greedy", "astar": "A*"}
COL = {"bfs": "#7F8C8D", "dfs": "#C0392B", "dijkstra": "#8E6BB8", "greedy": "#D68910", "astar": "#1F4E99"}
GOALS = [(2.0, 2.4), (3.7, 1.1), (2.5, -1.5), (0.2, 1.6)]
t = open(MAP + ".yaml").read()
ox, oy = [float(v) for v in re.search(r"origin:\s*\[([^,]+),([^,]+),", t).groups()]
import cv2
m = cv2.imread(MAP + ".pgm", -1); H, W = m.shape
img = np.full(m.shape, 0.85); img[m == 254] = 1.0; img[m == 0] = 0.0
ext = [ox, ox + W * 0.05, oy, oy + H * 0.05]

def track(a):
    R = list(csv.DictReader(open(f"{N}/out_nav/track_{a}.csv")))
    return np.array([(float(r["x"]), float(r["y"])) for r in R])

fig, ax = plt.subplots(1, 2, figsize=(15, 6.6))
for a_, algos, title in ((ax[0], ["dijkstra", "bfs", "greedy", "astar"], "A*, Dijkstra, BFS, Greedy: 4 / 4 goals"),
                         (ax[1], ["dfs"], "DFS: first goal not reached in 120 s")):
    a_.imshow(img, cmap="gray", vmin=0, vmax=1, extent=ext)
    for a in algos:
        P = track(a)
        a_.plot(P[:, 0], P[:, 1], color=COL[a], lw=2.4 if a == "astar" else 1.8, label=NAME[a], alpha=0.9)
    a_.plot(0, 0, "o", color="#2E8B57", ms=12)
    for i, (gx, gy) in enumerate(GOALS):
        a_.plot(gx, gy, "*", color="#2E8B57", ms=20)
        a_.text(gx + 0.12, gy + 0.1, str(i + 1), fontsize=17, fontweight="bold", color="#2E8B57")
    a_.set_title(title); a_.set_xticks([]); a_.set_yticks([])
h, l = ax[0].get_legend_handles_labels(); fig.legend(h, l, loc="lower center", ncol=4, frameon=False)
fig.tight_layout(rect=(0, 0.07, 1, 1)); fig.savefig(N + "/figs/gazebo_tracks.png", dpi=110)
print("ok")
