"""
Compare the grid planners on a saved slam_toolbox map.

    ros2 run slam_bot bench --map map.yaml --pairs 200 --out results.csv

Start/goal pairs are drawn at random (fixed seed) from the free space the robot can reach,
at least 1 m apart. For each pair every planner is timed and its path measured.
"""
import argparse
import csv
import os
import platform
import re
import time
from collections import deque

import numpy as np

from slam_bot.planners import PLANNERS, inflate, path_length, turns


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    tokens = re.findall(rb'(\S+)\s', re.sub(rb'#[^\n]*\n', b'\n', data[:200]))
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    idx, count = 0, 0
    while count < 4:
        while data[idx:idx + 1].isspace():
            idx += 1
        while not data[idx:idx + 1].isspace():
            idx += 1
        count += 1
    idx += 1
    img = np.frombuffer(data[idx:idx + w * h], dtype=np.uint8).reshape(h, w)
    return img


def load_map(yaml_path, inflation_m):
    text = open(yaml_path).read()
    res = float(re.search(r'resolution:\s*([\d.]+)', text).group(1))
    ox, oy = [float(v) for v in re.search(r'origin:\s*\[([^,]+),([^,]+),', text).groups()]
    image = re.search(r'image:\s*(\S+)', text).group(1)
    img = read_pgm(os.path.join(os.path.dirname(yaml_path), image))[::-1]  # row 0 = bottom (y = oy)
    occupied = img < 50
    unknown = (img > 150) & (img < 250)
    free = ~(inflate(occupied, int(round(inflation_m / res))) | unknown)
    return free, res, (ox, oy)


def largest_component(free):
    seen = np.zeros_like(free)
    best = []
    for r0, c0 in zip(*np.nonzero(free)):
        if seen[r0, c0]:
            continue
        comp, q = [], deque([(r0, c0)])
        seen[r0, c0] = True
        while q:
            r, c = q.popleft()
            comp.append((r, c))
            for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nr, nc = r + dr, c + dc
                if 0 <= nr < free.shape[0] and 0 <= nc < free.shape[1] and free[nr, nc] and not seen[nr, nc]:
                    seen[nr, nc] = True
                    q.append((nr, nc))
        if len(comp) > len(best):
            best = comp
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--pairs', type=int, default=200)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--inflation', type=float, default=0.2)
    ap.add_argument('--out', default='planner_bench.csv')
    a = ap.parse_args()

    free, res, _ = load_map(a.map, a.inflation)
    cells = largest_component(free)
    rng = np.random.default_rng(a.seed)
    pairs = []
    while len(pairs) < a.pairs:
        s, g = (cells[i] for i in rng.choice(len(cells), 2, replace=False))
        if np.hypot(s[0] - g[0], s[1] - g[1]) * res >= 1.0:
            pairs.append((tuple(map(int, s)), tuple(map(int, g))))

    print(f'{platform.machine()}: {free.sum()} free cells, {len(cells)} reachable, {len(pairs)} pairs')
    with open(a.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['pair', 'algorithm', 'found', 'plan_ms', 'expanded', 'length_m', 'turns'])
        for i, (s, g) in enumerate(pairs):
            for name, fn in PLANNERS.items():
                t0 = time.perf_counter()
                path, expanded = fn(free, s, g)
                ms = (time.perf_counter() - t0) * 1000
                w.writerow([i, name, int(path is not None), f'{ms:.3f}', expanded,
                            f'{path_length(path, res):.4f}' if path else '', turns(path) if path else ''])
    print('wrote', a.out)


if __name__ == '__main__':
    main()
