"""
Grid path planners on an occupancy grid: BFS, DFS, Dijkstra, Greedy best-first and A*.

The grid is a 2D bool array, True = free. Moves are 8-connected; a diagonal move is only
allowed when both side cells are free, so paths never cut the corner of an obstacle.
Each planner returns (path as list of (row, col), number of expanded cells). Pass a list as
trace to collect the expanded cells in order (used for plots).
"""
import heapq
import math
from collections import deque

import numpy as np

SQ2 = math.sqrt(2.0)
MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
         (-1, -1, SQ2), (-1, 1, SQ2), (1, -1, SQ2), (1, 1, SQ2)]


def inflate(occupied, radius_cells):
    """Grow obstacles by a disc of radius_cells so the robot centre can be treated as a point."""
    out = occupied.copy()
    h, w = occupied.shape
    for dr in range(-radius_cells, radius_cells + 1):
        for dc in range(-radius_cells, radius_cells + 1):
            if dr * dr + dc * dc > radius_cells * radius_cells:
                continue
            src = occupied[max(0, -dr):h - max(0, dr), max(0, -dc):w - max(0, dc)]
            out[max(0, dr):h - max(0, -dr), max(0, dc):w - max(0, -dc)] |= src
    return out


def neighbours(free, r, c):
    h, w = free.shape
    for dr, dc, cost in MOVES:
        nr, nc = r + dr, c + dc
        if not (0 <= nr < h and 0 <= nc < w) or not free[nr, nc]:
            continue
        if dr and dc and not (free[r + dr, c] and free[r, c + dc]):
            continue
        yield nr, nc, cost


def octile(a, b):
    dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dr + dc) + (SQ2 - 2.0) * min(dr, dc)


def backtrack(parent, goal):
    path = [goal]
    while parent[path[-1]] is not None:
        path.append(parent[path[-1]])
    return path[::-1]


def bfs(free, start, goal, trace=None):
    parent = {start: None}
    queue = deque([start])
    expanded = 0
    while queue:
        cur = queue.popleft()
        expanded += 1
        if trace is not None:
            trace.append(cur)
        if cur == goal:
            return backtrack(parent, goal), expanded
        for nr, nc, _ in neighbours(free, *cur):
            if (nr, nc) not in parent:
                parent[(nr, nc)] = cur
                queue.append((nr, nc))
    return None, expanded


def dfs(free, start, goal, trace=None):
    parent = {start: None}
    stack = [start]
    expanded = 0
    while stack:
        cur = stack.pop()
        expanded += 1
        if trace is not None:
            trace.append(cur)
        if cur == goal:
            return backtrack(parent, goal), expanded
        for nr, nc, _ in neighbours(free, *cur):
            if (nr, nc) not in parent:
                parent[(nr, nc)] = cur
                stack.append((nr, nc))
    return None, expanded


def best_first(free, start, goal, g_weight, h_weight, trace=None):
    """Shared loop: Dijkstra (1, 0), A* (1, 1), Greedy best-first (0, 1)."""
    g = {start: 0.0}
    parent = {start: None}
    heap = [(h_weight * octile(start, goal), 0, start)]
    closed = set()
    expanded = 0
    tie = 0
    while heap:
        _, _, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        closed.add(cur)
        expanded += 1
        if trace is not None:
            trace.append(cur)
        if cur == goal:
            return backtrack(parent, goal), expanded
        for nr, nc, cost in neighbours(free, *cur):
            nxt = (nr, nc)
            ng = g[cur] + cost
            if nxt not in g or ng < g[nxt]:
                g[nxt] = ng
                parent[nxt] = cur
                tie += 1
                heapq.heappush(heap, (g_weight * ng + h_weight * octile(nxt, goal), tie, nxt))
    return None, expanded


PLANNERS = {
    'bfs': bfs,
    'dfs': dfs,
    'dijkstra': lambda f, s, g, trace=None: best_first(f, s, g, 1.0, 0.0, trace),
    'greedy': lambda f, s, g, trace=None: best_first(f, s, g, 0.0, 1.0, trace),
    'astar': lambda f, s, g, trace=None: best_first(f, s, g, 1.0, 1.0, trace),
}


def path_length(path, resolution):
    p = np.asarray(path, dtype=float)
    return float(np.sum(np.hypot(*np.diff(p, axis=0).T)) * resolution) if len(p) > 1 else 0.0


def turns(path):
    """Number of heading changes along the path."""
    p = np.asarray(path)
    if len(p) < 3:
        return 0
    d = np.diff(p, axis=0)
    return int(np.sum(np.any(d[1:] != d[:-1], axis=1)))
