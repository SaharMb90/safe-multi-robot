"""
Deadlock handling for the reactive CBF controllers.

A CBF safety filter only looks at the current state, so robots can stop in front of an
obstacle or in front of each other (a deadlock). Two layers are added on top of the
nominal go-to-goal command; the safety filter itself is unchanged, so safety is not affected.

1. Global path guidance (planner layer): before the mission, each robot plans a path
   around the known obstacles with A* on a grid, and the path is shortened by removing
   waypoints that are in direct line of sight. The nominal command then points to the
   next waypoint instead of straight at the goal. This removes local minima caused by
   obstacles.

2. Perturbation when stuck: if a robot has moved less than STUCK_DIST in the last
   second while not at its goal, it turns its nominal command by 90 degrees (always to
   the same side) for ESCAPE_STEPS steps. Because all robots turn to the same side, two
   robots blocking each other slide past each other.
"""
import heapq
import numpy as np

RES = 0.1            # grid resolution for A*
INFLATE = 0.45       # clearance added to each obstacle radius when planning
WAYPOINT_TOL = 0.3   # switch to the next waypoint within this distance
STUCK_WINDOW = 20    # steps (1 s)
STUCK_DIST = 0.05
ESCAPE_STEPS = 20


def _free(p, obstacles, extra=0.0):
    return all(np.linalg.norm(p - c) > r + INFLATE + extra for c, r in obstacles)


def _line_free(a, b, obstacles):
    n = max(2, int(np.linalg.norm(b - a) / (RES / 2)))
    return all(_free(a + (b - a) * s, obstacles) for s in np.linspace(0, 1, n))


def plan_path(start, goal, obstacles, size=10.0):
    """8-connected A* on a grid, then line-of-sight shortcutting. Returns waypoints."""
    N = int(size / RES) + 1
    to_cell = lambda p: (int(round(p[0] / RES)), int(round(p[1] / RES)))
    to_pt = lambda c: np.array([c[0] * RES, c[1] * RES])
    s, g = to_cell(start), to_cell(goal)
    free = {}

    def is_free(c):
        if c not in free:
            free[c] = 0 <= c[0] < N and 0 <= c[1] < N and _free(to_pt(c), obstacles)
        return free[c]

    h = lambda c: np.hypot(c[0] - g[0], c[1] - g[1])
    open_, came, cost = [(h(s), 0.0, s)], {s: None}, {s: 0.0}
    while open_:
        _, cst, c = heapq.heappop(open_)
        if c == g:
            break
        if cst > cost[c]:
            continue
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == dy == 0:
                    continue
                nb = (c[0] + dx, c[1] + dy)
                if nb != g and not is_free(nb):
                    continue
                nc = cst + np.hypot(dx, dy)
                if nc < cost.get(nb, np.inf):
                    cost[nb], came[nb] = nc, c
                    heapq.heappush(open_, (nc + h(nb), nc, nb))
    if g not in came:
        return [goal.copy()]                       # no path found: fall back to straight line
    cells, c = [], g
    while c is not None:
        cells.append(c)
        c = came[c]
    pts = [start.copy()] + [to_pt(c) for c in reversed(cells[1:-1])] + [goal.copy()]
    # shortcut: keep a waypoint only when the straight line to the next one is blocked
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not _line_free(pts[i], pts[j], obstacles):
            j -= 1
        out.append(pts[j])
        i = j
    return out[1:]


class Guidance:
    """Nominal controller: straight to goal (as before), optionally with path guidance
    and/or perturbation when stuck."""

    def __init__(self, starts, goals, obstacles, vmax, k_goal, planner=False, perturb=False):
        self.goals, self.vmax, self.k = goals, vmax, k_goal
        self.planner, self.perturb = planner, perturb
        n = len(starts)
        self.paths = [plan_path(starts[i], goals[i], obstacles) if planner else [goals[i].copy()]
                      for i in range(n)]
        self.idx = [0] * n
        self.history = []
        self.escape = np.zeros(n, dtype=int)
        self.escapes_used = 0

    def control(self, P):
        n = len(P)
        U = np.zeros_like(P)
        for i in range(n):
            path = self.paths[i]
            while self.idx[i] < len(path) - 1 and np.linalg.norm(P[i] - path[self.idx[i]]) < WAYPOINT_TOL:
                self.idx[i] += 1
            target = path[self.idx[i]]
            if self.idx[i] < len(path) - 1:                   # intermediate waypoint: full speed
                d = target - P[i]
                U[i] = d / max(np.linalg.norm(d), 1e-9) * self.vmax[i]
            else:
                U[i] = self.k * (target - P[i])
        # small fixed rotation, as in the original controller, helps head-on encounters
        rot = np.array([[np.cos(0.3), -np.sin(0.3)], [np.sin(0.3), np.cos(0.3)]])
        U = U @ rot.T
        if self.perturb:
            self.history.append(P.copy())
            if len(self.history) > STUCK_WINDOW:
                old = self.history.pop(0)
                for i in range(n):
                    moved = np.linalg.norm(P[i] - old[i])
                    at_goal = np.linalg.norm(P[i] - self.goals[i]) < 0.2
                    if self.escape[i] == 0 and moved < STUCK_DIST and not at_goal:
                        self.escape[i] = ESCAPE_STEPS
                        self.escapes_used += 1
            turn = np.array([[0.0, 1.0], [-1.0, 0.0]])        # 90 degrees to the right
            for i in range(n):
                if self.escape[i] > 0:
                    d = U[i] @ turn.T
                    U[i] = d / max(np.linalg.norm(d), 1e-9) * self.vmax[i]
                    self.escape[i] -= 1
        speed = np.linalg.norm(U, axis=1, keepdims=True)
        vmax = self.vmax[:, None]
        return np.where(speed > vmax, U / np.maximum(speed, 1e-12) * vmax, U)
