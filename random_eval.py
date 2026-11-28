"""
Monte Carlo evaluation over random scenarios.

Each scenario draws: 4 robot starts on the left, 4 goals on the right,
2-3 circular obstacles in the middle, and a random speed (0.3-1.0) per robot.
A scenario is kept only if starts and goals are each connected (so the task is
feasible) and nothing starts inside an obstacle or too close to another robot.

Usage:  python random_eval.py [N_SCENARIOS] [SEED]   -> random_results.txt
"""
import sys
from multiprocessing import Pool

import numpy as np
import multi_robot as m


def sample_scenario(rng):
    n = 4
    while True:
        starts = np.column_stack([rng.uniform(0.5, 2.5, n), rng.uniform(1, 9, n)])
        goals = np.column_stack([rng.uniform(7.5, 9.5, n), rng.uniform(1, 9, n)])
        obs = [(np.array([rng.uniform(4, 6), rng.uniform(1, 9)]), rng.uniform(0.6, 1.3))
               for _ in range(rng.integers(2, 4))]
        speeds = rng.uniform(0.3, 1.0, n)
        pts = np.vstack([starts, goals])
        ok = all(np.linalg.norm(pts[i] - pts[j]) > 1.0
                 for k in (0, n) for i in range(k, k + n) for j in range(i + 1, k + n))
        ok &= all(np.linalg.norm(p - c) > r + 0.5 for p in pts for c, r in obs)
        # task must be feasible: team connected at start (tree links within buffered range) and at goals
        tree_ok = all(np.linalg.norm(starts[i] - starts[j]) < m.R_COMM - m.R_BUFFER
                      for i, j in m.spanning_tree(starts))
        if ok and tree_ok and m.graph_connected(starts) and m.graph_connected(goals):
            return starts, goals, obs, speeds


def run_one(args):
    seed, = args
    rng = np.random.default_rng(seed)
    starts, goals, obs, speeds = sample_scenario(rng)
    m.STARTS, m.GOALS, m.OBSTACLES, m.V_MAX = starts, goals, obs, speeds
    out = {}
    for name, conn, dyn in (("base", False, False), ("fixed", True, False), ("cbf", True, True)):
        r = m.simulate(conn, dyn)
        out[name] = (r["reached"], r["time"], r["min_rr"], r["min_obs"], r["disc_frac"], r["energy"])
    return out


def main():
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 50
    seed0 = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    with Pool() as pool:
        results = pool.map(run_one, [(seed0 + k,) for k in range(N)])

    lines = [f"Random scenarios: {N} (4 robots, 2-3 obstacles, speeds 0.3-1.0, R={m.R_COMM})", ""]
    for name, label in (("base", "Baseline (no connectivity)"),
                        ("fixed", "Connectivity CBF, fixed spanning tree"),
                        ("cbf", "Connectivity CBF, spanning tree updated every step")):
        A = np.array([r[name] for r in results], dtype=float)
        reached, time, min_rr, min_obs, disc, energy = A.T
        lines += [
            label,
            f"  reached all goals          : {reached.mean() * 100:.0f}% of scenarios",
            f"  collisions (robot/obstacle): {(min_rr < m.D_SAFE).sum()} / {(min_obs < 0).sum()} scenarios",
            f"  scenarios with any disconnection: {(disc > 0).mean() * 100:.0f}%",
            f"  disconnected time, mean / max   : {disc.mean() * 100:.1f}% / {disc.max() * 100:.1f}%",
            f"  mission time (reached only), mean: {time[reached == 1].mean():.1f} s",
            f"  energy, mean                    : {energy.mean():.1f}",
            "",
        ]
    out = "\n".join(lines)
    print(out)
    open("random_results.txt", "w").write(out)


if __name__ == "__main__":
    main()
