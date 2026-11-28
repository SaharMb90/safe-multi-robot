"""
Effect of the deadlock handling in guidance.py on the same 100 random scenarios.

Usage:  python deadlock_eval.py [N_SCENARIOS]   -> deadlock_results.txt
"""
import sys
from multiprocessing import Pool

import numpy as np
import multi_robot as m
import comm_sim as cs
from random_eval import sample_scenario

CONFIGS = [
    # key, label, kind, kwargs
    ("c_none",  "Centralized, connectivity CBF, straight to goal (as before)", "central", dict(use_connectivity=True)),
    ("c_pert",  "Centralized, connectivity CBF + perturbation",                "central", dict(use_connectivity=True, perturb=True)),
    ("c_plan",  "Centralized, connectivity CBF + path guidance",               "central", dict(use_connectivity=True, planner=True)),
    ("c_both",  "Centralized, connectivity CBF + path guidance + perturbation", "central", dict(use_connectivity=True, planner=True, perturb=True)),
    ("b_both",  "Centralized, no connectivity + path guidance + perturbation", "central", dict(use_connectivity=False, planner=True, perturb=True)),
    ("d_ideal", "Distributed, ideal channel + path guidance + perturbation",   "dist", dict(planner=True, perturb=True)),
    ("d_event", "Distributed, event-triggered, 0.15 s delay, 20% loss + path guidance + perturbation",
                "dist", dict(delay=3, p_loss=0.2, eps=0.2, planner=True, perturb=True)),
]


def run_one(seed):
    rng = np.random.default_rng(seed)
    m.STARTS, m.GOALS, m.OBSTACLES, m.V_MAX = sample_scenario(rng)
    out = {}
    for key, _, kind, kw in CONFIGS:
        r = m.simulate(**kw) if kind == "central" else cs.simulate_comm(seed=seed, **kw)
        out[key] = (r["reached"], r["time"], r["min_rr"], r["min_obs"], r["disc_frac"])
    return out


def main():
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 100
    with Pool() as pool:
        results = pool.map(run_one, range(N))
    lines = [f"Deadlock handling: {N} random scenarios (same generator as random_eval.py)", ""]
    for key, label, _, _ in CONFIGS:
        A = np.array([r[key] for r in results], dtype=float)
        reached, time, min_rr, min_obs, disc = A.T
        lines += [
            label,
            f"  reached all goals               : {reached.mean() * 100:.0f}%",
            f"  collisions (robot / obstacle)   : {(min_rr < m.D_SAFE).sum()} / {(min_obs < 0).sum()} scenarios",
            f"  scenarios with any disconnection: {(disc > 0).mean() * 100:.0f}%",
            f"  mean disconnected time          : {disc.mean() * 100:.1f}%",
            f"  mission time (reached only)     : {time[reached == 1].mean():.1f} s",
            "",
        ]
    out = "\n".join(lines)
    print(out)
    open("deadlock_results.txt", "w").write(out)


if __name__ == "__main__":
    main()
