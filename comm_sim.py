"""
Distributed version with a realistic communication channel.

Differences from multi_robot.py (which assumes a central computer with perfect,
instant knowledge of every robot):

* Each robot solves its OWN small CBF-QP, using only what it has heard from others.
  Each pairwise constraint is split between the two robots in proportion to their speeds.
* Messages (a robot's position) are broadcast and received only if the receiver is
  within range R. Each message is delayed by DELAY steps and lost with probability P_LOSS.
* Collision avoidance uses on-board sensing of nearby robots (no communication needed),
  in the spirit of controllers that rely only on local measurements.
* Messages carry position and velocity; receivers predict the sender's current position
  by dead reckoning. The possible prediction error is added as a safety margin to the
  connectivity constraint (a simple robust CBF). The margin is small when
  news arrives on time and grows with the age of the newest message when packets are lost.
* Event-triggered communication: a robot broadcasts only when its true position drifts
  more than EPS from the others' prediction, plus a heartbeat every HEARTBEAT steps.

Usage:  python comm_sim.py [N_SCENARIOS]     -> comm_results.txt
"""
import sys
from collections import deque
from multiprocessing import Pool

import numpy as np

import multi_robot as m
from random_eval import sample_scenario

HEARTBEAT = 20          # steps (1 s): broadcast at least this often
SENSE_R = 1.5           # on-board sensing range (e.g. lidar): nearby robots are measured directly


def solve_qp_2d(u_nom, A, b):
    """Exact solver for  min ||u - u_nom||^2  s.t.  A u + b >= 0,  u in R^2.
    In 2-D the optimum is u_nom itself, a projection onto one constraint line, or the
    intersection of two lines, so we check all candidates. Returns (u, feasible)."""
    cands = [u_nom]
    for a, c in zip(A, b):
        nn = a @ a
        if nn > 1e-12:
            cands.append(u_nom - (a @ u_nom + c) / nn * a)
    for p in range(len(A)):
        for q in range(p + 1, len(A)):
            M = np.array([A[p], A[q]])
            if abs(np.linalg.det(M)) > 1e-9:
                cands.append(np.linalg.solve(M, -np.array([b[p], b[q]])))
    cands = np.array(cands)
    viol = np.maximum(0, -(cands @ A.T + b)).max(axis=1)
    feas = viol <= 1e-9
    if feas.any():
        cost = np.sum((cands - u_nom) ** 2, axis=1)
        cost[~feas] = np.inf
        return cands[np.argmin(cost)], True
    return cands[np.argmin(viol)], False      # infeasible: least-violating input


def local_qp(i, p_i, u_nom, sensed, pred, vel, margins, links, vmax):
    """CBF-QP for robot i only (2 variables). Every constraint is  a . u + b >= 0.
    sensed[j]: position of a nearby robot j measured by on-board sensors (no communication).
    pred[j], vel[j]: robot i's estimate of j's current position and velocity from messages.
    - Collision avoidance uses sensing only, shared in proportion to speed
      (a slow robot cannot do half the work).
    - Each communication link is kept by the FASTER robot of the pair, which uses the
      partner's broadcast velocity: d/dt ||p_i - p_j||^2 = 2 d.(u_i - v_j).
    If all constraints cannot be met together, connectivity is dropped and safety kept."""
    vmax_i = vmax[i]
    A, B = [], []
    for j, pj in sensed.items():
        d = p_i - pj
        ds = m.D_SAFE + 0.05
        share = vmax_i / (vmax_i + vmax[j])
        A.append(2 * d); B.append(share * m.ALPHA * (d @ d - ds ** 2))         # collision, my share
    for c, r in m.OBSTACLES:
        d = p_i - c
        A.append(2 * d); B.append(m.ALPHA * (d @ d - (r + m.MARGIN) ** 2))   # obstacles: fully mine
    n_safety = len(A)
    for j in links:
        if (vmax_i, -i) > (vmax[j], -j):                                       # I am the faster one
            d = p_i - pred[j]
            rr = max(m.R_COMM - m.R_BUFFER - margins[j], 0.5)
            A.append(-2 * d); B.append(2 * d @ vel[j] + m.ALPHA * (rr ** 2 - d @ d))   # keep the link
    box_A = [-np.array([1.0, 0]), np.array([1.0, 0]), -np.array([0, 1.0]), np.array([0, 1.0])]
    box_B = [vmax_i] * 4                                                        # speed limit
    u, ok = solve_qp_2d(u_nom, np.array(A + box_A), np.array(B + box_B))
    if not ok:
        # priority: safety (collisions, obstacles) is never traded for connectivity
        u, ok = solve_qp_2d(u_nom, np.array(A[:n_safety] + box_A), np.array(B[:n_safety] + box_B))
    return u


def simulate_comm(delay=0, p_loss=0.0, eps=0.0, seed=0, planner=False, perturb=False):
    """eps = 0 -> broadcast every step (periodic).
    eps > 0 -> event-triggered: a robot broadcasts (position, velocity) only when its true
    position drifts more than eps from what the others predict (dead reckoning from its
    last message), or when the heartbeat is due."""
    from guidance import Guidance
    rng = np.random.default_rng(seed)
    P = m.STARTS.copy()
    guide = Guidance(m.STARTS, m.GOALS, m.OBSTACLES, m.V_MAX, m.K_GOAL, planner, perturb)
    n = len(P)
    vmax = m.V_MAX
    V = np.zeros_like(P)
    # msg[i][j] = (position, velocity, send step) of the newest message i has from j
    msg = [{j: (P[j].copy(), np.zeros(2), 0) for j in range(n) if j != i} for i in range(n)]
    last = [(P[j].copy(), np.zeros(2), 0) for j in range(n)]       # what j last broadcast
    inbox = deque()
    sent = 0
    gap = (1 if eps == 0 else HEARTBEAT) + delay   # longest normal wait for news when nothing is lost
    min_rr, min_obs, disc, k = np.inf, np.inf, 0, 0
    steps = int(m.T_MAX / m.DT)

    while k < steps:
        # --- communication ---
        for j in range(n):
            p0, v0, t0 = last[j]
            drift = np.linalg.norm(P[j] - (p0 + v0 * (k - t0) * m.DT))
            if eps == 0 or drift > eps or k - t0 >= HEARTBEAT:
                sent += 1
                last[j] = (P[j].copy(), V[j].copy(), k)
                for i in range(n):
                    if i != j and np.linalg.norm(P[i] - P[j]) <= m.R_COMM and rng.random() >= p_loss:
                        inbox.append((k + delay, i, j, P[j].copy(), V[j].copy(), k))
        while inbox and inbox[0][0] <= k:
            _, i, j, pos, vel, t_sent = inbox.popleft()
            if t_sent >= msg[i][j][2]:
                msg[i][j] = (pos, vel, t_sent)

        # --- each robot decides on its own ---
        U_nom = guide.control(P)
        U = np.zeros_like(P)
        for i in range(n):
            pred, vel, margins = {}, {}, {}
            for j, (pos, v, t_sent) in msg[i].items():
                age = k - t_sent
                pred[j] = pos + v * age * m.DT                                  # dead reckoning
                vel[j] = v
                # how far j may be from the prediction: small if news is on time,
                # grows with age if messages were lost
                margins[j] = ((eps + 2 * vmax[j] * (delay + 1) * m.DT) if age <= gap
                              else 2 * vmax[j] * (age + 1) * m.DT)
            allpos = np.array([P[i] if q == i else pred[q] for q in range(n)])
            links = [b if a == i else a for a, b in m.spanning_tree(allpos) if i in (a, b)]
            sensed = {j: P[j].copy() for j in range(n)
                      if j != i and np.linalg.norm(P[i] - P[j]) <= SENSE_R}
            U[i] = local_qp(i, P[i], U_nom[i], sensed, pred, vel, margins, links, vmax)
        P = P + m.DT * U
        V = U
        k += 1

        for a in range(n):
            for b in range(a + 1, n):
                min_rr = min(min_rr, np.linalg.norm(P[a] - P[b]))
            for c, r in m.OBSTACLES:
                min_obs = min(min_obs, np.linalg.norm(P[a] - c) - r)
        disc += 0 if m.graph_connected(P) else 1
        if np.all(np.linalg.norm(P - m.GOALS, axis=1) < 0.1):
            break

    reached = bool(np.all(np.linalg.norm(P - m.GOALS, axis=1) < 0.1))
    return dict(reached=reached, time=k * m.DT, min_rr=min_rr, min_obs=min_obs,
                disc_frac=disc / k, msgs_per_robot_s=sent / n / (k * m.DT))


CONFIGS = [
    ("ideal",    "Ideal channel (every step, no delay, no loss)", dict(delay=0, p_loss=0.0, eps=0.0)),
    ("periodic", "Periodic, 0.15 s delay, 20% packet loss",       dict(delay=3, p_loss=0.2, eps=0.0)),
    ("event",    "Event-triggered (EPS=0.2), same delay and loss", dict(delay=3, p_loss=0.2, eps=0.2)),
]


def run_one(seed):
    rng = np.random.default_rng(seed)
    m.STARTS, m.GOALS, m.OBSTACLES, m.V_MAX = sample_scenario(rng)
    return {key: simulate_comm(seed=seed, **kw) for key, _, kw in CONFIGS}


def main():
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 50
    with Pool() as pool:
        results = pool.map(run_one, range(N))
    lines = [f"Distributed CBF with a communication channel: {N} random scenarios "
             f"(same generator as random_eval.py)", ""]
    for key, label, _ in CONFIGS:
        R = [r[key] for r in results]
        reached = np.array([r["reached"] for r in R])
        lines += [
            label,
            f"  reached all goals             : {reached.mean() * 100:.0f}%",
            f"  robot collisions (true dist < {m.D_SAFE}): {sum(r['min_rr'] < m.D_SAFE for r in R)} scenarios",
            f"  obstacle collisions           : {sum(r['min_obs'] < 0 for r in R)} scenarios",
            f"  scenarios with any disconnection: {np.mean([r['disc_frac'] > 0 for r in R]) * 100:.0f}%",
            f"  mean disconnected time        : {np.mean([r['disc_frac'] for r in R]) * 100:.1f}%",
            f"  messages per robot per second : {np.mean([r['msgs_per_robot_s'] for r in R]):.1f}",
            f"  mission time (reached only)   : {np.mean([r['time'] for r in R if r['reached']]):.1f} s",
            "",
        ]
    out = "\n".join(lines)
    print(out)
    open("comm_results.txt", "w").write(out)


if __name__ == "__main__":
    main()
