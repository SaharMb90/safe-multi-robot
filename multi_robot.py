"""
Safe multi-robot control under connectivity constraints (continuous space).

Each robot is a single integrator  p_i' = u_i  with a speed limit.
A nominal go-to-goal controller is passed through a safety filter based on
Control Barrier Functions (CBF-QP): at every step we solve

    min  sum_i ||u_i - u_i_nom||^2
    s.t. collision avoidance between every pair of robots   (CBF)
         obstacle avoidance                                  (CBF)
         connectivity: each spanning-tree link stays < R     (CBF)
         |u_i,x|, |u_i,y| <= v_max,i   (robots have different speeds)

A CBF  h(p) >= 0  stays safe if  dh/dt + alpha * h >= 0, which is linear in u.

The script compares:
  1) baseline : collisions + obstacles only
  2) proposed : collisions + obstacles + connectivity
and reports time to goal, minimum distances, disconnected time and energy.

Usage:  pip install numpy scipy matplotlib pillow
        python multi_robot.py      -> results.txt, demo.gif
"""
import numpy as np
from scipy.optimize import minimize
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import animation

# ---------------- scenario ----------------
STARTS = np.array([[1.0, 2.0], [1.0, 4.0], [1.0, 6.0], [1.0, 8.0]])
GOALS = np.array([[9.0, 8.0], [9.0, 6.0], [9.0, 4.0], [9.0, 2.0]])   # order reversed -> robots must cross
OBSTACLES = [(np.array([5.0, 2.2]), 1.2), (np.array([5.0, 7.8]), 1.2)]
R_COMM = 3.5      # communication range
R_BUFFER = 0.1    # controller keeps links below R_COMM - R_BUFFER (discretization margin)
D_SAFE = 0.6      # minimum robot-robot distance
MARGIN = 0.3      # robot radius margin around obstacles
V_MAX = np.array([1.0, 0.4, 0.4, 1.0])   # heterogeneous robots: two fast, two slow
DT = 0.05
ALPHA = 2.0       # CBF gain
K_GOAL = 1.0
T_MAX = 80.0


def spanning_tree(P):
    """Minimum spanning tree (Prim) of the initial positions -> links to keep."""
    n, inside, edges = len(P), {0}, []
    while len(inside) < n:
        best = min(((i, j) for i in inside for j in range(n) if j not in inside),
                   key=lambda e: np.linalg.norm(P[e[0]] - P[e[1]]))
        edges.append(best)
        inside.add(best[1])
    return edges


def nominal_control(P):
    U = K_GOAL * (GOALS - P)
    # small rotation breaks symmetric deadlocks when robots meet head-on
    rot = np.array([[np.cos(0.3), -np.sin(0.3)], [np.sin(0.3), np.cos(0.3)]])
    U = U @ rot.T
    speed = np.linalg.norm(U, axis=1, keepdims=True)
    vmax = V_MAX[:, None]
    return np.where(speed > vmax, U / speed * vmax, U)


def safety_filter(P, U_nom, links):
    """CBF-QP. Each constraint is written as  a . u + b >= 0."""
    n = len(P)
    cons = []

    def add(a, b):
        cons.append({"type": "ineq", "fun": lambda u, a=a, b=b: a @ u + b, "jac": lambda u, a=a: a})

    for i in range(n):
        for j in range(i + 1, n):
            d = P[i] - P[j]
            a = np.zeros(2 * n)
            a[2*i:2*i+2], a[2*j:2*j+2] = 2 * d, -2 * d
            add(a, ALPHA * (d @ d - (D_SAFE + 0.05) ** 2))                      # no collision
    for i in range(n):
        for c, r in OBSTACLES:
            d = P[i] - c
            a = np.zeros(2 * n)
            a[2*i:2*i+2] = 2 * d
            add(a, ALPHA * (d @ d - (r + MARGIN) ** 2))                # no obstacle hit
    for i, j in links:
        d = P[i] - P[j]
        a = np.zeros(2 * n)
        a[2*i:2*i+2], a[2*j:2*j+2] = -2 * d, 2 * d
        add(a, ALPHA * ((R_COMM - R_BUFFER) ** 2 - d @ d))                          # stay connected

    u0 = U_nom.ravel()
    res = minimize(lambda u: np.sum((u - u0) ** 2), u0, jac=lambda u: 2 * (u - u0),
                   bounds=[(-v, v) for v in np.repeat(V_MAX, 2)], constraints=cons,
                   method="SLSQP", options={"maxiter": 100})
    return res.x.reshape(n, 2)


def graph_connected(P):
    reached, stack = {0}, [0]
    while stack:
        a = stack.pop()
        for b in range(len(P)):
            if b not in reached and np.linalg.norm(P[a] - P[b]) <= R_COMM:
                reached.add(b)
                stack.append(b)
    return len(reached) == len(P)


def simulate(use_connectivity, dynamic_tree=True, planner=False, perturb=False):
    """use_connectivity: add the connectivity CBF.
    dynamic_tree: recompute the minimum spanning tree at every step, so the team may
    change which robots relay for whom (a fixed tree can make some goals unreachable).
    planner / perturb: deadlock handling in the nominal controller (see guidance.py)."""
    from guidance import Guidance
    guide = Guidance(STARTS, GOALS, OBSTACLES, V_MAX, K_GOAL, planner, perturb)
    P = STARTS.copy()
    links = spanning_tree(STARTS) if use_connectivity else []
    hist = [P.copy()]
    min_rr, min_obs, disconnected, energy, t = np.inf, np.inf, 0, 0.0, 0.0
    while t < T_MAX:
        if use_connectivity and dynamic_tree:
            links = spanning_tree(P)
        U = safety_filter(P, guide.control(P), links)
        P = P + DT * U
        t += DT
        energy += np.sum(U ** 2) * DT                     # simple energy proxy
        hist.append(P.copy())
        for i in range(len(P)):
            for j in range(i + 1, len(P)):
                min_rr = min(min_rr, np.linalg.norm(P[i] - P[j]))
            for c, r in OBSTACLES:
                min_obs = min(min_obs, np.linalg.norm(P[i] - c) - r)
        disconnected += 0 if graph_connected(P) else 1
        if np.all(np.linalg.norm(P - GOALS, axis=1) < 0.1):
            break
    reached = bool(np.all(np.linalg.norm(P - GOALS, axis=1) < 0.1))
    return dict(hist=np.array(hist), time=t, reached=reached, min_rr=min_rr,
                min_obs=min_obs, disc_frac=disconnected / len(hist), energy=energy, links=links)


def animate(res, fname):
    H = res["hist"][::4]
    colors = ["tab:red", "tab:blue", "tab:green", "tab:orange"]
    fig, ax = plt.subplots(figsize=(5, 5))

    def draw(k):
        ax.clear()
        for c, r in OBSTACLES:
            ax.add_patch(plt.Circle(c, r, color="k"))
        P = H[k]
        for i in range(len(P)):
            for j in range(i + 1, len(P)):
                if np.linalg.norm(P[i] - P[j]) <= R_COMM:
                    ax.plot(*zip(P[i], P[j]), "k--", lw=0.7)
        for i, col in enumerate(colors):
            ax.plot(H[:k+1, i, 0], H[:k+1, i, 1], color=col, alpha=0.3)
            ax.plot(*GOALS[i], "*", color=col, ms=12)
            ax.plot(*P[i], "o", color=col, ms=10)
        ax.set_xlim(0, 10); ax.set_ylim(0, 10); ax.set_aspect("equal")
        ax.set_title(f"t = {k * 4 * DT:.1f} s   (dashed = comm. link, R = {R_COMM})")

    ani = animation.FuncAnimation(fig, draw, frames=len(H), interval=100)
    ani.save(fname, writer=animation.PillowWriter(fps=10))
    plt.close(fig)


def main():
    lines = []
    for name, conn in [("baseline (no connectivity)", False), ("connectivity-aware CBF", True)]:
        r = simulate(conn)
        lines.append(f"{name}: reached={r['reached']}, time={r['time']:.1f}s, "
                     f"min_robot_dist={r['min_rr']:.3f} (safe>={D_SAFE}), "
                     f"min_obstacle_clearance={r['min_obs']:.3f}, "
                     f"disconnected={100 * r['disc_frac']:.0f}% of time, energy={r['energy']:.1f}")
        if conn:
            animate(r, "demo.gif")
    out = "\n".join(lines)
    print(out)
    open("results.txt", "w").write(out + "\n")


if __name__ == "__main__":
    main()
