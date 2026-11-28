# Safe Multi-Robot Control under Connectivity Constraints

A small simulation of safe multi-robot control in continuous space. Four robots with **different speeds** cross each other between two obstacles. A safety filter based on **Control Barrier Functions (CBF)** keeps them **collision-free**, **away from obstacles**, and **connected** (every link of the team's communication spanning tree stays within range `R`).

![demo](demo.gif)

## Method
- **Robot model:** single integrator `p' = u` with a per-robot speed limit (two fast robots, two slow ones).
- **Nominal controller:** go-to-goal, with a small rotation that breaks head-on deadlocks.
- **Safety filter (CBF-QP):** at every step the controller solves
  `min Σ ||u_i − u_i_nom||²` subject to linear CBF constraints `ḣ + α h ≥ 0` for
  - robot–robot collision avoidance: `h = ||p_i − p_j||² − d_safe²`
  - obstacle avoidance: `h = ||p_i − c||² − (r + margin)²`
  - connectivity on the links of the minimum spanning tree, recomputed every step so robots can swap relay roles: `h = R² − ||p_i − p_j||²`
  - plus speed bounds. Small buffers absorb discretization error.
- **Independent monitor:** checks minimum distances and global graph connectivity (BFS over all pairs within `R`) at every step.

## Result (4 robots, R = 3.5, d_safe = 0.6)
| Controller | Reached goals | Time | Min robot distance | Disconnected time | Energy (Σ‖u‖²dt) |
|---|---|---|---|---|---|
| Baseline (collision + obstacles) | yes | 22.5 s | 0.65 | 39 % | 26.2 |
| Connectivity-aware CBF | yes | 22.5 s | 0.65 | **0 %** | 25.6 |

Without the connectivity constraint, the fast robots run ahead and the team loses communication for 39% of the mission. With it, fast robots slow down to keep the slow ones in range, at no cost in mission time.

## Monte Carlo evaluation (100 random scenarios)
Random starts and goals, 2–3 random obstacles, random speed per robot (0.3–1.0). Run `python random_eval.py 100`.

| Controller | Reached all goals | Collisions | Scenarios with any disconnection | Mean disconnected time |
|---|---|---|---|---|
| Baseline (no connectivity) | 73 % | 0 | 67 % | 32.8 % |
| Connectivity CBF, fixed spanning tree | 24 % | 0 | 0 % | 0 % |
| Connectivity CBF, tree updated every step | 72 % | 0 | **0 %** | **0 %** |

Findings:
- The safety filter never produced a collision in any scenario.
- Keeping a **fixed** communication tree guarantees connectivity but blocks most missions, because the final goal layout often needs a different tree. **Updating the tree** online keeps full connectivity while reaching goals as often as the unconstrained baseline.
- About a quarter of the missions fail even for the baseline: the reactive filter gets stuck in local minima behind obstacles (deadlock). A predictive (MPC) layer or a global planner on top is needed to fix this.

## Distributed control over a realistic communication channel (`comm_sim.py`)
The results above assume a central computer with perfect, instant knowledge of every robot. `comm_sim.py` removes that assumption:
- **Each robot solves its own 2-variable CBF-QP** (exact solver), using only its own measurements and the messages it has received.
- **Collision avoidance uses on-board sensing** of nearby robots (range 1.5), so it needs no communication. Each pairwise constraint is shared in proportion to the robots' speeds.
- **Messages** (position + velocity) reach only robots within range `R`, arrive after a delay, and can be lost. Receivers predict the sender's position by dead reckoning, and the possible prediction error is added as a margin to the connectivity constraint (a simple robust CBF).
- **Each communication link is kept by the faster robot** of the pair, using its partner's broadcast velocity.
- **Event-triggered communication:** a robot broadcasts only when its true position drifts more than 0.2 from what the others predict, plus a 1 s heartbeat.
- **Priority:** if all constraints cannot be met, connectivity is dropped and safety kept.

Results on the same 100 random scenarios (`python comm_sim.py 100`):

| Channel | Reached all goals | Collisions | Scenarios with any disconnection | Mean disconnected time | Messages / robot / s |
|---|---|---|---|---|---|
| Ideal (every step, no delay, no loss) | 65 % | 0 | 32 % | 20.2 % | 20.0 |
| Periodic, 0.15 s delay, 20 % loss | 63 % | 0 | 29 % | 17.4 % | 20.0 |
| Event-triggered, same delay and loss | 68 % | 0 | 56 % | 28.3 % | **1.0** |

Findings:
- **Safety held in every scenario** (no robot or obstacle collision), even with delay and packet loss, because collision avoidance relies on local sensing.
- **Event-triggered communication cut message traffic by 95 %** (20 → 1 message per robot per second) with a similar success rate, at the price of more disconnection.
- **Distributed connectivity is clearly harder than centralized:** with the same ideal channel, the team was disconnected 20 % of the time, against 0 % for the centralized controller. Robots plan links from their own, possibly different, views of the team, and the priority rule drops a link whenever it conflicts with safety. Closing this gap (for example with distributed MPC that exchanges predicted trajectories, or a formal guarantee for the link-switching rule) is the open problem this prototype points to.

## Run
```
pip install numpy scipy matplotlib pillow
python multi_robot.py      # centralized demo + GIF
python random_eval.py 100  # centralized, 100 random scenarios
python comm_sim.py 100     # distributed, realistic communication
```

## Limitations and next steps
- Deadlocks behind obstacles (see above); switching the tree is done heuristically, without a formal guarantee at the switching instants.
- The distributed version loses connectivity more often than the centralized one (see above); a **distributed MPC** that shares predicted trajectories is the natural next step.
- The prediction-error margin assumes on-time news is within the event threshold; under packet loss this is a heuristic, not a proof.
- Distance-only range model; obstacles do not block links yet, and signal strength is not modelled.
- Single-integrator dynamics; next: unicycle / quadrotor models and a ROS 2 + Gazebo implementation.
- Formal verification of the safety properties with a probabilistic model checker (PRISM), building on my earlier project `expectation-aware-adaptation`.
