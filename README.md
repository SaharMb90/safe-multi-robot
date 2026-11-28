# Safe Multi-Robot Control under Connectivity Constraints

A simulation of four robots with different speeds that move between obstacles to their goals. A safety filter based on control barrier functions (CBFs) keeps them from colliding with each other or with obstacles, and keeps the team's communication network connected.

The building blocks are standard methods from the literature (see References). My contribution is combining them, adding a realistic communication channel and deadlock handling, and evaluating the result on 100 random scenarios.

![demo](demo.gif)

## Method

- Robot model: single integrator `p' = u`, with a speed limit per robot (two fast robots and two slow ones in the demo).
- Nominal controller: go-to-goal. A small fixed rotation of the command helps robots pass each other when they meet head-on.
- Safety filter (CBF-QP), following Ames et al. (2017) and its multi-robot form in Wang, Ames and Egerstedt (2017): at every step the controller solves `min Σ ||u_i − u_i_nom||²` subject to the speed limits and linear CBF constraints `ḣ + α h ≥ 0` for:
  - robot–robot distance: `h = ||p_i − p_j||² − d_safe²`
  - obstacle clearance: `h = ||p_i − c||² − (r + margin)²`
  - communication links: `h = R² − ||p_i − p_j||²` for each link of the minimum spanning tree of the team (Prim, 1957), in the spirit of CBF-based connectivity maintenance (Capelli et al., 2021), recomputed every step so that robots can change which robot relays for which.

  The constraints use small margins (0.05 on d_safe, 0.1 on R) to absorb time-discretization error.
- Monitor: a separate check at every step measures the true minimum distances and whether the whole communication graph (all pairs within `R`) is connected.

## Demo scenario (4 robots, R = 3.5, d_safe = 0.6)

| Controller | Reached goals | Time | Min robot distance | Disconnected time | Energy (Σ‖u‖²dt) |
|---|---|---|---|---|---|
| Baseline (collision and obstacle constraints only) | yes | 22.5 s | 0.65 | 39 % | 26.2 |
| With connectivity constraint | yes | 22.5 s | 0.65 | 0 % | 25.6 |

Without the connectivity constraint the fast robots move ahead and the team is disconnected for 39% of the mission. With it, the fast robots slow down to stay in range of the slow ones, and the mission takes the same time.

## Random scenarios (100 runs, `python random_eval.py 100`)

Each scenario has 4 robots starting on the left and goals on the right, 2–3 random circular obstacles, and a random speed limit per robot (0.3–1.0). Scenarios are kept only if the robots are connected both at the start and at their goals, so the task is feasible.

| Controller | Reached all goals | Collisions | Scenarios with any disconnection | Mean disconnected time |
|---|---|---|---|---|
| Baseline (no connectivity constraint) | 73 % | 0 | 67 % | 32.8 % |
| Connectivity constraint, fixed spanning tree | 24 % | 0 | 0 % | 0 % |
| Connectivity constraint, tree updated every step | 72 % | 0 | 0 % | 0 % |

Findings:

- There were no collisions in any scenario.
- Keeping the initial spanning tree fixed kept the team connected but stopped most missions, because the goal layout often needs a different tree. Updating the tree at every step kept the team connected and reached the goals about as often as the baseline.
- The 27 baseline failures were all deadlocks: at the 80 s time limit every robot that had not arrived was standing still, several units away from its goal. A reactive filter cannot plan around such situations; a predictive (MPC) layer or a global planner would be needed.

## Distributed control with a realistic communication channel (`comm_sim.py`)

The results above assume a central computer that knows every robot's position exactly and at once. `comm_sim.py` removes this assumption:

- Each robot solves its own two-variable CBF-QP, using only its own sensing and the messages it has received.
- Robots measure nearby robots (within 1.5) with on-board sensing, so collision avoidance does not depend on communication. Each robot takes a share of each pairwise collision constraint in proportion to its speed.
- Messages contain position and velocity. They reach only robots within range `R`, arrive after a delay, and can be lost. A receiver predicts the sender's current position from its last message, and adds the possible prediction error as a margin to the connectivity constraint.
- Each communication link is maintained by the faster robot of the pair, using its partner's last reported velocity.
- Event-triggered communication: a robot sends a message only when its true position differs by more than 0.2 from what the others predict, and at least once per second.
- If a robot cannot satisfy all constraints, it drops the connectivity constraints and keeps the safety constraints.

Results on the same 100 scenarios (`python comm_sim.py 100`):

| Channel | Reached all goals | Collisions | Scenarios with any disconnection | Mean disconnected time | Messages per robot per second |
|---|---|---|---|---|---|
| Ideal (message every step, no delay, no loss) | 65 % | 0 | 32 % | 20.2 % | 20.0 |
| Message every step, 0.15 s delay, 20 % loss | 63 % | 0 | 29 % | 17.4 % | 20.0 |
| Event-triggered, 0.15 s delay, 20 % loss | 68 % | 0 | 56 % | 28.3 % | 1.0 |

Findings:

- There were no collisions in any scenario, including with delay and packet loss.
- Event-triggered communication reduced the number of messages by 95% (from 20 to 1 per robot per second) with a similar success rate, but the team was disconnected more often.
- The distributed controller kept the team connected less well than the centralized one: 20% disconnected time on the ideal channel, against 0%. Possible reasons are that each robot builds its spanning tree from its own view of the team, and that a robot drops its link constraints when they conflict with safety. I have not yet measured which reason dominates.

## Deadlock handling (`guidance.py`, `deadlock_eval.py`)

A CBF safety filter only reacts to the current state, so robots can come to a standstill before their goals. This is a known property of reactive CBF controllers, analysed in detail by Grover, Liu and Sycara (2021). Other approaches in the literature avoid it with a prediction horizon, as in nonlinear MPC for vehicles among obstacles (Heshmati-Alamdari et al., 2017), with navigation functions that have no local minima, also under connectivity constraints (Kan, Shea and Dixon, 2014), or with receding-horizon CBF control that moves robots onto deadlock-free states (Chandra et al., 2025).

As a first step I added two simple layers to the nominal command. The safety filter is unchanged, so the safety constraints still apply.

- Path guidance: before the mission each robot plans a path around the known obstacles with A* (Hart, Nilsson and Raphael, 1968) on a 0.1 grid, shortened by line-of-sight checks. The nominal command points to the next waypoint instead of straight at the goal.
- Perturbation: if a robot has moved less than 0.05 in the last second and is not at its goal, it turns its command 90° to the right for one second.

Results on the same 100 scenarios (`python deadlock_eval.py 100`):

| Controller | Reached all goals | Collisions | Scenarios with any disconnection | Mean disconnected time |
|---|---|---|---|---|
| Centralized, connectivity CBF, straight to goal (before) | 72 % | 0 | 0 % | 0 % |
| + perturbation | 91 % | 0 | 0 % | 0 % |
| + path guidance | 93 % | 0 | 0 % | 0 % |
| + path guidance and perturbation | 92 % | 0 | 0 % | 0 % |
| Centralized, no connectivity constraint, path guidance and perturbation | 100 % | 0 | 60 % | 18.2 % |
| Distributed, ideal channel, path guidance and perturbation | 91 % | 0 | 22 % | 7.5 % |
| Distributed, event-triggered, 0.15 s delay, 20 % loss, path guidance and perturbation | 96 % | 0 | 42 % | 10.1 % |

Findings:

- Path guidance raised the success rate of the connectivity-aware controller from 72% to 93%, with no collisions and no loss of connectivity. Adding the perturbation on top did not help further.
- Without the connectivity constraint, the guided controller reached the goals in all 100 scenarios. The remaining 7–8 failures with the constraint therefore come from the interaction between keeping the team connected and moving to the goals; I have not yet analysed these cases in detail.
- The guidance also improved the distributed controller (65% to 91% on the ideal channel, 68% to 96% with event-triggered communication), and reduced its disconnected time.
- The planner treats each robot separately and ignores the communication range. Planning paths that keep the team connected, or replacing the reactive layer with MPC, is the next step.

## Run

```
pip install numpy scipy matplotlib pillow
python multi_robot.py      # demo scenario, writes results.txt and demo.gif
python random_eval.py 100  # centralized controller, 100 random scenarios
python comm_sim.py 100     # distributed controller, communication channel
python deadlock_eval.py 100 # path guidance and perturbation
```

## Limitations and next steps

- Deadlocks: path guidance removes most of them, but 7–8% of missions with the connectivity constraint still fail.
- Changing the spanning tree during the mission has no formal safety guarantee at the moment of the change.
- The prediction-error margin is only valid if messages arrive on time; with packet loss it is a heuristic.
- Communication depends only on distance. Obstacles do not block links, and signal strength is not modelled.
- The robots are single integrators. Next steps are unicycle or quadrotor dynamics, a distributed MPC that shares predicted trajectories, and a ROS 2 and Gazebo implementation.
- Formal verification of the safety properties with the PRISM model checker, building on my earlier project `expectation-aware-adaptation`.

## References

Ames, A.D., Xu, X., Grizzle, J.W. and Tabuada, P. (2017) 'Control barrier function based quadratic programs for safety critical systems', *IEEE Transactions on Automatic Control*, 62(8), pp. 3861–3876.

Capelli, B., Fouad, H., Beltrame, G. and Sabattini, L. (2021) 'Decentralized connectivity maintenance with time delays using control barrier functions', in *2021 IEEE International Conference on Robotics and Automation (ICRA)*. Available at: https://arxiv.org/abs/2103.12614.

Chandra, R. et al. (2025) 'Deadlock-free, safe, and decentralized multi-robot navigation in social mini-games via discrete-time control barrier functions', *Autonomous Robots*, 49(2), article 12. doi:10.1007/s10514-025-10194-8.

Grover, J.S., Liu, C. and Sycara, K. (2021) 'Deadlock analysis and resolution for multi-robot systems', in *Proceedings of the 14th International Workshop on the Algorithmic Foundations of Robotics (WAFR)*, pp. 294–312. Available at: https://arxiv.org/abs/1911.09146.

Hart, P.E., Nilsson, N.J. and Raphael, B. (1968) 'A formal basis for the heuristic determination of minimum cost paths', *IEEE Transactions on Systems Science and Cybernetics*, 4(2), pp. 100–107.

Heshmati-Alamdari, S., Karras, G.C., Marantos, P. and Kyriakopoulos, K.J. (2017) 'A robust model predictive control approach for autonomous underwater vehicles operating in a constrained workspace', *arXiv preprint* arXiv:1709.04940.

Kan, Z., Shea, J.M. and Dixon, W.E. (2014) 'Navigation function based decentralized control of a multi-agent system with network connectivity constraints', *arXiv preprint* arXiv:1402.5951.

Prim, R.C. (1957) 'Shortest connection networks and some generalizations', *Bell System Technical Journal*, 36(6), pp. 1389–1401.

Wang, L., Ames, A.D. and Egerstedt, M. (2017) 'Safety barrier certificates for collisions-free multirobot systems', *IEEE Transactions on Robotics*, 33(3), pp. 661–674.
