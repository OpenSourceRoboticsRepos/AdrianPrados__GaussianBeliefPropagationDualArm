# CLAUDE.md

## What this is
Code for "Coordination of Learned Decoupled Dual-Arm Tasks through Gaussian Belief Propagation"
(Prados, Espinoza, Moreno, Barber, IROS 2025). Each arm follows its own reference path (in the paper
learned with TP-GMM from kinesthetic demonstrations; the LfD code lives in a separate repository and is
NOT included here). The end-effector of each arm is an "agent" with a short-horizon factor graph
(12 variable nodes of state x,y,z,vx,vy,vz); agents exchange messages via Gaussian Belief Propagation
(GBP) to avoid each other and obstacles while tracking the reference path.

## Layout
- `factor_graphs/` — generic Gaussian factor graph: `gaussian.py` (information form, product,
  marginalisation), `graph.py`, `factor_graph.py` (`VNode`, `FNode`, `FactorGraph.loopy_propagate`).
- `motionGBP/` — motion-planning factors: `agent.py`/`nodes.py`/`obstacle.py` (2D), `agent3D.py`/
  `nodes3D.py`/`obstacle3D.py` (3D). Factors: start/target priors, `DynaFNode` (constant velocity),
  `ObstacleFNode` (sphere/circle obstacle map), `DistFNode` (inter-agent distance, linked through
  `RemoteVNode`s). `Env.step_plan(iters=12)` = GBP message passing; `Env.step_move()` = state machine
  (1 follow path, 3 avoid, 2 recover to a path point).
- `test_factorgraph.py` — tiny 2D/3D factor graph examples (exact on a tree).
- `test_motion2D.py` (pygame) / `test_motion3D.py` (matplotlib) — one agent following a Bezier path
  around a circular/spherical obstacle (the second agent is commented out upstream).
- `2armsBullet.py` — two opposing KUKA IIWA (pybullet_data) with crossing Bezier paths, a fixed sphere
  obstacle and the other arm's link spheres as dynamic obstacles; EE tracked with PyBullet IK.
- `AdamGBP.py` + `Adam_sim/` — ADAM robot (2x UR3) beta simulator with LfD paths `data/Cubos1*.csv`;
  hard-coded absolute paths (`/home/adrian/...`), README marks the simulator as beta.
- `Adam_sim/paquetes_simulacion/` — vendored ROS 1 packages (not needed for the Python demos).

All upstream scripts are interactive and loop forever (`while True`), GUI only.

## Run (upstream)
`conda create -n GBPDualArm python=3.10.16`; pip numpy scipy pandas matplotlib pygame pybullet;
`python 2armsBullet.py` etc. from the repo root (needs Python >= 3.10 for `itertools.pairwise`).

## Docker (replication)
- `Dockerfile` (python:3.10-slim, CPU only), `.dockerignore`, `docker/run_demo.sh`,
  `docker/run_headless.py`.
- `docker/run_headless.py <part>` runs the upstream scripts unchanged via `runpy` with monkeypatches:
  `p.GUI -> p.DIRECT`, `time.sleep` no-op, SDL dummy driver, matplotlib Agg; wraps `Env.step_plan`
  (timing) and `Env.step_move` (metrics + stop condition raising `StopDemo`).
  Parts: `factorgraph`, `motion2d`, `motion3d`, `arms`.
- Build: `docker build --progress=plain -t osrr/adrianprados__gaussianbeliefpropagationdualarm:demo .`
- Run: `docker run --rm --name osrr_gbpdual osrr/adrianprados__gaussianbeliefpropagationdualarm:demo`
  -> prints per-part metrics and `[demo] RESULT: PASS|FAIL`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/adrianprados__gaussianbeliefpropagationdualarm:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/adrianprados__gaussianbeliefpropagationdualarm:demo osrr/adrianprados__gaussianbeliefpropagationdualarm:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
