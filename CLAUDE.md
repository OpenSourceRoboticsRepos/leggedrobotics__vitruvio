# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Vitruvio (Chadwick et al., RA-L 2020) is a MATLAB toolbox for early-stage leg design of walking robots. It takes a TOWR-generated motion (CoM pose, end-effector positions and contact forces over time, stored as `.mat` in `data/importedMotionData/`), tracks the end-effector trajectories with a serial leg model, and computes joint angles, speeds, torques, power, energy, cost of transport, etc. Optionally a genetic algorithm (`ga`) optimizes leg design parameters (link lengths, transmission ratios, parallel spring constants) to minimize a weighted cost function.

Upstream requires MATLAB + Robotics System Toolbox + Global Optimization Toolbox (+ Parallel Computing Toolbox). This replication runs it on GNU Octave 9.4 with small ports of the toolbox pieces (see Docker section).

## Running (upstream, MATLAB)

Add the repo with subfolders to the path, edit toggles in `main.m`, run `main.m`. Results end up in the workspace struct `results.<robotClass>.<task>(optimizationNumber)`.

## Architecture

- `main.m` — a script of toggles (leg/link count, actuators, transmissions, springs, plots, data set selection, optimization weights and bounds); ends by running `scripts/simulateSelectedTasks.m`.
- `scripts/simulateSelectedTasks.m` — loops over selected data sets, calls `runDataExtractionAndOptScripts` then `generatePlots` and `runVisualizationScripts`.
- `scripts/runDataExtractionAndOptScripts.m` — the pipeline for one data set:
  1. `trajectory extraction/` — hip-relative EE motion (`getRelativeMotionEEHips`, uses `quat2rotm`), liftoff/touchdown, cyclic averaging or full motion (`rotm2eul`), point interpolation.
  2. `robot and actuator properties/` — `getRobotProperties` (per robot class: link lengths, densities, hip positions; ANYmal = `ANYmalBear`), `getActuatorProperties` (ANYdrive, Neo, ...), transmissions.
  3. `joint space operations/` — custom numeric IK (`inverseKinematics`, `jointToPosJac`), finite-difference velocities, stance torques by J^T F plus component weights (`getStanceJointTorques`), swing torques by `inverseDynamics` of a `robotics.RigidBodyTree` (`buildRobotRigidBodyModel`, `getSwingJointTorques`), springs, transmission, electrical power.
  4. `meta parameter computation/` — max joint states, energy per cycle, CoT, power quality.
  5. `optimization/` — `evolveAndVisualizeOptimalLeg` -> `evolveOptimalLeg` (`ga` with `optimoptions`) -> `computePenalty` (re-simulates the leg for each candidate; penalty normalized so that the nominal design = 1).
- `scripts/plotting/` — plots and `tabulateResults` (MATLAB `string`/`table`), `export_fig` (third-party).
- `scripts/visualization/` — `show()` of the rigid body tree.

Toolbox calls used by the code: `robotics.RigidBodyTree/RigidBody/Joint`, `setFixedTransform`, `addBody`, `inverseDynamics`, `show`, `quat2rotm`, `rotm2eul`, `ga`, `optimoptions` (+ `@gacreationuniform`, `@mutationadaptfeasible`, `@gaplotbestindiv`).

## Docker (replication)

Files added (upstream files untouched): `Dockerfile`, `.dockerignore`, `docker/octave_compat/`, `docker/demo/`.

```bash
docker build --progress=plain -t osrr/leggedrobotics__vitruvio:demo .
docker run --rm --name osrr_vitruvio osrr/leggedrobotics__vitruvio:demo                          # ANYmal trot + GA (LF leg)
docker run --rm --name osrr_vitruvio -e VITRUVIO_OPTIMIZE=0 osrr/leggedrobotics__vitruvio:demo   # nominal analysis only
```

- `docker/demo/run_demo.m` reads upstream `main.m`, switches toggles with `regexprep` (plots off; `runOptimization`, population, generations, data set from env vars `VITRUVIO_OPTIMIZE`, `VITRUVIO_POP`, `VITRUVIO_GEN`, `VITRUVIO_DATASET`; `VITRUVIO_SEED`), `eval`s it, then `summarize.m` prints `[demo] ...` lines and `[demo] RESULT: PASS|FAIL` (PASS = finite nonzero torques for all legs and, if optimizing, best penalty < 1).
- `docker/demo/test_rnea.m` checks the RigidBodyTree port against closed-form 2-link dynamics (runs first in the demo).
- `docker/octave_compat/` (on the path before `scripts/`):
  - `+robotics/RigidBodyTree.m`, `RigidBody.m`, `Joint.m` — MATLAB semantics: revolute about local z, `Inertia=[Ixx Iyy Izz Iyz Ixz Ixy]` about the body frame, `CenterOfMass` in body frame, bodies get a default fixed joint; `inverseDynamics` is a recursive Newton-Euler with `Gravity`; `show` is a stick plot.
  - `quat2rotm.m`, `rotm2eul.m` (ZYX only).
  - `ga.m`, `optimoptions.m` (+ placeholder `gacreationuniform`, `mutationadaptfeasible`, `gaplotbestindiv`): uniform creation in bounds, rank scaling, stochastic-uniform selection, `ceil(0.05P)` elites, crossover fraction 0.8 with intermediate crossover, adaptive Gaussian mutation clipped to bounds; serial (no `UseParallel`).
  - `string.m`, `table.m`, `vitruvio_table_.m` — print-only stand-ins for `tabulateResults`.
  - `cross.m` — fast exact `cross` (Octave's m-file version took ~40% of run time).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/leggedrobotics__vitruvio:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/leggedrobotics__vitruvio:demo osrr/leggedrobotics__vitruvio:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
