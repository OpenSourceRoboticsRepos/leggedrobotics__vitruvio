---
venue: RAL
year: 2020
repo: leggedrobotics__vitruvio
url: https://github.com/leggedrobotics/vitruvio
commit: 866a8a9
paper: "Vitruvio: An Open-Source Leg Design Optimization Toolbox for Walking Robots"
languages: MATLAB
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/demo/run_demo.m, docker/demo/summarize.m, docker/demo/test_rnea.m, docker/demo/ifelse_.m, docker/demo/tf_.m, docker/octave_compat/+robotics/{RigidBodyTree,RigidBody,Joint}.m, docker/octave_compat/{ga,optimoptions,gacreationuniform,mutationadaptfeasible,gaplotbestindiv,quat2rotm,rotm2eul,string,table,vitruvio_table_,cross}.m
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: bundled (data/importedMotionData/ANYmalBear_fastTrot.mat, TOWR trot trajectory)
demo: "upstream main.m evaluated in Octave on the ANYmal fast trot: IK, joint speed/torque/power/energy for 4 legs, then GA link-length optimization of leg LF (pop 10 x 10 generations, the main.m defaults, cost = summed joint torque)"
run_command: docker build --progress=plain -t osrr/leggedrobotics__vitruvio:demo . && docker run --rm --name osrr_vitruvio osrr/leggedrobotics__vitruvio:demo
result: success
result_detail: "ANYmal trot nominal LF peak torque HAA/HFE/KFE 8.6/49.7/42.4 Nm, E_mech 0.22/44.9/5.7 J/cycle; GA optimized LF thigh/shank 0.25/0.33 -> 0.245/0.297 m, penalty 0.916 (-8.4% summed joint torque, paper: 5-10%); RNEA port matches closed form to 2e-15; RESULT: PASS"
fixes: Octave ports of Robotics System Toolbox (RigidBodyTree/RigidBody/Joint + RNEA inverseDynamics, quat2rotm, rotm2eul) and Global Optimization Toolbox (ga, optimoptions); print-only string/table stand-ins; fast exact cross() (Octave m-file was 40% of runtime); headless driver that regexprep-toggles main.m
image_size: 4.29 GB (base image; repo layer < 10 MB)
build_minutes: 1
work_minutes: 50
date: "2026-12-06"
---

## Summary

Vitruvio is a MATLAB toolbox (Chadwick et al., ETH RSL). It takes a TOWR trajectory (CoM pose, end-effector
positions and contact forces) and tracks it with a serial leg model. From this it computes joint angles,
speeds, torques, power, energy and cost of transport. A genetic algorithm can then optimize leg design
parameters such as link lengths, gear ratios and parallel springs. MATLAB is not available, so the code runs
unmodified in GNU Octave 9.4. The few toolbox functions it calls are replaced by small Octave ports in
`docker/octave_compat/`.

The bundled ANYmal fast-trot example runs end-to-end in Docker, CPU only and single-threaded. It covers the
nominal analysis of all 4 legs and the GA link-length optimization of the LF leg with the `main.m` defaults.
The optimizer finds a shorter shank and a slightly shorter thigh, which cuts the summed joint torque cost by
8.4%. That is in the 5-10% range the paper reports for ANYmal link-length optimization. Two identical runs
gave bit-identical results (seeded).

## Repository

- `main.m` holds the toggles and calls `scripts/simulateSelectedTasks.m`, which calls
  `scripts/runDataExtractionAndOptScripts.m` (the pipeline) and then the plotting and visualization code.
- Inverse kinematics is the authors' own numeric code (`inverseKinematics.m`, `jointToPosJac.m`), as are the
  stance torques (J^T F plus component weights).
- Swing torques use the Robotics System Toolbox `robotics.RigidBodyTree` + `inverseDynamics`
  (`buildRobotRigidBodyModel.m`, `getSwingJointTorques.m`).
- The optimization uses `ga`/`optimoptions` (`evolveOptimalLeg.m`). Each candidate is scored by
  `computePenalty.m`, which re-simulates the leg and normalizes the cost so that the nominal design scores 1.
- Toolbox calls in use: `robotics.RigidBodyTree/RigidBody/Joint`, `setFixedTransform`, `addBody`,
  `inverseDynamics`, `show` (visualization, off by default), `quat2rotm`, `rotm2eul('ZYX')`, `ga`,
  `optimoptions`. MATLAB-core `string`/`table` are used only by `tabulateResults` for printing.
- Data: 3 bundled `.mat` trajectories (ANYmalBear_fastTrot, mini_pronk, hopper_hop), all MATLAB v5 format, so
  Octave `load` reads them.

## Steps

1. Read the README, `main.m` and the pipeline, and grepped for toolbox calls (list above). Everything else is
   plain MATLAB that Octave can run. No neural networks.
2. Wrote the Octave compatibility layer (`docker/octave_compat/`), on the path ahead of `scripts/`:
   - `+robotics/RigidBodyTree.m`, `RigidBody.m`, `Joint.m`: handle classdefs with MATLAB semantics.
     - Revolute joints rotate about local z.
     - `JointToParentTransform` is set by `setFixedTransform`.
     - A new body gets a default fixed joint.
     - `Inertia = [Ixx Iyy Izz Iyz Ixz Ixy]` is about the body frame and `CenterOfMass` is in the body frame.
     - `addBody` stores a copy.
     - `inverseDynamics(robot,q,qd,qdd)` is a recursive Newton-Euler implementation (fixed base,
       `robot.Gravity`) that returns row torques for the non-fixed joints.
     - `show` draws a stick figure.
   - `quat2rotm` ([w x y z]) and `rotm2eul` (ZYX, 3x3xN).
   - `ga.m`, a bound-constrained GA following MATLAB's defaults as Vitruvio configures them:
     - creation: uniform in [lb, ub] (`gacreationuniform`)
     - scaling: rank 1/sqrt(rank)
     - selection: stochastic universal sampling
     - elites: ceil(0.05·P)
     - crossover: fraction 0.8, intermediate crossover (MATLAB's default with bounds)
     - mutation: adaptive Gaussian steps clipped to the bounds, standing in for `mutationadaptfeasible`
     - stops at MaxGenerations or after 50 stall generations
     - runs serially (`UseParallel` ignored)
   - `optimoptions.m` (struct), plus placeholder `gacreationuniform`/`mutationadaptfeasible`/`gaplotbestindiv`
     so that the `@` handles resolve.
   - `string.m`/`table.m`/`vitruvio_table_.m`: print-only stand-ins so `tabulateResults` prints its tables.
3. Wrote `docker/demo/run_demo.m`. It reads the upstream `main.m`, removes `clear all`/`close all`/`clc` and
   switches toggles with `regexprep`: plots off; optimization, population, generations and data set taken from
   env vars. It then `eval`s the result, so no upstream file is edited.
4. First nominal run with no optimization (Octave 9.4, plain image): it worked on the first try in 52 s. The
   only cosmetic problems were noisy `T = table(...)` struct dumps (fixed with a display-only classdef) and a
   gnuplot toolkit warning (removed).
5. First GA run: generation 0 (10 evaluations) took about 4 min. The profiler showed Octave's m-file `cross()`
   taking 40% of the time (420k calls from the upstream `jointToPosJac`) and `jointToPosJac` another 28%.
   - Added a fast `cross.m` that gives exactly the same results (checked: 0 difference on vectors, matrices and
     the dim argument).
   - Each GA generation then took about 1-1.5 min.
6. Added `docker/demo/test_rnea.m`. It compares the RigidBodyTree port with the closed-form dynamics of a planar
   2-link arm with a point mass on a fixed joint, over 20 random states. Max error 1.78e-15 Nm.
7. Added `docker/demo/summarize.m`, which prints `[demo]` lines and `RESULT: PASS|FAIL`. PASS means finite,
   nonzero joint torques on all legs and, when optimizing, a best normalized penalty below 1.
8. `Dockerfile`: `FROM gnuoctave/octave:9.4.0`, `COPY` of the repo, single-threaded BLAS, CMD runs the demo.
   Build took 1 s, as it is only the COPY layer.
9. Full GA run with the mounted repo, then the same run from the built image: identical output both times.
   - Mounted repo: 16.6 min wall time, host load average 6-8 on 16 cores.
   - Built image: 16.0 min wall time, load 3.3-4.5.

## Result

`docker run --rm --name osrr_vitruvio osrr/leggedrobotics__vitruvio:demo` took 16.0 min wall time with
single-threaded Octave (host load average 3.7-4.5 / 16 cores, uptime at 11:33-11:49):

```
[test] RNEA port vs closed-form 2-link dynamics: max |error| = 1.78e-15 Nm -> OK
[demo] dataset=ANYmalBear_fastTrot optimize=1 pop=10 gen=10 seed=1
    0           10         0.947715        4.96624       0
    ...
   10          110         0.915881        2.92108       2
[demo] simulation wall time: 959.8 s
[demo] ===== ANYmalBear fastTrot : nominal leg (joints HAA HFE KFE) =====
[demo] LF  links [m] [0.112 0.25 0.33] | max |tau| [Nm] [8.634 49.7 42.4] | max qdot [rad/s] [0.5534 7.864 9.802] | max P [W] [0.5343 114.3 28.41] | E_mech [J/cycle] [0.2178 44.88 5.691]
[demo] RF  links [m] [0.112 0.25 0.33] | max |tau| [Nm] [8.65 48.83 42.62] | max qdot [rad/s] [0.556 7.917 9.821] | max P [W] [0.6249 113.4 28.13] | E_mech [J/cycle] [0.3107 43.5 6.924]
[demo] LH  links [m] [0.112 0.25 0.33] | max |tau| [Nm] [9.006 47.19 42.14] | max qdot [rad/s] [0.5446 7.919 10.01] | max P [W] [0.4995 140.3 41.95] | E_mech [J/cycle] [0.2413 23.61 27.23]
[demo] RH  links [m] [0.112 0.25 0.33] | max |tau| [Nm] [8.738 47.69 43.02] | max qdot [rad/s] [0.5434 8.019 10.13] | max P [W] [0.7683 142.1 45.47] | E_mech [J/cycle] [0.2681 19.1 27.93]
[demo] mechanical cost of transport (nominal): 0.4557          (sum over legs; ~0.116 per leg)
[demo] ===== GA-optimized leg LF =====
[demo] LF  links nominal [0.112 0.25 0.33] -> optimized [0.112 0.2452 0.2971] [m]
[demo] LF  max |tau| [Nm] [8.634 49.7 42.4] -> [8.599 52.81 36.72]
[demo] LF  max P [W] [0.5343 114.3 28.41] -> [0.5748 111.4 31.26]
[demo] LF  E_mech [J/cycle] [0.2178 44.88 5.691] -> [0.2257 45.25 6.423]
[demo] LF  sum|tau| (penalty term totalTorque): 12968.1 -> 11877.2 Nm*samples (-8.4 %)
[demo] LF  best normalized penalty: 0.9159 (<1 = better than nominal)
[demo] RESULT: PASS
```

The nominal-only run (`-e VITRUVIO_OPTIMIZE=0`) takes about 50 s.

**Comparison with the paper.** I could not get the full paper text: IEEE Xplore is paywalled and the
papercept/ETH links failed. The abstract-level claims from secondary sources are:
- Vitruvio's cumulative joint torque and mechanical energy are within 8% of measured ANYmal trotting data.
  This cannot be checked here: the measured hardware data are not in the repository.
- Optimizing ANYmal's link lengths gives 5-10% reductions in joint torque, mechanical energy and mechanical
  cost of transport.

The replicated GA run uses the repository's default setup: cost = total joint torque only, thigh/shank within
±20%, pop 10 x 10 generations. It reduces the cost by 8.4%, which is consistent with the paper's torque
result. Energy and CoT do not improve here (E_mech +2%, CoT 0.1158 -> 0.1185) because they are not in the
default cost function. The nominal values are physically plausible for a 38.8 kg ANYmal:
- HFE/KFE peak torques are 42-50 Nm, around the ANYdrive limit of roughly 40 Nm continuous.
- Peak joint speed is about 10 rad/s.
- HFE peak power is 110-140 W.

**Do the substitutions preserve the paper's method?**
- Kinematics, stance torques, energy, metrics and the penalty function are the authors' own code, run
  unmodified.
- The RigidBodyTree port is a standard RNEA that reproduces MATLAB's conventions (verified against analytic
  dynamics). Swing torques should therefore match MATLAB up to round-off, assuming the conventions are read
  correctly; I did not compare against MATLAB output.
- `ga` is a re-implementation of MATLAB's default GA operators, not the identical code. With pop 10 x 10
  generations any GA is stochastic, and the exact optimum differs from a MATLAB run, as it also would between
  MATLAB runs with different seeds. The method (bounded GA over link lengths with the normalized penalty) is
  preserved.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/leggedrobotics__vitruvio.git
cd leggedrobotics__vitruvio
docker build --progress=plain -t osrr/leggedrobotics__vitruvio:demo .
docker run --rm --name osrr_vitruvio osrr/leggedrobotics__vitruvio:demo                              # ~16 min CPU
docker run --rm --name osrr_vitruvio -e VITRUVIO_OPTIMIZE=0 osrr/leggedrobotics__vitruvio:demo       # ~1 min
docker run --rm --name osrr_vitruvio -e VITRUVIO_POP=30 -e VITRUVIO_GEN=20 -e VITRUVIO_SEED=2 osrr/leggedrobotics__vitruvio:demo
```

Logs are in `/data/ecervera/replication_scratch/leggedrobotics__vitruvio/`: `build.log`, `nominal1.log`,
`opt2.log`, `final.log`.

## Limitations / notes

- The paper's hardware validation (measured ANYmal torque/energy) cannot be reproduced because the data are not
  released. Only the simulation and optimization pipeline is replicated.
- The GA is an Octave re-implementation, serial with no `UseParallel`. `mutationadaptfeasible` is approximated
  by adaptive Gaussian mutation within the bounds. Linear/nonlinear constraints and integer variables are not
  supported (Vitruvio uses none).
- Plots and the 3D robot visualization (`show`, `export_fig` to PDF) are switched off in the demo.
  `VITRUVIO_PLOTS=1` runs the joint-data plotting code with invisible figures that are not saved.
- Only the ANYmal data set was run. `mini_pronk`/`hopper_hop` can be selected with `VITRUVIO_DATASET` but were
  not tested (hopper needs `legCount=1`, which the driver sets).
- Base image `gnuoctave/octave:9.4.0` (4.29 GB) was already present on the host. A smaller
  `ubuntu:24.04 + apt octave` base would likely work too.
- GPU not used or needed (the host GPU was down; everything ran on CPU).
