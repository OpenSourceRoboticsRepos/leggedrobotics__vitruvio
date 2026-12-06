# Vitruvio (RA-L 2020) leg design analysis / GA optimization toolbox -- MATLAB code
# run headless with GNU Octave 9.4 (no MATLAB licence needed).
#
# The MATLAB toolboxes the code needs are replaced by small Octave ports in
# docker/octave_compat/ (added to the path before the upstream scripts):
#   Robotics System Toolbox  : robotics.RigidBodyTree / RigidBody / Joint (addBody,
#                              setFixedTransform, inverseDynamics = recursive Newton-Euler),
#                              quat2rotm, rotm2eul('ZYX')
#   Global Optimization Tbx  : ga + optimoptions (bound-constrained GA with MATLAB's defaults)
#   MATLAB core              : string / table (only used for printing the result tables)
#   performance only         : cross (fast exact replacement of Octave's slow m-file)
# The upstream main.m is read and evaluated with a few toggles switched via regexprep
# (plots off, optimization on/off, population/generations) by docker/demo/run_demo.m.
#
# Build:  docker build --progress=plain -t osrr/leggedrobotics__vitruvio:demo .
# Demo (ANYmal fast trot: joint torque/speed/power/energy for 4 legs + GA link-length
#       optimization of leg LF, population 10 x 10 generations as in main.m; ~20-30 min CPU):
#         docker run --rm --name osrr_vitruvio osrr/leggedrobotics__vitruvio:demo
# Nominal analysis only (~1 min):
#         docker run --rm --name osrr_vitruvio -e VITRUVIO_OPTIMIZE=0 osrr/leggedrobotics__vitruvio:demo
# Other options (env): VITRUVIO_DATASET=ANYmalBear_fastTrot|mini_pronk|hopper_hop,
#         VITRUVIO_POP, VITRUVIO_GEN, VITRUVIO_SEED (default 1)
# Interactive:  docker run --rm -it osrr/leggedrobotics__vitruvio:demo octave-cli
FROM gnuoctave/octave:9.4.0

ENV OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VITRUVIO_ROOT=/vitruvio
COPY . /vitruvio
WORKDIR /vitruvio
CMD ["octave-cli", "--no-gui", "--eval", "addpath('/vitruvio/docker/demo'); run_demo"]
