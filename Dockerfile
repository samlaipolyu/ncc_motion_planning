# Replication image for "Constrained Motion Planning of a Cable-Driven Soft Robot With
# Compressible Curvature Modeling" (Lai et al., RA-L 2022).
# The upstream code is MATLAB (opt.m + fwk/fwkeul_*/drawAnimation, Optimization Toolbox fmincon,
# Robotics Toolbox rotz/roty/rotm2eul). Here it runs UNCHANGED under GNU Octave; the missing
# toolbox functions are supplied by open shims in docker/octave_shims
# (fmincon -> Octave sqp, rotx/roty/rotz, rotm2eul ZYX/ZYZ, optimoptions, camproj no-op).
#
# Build:  docker build --progress=plain -t osrr/samlaipolyu__ncc_motion_planning:demo .
# Run:    docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_nccmp \
#             --user "$(id -u):$(id -g)" -v "$PWD/out:/out" osrr/samlaipolyu__ncc_motion_planning:demo
#   -> runs opt.m as shipped (figure-8 tip trajectory, 121 via-points, constant tip orientation
#      set by `var = 20` deg), headless: the per-step constrained optimisation of the 6 cable
#      tensions + base insertion, the drawAnimation pass and the analysis/orientation plots.
#      Then prints tip-tracking and orientation errors and "[demo] RESULT: PASS|FAIL".
#      Figures (PNG) and the solution (CSV) are written to $DEMO_OUT (default /out, else a temp dir).
# Env: DEMO_OUT [/out]   output directory
#      DEMO_POS_TOL [1.0]  max allowed RMS tip-position error in mm for PASS
#      DEMO_ANG_TOL [10.0] max allowed RMS tip-orientation error (each Euler angle, deg) for PASS
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        octave gnuplot-nox fonts-freefont-otf fonts-dejavu-core ghostscript ca-certificates \
    && rm -rf /var/lib/apt/lists/*
ENV OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
COPY . /opt/ncc
RUN useradd -m -s /bin/bash demo && \
    mkdir -p /out && chown demo /out
WORKDIR /opt/ncc
USER demo
CMD ["octave-cli", "--no-gui", "--norc", "/opt/ncc/docker/demo/run_demo.m"]
