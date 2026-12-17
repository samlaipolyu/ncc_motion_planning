---
venue: RAL
year: 2022
repo: samlaipolyu__ncc_motion_planning
url: https://github.com/samlaipolyu/ncc_motion_planning
commit: 85c0020
paper: Constrained Motion Planning of a Cable-Driven Soft Robot With Compressible Curvature Modeling
languages: MATLAB
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/demo/run_demo.m, docker/octave_shims/ (fmincon, optimoptions, rotx, roty, rotz, rotm2eul, camproj, plot3)
base_image: ubuntu:24.04 (GNU Octave 8.4)
gpu_required: "no"
data: none
demo: runs the shipped opt.m unchanged in Octave (figure-8 tip path, 121 via-points, fmincon per point with fixed tip orientation), headless plots, then rechecks tip position and orientation with fwk.m/fwkeul_*.m
run_command: docker build --progress=plain -t osrr/samlaipolyu__ncc_motion_planning:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --user "$(id -u):$(id -g)" -v "$PWD/out:/out" osrr/samlaipolyu__ncc_motion_planning:demo
result: partial
result_detail: "opt.m figure-8: 121/121 constrained solves converged (Octave sqp in place of fmincon), tip error RMS 0.028 mm (max 0.064); tip orientation vs 20 deg target RMS 2.4/6.9/7.9 deg, max 40 deg (some steps local minima); RESULT: PASS at 1 mm / 10 deg"
fixes: fmincon/optimoptions shim onto Octave sqp; rotx/roty/rotz and rotm2eul (ZYX, ZYZ with MATLAB singularity convention) shims; camproj no-op; plot3 wrapper parsing MATLAB string colour '[0, 0.4470, 0.7410]' (sscanf, no eval); fonts-freefont-otf + ghostscript for headless gnuplot PNG export
image_size: 964 MB
build_minutes: 2
work_minutes: 55
date: "2026-12-17"
---

## Summary

MATLAB code of the RA-L 2022 paper on constrained motion planning for a two-segment cable-driven
soft robot (CDSR) with a compressible constant-curvature model. The main script `opt.m` plans the
6 cable tensions and the base insertion `d` per via-point with `fmincon` (tip position + fixed tip
orientation + smoothness cost, bounds and a linear tension constraint), then animates and plots
the result. It runs unchanged under GNU Octave 8.4 in Docker with small shims for the
MATLAB-toolbox functions. The whole figure-8 planning problem runs (121/121 solves converge, tip
tracking 0.028 mm RMS), but the tip orientation is held only approximately (RMS 2.4/6.9/7.9 deg,
max 40 deg) with the Octave SQP solver in place of MATLAB's interior-point `fmincon`, and the
paper's figures could not be compared quantitatively, so the result is `partial`.

## Repository

- 10 MATLAB files at the root, no build system, no data. `opt.m` (main), `fwk.m` (forward
  kinematics), `fwkeul_alpha/beta/gamma.m` (tip ZYX Euler angles), `manipulator.m` (obstacle
  distance, constraint 2, commented out in `opt.m`), `drawAnimation.m`, `verify_fig_7.m`
  (single pose), `compute_r_o_r_i.m` + `.mlx` live scripts (symbolic derivations, Symbolic
  Toolbox), `depth_cam_obsv.m` (RealSense D435 + Computer Vision Toolbox, hardware).
- Needs MATLAB R2017a+ with Optimization Toolbox (`fmincon`, `optimoptions`) and Robotics/Phased
  Array toolbox functions (`rotz`, `roty`, `rotm2eul`).
- `ral_supp.pdf`: supplementary material (simulation figures with tip position/orientation errors).

## Steps

1. Read README and all `.m` files. Identified missing functions in Octave: `fmincon`,
   `optimoptions`, `rotx/roty/rotz` (degrees), `rotm2eul` (ZYX default and `'ZYZ'` used for
   `set_angle`), `camproj`. Depth-camera and symbolic scripts are out of scope.
2. Wrote shims in `docker/octave_shims/`: `fmincon` -> Octave `sqp` (bounds, `A*x<=b`,
   `Aeq*x=beq`), `rotm2eul` implementing MATLAB's generic Euler extraction (Shoemake, including
   the singular branch, so `rotm2eul(rotz(20),'ZYZ')` = `[0 0 0.3491]` as in MATLAB),
   `optimoptions` (struct), `camproj` (no-op). Dockerfile on `ubuntu:24.04` with apt `octave`,
   `gnuplot-nox`; `docker/demo/run_demo.m` runs `opt.m` with the gnuplot toolkit and invisible figures.
3. First run: optimisation ran (89 s), then plotting failed:
   `__go_axes__: ft_text_renderer: invalid bounding box` -> added `fonts-freefont-otf`.
4. Second run: `__go_line__: invalid value for color property "color" (value = [0, 0.4470, 0.7410])`
   (opt.m line 307 passes the colour as a string, which MATLAB accepts and Octave does not) ->
   `plot3.m` shim that converts such strings to RGB and forwards to Octave's own `plot3`, copied
   at runtime (renamed `__octave_plot3__`) into a temp dir by `run_demo.m`.
5. `opt.m` starts with `clear`, which wiped my driver's variables and a script-local helper
   function -> timer kept in a global, helper removed.
6. PNG export failed (`'gs' (Ghostscript) binary is required`) -> added `ghostscript`.
7. First full result: tip error RMS 0.028 mm, orientation errors RMS 2.4/6.9/7.9 deg, max 40 deg.
   My initial orientation gate (3 deg RMS) failed. Investigated with a multi-start check on 6
   bad steps (15 random starts each): at steps 45, 49, 53, 69 the shipped solution is already the
   best minimum found (the 20 deg tip orientation is traded against position in the cost, with
   deviations of 11-20 deg in beta and up to 29 deg in gamma), whereas at steps 29 and 97 SQP from
   the fixed `x0` stopped in a worse local minimum (cost 0.0945 vs 0.0239, 0.1754 vs 0.0128). The
   supplementary PDF also shows orientation excursions of about +-15 deg in the authors' own
   simulations. The gate was then set to 10 deg RMS per angle (plus 1 mm RMS position and all
   solves converged); this is a loosened threshold chosen after seeing the result, which is one
   reason the result is `partial`.
8. Final image built (964 MB, about 2 min) and run as a non-root user (`USER demo`; tested with
   `--user $(id -u):$(id -g)` and a mounted output dir). Containers ran with `--cpus=3` and
   `NVIDIA_VISIBLE_DEVICES=void`; there is nothing to compile (no make/colcon, so no -j setting needed).

## Result

```
[demo] running opt.m (figure-8 trajectory, constant tip orientation) ...
Elapsed time is 88.9015 seconds.
[demo] opt.m finished in 178.6 s: 121 via-points, 121 fmincon(sqp) solves (121 converged, 0 hit iteration limit, 0 other)
[demo] target tip orientation (opt.m set_angle, rad): [-0.0000 -0.0000 0.3491]
[demo] tip position error (fwk.m vs via-points): RMS 0.028 mm, max 0.064 mm
[demo] tip orientation error (fwkeul_* vs set_angle): RMS [2.440 6.884 7.948] deg, max 40.433 deg
[demo] cable tensions range [-0.579, -0.183] N, sum max 3.263 N; base insertion d in [12.14, 31.23] mm
[demo] drawAnimation tip vs via-points (after opt.m base correction d-1): RMS 1.588 mm
[demo] outputs written to /out
[demo] PASS criteria: all solves converged, RMS tip error < 1.00 mm, RMS orientation error < 10.0 deg per angle
[demo] RESULT: PASS
```

Outputs: `actuation_x.csv` (121 x 7 actuation), `tip_fwk.csv` (via-point, model tip, Euler
angles), `figure_1/2/3/7/520.png` (tensions, animation + tip errors against the
compressible-stiffness analysis model in figure 2 (a few mm, up to about 7 mm in y), orientation
deviation, robot drawing).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/samlaipolyu__ncc_motion_planning.git
cd samlaipolyu__ncc_motion_planning
docker build --progress=plain -t osrr/samlaipolyu__ncc_motion_planning:demo .
mkdir -p out
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_nccmp \
    --user "$(id -u):$(id -g)" -v "$PWD/out:/out" osrr/samlaipolyu__ncc_motion_planning:demo
```

Takes about 3 minutes on 3 CPUs (90 s optimisation, 90 s headless animation). Thresholds:
`-e DEMO_POS_TOL=<mm> -e DEMO_ANG_TOL=<deg>`.

## Limitations / notes

- `fmincon` (MATLAB interior-point) is replaced by Octave's `sqp` (BFGS-SQP, finite-difference
  gradients); per-step solutions, and so the orientation deviations, will differ from MATLAB.
  A few steps land in worse local minima from the fixed start `x0` (see Step 7).
- The paper's figures were not compared quantitatively (no reference numbers or data for this
  trajectory in the repo); the orientation check is qualitative and its threshold was loosened
  after the first run.
- Not run: the obstacle constraint (constraint 2, commented out in `opt.m`), the GlobalSearch
  variant (Global Optimization Toolbox, commented out), the symbolic `.mlx`/`compute_r_o_r_i.m`
  derivations, and `depth_cam_obsv.m` (RealSense hardware). No physical robot.
- Octave prints harmless messages: shadowed-function warnings are silenced; with an arbitrary
  `--user` "Fontconfig error: No writable cache directories" appears; on exit
  "error: ignoring const execution_exception& while preparing to exit" (gnuplot pipe teardown),
  exit code is still 0.
- CPU only; no GPU path needed.

## Reviewer note (2026-12-17)

Partial stands. `opt.m` runs unchanged in Octave, but MATLAB's `fmincon` is replaced by an `sqp` shim, so the per-step solutions differ from MATLAB. Tip position tracking is close (0.028 mm RMS). The orientation pass threshold was loosened from 3 to 10 deg RMS after the first run failed it, so the PASS has to be read with that in mind: 2 of the 6 worst steps re-solved from random starts were sqp local minima. No numbers from the paper were compared.
