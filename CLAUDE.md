# CLAUDE.md

## What this is

Visibility-based Marching (VBM), Ibrahim et al., "Exact Wavefront Propagation for
Globally Optimal One-to-All Path Planning on 2D Cartesian Grids", IEEE RA-L 2024.
VBM propagates a wavefront over an occupancy grid using exact (Euclidean or other
Minkowski) distances from "light sources" (the start cells plus pivots created at
obstacle corners), instead of an Eikonal discretisation as in fast marching. It
yields one-to-all distance fields and globally optimal any-angle paths (follow the
`cameFrom` chain of light sources). Also included: V* (greedy VBM), A*, and an
ESDF computation (`computeDistanceFunction`).

## Build

```sh
sudo apt install cmake g++ libsfml-dev      # SFML only used to write PNGs
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j3                      # binary ./vbm is put in the repo root
ctest --test-dir build --output-on-failure   # visibility-cache unit tests
```

## Run

`./vbm` must be started from the repo root: it parses `config/settings.config`
(mode=1 random rectangles map, mode=2 load `imagePath`; `initialFrontline={x1,y1,...}`
and `target_x/target_y` use a bottom-left origin) and writes `output/*.txt` (distance
field, cameFrom, light sources, paths) and `output/*.png`.

`interface_octave.m` (and `interface_MATLAB.m`) call `./vbm` and plot the results.
On Octave the config must not contain comments / blank lines / spaces inside
`initialFrontline` (Octave's textscan splits them differently); see
`docker/octave_headless/`.

## Architecture

- `src/main.cpp` - parse config, build environment, run the enabled solvers.
- `src/parser.cpp`, `include/parser/parser.hpp` - `Config` struct and key=value parser.
- `src/environment.cpp` - random rectangle maps or image maps (gray > 128 = free);
  visibility field (1 free / 0 occupied) and speed field.
- `src/solver.cpp`, `include/solver/solver.hpp` - VBM (`visibilityBasedSolver`),
  V*, A*, distance function; recursive visibility interpolation with threshold
  `visibilityThreshold` (0.5); `visibility_cache.hpp` compact per-cell cache.
- `tests/` - cache unit test (ctest) and a hash-table-vs-cache comparison script.
- `fast_marching/` - D. Kroon's Multistencil Fast Marching (MSFM, MATLAB MEX) used
  for comparison; `expfig/` - export_fig.

## Docker (replication)

```sh
docker build -t osrr/ibrahimsquared__visibility-based-marching:demo .
docker run --rm --cpus=3 osrr/ibrahimsquared__visibility-based-marching:demo
docker run --rm --cpus=3 -v $PWD/results:/vbm/results osrr/ibrahimsquared__visibility-based-marching:demo
```

Ubuntu 24.04 (GCC 13, SFML 2.6, Octave 8). The demo (`docker/run_demo.sh`) runs
ctest, the stock `./vbm` on a fixed-seed random map and on `images/lab_image_edited.png`,
the upstream `interface_octave.m` headless (figures to PNG), and
`docker/experiments.py`, then prints `[demo] RESULT: PASS|FAIL`. Replication files:

- `docker/vbm_probe.cpp` - runs the unmodified solver on a given grid, dumps the full
  precision distance field and timing.
- `docker/anya_vg.cpp` - exact any-angle ground truth (visibility graph over convex
  obstacle corners, Anya's zero-radius model) replacing Anya (Java) for Table I.
- `docker/msfm_run.m`, `docker/patch_msfm2d.sh` - bundled MSFM compiled as an Octave
  MEX (patched copy: `mwSize`/`int` dims mismatch under 64-bit Octave).
- `docker/experiments.py` - E1 free space exactness, E2 AcrosstheCape (Moving AI,
  downloaded at build) Table I analogue, E3 bundled maps vs exact, E4 run time vs size.
- `docker/octave_headless/` - `waitfor` shim and runner for `interface_octave.m`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/ibrahimsquared__visibility-based-marching:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/ibrahimsquared__visibility-based-marching:demo osrr/ibrahimsquared__visibility-based-marching:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
