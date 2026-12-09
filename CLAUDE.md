# CLAUDE.md

## What this is

`jps3d` (MRSL Jump Point Search Planning Library v1.1, KumarRobotics / Sikang Liu) is the
graph-search front end of Liu et al., "Planning Dynamically Feasible Trajectories for
Quadrotors Using Safe Flight Corridors in 3-D Complex Environments" (RA-L 2017, presented at
ICRA 2017). It provides:

- `JPSPlanner2D` / `JPSPlanner3D`: Jump Point Search (2-D and the paper's 3-D extension) and
  plain A* on the same occupancy grid (`plan(start, goal, eps, use_jps)`).
- `DMPlanner`: a distance-map planner that pushes a JPS path away from obstacles (added after
  the paper).

The rest of the paper's pipeline lives elsewhere: Safe Flight Corridor generation in
`sikang/DecompUtil` (public, header-only) and the QP trajectory optimisation inside the
corridor, which has not been released.

## Build (native)

Dependencies: Eigen3, yaml-cpp, Boost (headers), CMake, pkg-config.

    mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j3
    make test        # runs test_planner_2d, test_planner_3d, test_distance_map_planner_2d

## Run

    ./build/test_planner_2d data/corridor.yaml          # JPS vs A* timings + distances, writes output.svg
    ./build/test_planner_3d data/simple3d.yaml          # 3-D example (see note below)
    ./build/test_distance_map_planner_2d data/corridor.yaml

Note: since commit 519604a (voxel centres shifted by half a resolution) the start/goal of
`data/simple3d.yaml` (on voxel corners) map to cell -1, so `test_planner_3d` prints
"start is outside!" and finds no path; ctest still reports it as passed (exit code 0).

## Architecture

- `include/jps_basis/` data types (Eigen aliases, `DATA_TYPE_H` guard shared with DecompUtil) and utilities.
- `include/jps_collision/map_util.h` `MapUtil<Dim>` occupancy grid (`OccMapUtil`, `VoxelMapUtil`).
- `include/jps_planner/jps_planner/` + `src/jps_planner/` `JPSPlanner<Dim>` and `JPS::GraphSearch` (JPS/A* in 2-D/3-D).
- `include/jps_planner/distance_map_planner/` + `src/distance_map_planner/` `DMPlanner`.
- `test/` examples and `read_map.hpp` (YAML map reader: start, goal, origin, dim, resolution, data); `create_map.cpp` map generator.
- `data/` sample maps (`corridor.yaml` 799x199 @0.05 m, `simple.yaml` 199x99 @0.1 m, `simple3d.yaml` 5x5x5).

## Docker (OSRR replication)

- `Dockerfile` (ubuntu:18.04): builds DecompUtil (pinned b0836c7, ctest), jps3d (Release) and
  `docker/jps_bench.cpp`.
- `docker/run_demo.sh` (default CMD): upstream ctest, the README examples, then `jps_bench`
  (JPS vs A* on the shipped maps and on seeded synthetic 2-D/3-D maps: median time, cost
  equality, expanded nodes, collision check; SFC via DecompUtil `EllipsoidDecomp` on the JPS
  path with containment checks). Ends with `[demo] RESULT: PASS|FAIL`.

      docker build --progress=plain -t osrr/kumarrobotics__jps3d:demo .
      docker run --rm --cpus=3 --name osrr_jps3d osrr/kumarrobotics__jps3d:demo
      docker run --rm --cpus=3 -v $PWD/out:/out osrr/kumarrobotics__jps3d:demo   # also copies SVG plots

- Including both `decomp_util/*` and `jps_basis/data_utils.h` in one translation unit fails
  (redefinition of `total_distance`/`transform_vec`); include DecompUtil first and skip
  `jps_basis/data_utils.h`.
- `JPSPlanner::getPath()` shortcuts with `MapUtil::isBlocked()` (obstacles = cells >= 100); `test/read_map.hpp`
  stores occupied cells as 1, so set them to 100 before `setMap` or `getPath()` cuts through walls.
- DecompUtil b0836c7: use `EllipsoidDecomp3D` without the (origin, dim) global bbox (its 3-D lower-Y face is wrong,
  every polyhedron becomes empty); never pass a path segment that touches an obstacle point (the 2-D ellipsoid loop hangs).
