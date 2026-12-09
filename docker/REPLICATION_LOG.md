---
venue: RAL
year: 2017
repo: KumarRobotics__jps3d
url: https://github.com/KumarRobotics/jps3d
commit: ef65e36
paper: Planning Dynamically Feasible Trajectories for Quadrotors Using Safe Flight Corridors in 3-D Complex Environments
languages: C++11 (Eigen3, yaml-cpp, Boost headers; the JS share is the bundled Doxygen HTML)
ros: none (optional catkin build, not needed)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/jps_bench.cpp
base_image: ubuntu:18.04
gpu_required: "no"
data: bundled (data/corridor.yaml, simple.yaml, simple3d.yaml) + synthetic seeded 2-D/3-D maps generated in the benchmark
demo: upstream ctest + README examples, then jps_bench (JPS vs A* time/cost/expanded nodes on 6 maps, Safe Flight Corridors via sikang/DecompUtil on the JPS path with containment checks)
run_command: docker build --progress=plain -t osrr/kumarrobotics__jps3d:demo . && docker run --rm --cpus=3 --name osrr_jps3d osrr/kumarrobotics__jps3d:demo
result: partial
result_detail: "ctest 3/3; JPS cost == A* cost on all 6 maps; JPS faster by 5.0x (corridor, 6.0 vs 30.1 ms), 8.9x (simple), 3.4x (random 2-D), 2.1x/1.8x (3-D forests, 61 vs 131 ms, 202 vs 372 ms), 4-22x fewer expansions; SFC 2-48 ms, all segments inside, 0 obstacles inside; [demo] RESULT: PASS; QP trajectory part of the paper is not public; shipped 3-D example broken"
fixes: cmake 3.10 has no -S/-B; occupied cells set to 100 in the benchmark (getPath() shortcut only sees cells >= 100, read_map.hpp stores 1); simple3d start/goal moved to voxel centres; DecompUtil used without global bbox (3-D bbox bug) and after jps3d-incompatible data_utils.h dropped from the TU
image_size: 500 MB
build_minutes: 2
work_minutes: 35
date: "2026-12-09"
---

## Summary

`jps3d` is the graph-search front end of Liu et al. (RA-L 2017). It contains Jump Point Search in 2-D and the paper's 3-D extension,
plain A* on the same grid, and a later distance-map planner (DMP). The paper's pipeline has three stages: JPS path, then Safe Flight
Corridor (SFC) by ellipsoid decomposition, then QP trajectory optimisation inside the corridor. The corridor code is public
(`sikang/DecompUtil`, header-only; `sikang/DecompROS` is its ROS wrapper). The QP trajectory generation has not been released.
`sikang/motion_primitive_library` / `mpl_ros` is a different, later method (search over motion primitives), not the paper's QP.
The trajectory stage (dynamic feasibility, flight experiments, trajectory-quality and timing numbers) therefore cannot be replicated.

The library builds on Ubuntu 18.04 (and 16.04) without changes, and the 3 upstream ctests pass. The README examples reproduce the
README distances exactly: corridor JPS = A* = 35.109545, DMP 37.186501, simple 22.727922. A new benchmark checked the claims that
can be checked:

- JPS and A* return paths of identical cost on all 6 maps (2 shipped 2-D, the shipped 3-D, a random 2-D and two random 3-D "forest" maps).
- JPS is always faster than A*: 5-9x on the shipped 2-D maps, 3.4x on a 800x800 random 2-D map, but only 1.8-2.1x on 1.6M- and
  4.5M-voxel 3-D maps. JPS expands 8-23x fewer nodes.
- SFC generation with DecompUtil on the JPS path takes 2-48 ms. Every path segment lies inside its polyhedron and no obstacle voxel
  centre lies inside any polyhedron.

Several upstream defects showed up and are documented in the demo output (see Limitations). The result is `partial`. JPS/A*
optimality and speed-up and corridor generation work. The 3-D speed-up is modest. The QP trajectory stage, the paper's main
contribution, is missing. The paper's own tables could not be compared because the paper PDF is paywalled (IEEE, no arXiv or
open-access copy found) and was not available on this machine.

## Repository

- Plain CMake: `jps_lib` (`src/jps_planner/`), `dmp_lib` (`src/distance_map_planner/`), header-only map util
  (`include/jps_collision/map_util.h`), tests `test/test_planner_2d.cpp`, `test_planner_3d.cpp`, `test_distance_map_planner_2d.cpp`
  (registered with ctest), `test/read_map.hpp` YAML map reader, and `data/*.yaml` maps. The 71% "JS" in the triage is the committed Doxygen site in `docs/`.
- README: complete install (apt list), build, test and usage instructions, with expected output.
- Local HEAD ef65e36 (2019-03-12) is also the latest upstream commit.

## Steps

1. Read README, CMakeLists, tests and API. Write `CLAUDE.md`.
2. `Dockerfile` on ubuntu:18.04 (era of the last commit): apt deps from the README, clone `sikang/DecompUtil` pinned at b0836c7
   (latest, 2018-09) and run its own ctest, build jps3d in Release, compile `docker/jps_bench.cpp`.
   - First build: `CMake Error: The source directory "/DecompUtil/build" does not exist`. CMake 3.10 has no `-S/-B`, so the
     Dockerfile uses `mkdir build && cd build && cmake ..`.
   - `jps_bench` compile error: `include/jps_basis/data_utils.h:12: error: redefinition of 'transform_vec'` / `total_distance`.
     jps3d and DecompUtil share the include guard `DATA_TYPE_H` for `data_type.h`, but their `data_utils.h` headers redefine the
     same templates. Fix: include DecompUtil first and skip `jps_basis/data_utils.h`.
3. First demo run. ctest 3/3 "Passed", but `test_planner_3d data/simple3d.yaml` prints `start is outside! startI: -1 -1 -1` and
   finds no path. Upstream commit 519604a (2018-06, "shift the voxel by half resolution") changed `floatToInt` to
   `round(x/res - 0.5)`, so the YAML start (0,0,0) on a voxel corner maps to cell -1. ctest does not catch it because the program
   exits 0. The benchmark plans from the voxel centres (start/goal + 0.5 res).
4. The benchmark then hung inside DecompUtil. Debugging showed that `JPSPlanner::getPath()` (the simplified path that feeds the
   corridor) was a straight line start->goal through obstacles. `getPath()` shortcuts waypoints with `MapUtil::isBlocked()`, which
   only treats cells `>= 100` as obstacles. `test/read_map.hpp` stores occupied cells as `1`, so nothing ever blocks. In ROS use
   (occupancy 100) this does not happen. With an obstacle centre exactly on a segment, DecompUtil's 2-D `find_ellipsoid` loop never
   ends (`axes(1)` becomes 0 and the point is never removed). Fix in the benchmark: occupied cells set to 100, plus a guard
   (minimum obstacle-to-path distance > 0) before calling DecompUtil.
5. The next run passed in 2-D but all 3-D corridors were empty: path samples outside by up to 29 m. Cause: DecompUtil's 3-D
   `EllipsoidDecomp::add_global_bbox` adds the lower Y face as `Hyperplane3D(Vec3f(0, global_bbox_max_(1), 0), Vec3f(0, -1, 0))`
   (max instead of min), which requires y >= y_max. Fix: use the default constructor without a global bbox, as DecompROS's
   `test_path_decomp_3d.cpp` does. The demo prints a one-line reproduction of the bug.
6. The final run passed all checks (below). The same jps3d HEAD also builds and passes ctest on ubuntu:16.04. On ubuntu:14.04 it
   fails with `fatal error: Eigen/Geometry: No such file or directory` (see the comparison section).

## Result

Upstream tests and README examples (Release build, `--cpus=3`, host load average 6-9 from other replications):

```
100% tests passed, 0 tests failed out of 3
[demo] --- test_planner_2d ../data/corridor.yaml
JPS Planner takes: 4.000000 ms
JPS Path Distance: 35.109545
AStar Planner takes: 31.000000 ms
AStar Path Distance: 35.109545
[demo] --- test_planner_3d ../data/simple3d.yaml
start is outside!
[demo] KNOWN ISSUE: simple3d.yaml start/goal lie on voxel corners; since commit 519604a they map to cell -1,
[demo] --- test_distance_map_planner_2d ../data/corridor.yaml
JPS Path Distance: 35.109545
DMP Path Distance: 37.186501
```

README states 5 ms (JPS) / 62 ms (A*) / 35.109545 for corridor, and 7 ms JPS / 8 ms DMP / 37.186501. Distances match exactly. JPS
time is the same; A* is about 2x faster here (newer CPU), so the ratio is 5x rather than 12x.

`jps_bench` (median of repeated runs; uptime load average 6.1-8.3 during the final run; times include the per-call graph allocation of `plan()`):

| map | cells | JPS ms | A* ms | A*/JPS | cost (JPS = A*) | closed nodes JPS / A* | SFC polyhedra | SFC ms |
|---|---|---|---|---|---|---|---|---|
| corridor.yaml (2-D, 0.05 m) | 159k | 5.98 | 30.07 | 5.0x | 35.109545 | 1671 / 65361 | 16 | 2.07 |
| simple.yaml (2-D, 0.1 m) | 19.7k | 0.42 | 3.74 | 8.9x | 22.727922 | 59 / 9458 | 2 | 0.05 |
| simple3d.yaml (3-D 5x5x5, centres) | 125 | 0.008 | 0.008 | 1.0x | 21.170844 | 25 / 25 | 10 | 0.05 |
| random 2-D 40x40 m, 0.05 m | 640k | 18.6 | 62.5 | 3.4x | 57.848947 | 5658 / 122676 | 27 | 7.6 |
| forest 3-D 20x20x4 m, 0.1 m | 1.6M | 61.6 | 130.6 | 2.1x | 27.641558 | 8561 / 93981 | 13 | 24.4 |
| forest 3-D 30x30x5 m, 0.1 m | 4.5M | 202.2 | 372.4 | 1.8x | 41.852250 | 22363 / 183567 | 18 | 48.7 |

All checks `[ok]`: both planners find a path; costs equal; raw paths are valid grid paths through free cells; the simplified
`getPath()` is not blocked by the library ray trace; every path segment is inside its SFC polyhedron (max violation < -0.01 m);
0 obstacle points are inside any polyhedron. `[bench] PASS (0 failed checks)`, `[demo] RESULT: PASS`. A* prints `ASTAR ERROR!`
28 times on the random 2-D map: a closed node is reached again with a lower g (floating-point tie). This is a harmless diagnostic;
the costs still match.

Comparison with the paper: the paper reports that JPS is much faster than A* while giving the same optimal cost, and that the
corridor is fast enough for online replanning. Equal cost is confirmed on every map. "Much faster" holds in 2-D (3-9x) but is
only about 2x on the 3-D maps tried here, where the jump checks along 26 directions cost more per expansion. The paper's
numerical tables (planning and optimisation times, trajectory comparisons) could not be checked against the PDF, which was not
accessible (IEEE paywall; no arXiv or open-access copy). The trajectory part cannot be checked at all because the QP code is not public.

## Comparison with Try to Start It! (2018)

In Cervera's 2018 study, jps3d [17] was one of only 4 of the 30 ICRA 2017 repositories with complete documentation (prerequisites,
build and run). It still failed at the **build** stage (Fig. 5): Table III lists `fatal error: Eigen/Geometry: No such file`,
marked as fixable.

- **Still occurs (platform-dependent):** the same error appears today with HEAD on ubuntu:14.04. Eigen 3.2.0 there has no
  `Eigen3Config.cmake`, so `${EIGEN3_INCLUDE_DIRS}` is empty, and `CMakeLists.txt` never adds `/usr/include/eigen3`. The README
  still does not say which Ubuntu version is expected.
- **Fixed in practice:** on ubuntu:16.04 and 18.04 the documented `apt install` + `cmake` + `make test` works unchanged. The
  repository has also gained ctest tests, sample maps and expected outputs in the README since early 2018 (v1.0/v1.1).
- **New problems:** (1) the shipped 3-D example (`simple3d.yaml`) finds no path since 2018-06 (start/goal on voxel corners), while
  ctest still reports it as passed; (2) with the bundled YAML reader (occupied = 1), `getPath()` returns a straight line through
  obstacles; (3) jps3d and DecompUtil headers cannot be included in the same translation unit; (4) DecompUtil's 3-D global
  bounding box is wrong (empty corridors) and its 2-D ellipsoid loop can hang. None of these stop the build, which is what the
  2018 study measured. They do affect anyone trying to reproduce the paper's pipeline.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/KumarRobotics__jps3d.git
cd KumarRobotics__jps3d
docker build --progress=plain -t osrr/kumarrobotics__jps3d:demo .
docker run --rm --cpus=3 --name osrr_jps3d osrr/kumarrobotics__jps3d:demo          # ends with [demo] RESULT: PASS
docker run --rm --cpus=3 -v $PWD/out:/out osrr/kumarrobotics__jps3d:demo           # also writes SVG plots of the 2-D examples to ./out
docker run --rm osrr/kumarrobotics__jps3d:demo /jps3d/build/jps_bench /jps3d/data   # benchmark only
```

No downloads besides apt packages and the DecompUtil git clone (pinned at b0836c7). Runtime about 15 s.

## Limitations / notes

- The QP trajectory optimisation inside the SFC (the paper's main contribution: dynamically feasible trajectories, comparisons and
  flight experiments) is not public, so the result cannot be `success`. DecompUtil is a later public release of the corridor code,
  not necessarily the paper's exact version.
- The paper PDF was not available, so the comparison is against the claims (JPS = A* cost, JPS faster) and the README numbers,
  not the paper's tables.
- Synthetic maps (pillars of 0.6 m and floating 1 m cubes, fixed seeds) stand in for the paper's 3-D environments, which are not
  shipped. Timings were taken under host load average 6-9 with other replications running, and include the graph allocation inside
  `plan()`, which narrows the JPS/A* gap on big 3-D grids.
- Workarounds live in `docker/jps_bench.cpp` (no upstream file was modified): occupancy value 100, voxel-centre start/goal for
  `simple3d.yaml`, DecompUtil without a global bbox, and an obstacle-on-segment guard before DecompUtil.
- Build log: `/data/ecervera/replication_scratch/KumarRobotics__jps3d/build_final.log`; runs: `demo_final.log`, `ubuntu1404.log`, `ubuntu1604.log` in the same folder.
