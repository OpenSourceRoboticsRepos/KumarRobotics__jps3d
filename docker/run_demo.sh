#!/bin/bash
# Headless demo for jps3d: upstream ctest, the three README examples, and the
# JPS-vs-A* / Safe-Flight-Corridor benchmark. Prints "[demo] RESULT: PASS|FAIL".
set -u
cd /jps3d/build
fail=0
echo "[demo] ===== ctest (upstream tests) ====="
ctest --output-on-failure || fail=1

echo "[demo] ===== README examples ====="
mkdir -p /tmp/out
for t in "test_planner_2d ../data/corridor.yaml" "test_planner_2d ../data/simple.yaml" \
         "test_planner_3d ../data/simple3d.yaml" "test_distance_map_planner_2d ../data/corridor.yaml"; do
  set -- $t
  echo "[demo] --- $1 $2"
  (cd /tmp/out && /jps3d/build/$1 /jps3d/$(echo $2 | sed 's#^\.\./##')) > /tmp/out/$1.log 2>&1 || fail=1
  grep -v "^ *-\?[0-9.]\+ \+-\?[0-9.]\+ \+-\?[0-9.]\+$" /tmp/out/$1.log
  if grep -q "start is outside" /tmp/out/$1.log; then
    echo "[demo] KNOWN ISSUE: simple3d.yaml start/goal lie on voxel corners; since commit 519604a they map to cell -1,"
    echo "[demo]              so test_planner_3d finds no path (ctest still passes). jps_bench re-plans from the voxel centres."
  fi
  [ -f /tmp/out/output.svg ] && mv /tmp/out/output.svg /tmp/out/$1_$(basename $2 .yaml).svg
done

echo "[demo] ===== JPS vs A* and SFC benchmark ====="
/jps3d/build/jps_bench /jps3d/data || fail=1

if [ -d /out ]; then cp /tmp/out/*.svg /out/ 2>/dev/null; echo "[demo] SVG plots copied to /out"; fi
if [ $fail -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $fail
