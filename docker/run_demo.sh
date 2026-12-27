#!/bin/bash
# Solver test, then the authors' simulation(s) with their unmodified launch files, headless.
# Default: solver test and the arctic mission (Ice). FULL=1 adds the chemical plant (Factory).
# The exit code tells if the working parts work: solver test, every subtask performed, no rule broken.
# STRICT=1 asks for all criteria of docker/REPLICATION_LOG.md, as far as single runs can answer them.
# Environment: FULL (0), STRICT (0), SCENARIOS ("Ice", with FULL=1 "Ice Factory"),
#              MAPS (/maps), DEMO_OUT (new temporary folder),
#              SOLVER_CASES (200; 0 skips the solver test), MISSION_TIMEOUT (s, 2400),
#              REMARKS (1: only show two remarks of the pull request with check_remarks.py, seconds),
#              NO_LOG_DIR (1: do not create src/test/logs, as in a fresh clone: the mission does not start),
#              OPERATOR (1: free stuck robots with the authors' recover command and count it; 0: do not),
#              VIDEO_ORDER (1: Factory events in the order of the paper's Fig. 7 and of the authors' video:
#              third and fourth victim swapped, no "sleep 1000", the repeated flame left out: 30 tasks).
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="${CATKIN_WS:-/catkin_ws}"
MAPS="${MAPS:-/maps}"
OUT="${DEMO_OUT:-$(mktemp -d)}"
FILES="$WS/src/test/files"
export PYTHONPATH="$HERE:$HERE/gurobi_highs:$WS/src/task_alloc_milp/scripts:${PYTHONPATH:-}"
set +u
. /opt/ros/noetic/setup.sh
. "$WS/devel/setup.sh"
set -u
if [ "${REMARKS:-0}" = 1 ]; then
    SCRIPTS="$WS/src/test/scripts:$WS/src/task_alloc_milp/scripts"
    PYTHONPATH="$HERE:$HERE/gurobi_highs:$SCRIPTS:$PYTHONPATH" exec python3 "$HERE/check_remarks.py"
fi
export STRICT="${STRICT:-0}"
[ "${FULL:-0}" = 1 ] && all="Ice Factory" || all=Ice
mkdir -p "$OUT"
status=0

if [ "${SOLVER_CASES:-200}" != 0 ]; then
    SOLVER_OUT="$OUT/solver_cases.json" python3 "$HERE/test_solver.py" || status=1
fi

roscore > "$OUT/roscore.log" 2>&1 &
core=$!
timeout 60 bash -c 'until rosparam get /rosdistro > /dev/null 2>&1; do sleep 1; done'

for name in ${SCENARIOS:-$all}; do
    [ "$name" = Ice ] && suffix=_ice || suffix=
    run="$OUT/$name"
    mkdir -p "$run/milp"
    rm -rf "$WS/src/test/logs"
    [ "${NO_LOG_DIR:-0}" = 1 ] || mkdir -p "$WS/src/test/logs"   # missing in a fresh clone
    if [ ! -r "$MAPS/$name.pcd" ]; then
        echo "[demo] $MAPS/$name.pcd is missing: run docker/fetch_maps.sh and mount its folder at $MAPS"
        status=1
        continue
    fi
    ln -sf "$MAPS/$name.pcd" "$FILES/$name.pcd"
    if [ "$name" = Factory ] && [ "${VIDEO_ORDER:-0}" = 1 ]; then
        cp "$HERE/Factory_script_video.txt" "$FILES/Factory_script.txt"
    fi
    events=$(grep -cvE '^(sleep|[[:space:]]*$)' "$FILES/${name}_script.txt")
    rosparam set /task_alloc_milp/log_dir "$run/milp/"           # an option of the authors' node
    export MILP_LOG="$run/milp.jsonl"
    rm -f "$MILP_LOG"
    pids=""
    roslaunch test "map$suffix.launch" > "$run/map.log" 2>&1 & pids="$pids $!"
    roslaunch test "sim$suffix.launch" > "$run/sim.log" 2>&1 & pids="$pids $!"
    echo "[demo] $name: waiting for the map"
    timeout 120 rostopic echo -n 1 /map_generator/global_cloud/width || status=1
    sleep 5
    python3 "$HERE/mission_recorder.py" "$run/record.json" "$events" "${MISSION_TIMEOUT:-2400}" "${OPERATOR:-1}" &
    recorder=$!
    sleep 3
    roslaunch test "test$suffix.launch" > "$run/test.log" 2>&1 & pids="$pids $!"
    echo "[demo] $name: mission started, $events scripted events"
    wait "$recorder"
    cp -r "$WS/src/test/logs" "$run/authors_logs" 2> /dev/null
    for pid in $pids; do kill -INT "$pid" 2> /dev/null; done
    for pid in $pids; do wait "$pid"; done
    python3 "$HERE/check_mission.py" "$name" "$run" "$FILES" | tee "$run/check.txt"
    [ "${PIPESTATUS[0]}" = 0 ] || status=1
done
kill -INT "$core" 2> /dev/null
wait "$core"
echo "[demo] outputs in $OUT"
[ "$STRICT" = 1 ] && what="all criteria that these runs can answer" || what="working parts"
if [ "$status" = 0 ]; then echo "[demo] RESULT: PASS ($what, $SECONDS s)"; else echo "[demo] RESULT: FAIL ($what, $SECONDS s)"; fi
exit "$status"
