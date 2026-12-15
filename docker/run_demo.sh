#!/bin/bash
# Headless LOTUSim demo (runs inside osrr/naval-group__lotusim:demo).
#
#  0. colcon gtest suite of the workspace (DEMO_SKIP_TESTS=1 skips it)
#  1. Controlled vessel (examples/python-scripts/controlling_ships.py): an xdyn
#     co-simulation server for the LRAUV, Gazebo + LOTUSim plugins on
#     lotusim.world, the LRAUV spawned through the multi-agent system and driven
#     at 200 rpm over ROS 2; PASS if it moves on /lotusim/poses.
#  2. Multi-vessel physics (assets/worlds/xdyn_multithread_test.world): two DTMB
#     frigates, each on its own xdyn server (Airy waves, JONSWAP Hs 1.5 m);
#     PASS if both report poses that evolve.
#  3. Rendering sensor (scripts/check.sh case): a DTMB hull with a gpu_lidar under
#     the Sensors system renders on Mesa llvmpipe (no GPU); PASS if a LaserScan
#     arrives on its gz topic and gz logs no error.
# Prints "[demo] RESULT: PASS|FAIL" and exits 0|1.
set -uo pipefail

SIM_SECONDS=${DEMO_SIM_SECONDS:-30}
OUT=${DEMO_OUT:-$(mktemp -d)}
mkdir -p "$OUT"
MODELS=${LOTUSIM_MODELS_PATH}
WORLDS=${LOTUSIM_PATH}/assets/worlds
HERE=$(dirname "$(readlink -f "$0")")
export LOTUSIM_SPDLOG_LEVEL=${LOTUSIM_SPDLOG_LEVEL:-info}

declare -a RESULTS=()
overall=0
PIDS=()

record() { # record <name> <0|1> <detail>
    if [ "$2" -eq 0 ]; then RESULTS+=("PASS  $1: $3"); else RESULTS+=("FAIL  $1: $3"); overall=1; fi
}

stop_all() {
    for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null; done
    sleep 3
    for pid in "${PIDS[@]}"; do kill -KILL "$pid" 2>/dev/null; wait "$pid" 2>/dev/null; done
    # gz sim forks a server process; leave nothing behind.
    pkill -KILL -f "gz sim" 2>/dev/null
    pkill -KILL -x xdyn 2>/dev/null
    PIDS=()
}
trap stop_all EXIT

wait_port() { # wait_port <port> <seconds>
    local i
    for ((i = 0; i < $2 * 5; i++)); do
        (exec 3<>"/dev/tcp/127.0.0.1/$1") 2>/dev/null && return 0
        sleep 0.2
    done
    return 1
}

start_xdyn() { # start_xdyn <yaml> <port> <log>
    xdyn serve-cs "$1" --dt 0.2 --port "$2" >"$3" 2>&1 &
    PIDS+=($!)
    wait_port "$2" 30 || { echo "[demo] xdyn on port $2 did not come up"; tail -5 "$3"; return 1; }
    echo "[demo] xdyn serve-cs $(basename "$1") listening on :$2"
}

start_gz() { # start_gz <world> <log>
    gz sim -s -r --headless-rendering -v 3 "$1" >"$2" 2>&1 &
    PIDS+=($!)
    echo "[demo] gz sim -s $(basename "$1") (pid $!)"
}

echo "[demo] LOTUSim headless demo; outputs in $OUT"
echo "[demo] xdyn: $(xdyn --version 2>&1 | head -1)"
echo "[demo] gz sim: $(gz sim --version 2>&1 | head -1)"

# 0. Unit tests ------------------------------------------------------------------
if [ "${DEMO_SKIP_TESTS:-0}" != "1" ]; then
    echo "[demo] === 0. colcon test (gtest suite) ==="
    (cd "$LOTUSIM_WS" && colcon test --merge-install --test-result-base "$OUT/test_results" \
        --event-handlers console_cohesion- >"$OUT/colcon_test.log" 2>&1)
    summary=$(cd "$LOTUSIM_WS" && colcon test-result --test-result-base "$OUT/test_results" 2>&1 | tail -1)
    echo "[demo] $summary"
    if echo "$summary" | grep -qE ' 0 errors, 0 failures' && ! echo "$summary" | grep -q '^Summary: 0 tests'; then
        record "unit tests" 0 "$summary"
    else
        record "unit tests" 1 "$summary"
    fi
fi

# 1. Controlled LRAUV ----------------------------------------------------------------
echo "[demo] === 1. spawn and drive an LRAUV (controlling_ships example) ==="
start_xdyn "$MODELS/lrauv/lrauv.yml" 12346 "$OUT/xdyn_lrauv_uw.log"
start_xdyn "$MODELS/lrauv/lrauv.yml" 12345 "$OUT/xdyn_lrauv_surf.log"
start_gz "$WORLDS/lotusim.world" "$OUT/gz_control.log"
timeout -s KILL $((SIM_SECONDS + 120)) python3 "$HERE/demo_client.py" control \
    --csv "$OUT/control_poses.csv" --drift 5 --drive "$SIM_SECONDS" --rpm 200 --pd 0.88 \
    | tee "$OUT/client_control.log"
rc=${PIPESTATUS[0]}
stop_all
s=$(sed -n 's/^\[client\] SUMMARY //p' "$OUT/client_control.log")
record "LRAUV control" "$rc" "${s:-no summary}"

# 2. Two frigates in waves -----------------------------------------------------------
echo "[demo] === 2. two DTMB frigates on two xdyn servers (xdyn_multithread_test.world) ==="
start_xdyn "$MODELS/dtmb_hull/dtmb-xdyn.yml" 12345 "$OUT/xdyn_frigate0.log"
start_xdyn "$MODELS/dtmb_hull/dtmb-xdyn.yml" 12346 "$OUT/xdyn_frigate1.log"
start_gz "$WORLDS/xdyn_multithread_test.world" "$OUT/gz_frigates.log"
sleep 5
timeout -s KILL $((SIM_SECONDS + 120)) python3 "$HERE/demo_client.py" observe \
    --csv "$OUT/frigate_poses.csv" --drive "$SIM_SECONDS" --min-vessels 2 \
    | tee "$OUT/client_frigates.log"
rc=${PIPESTATUS[0]}
stop_all
s=$(sed -n 's/^\[client\] SUMMARY //p' "$OUT/client_frigates.log")
record "two frigates" "$rc" "${s:-no summary}"

# 3. gpu_lidar render context (scripts/check.sh case) ----------------------------------
echo "[demo] === 3. gpu_lidar sensor rendering on CPU (check.sh case) ==="
cat >"$OUT/sensors.world" <<'XML'
<?xml version="1.0"?>
<sdf version="1.7">
  <world name="sensor_check">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics" />
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors" />
    <include><uri>model://dtmb_hull</uri></include>
  </world>
</sdf>
XML
start_gz "$OUT/sensors.world" "$OUT/gz_sensors.log"
scan_topic=/world/sensor_check/model/dtmb/link/base_link/sensor/lidar_sensor/scan
timeout -s KILL 90 gz topic -e -n 1 -t "$scan_topic" >"$OUT/lidar_scan.txt" 2>&1
stop_all
beams=$(sed -n 's/^count: //p' "$OUT/lidar_scan.txt" | head -1)
if grep -aq '\[Err\]' "$OUT/gz_sensors.log"; then
    record "gpu_lidar render" 1 "$(grep -a '\[Err\]' "$OUT/gz_sensors.log" | head -1)"
elif [ -z "$beams" ]; then
    record "gpu_lidar render" 1 "no LaserScan on $scan_topic within 90 s"
else
    finite=$(grep -a '^ranges: ' "$OUT/lidar_scan.txt" | grep -vc 'inf')
    record "gpu_lidar render" 0 "LaserScan received on $scan_topic, $beams beams ($finite finite), no [Err] in gz log"
fi

echo
echo "[demo] ===== summary ====="
for r in "${RESULTS[@]}"; do echo "[demo] $r"; done
if [ "$overall" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$overall"
