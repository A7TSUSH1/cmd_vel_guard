#!/bin/bash
# SPDX-FileCopyrightText: 2026 Atsushi Yamatomi
# SPDX-License-Identifier: BSD-3-Clause

set -u

dir=~
[ "${1:-}" != "" ] && dir="$1"

export PYTHONUNBUFFERED=1
export RCUTILS_LOGGING_BUFFERED_STREAM=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

pass=0
fail=0
LOG="/tmp/cmd_vel_guard_test.log"
SAMPLES="/tmp/cmd_vel_guard_samples.txt"
LAUNCH_PID=""

stop_launch() {
    [ -z "$LAUNCH_PID" ] && return
    kill -TERM "$LAUNCH_PID" 2>/dev/null || true
    local i
    for ((i = 0; i < 150; i++)); do
        if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
            wait "$LAUNCH_PID" 2>/dev/null || true
            LAUNCH_PID=""
            return
        fi
        sleep 0.1
    done
    kill -KILL "$LAUNCH_PID" 2>/dev/null || true
    wait "$LAUNCH_PID" 2>/dev/null || true
    LAUNCH_PID=""
}

cleanup() {
    stop_launch
}
trap cleanup EXIT

ok() {
    echo "PASS: $1"
    pass=$((pass + 1))
}

ng() {
    echo "FAIL (line $1): $2"
    fail=$((fail + 1))
}

wait_for_log() {
    local pattern="$1"
    local timeout_sec="$2"
    local i
    for ((i = 0; i < timeout_sec * 10; i++)); do
        if grep -q "$pattern" "$LOG"; then
            return 0
        fi
        sleep 0.1
    done
    return 1
}

wait_for_log_after() {
    local start_line="$1"
    local pattern="$2"
    local timeout_sec="$3"
    local i
    for ((i = 0; i < timeout_sec * 10; i++)); do
        if tail -n +"$start_line" "$LOG" | grep -q "$pattern"; then
            return 0
        fi
        sleep 0.1
    done
    return 1
}

cd "$dir/ros2_ws" || exit 1

set +u
source /opt/ros/jazzy/setup.bash
colcon build --packages-select cmd_vel_guard || exit 1
source install/setup.bash
set -u

# 1. Unit tests for pure helper functions
if python3 -m unittest discover -s src/cmd_vel_guard/test -p "test_logic.py" -v; then
    ok "unit tests (test_logic.py)"
else
    ng "$LINENO" "unit tests (test_logic.py)"
fi

# 2. Launch both nodes via launch file
rm -f "$LOG" "$SAMPLES"
ros2 launch cmd_vel_guard cmd_vel_guard.launch.py \
    max_linear_vel:=0.6 cmd_timeout:=0.4 > "$LOG" 2>&1 &
LAUNCH_PID=$!

if wait_for_log "State: IDLE" 10; then
    ok "launch and initial IDLE state"
else
    ng "$LINENO" "launch and initial IDLE state"
fi

# 3. Velocity clamping and acceleration limiting
timeout 3 ros2 topic pub -r 20 /cmd_vel_raw geometry_msgs/msg/Twist \
    "{linear: {x: 2.0}}" > /dev/null 2>&1 &
PUB_PID=$!
sleep 0.5
timeout 2.5 ros2 topic echo /cmd_vel geometry_msgs/msg/Twist \
    --field linear.x > "$SAMPLES" 2>/dev/null || true
wait "$PUB_PID" 2>/dev/null || true

if python3 - "$SAMPLES" <<'PYEOF'
import sys

vals = []
with open(sys.argv[1], encoding='utf-8') as f:
    for line in f:
        s = line.strip()
        try:
            vals.append(float(s))
        except ValueError:
            continue

if not vals:
    print('No /cmd_vel samples received')
    sys.exit(1)
if max(vals) > 0.6001:
    print(f'Velocity exceeded limit 0.6: max={max(vals)}')
    sys.exit(1)
if max(vals) <= 0.0:
    print(f'Velocity did not increase: max={max(vals)}')
    sys.exit(1)
print(f'Samples={len(vals)}, min={min(vals):.3f}, max={max(vals):.3f}')
PYEOF
then
    ok "velocity clamped within 0.6 m/s"
else
    ng "$LINENO" "velocity clamped within 0.6 m/s"
fi

if wait_for_log "State: CLAMPED" 5; then
    ok "status transitioned to CLAMPED"
else
    ng "$LINENO" "status transitioned to CLAMPED"
fi

# 4. Timeout stop after command stream ends
if wait_for_log "State: TIMEOUT" 5; then
    ok "status transitioned to TIMEOUT"
else
    ng "$LINENO" "status transitioned to TIMEOUT"
fi

# 5. Normal command transitions to ACTIVE
timeout 2.5 ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist \
    "{linear: {x: 0.2}}" > /dev/null 2>&1 || true
if wait_for_log "State: ACTIVE" 5; then
    ok "status transitioned to ACTIVE"
else
    ng "$LINENO" "status transitioned to ACTIVE"
fi

# 6. NaN rejection transitions to INVALID_CMD
timeout 2.5 ros2 topic pub -r 5 /cmd_vel_raw geometry_msgs/msg/Twist \
    "{linear: {x: .nan}}" > /dev/null 2>&1 || true
if wait_for_log "State: INVALID_CMD" 5; then
    ok "NaN rejected and status transitioned to INVALID_CMD"
else
    ng "$LINENO" "NaN rejected and status transitioned to INVALID_CMD"
fi

# 7. Emergency stop engage blocks commands and reports ESTOP
estop_on=$(timeout 10 ros2 service call /emergency_stop \
    std_srvs/srv/SetBool "{data: true}" 2>&1 || true)
if echo "$estop_on" | grep -q "success=True" && wait_for_log "State: ESTOP" 5; then
    ok "emergency stop engaged and status is ESTOP"
else
    ng "$LINENO" "emergency stop engaged: $estop_on"
fi

timeout 2 ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist \
    "{linear: {x: 0.5}}" > /dev/null 2>&1 &
PUB_PID=$!
sleep 0.5
timeout 1.5 ros2 topic echo /cmd_vel geometry_msgs/msg/Twist \
    --field linear.x > "$SAMPLES" 2>/dev/null || true
wait "$PUB_PID" 2>/dev/null || true

if python3 - "$SAMPLES" <<'PYEOF'
import sys

vals = []
with open(sys.argv[1], encoding='utf-8') as f:
    for line in f:
        s = line.strip()
        try:
            vals.append(float(s))
        except ValueError:
            continue

if not vals:
    print('No /cmd_vel samples during ESTOP')
    sys.exit(1)
if any(abs(v) > 1e-6 for v in vals):
    print(f'Non-zero velocity during ESTOP: {vals[:5]}')
    sys.exit(1)
PYEOF
then
    ok "commands blocked at 0.0 during ESTOP"
else
    ng "$LINENO" "commands blocked at 0.0 during ESTOP"
fi

# 8. Emergency stop release returns to IDLE
next_line=$(( $(wc -l < "$LOG") + 1 ))
estop_off=$(timeout 10 ros2 service call /emergency_stop \
    std_srvs/srv/SetBool "{data: false}" 2>&1 || true)
if echo "$estop_off" | grep -q "success=True" \
    && wait_for_log_after "$next_line" "State: IDLE" 5; then
    ok "emergency stop released and returned to IDLE"
else
    ng "$LINENO" "emergency stop released: $estop_off"
fi

# 9. Dynamic parameter validation (reject invalid, accept valid)
bad_param=$(timeout 10 ros2 param set /velocity_guard \
    max_linear_vel -1.0 2>&1 || true)
good_param=$(timeout 10 ros2 param set /velocity_guard \
    max_linear_vel 0.3 2>&1 || true)
get_param=$(timeout 10 ros2 param get /velocity_guard \
    max_linear_vel 2>&1 || true)

if echo "$bad_param" | grep -q "Setting parameter failed" \
    && echo "$good_param" | grep -q "Set parameter successful" \
    && echo "$get_param" | grep -q "0.3"; then
    ok "dynamic parameter validation"
else
    ng "$LINENO" "dynamic parameter validation ($bad_param | $good_param | $get_param)"
fi

# 10. Clean shutdown without Traceback
stop_launch

if ! grep -q "Traceback" "$LOG"; then
    ok "clean shutdown without Traceback"
else
    ng "$LINENO" "Traceback found in launch log"
fi

echo "PASS: $pass, FAIL: $fail"
if [ "$fail" -ne 0 ]; then
    echo "--- launch log ---"
    cat "$LOG"
    exit 1
fi