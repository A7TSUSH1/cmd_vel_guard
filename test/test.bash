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

fail=0
LOG="/tmp/cmd_vel_guard_test.log"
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

wait_for_log() {
    local pattern="$1"
    local timeout_sec="$2"
    local i
    for ((i = 0; i < timeout_sec * 10; i++)); do
        if [ -f "$LOG" ] && grep -q "$pattern" "$LOG"; then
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
    echo "PASS: unit tests (test_logic.py)"
else
    echo "FAIL: unit tests (test_logic.py)"
    fail=$((fail + 1))
fi

# 2. Launch both nodes via launch file and wait until status_monitor logs IDLE
rm -f "$LOG"
ros2 launch cmd_vel_guard cmd_vel_guard.launch.py \
    max_linear_vel:=0.6 cmd_timeout:=0.4 > "$LOG" 2>&1 &
LAUNCH_PID=$!

if wait_for_log "State: IDLE" 15; then
    echo "PASS: launch and initial IDLE log"
else
    echo "FAIL: launch and initial IDLE log"
    fail=$((fail + 1))
fi

# 3. Run rclpy-based integration checks
if ! python3 - <<'PYEOF'
import math
import sys
import time

from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool


class GuardVerifier(Node):
    def __init__(self):
        super().__init__('guard_verifier')
        self.pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.vel_samples = []
        self.states = []
        self.latest_state = None
        self.latest_vx = None

        self.create_subscription(Twist, '/cmd_vel', self._vel_cb, 50)
        self.create_subscription(
            DiagnosticStatus, '/velocity_guard/status', self._status_cb, 50
        )
        self.estop_cli = self.create_client(SetBool, '/emergency_stop')
        self.set_param_cli = self.create_client(
            SetParameters, '/velocity_guard/set_parameters'
        )
        self.get_param_cli = self.create_client(
            GetParameters, '/velocity_guard/get_parameters'
        )

    def _vel_cb(self, msg: Twist):
        self.latest_vx = msg.linear.x
        self.vel_samples.append(msg.linear.x)

    def _status_cb(self, msg: DiagnosticStatus):
        kv = {item.key: item.value for item in msg.values}
        state = kv.get('state')
        if state is not None:
            self.latest_state = state
            self.states.append(state)

    def spin_until(self, predicate, timeout_sec=10.0):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def publish_while(self, vx: float, duration_sec: float, rate_hz=20.0):
        msg = Twist()
        msg.linear.x = vx
        period = 1.0 / rate_hz
        deadline = time.monotonic() + duration_sec
        next_pub = time.monotonic()
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_pub:
                self.pub.publish(msg)
                next_pub = now + period
            rclpy.spin_once(self, timeout_sec=0.02)

    def call_service(self, client, req, name: str, timeout_sec=10.0):
        if not client.wait_for_service(timeout_sec=timeout_sec):
            raise RuntimeError(f'Service not available: {name}')
        future = client.call_async(req)
        if not self.spin_until(future.done, timeout_sec=timeout_sec):
            raise RuntimeError(f'Service call timed out: {name}')
        return future.result()

    def set_double_param(self, name: str, value: float):
        param = Parameter(
            name=name,
            value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE,
                double_value=value,
            ),
        )
        res = self.call_service(
            self.set_param_cli,
            SetParameters.Request(parameters=[param]),
            'set_parameters',
        )
        return res.results[0]

    def get_double_param(self, name: str):
        res = self.call_service(
            self.get_param_cli,
            GetParameters.Request(names=[name]),
            'get_parameters',
        )
        return res.values[0].double_value


def main():
    rclpy.init()
    node = GuardVerifier()
    failures = 0

    def report(ok: bool, label: str, detail: str = ''):
        nonlocal failures
        if ok:
            print(f'PASS: {label}', flush=True)
        else:
            failures += 1
            suffix = f' ({detail})' if detail else ''
            print(f'FAIL: {label}{suffix}', flush=True)

    try:
        connected = node.spin_until(
            lambda: (
                node.pub.get_subscription_count() >= 1
                and node.latest_state == 'IDLE'
            ),
            timeout_sec=15.0,
        )
        report(
            connected,
            'connected to velocity_guard in IDLE state',
            f'subs={node.pub.get_subscription_count()}, state={node.latest_state}',
        )
        if not connected:
            return 1

        # Velocity clamp (limit is 0.6 m/s from launch arg)
        node.vel_samples.clear()
        node.states.clear()
        node.publish_while(2.0, 1.0)
        vals = list(node.vel_samples)
        clamped_ok = bool(vals) and 0.0 < max(vals) <= 0.6001
        detail = (
            f'n={len(vals)}, min={min(vals):.3f}, max={max(vals):.3f}'
            if vals
            else 'no /cmd_vel samples'
        )
        print(f'  /cmd_vel stats: {detail}', flush=True)
        report(clamped_ok, 'velocity clamped within 0.6 m/s', detail)
        report(
            'CLAMPED' in node.states,
            'status transitioned to CLAMPED',
            f'states={sorted(set(node.states))}',
        )

        # Timeout stop (cmd_timeout is 0.4 s)
        node.states.clear()
        timed_out = node.spin_until(
            lambda: 'TIMEOUT' in node.states, timeout_sec=5.0
        )
        stopped = node.spin_until(
            lambda: node.latest_vx is not None and abs(node.latest_vx) <= 1e-6,
            timeout_sec=3.0,
        )
        report(
            timed_out and stopped,
            'status transitioned to TIMEOUT and stopped',
            f'timed_out={timed_out}, latest_vx={node.latest_vx}',
        )

        # Normal command -> ACTIVE
        node.states.clear()
        node.publish_while(0.2, 0.5)
        active = 'ACTIVE' in node.states or node.spin_until(
            lambda: 'ACTIVE' in node.states, timeout_sec=2.0
        )
        report(
            active,
            'status transitioned to ACTIVE',
            f'states={sorted(set(node.states))}',
        )

        # NaN rejection -> INVALID_CMD
        node.states.clear()
        node.publish_while(math.nan, 0.3)
        invalid = 'INVALID_CMD' in node.states or node.spin_until(
            lambda: 'INVALID_CMD' in node.states, timeout_sec=2.0
        )
        report(
            invalid,
            'NaN rejected and status transitioned to INVALID_CMD',
            f'states={sorted(set(node.states))}',
        )

        # Emergency stop engage
        node.states.clear()
        res_on = node.call_service(
            node.estop_cli, SetBool.Request(data=True), 'emergency_stop'
        )
        is_estop = node.spin_until(
            lambda: node.latest_state == 'ESTOP', timeout_sec=5.0
        )
        report(
            res_on.success and is_estop,
            'emergency stop engaged and status is ESTOP',
            f'success={res_on.success}, state={node.latest_state}',
        )

        # Commands blocked during ESTOP
        node.vel_samples.clear()
        node.publish_while(0.5, 0.5)
        estop_vals = list(node.vel_samples)
        blocked_ok = bool(estop_vals) and all(
            abs(v) <= 1e-6 for v in estop_vals
        )
        report(
            blocked_ok,
            'commands blocked at 0.0 during ESTOP',
            f'n={len(estop_vals)}, sample={estop_vals[:5]}',
        )

        # Emergency stop release -> IDLE
        res_off = node.call_service(
            node.estop_cli, SetBool.Request(data=False), 'emergency_stop'
        )
        back_idle = node.spin_until(
            lambda: node.latest_state == 'IDLE', timeout_sec=5.0
        )
        report(
            res_off.success and back_idle,
            'emergency stop released and returned to IDLE',
            f'success={res_off.success}, state={node.latest_state}',
        )

        # Dynamic parameter validation
        bad = node.set_double_param('max_linear_vel', -1.0)
        good = node.set_double_param('max_linear_vel', 0.3)
        val = node.get_double_param('max_linear_vel')
        param_ok = (not bad.successful) and good.successful and abs(val - 0.3) < 1e-6
        report(
            param_ok,
            'dynamic parameter validation',
            f'bad={bad.successful} ({bad.reason}), good={good.successful}, get={val}',
        )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return 0 if failures == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
PYEOF
then
    fail=$((fail + 1))
fi

# 4. Stop launch cleanly so logs are flushed before inspection
stop_launch

# 5. Verify status_monitor logged every state transition
missing=0
for state in IDLE CLAMPED TIMEOUT ACTIVE INVALID_CMD ESTOP; do
    if ! grep -q "State: $state" "$LOG"; then
        echo "FAIL: status_monitor log missing State: $state"
        missing=1
    fi
done
if [ "$missing" -eq 0 ]; then
    echo "PASS: status_monitor logged all state transitions"
else
    fail=$((fail + 1))
fi

# 6. Verify no Traceback in launch log
if ! grep -q "Traceback" "$LOG"; then
    echo "PASS: clean shutdown without Traceback"
else
    echo "FAIL: Traceback found in launch log"
    fail=$((fail + 1))
fi

if [ "$fail" -ne 0 ]; then
    echo "RESULT: FAIL"
    echo "--- launch log ---"
    cat "$LOG"
    exit 1
fi
echo "RESULT: ALL PASS"