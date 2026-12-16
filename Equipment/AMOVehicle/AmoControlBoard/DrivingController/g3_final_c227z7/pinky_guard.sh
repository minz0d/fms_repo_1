#!/usr/bin/env bash
# Run in Pinky 2 after the previous camera + guard have exited.
# Also accepts an SSH pipe: ssh pinky@<robot> 'bash -s' < pinky_guard.sh
set -eo pipefail
source /opt/ros/jazzy/setup.bash
set -u
client=${SSH_CLIENT:-}
host=${1:-${client%% *}}
[[ -n "$host" ]] || { echo '노트북에서 SSH로 접속하거나 노트북 IPv4 주소를 인수로 지정하세요.' >&2; exit 1; }
cd "$HOME/amode_basic_drive"
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=30
export PYTHONDONTWRITEBYTECODE=1
if pgrep -f '(^|/)python3([.][0-9]+)? .*amode_drive[.]ros[.](pinky_guard|camera_sender)( |$)' >/dev/null; then
    echo '기존 Pinky 가드 또는 카메라가 실행 중입니다. 가드 해제 후 기존 창에서 Ctrl+C를 누르세요.' >&2
    exit 1
fi
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/amode-pinky-g3-$(id -u).lock"
flock -n 9 || { echo 'G3 가드가 이미 실행 중입니다.' >&2; exit 1; }
echo "G3 Pinky · ROS_DOMAIN_ID=30 · $host · scan_yaw=π · scan_x=-0.017 · armed=false"
children=()
cleanup() {
    trap - EXIT
    trap '' INT HUP TERM
    for child in "${children[@]}"; do
        kill -TERM "$child" 2>/dev/null || true
    done
    for child in "${children[@]}"; do
        wait "$child" 2>/dev/null || true
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP
# Keep the guard's own output alive until its final stop has been sent.
# The module's normal signal handler can close DDS before its finally block.
python3 -u - --ros-args -p armed:=false -p scan_yaw:=3.14159265 -p scan_x:=-0.017 -p stop_m:=0.0 <<'PY' &
import signal
import time
import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from amode_drive.ros.pinky_guard import PinkyGuard

stopping = False
def stop(*args):
    global stopping
    stopping = True

for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, stop)
class G3Guard(PinkyGuard):
    scan_received = -float('inf')

    def on_scan(self, msg):
        if (msg.header.frame_id.strip('/') != 'rplidar_link'
                or sum(msg.range_min < x < msg.range_max for x in msg.ranges) < 30):
            self.scan_received = -float('inf')
            return
        super().on_scan(msg)
        self.scan_received = time.monotonic()

    def tick(self):
        if self.armed and time.monotonic()-self.scan_received > .55:
            self.armed = False
            self.out.publish(Twist())
            self.get_logger().warn('scan stale or invalid: disarmed')
        super().tick()

rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
guard = G3Guard()
try:
    while rclpy.ok() and not stopping:
        rclpy.spin_once(guard, timeout_sec=.05)
finally:
    guard.armed = False
    if rclpy.ok():
        for i in range(3):
            guard.out.publish(Twist())
            time.sleep(.05)
    guard.destroy_node()
    rclpy.try_shutdown()
PY
children+=("$!")
# The camera module normally keeps spinning after the capture thread ends.
# Propagate a failed capture to the supervisor, even if rpicam never starts.
python3 -u - --ros-args -p "host:=$host" -p vehicle:=1 <<'PY' &
import rclpy
from rclpy.executors import ExternalShutdownException
from amode_drive.ros import camera_sender

capture = camera_sender.CameraSender.rpicam
def watched_capture(node):
    try:
        capture(node)
    finally:
        rclpy.try_shutdown()

camera_sender.CameraSender.rpicam = watched_capture
try:
    camera_sender.main()
except ExternalShutdownException:
    pass
PY
children+=("$!")
result=0
wait -n "${children[@]}" || result=$?
echo '가드 또는 카메라가 종료되어 이 스크립트가 시작한 두 프로세스를 함께 종료합니다.' >&2
exit "$result"
