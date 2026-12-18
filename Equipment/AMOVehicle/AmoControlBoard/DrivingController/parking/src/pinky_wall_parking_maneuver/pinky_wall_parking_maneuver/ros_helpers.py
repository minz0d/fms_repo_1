"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/ros_helpers.py

노드 공용 작은 도구 (ROS 쪽: tf, 메시지, spin)

역할: 주차 노드들이 함께 쓰는 ROS 도구. dataclass 파라미터 선언, 라이다 장착 자세 (tf), 기어 목록 -> nav_msgs/Path,
      속도 명령, 영상 -> rgb, Ctrl+C 를 놓치지 않는 spin (시뮬 시간이 멈춰도 period 마다
      깨어남, 무시된 SIGINT 복구), 노드 실행 run (main 공용). 자세 계산 (compose 등) 은 pose_math.
실행: 라이브러리 (노드에서 호출).
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 삼각 함수
import signal  # SIGINT 처리기
from dataclasses import fields  # 파라미터 항목

import rclpy  # spin

# --- ROS 2, 외부 라이브러리 -------------------------------------------------------
from cv_bridge import CvBridgeError  # 영상 형식 오류
from geometry_msgs.msg import (
    PoseStamped,  # 경로 점
    Twist,  # 속도 명령
)
from nav_msgs.msg import Path  # 경로
from rclpy.executors import (
    ExternalShutdownException,  # launch 종료 (SIGINT 처리 후)
    MultiThreadedExecutor,  # 실행 줄 여럿 (탐색 노드: 영상 줄 + 센서 줄)
)
from rclpy.signals import SignalHandlerOptions  # Ctrl+C 직접 처리
from rclpy.time import Time  # tf 최신

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import yaw_of  # 쿼터니언 -> yaw


def declare(node, cls):
    """ROS 파라미터를 dataclass 항목과 같은 이름으로 선언하고, 값을 채운 객체를 돌려줌."""
    base = cls()
    return cls(
        **{
            f.name: node.declare_parameter(f.name, getattr(base, f.name)).value
            for f in fields(cls)
        }
    )


def lidar_mount(buf, frame, yaw_offset_deg):
    """Return the lidar pose (x, y, yaw) in base_footprint from tf plus the mount yaw
    correction, or None if unknown.
    """
    if not buf.can_transform('base_footprint', frame, Time()):
        return None
    t = buf.lookup_transform('base_footprint', frame, Time()).transform
    return (
        t.translation.x,
        t.translation.y,
        yaw_of(t.rotation) + math.radians(yaw_offset_deg),
    )


def spin(node, period=0.1, threads=1):
    """Spin until Ctrl+C or shutdown, waking every period s (wall clock) so Ctrl+C is
    seen even if sim time stops. threads > 1: a multi-threaded executor (callbacks of
    different callback groups run at the same time).

    rclpy.spin waits inside C until a callback is ready; with sim-time timers and a
    stopped /clock nothing becomes ready and KeyboardInterrupt (SignalHandlerOptions.NO)
    is never raised.
    A process started with & from a non-interactive shell inherits SIGINT ignored, and
    Python then installs no KeyboardInterrupt handler, so it is installed here
    explicitly.
    Shutdown from outside (rclpy's own signal handler, launch stop) raises
    ExternalShutdownException: also normal.
    """
    signal.signal(signal.SIGINT, signal.default_int_handler)
    ex = MultiThreadedExecutor(num_threads=threads) if threads > 1 else None
    if ex is not None:
        ex.add_node(node)
    try:
        while rclpy.ok():
            if ex is None:
                rclpy.spin_once(node, timeout_sec=period)
            else:
                ex.spin_once(timeout_sec=period)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if ex is not None:
            ex.shutdown()  # 돌던 콜백이 끝날 때까지


def run(make, args=None, halt=False, threads=1):
    """Run the node make() until Ctrl+C or shutdown (the shared body of each node's
    main). threads: executor threads (spin).

    halt: the node drives the robot, so Ctrl+C is handled here (SignalHandlerOptions.NO
          keeps publishing possible)
    and node.halt() sends stop commands before the node is destroyed.
    """
    rclpy.init(
        args=args,
        **({'signal_handler_options': SignalHandlerOptions.NO} if halt else {}),
    )
    node = make()
    try:
        spin(node, threads=threads)
    finally:
        if halt:
            node.halt()  # Ctrl+C 에도 정지 명령
        node.destroy_node()
        rclpy.try_shutdown()


def to_rgb(bridge, msg, compressed, logger):
    """Return the rgb8 image of msg (CompressedImage if compressed), or None with a
    warning on a bad image.
    """
    try:
        return (
            bridge.compressed_imgmsg_to_cv2(msg, 'rgb8')
            if compressed
            else bridge.imgmsg_to_cv2(msg, 'rgb8')
        )
    except CvBridgeError as exc:  # 한 장 오류로 멈추지 않게
        logger.warn(f'image: {exc}')
        return None


def twist(v, w):
    """Return a geometry_msgs/Twist with linear x v and angular z w."""
    msg = Twist()
    msg.linear.x, msg.angular.z = float(v), float(w)
    return msg


def path_msg(gears, frame_id, stamp):
    """Return a nav_msgs/Path of all gear points."""
    path = Path()
    path.header.frame_id, path.header.stamp = frame_id, stamp
    for x, y, yaw in (q for pts, _ in gears for q in pts):
        pose = PoseStamped(header=path.header)
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z, pose.pose.orientation.w = (
            math.sin(yaw / 2),
            math.cos(yaw / 2),
        )
        path.poses.append(pose)
    return path
