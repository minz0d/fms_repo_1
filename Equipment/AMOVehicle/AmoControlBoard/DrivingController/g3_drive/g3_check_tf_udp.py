"""Require live map -> odom inside the drive container before ROS launch."""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def check(n):
    fresh = {}
    stamps = {}
    counts = {}
    def observe(k, stamp, past, future):
        now = n.get_clock().now().nanoseconds
        t = stamp.sec*1_000_000_000+stamp.nanosec
        if -future <= (now-t)*1e-9 <= past and t > stamps.get(k, 0):
            counts[k] = counts.get(k,0)+1
            stamps[k] = t
            fresh[k] = time.monotonic()

    def tf(msg):
        for t in msg.transforms:
            if t.header.frame_id.strip('/') == 'map' and t.child_frame_id.strip('/') == 'odom':
                v,q = t.transform.translation,t.transform.rotation
                if all(math.isfinite(a) for a in (v.x,v.y,q.x,q.y,q.z,q.w)):
                    observe('tf', t.header.stamp, .45, 1.25)

    def guard(msg):
        try:
            disarmed = json.loads(msg.data)['armed'] is False
        except (KeyError,ValueError,TypeError):
            disarmed = False
        if not disarmed:
            raise SystemExit('시작 중단. 위 4에서 가드 해제 상태를 확인하세요.')
        fresh['guard']=time.monotonic()

    n.create_subscription(TFMessage,'/tf',tf,qos_profile_sensor_data)
    n.create_subscription(String,'/amode/guard_status',guard,5)
    end = time.monotonic()+9
    while time.monotonic()<end:
        rclpy.spin_once(n,timeout_sec=.1)
        now=time.monotonic()
        if (counts.get('tf',0)>=5 and now-fresh['tf']<.35
                and now-fresh.get('guard',-math.inf)<1.
                and n.count_publishers('/amode/guard_status')==1):
            print('G3 TF OK | map -> odom | UDPv4 | armed=false')
            return
    raise SystemExit(f"시작 중단. 컨테이너 TF 갱신 {counts.get('tf',0)}건. "
                     "AMCL과 가드 상태를 확인하세요.")


if __name__ == '__main__':
    rclpy.init()
    n=Node('g3_udp_tf_check',enable_rosout=False,start_parameter_services=False)
    try:
        check(n)
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
