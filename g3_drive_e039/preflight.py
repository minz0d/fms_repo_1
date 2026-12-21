"""PC 2 preflight. Read DDS and query state services without starting a ROS daemon."""
import json
import math
from pathlib import Path
import time

import numpy as np
from PIL import Image
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener


def map_reference():
    path = Path(__file__).resolve().parent / 'overlay/slam_reference/map_clean.yaml'
    cfg = yaml.safe_load(path.read_text())
    with Image.open(path.parent / cfg['image']) as image:
        gray = np.asarray(image.convert('L'), dtype=float)
    probability = (255 - gray) / 255
    cells = np.full(gray.shape, -1, dtype=np.int8)
    cells[probability > cfg['occupied_thresh']] = 100
    cells[probability < cfg['free_thresh']] = 0
    return cfg, np.flipud(cells)


def yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


class Check(Node):
    def __init__(self):
        super().__init__('g3_preflight', enable_rosout=False, start_parameter_services=False)
        self.cfg, self.reference = map_reference()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.guard = None
        self.times = {}
        self.stamps = {}
        self.battery = {}
        self.map_ok = None
        self.create_subscription(String, '/amode/guard_status', self.on_guard, 5)
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for name, msg_type in (('/odom', Odometry), ('/scan', LaserScan)):
            self.create_subscription(msg_type, name, lambda m, k=name: self.stamp(k, m),
                                     qos_profile_sensor_data)
        for field in ('voltage', 'percent'):
            self.create_subscription(Float32, '/battery/'+field,
                                     lambda m, k=field: self.battery.update({k: m.data}),
                                     qos_profile_sensor_data)
        self.check_clients = {n: self.create_client(GetState, '/'+n+'/get_state')
                              for n in ('amcl', 'map_server')}
        self.check_clients['guard'] = self.create_client(GetParameters, '/amode_pinky_guard/get_parameters')
        self.replies = {}

    def stamp(self, name, msg):
        s = msg.header.stamp
        value = s.sec*1_000_000_000+s.nanosec
        if value > self.stamps.get(name, 0):
            if name in self.stamps:
                self.times[name] = time.monotonic()
            self.stamps[name] = value

    def on_guard(self, msg):
        try:
            self.guard = json.loads(msg.data)['armed']
            self.times['guard'] = time.monotonic()
        except (ValueError, KeyError, TypeError):
            self.guard = None

    def on_map(self, msg):
        p = msg.info.origin
        xyh = (p.position.x, p.position.y, yaw(p.orientation))
        self.map_ok = (msg.header.frame_id.lstrip('/') == 'map'
                       and (msg.info.height, msg.info.width) == self.reference.shape
                       and abs(msg.info.resolution-self.cfg['resolution']) < 1e-6
                       and np.allclose(xyh, self.cfg['origin'], atol=1e-5)
                       and np.array_equal(msg.data, self.reference.ravel()))

    def request(self):
        for name, client in self.check_clients.items():
            if name not in self.replies and client.service_is_ready():
                req = (GetParameters.Request(names=['scan_yaw', 'scan_x']) if name == 'guard'
                       else GetState.Request())
                self.replies[name] = client.call_async(req)

    def issues(self):
        now = time.monotonic()
        names = self.get_node_names()
        for name in ('goal_stop', 'amode_drive_brain'):
            if name in names:
                yield f'{name} 실행 중. 기존 PC 3 목표 수신기와 PC 2 주행기를 종료하세요.'
        for topic in ('/amode/cmd_vel', '/amode/mission'):
            owners = [p.node_name for p in self.get_publishers_info_by_topic(topic)]
            if owners:
                yield f'{topic} 발행 중. 기존 제어 프로그램을 종료하세요. {owners}'
        owners = [p.node_name for p in self.get_publishers_info_by_topic('/cmd_vel')]
        if owners != ['amode_pinky_guard']:
            yield f'/cmd_vel 발행기는 Pinky 가드 하나여야 합니다. 현재 {owners}'
        if self.count_publishers('/amode/guard_status') != 1 or names.count('amode_pinky_guard') != 1:
            yield 'Pinky 2에서 가드 한 개만 실행하고 ROS_DOMAIN_ID=31을 확인하세요.'
        if self.guard is not False or now - self.times.get('guard', 0.) > 1.4:
            yield 'Pinky 4에서 /amode/arm에 false를 보내고 guard_status 수신을 확인하세요.'
        for name in ('/odom', '/scan'):
            if self.count_publishers(name) != 1 or now - self.times.get(name, 0.) > 1.0:
                yield f'{name} 발행기 한 개와 연속된 시각이 필요합니다. Pinky 1과 Wi-Fi를 확인하세요.'
        for name in ('map_server', 'amcl'):
            f = self.replies.get(name)
            if not f or not f.done() or f.result().current_state.id != 3:
                yield f'/{name} active 상태를 확인하지 못했습니다. PC 1에서 run_localization.sh를 확인하세요.'
        if self.map_ok is not True or self.count_publishers('/map') != 1:
            yield 'G3 실측 지도와 일치하는 /map 한 개가 필요합니다. PC 1 위치추정 설정을 확인하세요.'
        try:
            self.tf.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            yield 'map → base_footprint TF 없음. 가드 해제 후 PC 1에서 run_relocalize.sh를 실행하세요.'
        try:
            laser = self.tf.lookup_transform('base_footprint','rplidar_link',Time()).transform
            if (abs(math.remainder(yaw(laser.rotation)-math.pi,2*math.pi))>.01
                    or abs(laser.translation.x+.017)>.002 or abs(laser.translation.y)>.002):
                yield '이 Pinky의 LiDAR 위치가 측정 기준과 다릅니다. 장착 위치와 TF를 확인하세요.'
        except TransformException:
            yield 'base_footprint → rplidar_link TF 없음. Pinky 1 장치와 TF를 확인하세요.'
        f = self.replies.get('guard')
        if not f or not f.done():
            yield '가드 설정 조회 실패. /amode_pinky_guard/get_parameters 서비스와 연결을 확인하세요.'
        else:
            values = f.result().values
            if (len(values) != 2 or any(p.type != ParameterType.PARAMETER_DOUBLE for p in values)
                    or not abs(math.remainder(values[0].double_value-math.pi, 2*math.pi)) < .01
                    or not abs(values[1].double_value+.017) < .001):
                yield ('Pinky 가드의 LiDAR 설정이 다릅니다. 가드 해제 후 Pinky 2에서 기존 프로그램을 '
                       '종료하고 pinky_guard.sh로 재시작하세요. scan_yaw=π, scan_x=-0.017')
        if 'voltage' in self.battery and not self.battery['voltage'] >= 6.8:
            yield 'Pinky 저전압입니다. 충전 또는 배터리 교체 후 다시 확인하세요.'

    def verify(self):
        t0 = time.monotonic()
        next_check = t0 + 2.5
        while time.monotonic() < t0 + 9.:
            rclpy.spin_once(self, timeout_sec=.1)
            self.request()
            if time.monotonic() >= next_check:
                errors = list(self.issues())
                # The robot publishes voltage only once per five seconds.
                if not errors and ('voltage' in self.battery or time.monotonic()-t0 >= 6.5
                                   or not self.count_publishers('/battery/voltage')):
                    break
                next_check = time.monotonic()+.25
        else:
            errors = list(self.issues())
        print('Pinky 배터리', ' '.join(f'{k}={x:.2f}' for k,x in self.battery.items())
              or '값 미수신. Pinky 3에서 battery 명령으로 확인하세요.')
        if errors:
            raise SystemExit('\n'.join('확인 필요  '+error for error in errors))
        print('G3 지도, AMCL, 센서, 가드 해제 및 제어 프로그램 중복 여부 확인 완료.')


if __name__ == '__main__':
    rclpy.init()
    node = Check()
    try:
        node.verify()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
