"""Passive PC 3 observer. Only an explicit G3 start opens a recording.

MP4 is a fixed-rate sample reel. JSONL maps each written frame to its original
camera stamp and monotonic arrival time, including gaps between frames.
"""
from datetime import datetime
import json
from pathlib import Path
import queue
import threading
import time
import uuid

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from signal_v2.recording import LampFrames, compose

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None

FPS = 8
MAX_SECONDS = 300
GUIDE = '/pinky_1/amode/guide_debug'
LANE = '/pinky_1/amode/lane_sides_debug/compressed'


def read_json(msg):
    if len(msg.data) > 65536:
        return {}
    try:
        data = json.loads(msg.data)
        return data if isinstance(data, dict) else {}
    except (ValueError, RecursionError):
        return {}


class Recording:
    """Owned exclusively by the writer thread."""
    def __init__(self, run_id):
        self.run_id = run_id
        directory = Path.home() / 'amode_runs'
        directory.mkdir(parents=True, exist_ok=True)
        stem = f'g3_{datetime.now():%Y%m%d_%H%M%S}_{uuid.uuid4().hex[:10]}'
        self.log = (directory / f'{stem}.jsonl').open('x', encoding='utf-8')
        self.path = directory / f'{stem}.mp4'
        self.video = None
        self.frames = 0
        self.video_failed = cv2 is None
        self.flush_at = 0.
        print('기록 시작', self.log.name)

    def write(self, row, msg):
        jpeg = row.pop("_matched_jpeg", None)
        if msg is not None:
            if self.video_failed:
                return
            try:
                self.frame(row, msg, jpeg)
            except Exception as exc:
                self.video_failed = True
                row['video_error'] = str(exc)
                print('영상 저장 오류, JSONL 기록 유지', exc)
        self.log.write(json.dumps(row, ensure_ascii=False) + '\n')
        if row['kind'] == 'event' or row['elapsed_s'] >= self.flush_at:
            self.log.flush()
            self.flush_at = row['elapsed_s'] + 1.

    def frame(self, row, msg, jpeg):
        data = np.frombuffer(msg.data, dtype=np.uint8)
        if isinstance(msg, CompressedImage):
            image = cv2.imdecode(data, cv2.IMREAD_COLOR)
            if image is None:
                row['skipped'] = 'decode'
                return
        else:
            h, w = msg.height, msg.width
            if (msg.encoding not in ('rgb8', 'bgr8') or not h or not w
                    or msg.step < w * 3 or data.size < msg.step * h):
                row['skipped'] = 'format'
                return
            image = np.ndarray((h, w, 3), np.uint8, buffer=data, strides=(msg.step, 3, 1))
            if msg.encoding == 'rgb8':
                image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        image = cv2.resize(image, (640, 480))
        if self.video is None:
            self.video = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*'mp4v'),
                                         FPS, (1024, 480))
            if not self.video.isOpened():
                raise RuntimeError('mp4v encoder unavailable')
        label = f"{row['elapsed_s']:.2f}s {row['mode']} {row['state']}"
        for c, thickness in ((0, 3), (255, 1)):
            cv2.putText(image, label, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, .5, (c,c,c), thickness)
        try:
            image = compose(cv2, np, image, row, jpeg)
        except Exception as error:
            # The extra display must never end an existing drive recording.
            row['panel_error'] = type(error).__name__
            image = cv2.copyMakeBorder(image, 0, 0, 0, 384, cv2.BORDER_CONSTANT)
        self.video.write(image)
        row['frame_index'] = self.frames
        self.frames += 1

    def close(self):
        try:
            if self.video is not None:
                self.video.release()
        finally:
            self.log.close()
        print('기록 종료', self.log.name, f'{self.frames} frames',
              self.path if self.frames else '저장된 영상 없음')


class Monitor(Node):
    def __init__(self):
        super().__init__('g3_monitor', enable_rosout=False, start_parameter_services=False)
        self.run_id = None
        self.video_sub = None
        self.topic = None
        self.jobs = queue.Queue(maxsize=32)
        self.done = threading.Event()
        self.writer = threading.Thread(target=self.record, daemon=True)
        self.writer.start()
        self.create_subscription(String, '/amode/g3_event', self.event, 20)
        self.create_subscription(String, '/amode/drive_status', self.status, qos_profile_sensor_data)
        self.lights = LampFrames()
        self.create_timer(.015, self.poll_lamp)
        self.create_timer(.5, self.check)
        print('G3 z26 모니터 대기 중 | V2 BOX REC | 주행 시작 시 ~/amode_runs에 녹화합니다.')
        if cv2 is None:
            print('OpenCV를 찾지 못해 JSONL만 기록합니다.')

    def poll_lamp(self):
        if self.run_id is not None and self.lights.head:
            try:
                self.lights.poll()
            except (OSError, TypeError, ValueError, RecursionError):
                self.lights.sample = None

    def record(self):
        run = None
        try:
            while not self.done.is_set() or not self.jobs.empty():
                try:
                    row, msg = self.jobs.get(timeout=.2)
                except queue.Empty:
                    continue
                try:
                    if row['kind'] == 'event' and row['data'].get('event') == 'start':
                        if run:
                            run.close()
                        run = Recording(row['id'])
                    if run and row['id'] == run.run_id:
                        run.write(row, msg)
                        if row['kind'] == 'end':
                            run.close()
                            run = None
                except Exception as exc:
                    print('기록 중단', exc)
                    if run:
                        try:
                            run.close()
                        except Exception as err:
                            print('파일 마감 오류', err)
                    run = None
        finally:
            if run:
                run.close()

    def save(self, kind, msg=None, **fields):
        # Reserve room for events and the terminal marker even under disk pressure.
        if self.jobs.qsize() >= {'frame': 4, 'status': 12, 'event': 28}.get(kind, 32):
            self.dropped += 1
            return
        row = dict(kind=kind, id=self.run_id, mode=self.mode, wall_ns=time.time_ns(),
                   elapsed_s=round(time.monotonic()-self.started, 6), **fields)
        try:
            self.jobs.put_nowait((row, msg))
        except queue.Full:
            self.dropped += 1

    def select(self, topic):
        if self.topic == topic:
            return
        if self.video_sub is not None:
            self.destroy_subscription(self.video_sub)
            self.video_sub = None
        self.topic = topic
        if topic and cv2 is not None:
            self.last_image = time.monotonic()
            self.sample_at = 0.
            kind = CompressedImage if topic.endswith('/compressed') else Image
            self.video_sub = self.create_subscription(
                kind, topic, lambda msg: self.image(msg, topic), qos_profile_sensor_data)

    def finish(self, reason):
        if self.run_id is not None:
            self.save('end', reason=reason, queue_drops=self.dropped)
            self.run_id = None
            self.select(None)
            self.lights.reset()

    def event(self, msg):
        item = read_json(msg)
        event, key = item.get('event'), item.get('id')
        if not isinstance(event, str):
            return
        print(f"[{event}] {item.get('mode','')} {item.get('message','')}")
        if event == 'start' and isinstance(key, str) and key and self.run_id != key:
            self.finish('replaced')
            self.run_id = key
            self.started = time.monotonic()
            self.mode = self.state = ''
            self.dropped = self.status_at = self.print_at = 0
        if self.run_id is None or key != self.run_id:
            return
        if event in ('stage', 'start'):
            self.mode = item.get('mode', '')
            words = str(item.get('message','')).split()
            self.lights.reset(item.get('stage_id'), words[-1] if words and event == 'stage' else None)
            self.poll_lamp()
            self.select(LANE if self.mode == 'VLC' else GUIDE + '/compressed')
        self.save('event', data=item)
        if event in ('arrived', 'abort'):
            self.finish(event)

    def status(self, msg):
        now = time.monotonic()
        if self.run_id is None or now < self.status_at:
            return
        data = read_json(msg)
        if not data:
            return
        self.status_at = now + .2
        self.state = str(data.get('state', ''))[:42]
        self.save('status', data=data)
        if now >= self.print_at:
            self.print_at = now + 2.
            print(f"[{self.mode}] {self.state} {data.get('source','')} "
                  f"v={data.get('v')} w={data.get('w')}")

    def image(self, msg, topic):
        now = time.monotonic()
        if self.run_id is None or topic != self.topic or now < self.sample_at:
            return
        if not 0 < len(msg.data) <= 8_000_000:
            return
        self.last_image = now
        self.sample_at = now + 1/FPS
        stamp = msg.header.stamp
        camera_ns = stamp.sec*1_000_000_000 + stamp.nanosec
        self.poll_lamp()
        light, jpeg = self.lights.snapshot(camera_ns)
        self.save('frame', msg, topic=topic, state=self.state,
                  camera_ns=camera_ns, lamp=light, _matched_jpeg=jpeg)

    def check(self):
        if self.run_id is None:
            return
        if time.monotonic() - self.started >= MAX_SECONDS:
            print('5분 기록 한도 도달. 모니터가 진행 중인 주행을 정지시키지는 않습니다.')
            self.finish('recording_limit')
        elif (cv2 is not None and self.topic == GUIDE + '/compressed'
              and time.monotonic() - self.last_image > 2.):
            self.select(GUIDE)


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.finish('monitor_exit')
        node.done.set()
        node.writer.join(timeout=4.)
        if node.writer.is_alive():
            print('저장 지연으로 마지막 영상이 불완전할 수 있습니다.')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
