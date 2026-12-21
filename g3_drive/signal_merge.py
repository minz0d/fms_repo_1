"""Signal merger on the driving laptop: Main Control first, the camera as a check.

Inputs (std_msgs/String JSON):
    /amode/signals_fms     {"heads": {"TL-W": "RED", ...}, "source": "main_control"}
                           Main Control's signal plan, 5 Hz (signal_feed.py).
    /amode/signals_vision  {"heads": {"<head>": "RED|YELLOW|GREEN"}, ...}
                           the AI PC camera's light (vision_bridge with
                           signals_topic:=/amode/signals_vision), only while seen.
Output, 5 Hz, for the driving: /amode/signals {"heads": {...}, "source": ...}.

Rules: Main Control decides. A fresh camera light can only make a head more
cautious (green -> yellow or red), never less; the camera sees the light in front
of this robot, which is the only head this robot's driving reads at a stop line.
Without Main Control the camera alone decides; without either nothing is sent and
the driving treats the junction as unknown (it stops at the line). Each
disagreement is counted and reported on /amode/signal_check once a second.

    python3 signal_merge.py --ros-args -p fresh_s:=1.5
"""

from __future__ import annotations

import json

RANK = {'GREEN': 0, 'YELLOW': 1, 'RED': 2}  # Higher is more cautious.


def heads_of(text):
    try:
        doc = json.loads(text)
    except (TypeError, ValueError):
        return {}
    heads = doc.get('heads') if isinstance(doc, dict) else None
    if not isinstance(heads, dict):
        return {}
    return {str(k): str(v).upper() for k, v in heads.items() if str(v).upper() in RANK}


def camera_light(heads):
    """The most cautious light the camera reports (it sees one light at a time)."""
    if not heads:
        return None
    return max(heads.values(), key=RANK.__getitem__)


def merge(fms, camera, fms_fresh, camera_fresh):
    """(heads, source, disagreement) from the two inputs."""
    light = camera_light(camera) if camera_fresh else None
    if fms_fresh and fms:
        out, differs = {}, False
        for head, state in fms.items():
            if light is not None and RANK[light] > RANK[state]:
                out[head], differs = light, True
            else:
                out[head] = state
        if light is not None and all(RANK[light] < RANK[s] for s in fms.values()):
            differs = True  # The camera sees green where every head is red.
        source = 'main_control+camera' if light is not None else 'main_control'
        return out, source, differs
    if light is not None:
        return dict.fromkeys(camera, light), 'camera', False
    return {}, '', False


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    class Merger(Node):
        def __init__(self):
            super().__init__('amode_signal_merge')
            self.fresh_s = float(self.declare_parameter('fresh_s', 1.5).value)
            self.fms = self.camera = {}
            self.fms_t = self.camera_t = -1e9
            self.checks = self.disagreements = 0
            self.out = self.create_publisher(String, '/amode/signals', 10)
            self.check = self.create_publisher(String, '/amode/signal_check', 1)
            self.create_subscription(String, '/amode/signals_fms', self.on_fms, 10)
            self.create_subscription(String, '/amode/signals_vision', self.on_cam, 10)
            self.create_timer(0.2, self.tick)
            self.create_timer(1.0, self.report)
            self.last = ('', {})
            self.get_logger().info('signal merger: Main Control first, camera checks')

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_fms(self, msg):
            self.fms, self.fms_t = heads_of(msg.data), self.now()

        def on_cam(self, msg):
            self.camera, self.camera_t = heads_of(msg.data), self.now()

        def tick(self):
            t = self.now()
            heads, source, differs = merge(
                self.fms,
                self.camera,
                t - self.fms_t <= self.fresh_s,
                t - self.camera_t <= self.fresh_s,
            )
            if t - self.camera_t <= self.fresh_s and t - self.fms_t <= self.fresh_s:
                self.checks += 1
                if differs:
                    self.disagreements += 1
                    self.get_logger().warn(
                        f'signal check: FMS {self.fms} vs camera {self.camera}',
                        throttle_duration_sec=2.0,
                    )
            self.last = (source, heads)
            if heads:
                self.out.publish(
                    String(data=json.dumps({'heads': heads, 'source': source}))
                )

        def report(self):
            t = self.now()
            doc = {
                'source': self.last[0],
                'heads': self.last[1],
                'fms_age_s': round(t - self.fms_t, 2),
                'camera_age_s': round(t - self.camera_t, 2),
                'checks': self.checks,
                'disagreements': self.disagreements,
            }
            self.check.publish(String(data=json.dumps(doc)))

    rclpy.init()
    node = Merger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
