"""A small kinematic world to check the brain before any hardware (simulated).

Cars are unicycles with command delay and a first order speed response.
Brain cars get drifting odometry, a noisy lane centre from the lane they are
physically in, LiDAR hits from the other cars and the simulated signal phase.
Scripted cars follow a route at a fixed speed and keep their distance.
"""

from __future__ import annotations

import math
import random
from collections import deque
from dataclasses import dataclass, field

from amode_drive.brain import Brain, Command, Sense
from amode_drive.follow import Limits, pursue
from amode_drive.geometry import Polyline, Pose, apply, apply_all, compose, inverse
from amode_drive.mission import Mission
from amode_drive.plan import DriveMap
from amode_drive.signals import heads_for, phase_at
from amode_drive.sim.sensors import Noise, lane_view, scan, too_close

DT = 0.01
BRAIN_DT = 0.05
LENGTH, WIDTH = 0.146, 0.12


@dataclass
class Car:
    name: str
    pose: Pose
    brain: Brain | None = None
    mission: Mission | None = None  # Scripted cars only.
    speed: float = 0.0  # Scripted cruise speed.
    v: float = 0.0
    w: float = 0.0
    odom: Pose = (0.0, 0.0, 0.0)
    queue: deque = field(default_factory=deque)
    last: Command | None = None
    trace: list = field(default_factory=list)
    views: deque = field(default_factory=deque)


class World:
    def __init__(self, dmap: DriveMap, seed: int = 1, signals: str = 'sim') -> None:
        self.dmap, self.t, self.cars = dmap, 0.0, []
        self.rng = random.Random(seed)
        self.noise = Noise()
        self.signals = signals  # sim or none
        self.collisions: list[tuple[float, str, str]] = []
        self.phase_offset = 0.0

    def add_brain(self, name: str, brain: Brain, stops, place_error=True) -> Car:
        lane, s = stops[0]
        nominal = self.dmap.graph.lanes[lane].at(s)
        err = (0.008, -0.006, math.radians(1.5)) if place_error else (0, 0, 0)
        car = Car(name, compose(nominal, err), brain=brain)
        car.odom = (0.0, 0.0, 0.0)
        brain.start(stops, car.odom, name)
        self.cars.append(car)
        return car

    def add_scripted(self, name: str, stops, speed: float) -> Car:
        mission = Mission(self.dmap, stops, name)
        car = Car(name, mission.start_pose, mission=mission, speed=speed)
        self.cars.append(car)
        return car

    def heads(self) -> dict[str, str]:
        if self.signals != 'sim':
            return {}
        return heads_for(phase_at(self.t, self.phase_offset), self.dmap.phases)

    def _brain_step(self, car: Car) -> None:
        cap = self.t - self.noise.lane_delay_s
        while len(car.views) > 1 and car.views[1][0] <= cap:
            car.views.popleft()
        view = car.views[0] if car.views and car.views[0][0] <= cap else None
        if self.rng.random() < self.noise.lane_drop:
            view = None
        others = [c.pose for c in self.cars if c is not car]
        sense = Sense(
            self.t,
            car.odom,
            lane=view[1] if view else None,
            lane_t=view[0] if view else -math.inf,
            scan=scan(car.pose, others, self.rng, self.noise),
            heads=self.heads(),
            heads_t=self.t if self.signals == 'sim' else -math.inf,
        )
        sense.stop, sense.stop_t = self._stop_view(car), self.t
        cmd = car.brain.step(sense)
        car.last = cmd
        car.queue.append((self.t + self.noise.cmd_delay_s, cmd.v, cmd.w))

    def _stop_view(self, car: Car):
        """Near edge of the next stop line on the route, odom frame, when the
        camera would see it (0.155 to 0.6 m ahead), with 1 cm noise."""
        m = car.brain.mission
        d, _ = m.plan.path.project(car.pose[:2], m.d - 0.3, m.d + 0.6)
        for g in m.plan.gates:
            ahead = g.at - d
            if 0.155 <= ahead <= 0.6:  # Far lines read short, like the real camera.
                err = self.rng.gauss(0.0, 0.01) - 0.5 * max(ahead - 0.25, 0.0)
                x, y, yaw = m.plan.path.at(g.at + err)
                return apply(compose(car.odom, inverse(car.pose)), (x, y))
        return None

    def _script_step(self, car: Car) -> None:
        m = car.mission
        m.track(car.pose)
        if m.done:
            car.queue.append((self.t, 0.0, 0.0))
            return
        path = Polyline(apply_all(inverse(car.pose), m.plan.path.slice(m.d, m.d + 1)))
        v = car.speed
        for other in self.cars:
            if other is not car and too_close(car.pose, other.pose, path):
                v = 0.0
        v, w = pursue(Limits(), path, min(v, m.remaining / 0.5 + 0.01))
        car.queue.append((self.t, v, w))

    def _view(self, car: Car) -> None:
        lanes = frozenset(leg.lane for leg in car.brain.mission.plan.route.legs)
        pts = lane_view(self.dmap, car.pose, self.rng, self.noise, lanes)
        if pts is not None:
            odom_from_map = compose(car.odom, inverse(car.pose))
            car.views.append((self.t, apply_all(odom_from_map, pts)))

    def step(self) -> None:
        tick = round(self.t / DT)
        for car in self.cars:
            if car.brain and tick % round(1 / (15 * DT)) == 0:
                self._view(car)
            if tick % round(BRAIN_DT / DT) == 0:
                (self._brain_step if car.brain else self._script_step)(car)
            while car.queue and car.queue[0][0] <= self.t:
                _, v_cmd, w_cmd = car.queue.popleft()
                car.target = (v_cmd, w_cmd)
            v_cmd, w_cmd = getattr(car, 'target', (0.0, 0.0))
            car.v += (v_cmd - car.v) * min(DT / 0.08, 1.0)
            car.w += (w_cmd - car.w) * min(DT / 0.05, 1.0)
            x, y, yaw = car.pose
            yaw2 = yaw + car.w * DT
            mid = yaw + car.w * DT / 2
            car.pose = (x + car.v * DT * math.cos(mid), y + car.v * DT * math.sin(mid),
                        math.atan2(math.sin(yaw2), math.cos(yaw2)))  # fmt: skip
            if car.brain:
                n = self.noise
                ov = car.v * DT * (1 + n.odom_scale)
                ow = (car.w + n.odom_yaw_bias) * DT
                car.odom = compose(car.odom, (ov, 0.0, ow))
            car.trace.append((self.t, *car.pose, car.v))
        self._collide()
        self.t += DT

    def _collide(self) -> None:
        for i, a in enumerate(self.cars):
            for b in self.cars[i + 1 :]:
                rel = compose(inverse(a.pose), b.pose)
                if abs(rel[0]) < LENGTH * 0.95 and abs(rel[1]) < WIDTH * 0.95:
                    if not self.collisions or self.collisions[-1][1:] != (
                        a.name,
                        b.name,
                    ):
                        self.collisions.append((self.t, a.name, b.name))

    def run(self, seconds: float, until=None) -> None:
        end = self.t + seconds
        while self.t < end:
            self.step()
            if until and until(self):
                break
