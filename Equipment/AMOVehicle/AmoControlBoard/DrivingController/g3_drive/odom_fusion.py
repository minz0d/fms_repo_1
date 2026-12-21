"""Wheel odometry + gyro fusion core for the G3 driver (AMODE_FMS_EKF=1).

The camera driver follows corners it cannot see on odometry (camera_memory), so a
heading error from wheel slip in a bend shows up as the wrong lane after it. This
node fuses the wheel yaw rate with the IMU gyro, weighting each by its uncertainty
(a one-state Kalman update per wheel message; the wheel is trusted less the faster
it turns and drives), and integrates the fused rate into /odom_ekf.

- The gyro bias is learnt while the car stands still.
- The gyro sign is learnt from the first turns (wheel and gyro must agree in more
  than 80 % of samples); until then, or if they disagree, the wheel is used alone.
- /odom_ekf keeps the wheel message's timestamp, so camera frames still line up.
- Between runs, at rest, /odom_ekf is set back onto the wheel pose. AMCL and the
  start pose work in the wheel frame (map -> odom), so a run starts where both
  agree; the difference is logged, which measures what the fusion corrected.
- The raw wheel odometry is relayed on /odom_wheel for the Main Control link, as the
  G3 processes have /odom remapped to /odom_ekf.

The ROS node is odom_ekf.py; this module is the fusion core without ROS.
"""

from __future__ import annotations

import math

GYRO_STD = 0.02  # rad/s
WHEEL_STD = 0.05  # rad/s at rest; grows with turn rate and speed (slip).
WHEEL_TURN_GAIN = 0.5
WHEEL_SPEED_GAIN = 0.3
GYRO_FRESH_S = 0.10
REST_V, REST_W = 0.005, 0.02
BIAS_RATE = 0.02  # Low-pass share per message at rest.
SIGN_TURN = 0.3  # rad/s: wheel turns used to learn the gyro sign.
SIGN_SAMPLES = 20
SIGN_AGREE = 0.8
MAX_DT = 0.5
REALIGN_REST_S = 0.5
REALIGN_STATES = ('idle', 'arrived', 'stuck')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Fusion:
    """Pure fusion core (no ROS)."""

    def __init__(self):
        self.pose = None  # Fused (x, y, yaw), odometry frame.
        self.prev = None  # Last wheel pose.
        self.t = None
        self.bias = 0.0
        self.bias_n = 0
        self.gz, self.gz_t = None, -math.inf
        self.sign = None  # +1 / -1 once learnt; 0 disables the gyro.
        self.agree = self.samples = 0
        self.rate = 0.0  # Last fused yaw rate.
        self.rest_since = None
        self.notes = []  # Messages for the log.

    def gyro(self, gz, t):
        if math.isfinite(gz):
            self.gz, self.gz_t = gz, t

    def gyro_rate(self, t):
        """Bias-corrected gyro yaw rate in the wheel's sign, or None."""
        if not self.sign or self.gz is None or t - self.gz_t > GYRO_FRESH_S:
            return None
        return self.sign * (self.gz - self.bias)

    def learn_sign(self, w_wheel, t):
        if self.sign is not None or self.gz is None or t - self.gz_t > GYRO_FRESH_S:
            return
        if abs(w_wheel) < SIGN_TURN or abs(self.gz - self.bias) < 0.05:
            return
        self.samples += 1
        self.agree += (w_wheel > 0) == (self.gz - self.bias > 0)
        if self.samples < SIGN_SAMPLES:
            return
        share = self.agree / self.samples
        if share >= SIGN_AGREE:
            self.sign = 1
        elif share <= 1 - SIGN_AGREE:
            self.sign = -1
        else:
            self.sign = 0
        word = {1: 'agrees', -1: 'is reversed', 0: 'disagrees; wheel only'}[self.sign]
        self.notes.append(f'gyro {word} ({share:.0%} of {self.samples} turn samples)')

    def wheel(self, pose, t):
        """Next wheel pose (x, y, yaw) at time t: returns the fused pose."""
        if self.prev is None:
            self.prev, self.pose, self.t = pose, pose, t
            return self.pose
        dt = t - self.t
        px, py, pyaw = self.prev
        dx, dy = pose[0] - px, pose[1] - py
        ds = dx * math.cos(pyaw) + dy * math.sin(pyaw)
        dyaw = wrap(pose[2] - pyaw)
        self.prev, self.t = pose, t
        x, y, yaw = self.pose
        if dt <= 0 or dt > MAX_DT:  # A gap: carry the wheel step over as it is.
            self.pose = (
                x + ds * math.cos(yaw),
                y + ds * math.sin(yaw),
                wrap(yaw + dyaw),
            )
            self.rate = 0.0
            return self.pose
        v, w_wheel = ds / dt, dyaw / dt
        rest = abs(v) < REST_V and abs(w_wheel) < REST_W
        if rest and self.gz is not None and t - self.gz_t <= GYRO_FRESH_S:
            self.bias_n += 1
            share = max(BIAS_RATE, 1.0 / self.bias_n)
            self.bias += share * (self.gz - self.bias)
        self.learn_sign(w_wheel, t)
        g = self.gyro_rate(t)
        if rest:
            w = 0.0
        elif g is None:
            w = w_wheel
        else:
            sw = WHEEL_STD + WHEEL_TURN_GAIN * abs(w_wheel) + WHEEL_SPEED_GAIN * abs(v)
            iw, ig = 1.0 / (sw * sw), 1.0 / (GYRO_STD * GYRO_STD)
            w = (w_wheel * iw + g * ig) / (iw + ig)
        mid = yaw + 0.5 * w * dt
        self.pose = (x + ds * math.cos(mid), y + ds * math.sin(mid), wrap(yaw + w * dt))
        self.rate = w
        self.rest_since = (self.rest_since or t) if rest else None
        return self.pose

    def at_rest(self, t):
        return self.rest_since is not None and t - self.rest_since >= REALIGN_REST_S

    def realign(self):
        """Set the fused pose back onto the wheel pose; returns (metres, radians)."""
        if self.prev is None or self.pose is None:
            return 0.0, 0.0
        moved = (
            math.dist(self.pose[:2], self.prev[:2]),
            wrap(self.pose[2] - self.prev[2]),
        )
        self.pose = self.prev
        return moved
