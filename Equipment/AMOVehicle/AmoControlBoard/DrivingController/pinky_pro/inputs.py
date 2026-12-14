import secrets

import ground_lane_drive_ros as guard
from contract import Observation
from settings import MAX_AGE_NS, OPERATOR_NS

ARM_ECHO_MAX_NS = 120_000_000


class TrialInputs:
    """Bind live input to one ROS endpoint per topic and pin it for the trial."""

    def __init__(self, token: str):
        self.token = token
        self.last_camera_stamp = 0
        self.vision_reject_reason = None
        self.owners = {}
        self.vision = None
        self.confirmed = False
        self.last_echo = 0
        self.last_operator = 0
        self.operator_expiry = 0
        self.sent = set()
        self.camera_stamps = set()
        self.reason = None

    def trip(self, reason):
        self.reason = self.reason or reason

    def verify_owner(self, topic, peers, datatype, name=None):
        if len(peers) > 1:
            self.trip(f'MULTIPLE_PUBLISHERS:{topic}')
            return False
        if not peers:
            if self.confirmed:
                self.trip(f'PUBLISHER_MISSING:{topic}')
            return False
        (peer,) = peers
        gid = bytes(peer.endpoint_gid)
        if (
            peer.topic_type != datatype
            or not any(gid)
            or (name and guard.publisher_name(peer) != name)
        ):
            if self.confirmed or topic in self.owners:
                self.trip(f'PUBLISHER_IDENTITY_INVALID:{topic}')
            return False
        if self.owners.get(topic, gid) != gid:
            self.trip(f'PUBLISHER_REPLACED:{topic}')
            return False
        self.owners[topic] = gid
        return True

    def match(self, topic, info):
        expected = self.owners.get(topic)
        # Jazzy may omit the sender GID in callback metadata. The caller then
        # rechecks the graph against the pinned endpoint before accepting data.
        raw_gid = info.get('publisher_gid')
        gid = bytes(raw_gid) if raw_gid is not None else expected
        if expected is not None and gid != expected:
            self.trip(f'UNOWNED_MESSAGE:{topic}')
        return expected is not None and expected == gid and self.reason is None

    def add_status(self, epoch_ns):
        self.sent = {n for n in self.sent if 0 <= epoch_ns - n <= OPERATOR_NS}
        self.sent.add(epoch_ns)

    def accept_operator(self, data, now_ns, ready):
        token, counter, echo = (data.get(k) for k in ('token', 'counter', 'echo_ns'))
        if not isinstance(token, str) or not secrets.compare_digest(self.token, token):
            self.trip('OPERATOR_TOKEN_INVALID')
            return
        if not (
            type(counter) is int
            and type(echo) is int
            and type(data.get('confirm')) is bool
        ):
            self.trip('OPERATOR_MESSAGE_INVALID')
            return
        if (
            counter <= self.last_operator
            or echo not in self.sent
            or echo < self.last_echo
        ):
            return  # An old or repeated packet cannot extend the deadline.
        if self.confirmed and now_ns >= self.operator_expiry:
            self.trip('OPERATOR_COMMUNICATION_TIMEOUT')
            return
        self.last_operator, self.last_echo = counter, echo
        self.operator_expiry = echo + OPERATOR_NS
        if (
            not self.confirmed
            and data['confirm']
            and ready
            and 0 <= now_ns - echo <= ARM_ECHO_MAX_NS
            and self.fresh_vision(now_ns)
        ):
            self.confirmed = True
        if self.confirmed and data['confirm'] is False:
            self.trip('OPERATOR_DISARMED')

    def accept_camera(self, message, now_ns):
        h = message.header.stamp
        stamp = h.sec * 1_000_000_000 + h.nanosec
        self.camera_stamps = {
            n for n in self.camera_stamps if 0 <= now_ns - n <= MAX_AGE_NS
        }
        if message.data and 0 <= now_ns - stamp <= MAX_AGE_NS:
            self.camera_stamps.add(stamp)
            self.last_camera_stamp = max(stamp, self.last_camera_stamp)

    def accept_vision(self, data: dict, now_ns: int):
        obs = Observation.parse(data)
        if self.vision is not None and obs.source_ns <= self.vision.source_ns:
            return
        if (
            obs.source_ns not in self.camera_stamps
            or not 0 <= now_ns - obs.source_ns <= MAX_AGE_NS
        ):
            self.vision_reject_reason = 'UNMATCHED_OR_STALE_CAMERA'
            return
        self.vision = obs
        self.vision_reject_reason = None

    def fresh_vision(self, now_ns: int) -> bool:
        return (
            self.vision is not None
            and 0 <= now_ns - self.vision.source_ns <= MAX_AGE_NS
        )

    def safety(self, now_ns: int):
        if self.confirmed:
            if now_ns >= self.operator_expiry:
                self.trip('OPERATOR_COMMUNICATION_TIMEOUT')
            if not self.fresh_vision(now_ns):
                self.trip('CAMERA_OR_VISION_COMMUNICATION_TIMEOUT')
        if self.reason:
            raise guard.StopTrial(self.reason)


def capture_station(history, stamp_ns):
    if not history:
        return None
    end_stamp, end_station = history[-1]
    if stamp_ns == end_stamp:
        return end_station
    for start_stamp, start_station in reversed(history):
        if start_stamp <= stamp_ns < end_stamp:
            if end_stamp - start_stamp > 150_000_000:
                return None
            fraction = (stamp_ns - start_stamp) / (end_stamp - start_stamp)
            return start_station + fraction * (end_station - start_station)
        end_stamp, end_station = start_stamp, start_station
    return None
