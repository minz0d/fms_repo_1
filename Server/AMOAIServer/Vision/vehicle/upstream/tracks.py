"""Read one car-light-test detection stream and decode each strip independently."""

import json
import math
import sys
from dataclasses import dataclass, field

from interfaces.vehicle_lights import MODEL_LABELS, Light, Timing

from .state_machine import IntentionState


@dataclass
class TrackDecoder:
    timing: Timing = Timing()
    machines: dict[int, IntentionState] = field(default_factory=dict)
    last_stamp: float | None = None
    clock: str | None = None

    def process(self, row: dict) -> dict:
        stamp = row['timestamp']
        if type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp < 0:
            raise ValueError('Expected nonnegative capture time in seconds')
        clock = row.get('timestamp_source', 'stream')
        if self.last_stamp is not None and (
            stamp <= self.last_stamp or clock != self.clock
        ):
            raise ValueError('Expected increasing stamps from one camera clock')
        seen = {}
        for item in row['detections']:
            track = item.get('track_id')
            if track is None:
                continue
            if type(track) is not int or track < 0 or track in seen:
                raise ValueError('Expected one observation per tracked strip')
            confidence = item['confidence']
            if type(confidence) not in (int, float) or not 0 <= confidence <= 1:
                raise ValueError('Invalid confidence')
            # Legacy temporal_state can hide the OFF half of a turn signal.
            label = item.get('observed_light_state', item.get('state'))
            seen[track] = (
                MODEL_LABELS.get(label, Light.UNKNOWN),
                confidence,
                item.get('vehicle_confirmed') is True,
            )
        self.last_stamp, self.clock = stamp, clock
        for track in seen:
            if track not in self.machines:
                self.machines[track] = IntentionState(self.timing)
        states = []
        for track, machine in list(self.machines.items()):
            raw, confidence, confirmed = seen.get(track, (Light.UNKNOWN, 0.0, False))
            data = machine.update(stamp, track, raw, confidence)
            data.pop('vehicle_id')
            states.append(dict(track_id=track, vehicle_confirmed=confirmed, **data))
            if track not in seen and (
                machine.last_seen is None
                or stamp - machine.last_seen > self.timing.unknown_after_s
            ):
                del self.machines[track]
        return dict(timestamp=stamp, frame_id=row.get('frame_id'), tracks=states)


def main():
    decoder = TrackDecoder()
    for number, line in enumerate(sys.stdin, 1):
        try:
            print(
                json.dumps(decoder.process(json.loads(line)), allow_nan=False),
                flush=True,
            )
        except (ValueError, TypeError, KeyError, AttributeError) as exc:
            raise SystemExit(f'Invalid observation on line {number}: {exc}') from exc


if __name__ == '__main__':
    main()
