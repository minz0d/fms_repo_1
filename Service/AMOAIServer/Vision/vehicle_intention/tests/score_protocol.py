"""Score six scripted light protocols independently of image inference."""

import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

from interfaces.vehicle_lights import FLASH, STEADY, Intention, Timing
from Service.AMOAIServer.Vision.vehicle_intention.state_machine import IntentionState


def score() -> dict:
    timing = Timing()
    cases = [(intent, (light,)) for light, intent in STEADY.items()]
    for pair, intent in FLASH.items():
        lights = tuple(sorted(pair))
        cases.extend(((intent, lights), (intent, lights[::-1])))
    by_event = defaultdict(Counter)
    by_time_s = defaultdict(Counter)
    latencies = defaultdict(list)
    false_transitions = 0
    for hz in (8, 15, 30):
        for expected, lights in cases:
            state = IntentionState(timing)
            timeline = []
            last = None
            for frame in range(4 * hz):
                stamp = frame / hz
                observed = lights[int(stamp / timing.half_period_s) % len(lights)]
                snapshot = state.update(stamp, 1, observed, 0.99)
                found = snapshot['driving_intention']
                timeline.append((stamp, found))
                if snapshot['intention_valid'] and found not in (last, expected):
                    false_transitions += 1
                last = found
            first_confirmed = next(
                (
                    (t, value)
                    for t, value in timeline
                    if value
                    not in (
                        Intention.UNKNOWN,
                        Intention.PENDING,
                    )
                ),
                None,
            )
            found = first_confirmed[1] if first_confirmed else Intention.UNKNOWN
            by_event[expected][found] += 1
            if found == expected:
                latencies[expected].append(first_confirmed[0])
            horizon = (
                timing.steady_s
                if len(lights) == 1
                else (2 * timing.half_period_s + timing.debounce_s)
            )
            for t, found in timeline:
                if t >= horizon:
                    by_time_s[expected][found] += 1 / hz

    def metrics(confusion):
        return {
            'accuracy': sum(c[k] for k, c in confusion.items())
            / sum(sum(c.values()) for c in confusion.values()),
            'confusion': confusion,
            'per_class': {
                k: {
                    'precision': c[k] / sum(r[k] for r in confusion.values())
                    if sum(r[k] for r in confusion.values())
                    else None,
                    'recall': c[k] / sum(c.values()),
                    'f1': 2
                    * c[k]
                    / (sum(r[k] for r in confusion.values()) + sum(c.values())),
                }
                for k, c in confusion.items()
            },
        }

    return {
        'scope': 'Scripted observations only; excludes imaging and target selection',
        'event_count': sum(sum(c.values()) for c in by_event.values()),
        'events': metrics(by_event),
        'time_s_after_protocol_window': metrics(by_time_s),
        'confirmation_latency_s': latencies,
        'false_confirmed_transitions': false_transitions,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.write_text(json.dumps(score(), indent=2) + '\n')


if __name__ == '__main__':
    main()
