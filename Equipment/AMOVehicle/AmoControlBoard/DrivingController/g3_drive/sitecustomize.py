"""Crossing settings for the map-free V2L/V2R runs, set at container start.

The team's amode_drive.junction.TURNS were measured on a photo of the board's
crossing seen from the west. laptop_vision.sh sets AMODE_TURNS (and optionally
AMODE_JUNCTION) and puts this folder first on PYTHONPATH, so every Python
process in the container loads this file. Only these values change; no
repository file is edited.

    AMODE_TURNS="right=0.2475,-0.0075;left=0.2925,0.1425"  # radius m, lead m past the stop line's near edge
    AMODE_JUNCTION="exit_m=0.8"                             # JunctionConfig defaults by name
    AMODE_STOP_AFTER_TURN=1   # after the turn, stop at the next stop line seen in the exit lane
    AMODE_LIVE_TURNS=1        # measure the guide dashes with the camera each run (amode_live_turns.py)
"""
import os
import sys


def _log(msg):
    print(f'[amode turns] {msg}', file=sys.stderr, flush=True)


_turns = os.environ.get('AMODE_TURNS', '').strip()
_junction = os.environ.get('AMODE_JUNCTION', '').strip()
_stop_after = os.environ.get('AMODE_STOP_AFTER_TURN', '') == '1'
_live = os.environ.get('AMODE_LIVE_TURNS', '') == '1'
if _turns or _junction or _stop_after or _live:
    try:
        import inspect

        from amode_drive import junction as _j

        for _part in filter(None, _turns.split(';')):
            _k, _v = _part.split('=')
            _r, _lead = (float(x) for x in _v.split(','))
            _j.TURNS[_k.strip()] = _j.TurnShape(_r, _lead)
        if _junction:
            _init = _j.JunctionConfig.__init__
            _names = [p.name for p in inspect.signature(_init).parameters.values()
                      if p.default is not inspect.Parameter.empty]
            _defaults = list(_init.__defaults__)
            for _part in filter(None, _junction.split(';')):
                _k, _v = (s.strip() for s in _part.split('='))
                _i = _names.index(_k)
                _defaults[_i] = type(_defaults[_i])(_v)
            _init.__defaults__ = tuple(_defaults)
        if _stop_after:
            # The team's Junction looks for one stop line (the junction's) and ignores lines
            # once through it. Here, through the junction, a fresh line memory looks for the
            # next stop line in the exit lane; the lane keeper then stops 30 mm before it
            # (its 'line' state) and stays there, and no second turn is started.
            from amode_drive.geometry import apply as _apply
            from amode_drive.geometry import inverse as _inverse
            from amode_drive.linememory import LineMemory
            from math import dist

            _orig_room, _orig_go = _j.Junction.room, _j.Junction.go

            class _ExitLines(LineMemory):
                """Keep the confirmed approach mark out of fresh exit observations."""

                def __init__(self, prior):
                    super().__init__(agree_m=prior.agree_m, sightings=prior.sightings,
                                     travel_m=prior.travel_m, line=prior.line, seen=prior.seen)
                    self.approach_line = None
                    self.last_observation = None
                    self.on_exit = False

            def _room(self, s, reach, lim):
                if not isinstance(self.lines, _ExitLines):
                    self.lines = _ExitLines(self.lines)
                lines = self.lines
                if not self.passed:
                    lines.on_exit = False
                    lines.last_observation = s.stop_t
                    return _orig_room(self, s, reach, lim)
                if not lines.on_exit:
                    lines.approach_line = lines.line
                    lines.clear()
                    lines.on_exit = True
                if (s.stop is not None and 0 <= s.t - s.stop_t <= 0.4
                        and (lines.last_observation is None or s.stop_t > lines.last_observation)):
                    lines.last_observation = s.stop_t
                    ahead = _apply(_inverse(s.odom), s.stop)[0]
                    same_entry = (lines.approach_line is not None and
                                  dist(s.stop, lines.approach_line) <= lines.agree_m)
                    if not same_entry and 0.0 < ahead <= reach:
                        lines.add(s.stop, s.odom[:2])
                if lines.line is None:
                    return None
                ahead = _apply(_inverse(s.odom), lines.line)[0]
                return ahead - lim.half_length - self.config.gap_m

            def _go(self, s, room, v, lim):
                return False if self.passed else _orig_go(self, s, room, v, lim)

            _j.Junction.room, _j.Junction.go = _room, _go
        if _live:  # after the stop-after-turn patch, so it wraps that room()
            import amode_live_turns as _lt

            _lt.install_brain_side()
            _lt.install_camera_side()
        _cfg = _j.JunctionConfig()
        _source = 'live camera guides' if _live else f'turn shapes {dict(_j.TURNS)}'
        _log(f'{_source}, exit_m={_cfg.exit_m} handover_deg={_cfg.handover_deg} '
             f'stop_after_turn={_stop_after} live_turns={_live}')
    except Exception as _e:  # noqa: BLE001  never break other nodes
        raise SystemExit(f'Final-map drive initialization failed: {_e!r}') from _e

# A single combined image. The camera hooks wrap the final-map detector first.
if _live:
    try:
        import amode_lane_change as _lc
        _lc.install_brain_side()
        _lc.install_camera_side()
    except Exception as exc:
        raise SystemExit(f'G3 lane change integration failed: {exc!r}') from exc
