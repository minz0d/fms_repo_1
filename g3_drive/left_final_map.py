"""V2L final-map approach steering and handoff to a camera-observed outlet."""

import math
import os
import time
from dataclasses import replace

from amode_drive.follow import stop_cap
from amode_drive.geometry import apply, apply_all, inverse, wrap
from right_final_map import observed_boundary_points
from left_alignment import FINAL_ROOM_M, LeftAlignment, steering_bound


MAX_AGE = .40
OUTLET_WAIT_S = 2.0           # Last verified outlet to terminal stop; wait at rest if lost.
MAX_NEAR_M = .25              # Near end of the forward camera's supported straight.
ALIGN_FRAMES = 3
CENTERED_FRACTION = .30       # of the configured half lane width
MAX_AXLE_FRACTION = .40       # axle must still be inside the middle of the measured lane
MAX_BACKPROJECTION = .50     # only for a fresh fit converging on an already verified strip
CENTERED_HEADING = math.radians(10)
RECHECK_S = 1.0


class LeftRadiusEvidence:
    """Confirm a widening extrapolation against fresh paint in odometry."""

    def __init__(self):
        self.reference = None
        self.seq = self.stamp = None
        self.count = 0

    def accepts(self, current, radius, end, tangent, samples, seq, stamp):
        # In the 12:45 run the final isolated update added 4.2 cm. Smaller
        # updates still pass the normal guide geometry and continuity checks.
        if current is None or radius <= current + .035:
            self.reference = None
            self.count = 0
            return True

        centre = (end[0] - radius * math.sin(tangent), end[1] + radius * math.cos(tangent))
        # Cached knots may extend the route. Count only current camera points
        # on the proposed circle when deciding whether to accept a wider arc.
        support = [p[:2] for p in samples if abs(math.dist(p[:2], centre) - radius) <= .025]
        if len(support) < 3 or math.dist(support[0], support[-1]) < .06:
            self.reference = None
            self.count = 0
            return False
        if self.reference is not None:
            if seq <= self.seq or stamp <= self.stamp:
                return False
            ref_radius, ref_centre = self.reference
            if (seq != self.seq + 1 or stamp - self.stamp > 400_000_000
                    or abs(radius - ref_radius) > .025 or math.dist(centre, ref_centre) > .04):
                self.reference = None
        if self.reference is None:
            self.reference = radius, centre
            self.count = 0
        self.seq, self.stamp = seq, stamp
        self.count += 1
        if self.count < 3:
            return False
        self.reference = None
        return True


def _left_guide_evidence(driver, side):
    """'left' is currently observed, 'lost' means our own sighting just left view."""
    packet = None if side is None else side.inner_packet
    if packet is None:
        return 'unknown'
    arrived, msg = packet
    goal = getattr(driver, 'final_map_left_goal_id', None)
    if goal and msg.get('left_goal_id') != goal:
        return 'unknown'
    stamp, seq = msg.get('frame_time_ns'), msg.get('seq')
    if not (type(stamp) is int and type(seq) is int and
            0 <= time.monotonic()-arrived <= .30 and 0 <= time.time_ns()-stamp <= 300_000_000):
        return 'unknown'
    guide = msg.get('left_inner') or {}
    view = msg.get('dash_view') or {}
    marks = view.get('marks', ())
    def left_edge(mark):
        region = mark.get('region', '')
        return region.startswith(('clipped_left', 'outside_left'))
    if (msg.get('inner_reason') == 'observed inner boundary' and guide.get('n_inner', 0) >= 2
            and view.get('state') == 'confirmed' and guide.get('frame_time_ns') == stamp
            and guide.get('seq') == seq and sum(bool(m.get('current')) for m in marks) >= 2):
        if driver.fm_last_marks_ns is not None:
            same = stamp == driver.fm_last_marks_ns and seq == driver.fm_last_marks_seq
            if not same and (stamp <= driver.fm_last_marks_ns or seq <= driver.fm_last_marks_seq):
                return 'unknown'
        driver.fm_last_marks_ns, driver.fm_last_marks_seq = stamp, seq
        # Also protect a confirmed chain approaching the edge before clipping.
        for mark in marks:
            xy = mark.get('base', ())
            if mark.get('current') and (left_edge(mark) or
                    (len(xy) == 2 and xy[0] > 0 and xy[1] > .32*xy[0])):
                return 'left'
        return 'visible'
    if (driver.fm_last_marks_ns is not None and view.get('age_s') is not None
            and 0 <= view['age_s'] <= .45
            and abs((stamp-driver.fm_last_marks_ns)*1e-9 - view['age_s']) <= .00051
            and sum(mark.get('origin') == 'last_live' and left_edge(mark) for mark in marks) >= 2):
        return 'lost'
    return 'unknown'


def _watch_marks(driver, evidence, room, output):
    """Slow at the edge. After a dropout wait for a *new* confirmed camera pair."""
    if driver.fm_guide_wait is not None:
        since, after_ns, after_seq = driver.fm_guide_wait
        if time.monotonic()-since > RECHECK_S:
            return 'timeout'
        # The inner tracker already requires two agreeing camera frames.
        # A cached observation, prediction or repeated control tick cannot release us.
        if not (evidence in ('left', 'visible') and driver.fm_last_marks_ns > after_ns
                and driver.fm_last_marks_seq > after_seq):
            return 'wait'
        driver.fm_guide_wait = None
    if evidence in ('left', 'visible'):
        driver.fm_watch_edge = evidence == 'left' and (room <= FINAL_ROOM_M or output.w < 0)
    elif evidence == 'lost' or driver.fm_watch_edge:
        driver.fm_guide_wait = (time.monotonic(), time.time_ns(), driver.fm_last_marks_seq)
        return 'wait'
    return 'slow' if evidence == 'left' else 'clear'


def _west_approach(driver, s, listener, evidence, room, output):
    """Bridge clipped left dashes only on the last measured straight to the west stop."""
    goal = getattr(driver, 'final_map_left_goal_id', None)
    line = driver.junction.lines.line
    if (not goal or line is None or not .004 < room <= FINAL_ROOM_M
            or output.info.get('left_alignment') != 'final straight'
            or abs(output.info['align_error_deg']) > 6.
            or abs(output.info['align_offset_m']) > .025
            or driver.fm_guide_wait is not None):
        return None
    anchor = driver.fm_west_anchor
    if evidence in ('left', 'visible'):
        if anchor is None or driver.fm_last_marks_ns > anchor[3]:
            driver.fm_west_anchor = (goal, tuple(line), s.odom[:2], driver.fm_last_marks_ns)
        return None
    packet = listener.inner_packet if listener else None
    stamp = packet[1].get('frame_time_ns') if packet else None
    if not (anchor and packet and driver.fm_watch_edge and anchor[0] == goal
            and room <= .08 and math.dist(line, anchor[1]) <= .02
            and packet[1].get('left_goal_id') == goal
            and 0 <= time.monotonic() - packet[0] <= .30
            and type(stamp) is int and stamp > anchor[3]
            and 0 <= time.time_ns() - stamp <= 300_000_000):
        return None
    age = (time.time_ns() - anchor[3]) * 1e-9
    moved = math.dist(s.odom[:2], anchor[2])
    if not (0 <= age <= 4.0 and moved <= min(.08, driver.config.blind_m)):
        return None
    # Only limit an existing forward command. The crossing needs its own
    # fresh observation, independent of this approach reference.
    cmd = _approach_command(driver, output, evidence, room, True)
    return replace(cmd, info={**cmd.info, 'left_approach': 'west measured straight',
                              'west_marks_age_s': round(age, 3), 'west_gap_m': round(moved, 3)})


def _approach_command(driver, output, evidence, room, slow):
    # Apply the envelope last, including on the edge -> vision handoff.
    # No reference or a timed-out reference must not expose raw steering.
    confirmed = driver.junction.lines.line is not None
    if not (confirmed or slow or room <= FINAL_ROOM_M or output.state == 'line'):
        return output
    lim = driver.config.limits
    speed = output.v
    if (room <= FINAL_ROOM_M or output.info.get('src') in ('edge', 'none')
            or output.state == 'line' or slow):
        speed = min(speed, 2 * lim.creep)
    if slow and room <= FINAL_ROOM_M:
        speed = min(speed, 1.5 * lim.creep)
    bound = steering_bound(lim, speed)
    if room <= FINAL_ROOM_M and 'left_alignment' not in output.info:
        bound *= .25
    yaw = max(-bound, min(bound, output.w * speed / output.v))
    if slow and 'left_alignment' not in output.info:
        yaw = max(0., yaw)
    driver.v = min(driver.v, speed)
    return replace(output, v=speed, w=yaw, route_odom=[],
                   info={**output.info, 'left_approach': 'edge slow' if slow else 'limited steering',
                         'left_marks': evidence, 'left_marks_seq': driver.fm_last_marks_seq,
                         'line_room_m': round(room, 4) if confirmed else None,
                         'approach_requested_w': output.info.get('align_requested_w', round(output.w, 3))})


def _outlet(crossing, s, lane, half_width):
    """Fit a straight part of the selected exit lane with current boundary support."""
    if (lane is None or lane is not s.lane or not getattr(lane, 'has_centre', False)
            or not 0 <= s.t - s.lane_t <= MAX_AGE
            or not -.05 <= s.t - getattr(lane, 'frame_ns', 0) * 1e-9 <= MAX_AGE):
        return None
    base = inverse(s.odom)
    samples = [q for q in apply_all(base, lane)
               if .03 <= q[0] <= .55 and all(math.isfinite(v) for v in q)]
    if len(samples) < 4:
        return None
    near = min(x for x, _ in samples)
    far = max(x for x, _ in samples)
    if far - near < .12 or near > MAX_NEAR_M or samples[-1][0] <= samples[0][0]:
        return None
    mx = sum(x for x, _ in samples) / len(samples)
    my = sum(y for _, y in samples) / len(samples)
    slope = sum((x-mx)*(y-my) for x, y in samples) / sum((x-mx)**2 for x, _ in samples)
    offset = my - slope * mx
    yaw = math.atan(slope)
    if (any(abs(y - (offset+slope*x)) > .22*half_width for x, y in samples)
            or abs(offset) > half_width or abs(yaw) > math.radians(30)
            or abs(wrap(s.odom[2]+yaw-crossing.entry[2]-math.pi/2)) > math.radians(30)):
        return None
    # Pair the lane centre with a directly observed border on the same visible
    # longitudinal interval; a lane position inferred from width alone is insufficient.
    supported = []
    for side_sign, border in zip((1, -1), observed_boundary_points(lane)):
        aligned = [(x, side_sign*(y-offset-slope*x)*math.cos(yaw))
                   for x, y in apply_all(base, border) if near <= x <= far]
        if len(aligned) < 3:
            continue
        distances = [lat for _, lat in aligned]
        if (min(distances) >= .45*half_width and max(distances) <= 1.55*half_width
                and max(distances)-min(distances) <= .45*half_width):
            supported.append((min(x for x, _ in aligned), max(x for x, _ in aligned)))
    if not supported:
        return None
    near, far = max(supported, key=lambda span: span[1] - span[0])
    if near > MAX_NEAR_M or far-near < .10:
        return None
    heading = wrap(s.odom[2] + yaw)
    point, end = apply_all(s.odom, [(near, offset+slope*near), (far, offset+slope*far)])
    # The control line under the base has the direction and offset measured
    # ahead. Its forward endpoint is bounded by the observed border.
    route = apply_all(s.odom, [(-.10, offset-.10*slope), (far, offset+far*slope)])
    return dict(point=point, end=end, strip=[point, end], route=route, heading=heading,
                offset=offset, yaw=yaw)


def _outlet_alignment(entry_yaw, pose, proposal, half_width, *, reference=None):
    """Check where the axle's forward ray meets the finite observed outlet."""
    yaw = proposal['heading']
    dx, dy = pose[0]-proposal['point'][0], pose[1]-proposal['point'][1]
    cs, sn = math.cos(yaw), math.sin(yaw)
    along, lateral = cs*dx + sn*dy, -sn*dx + cs*dy
    span = math.dist(proposal['point'], proposal['end'])
    error = wrap(pose[2]-yaw)
    if (not all(math.isfinite(a) for a in (error, lateral, along, span, half_width, entry_yaw))
            or half_width <= 0 or span < .10 - 1e-6
            or abs(wrap(pose[2]-entry_yaw-math.pi/2)) > math.radians(15)
            or abs(error) > CENTERED_HEADING or not -MAX_NEAR_M <= along <= span
            or abs(lateral) > half_width*MAX_BACKPROJECTION):
        return False, None
    # The 13:07 run saw a straight whose first paint was 22 cm ahead.
    # Check the actual driving direction against the near part of that paint.
    # Its length need not span the entire blind area between the camera and axle.
    start = max(along, 0.)
    end = min(start + .08, span)
    near_error = lateral + (start-along)*math.tan(error)
    far_error = lateral + (end-along)*math.tan(error)
    # The camera sees a strip ahead, not the axle. A few degrees of noise in a
    # short new strip can put its backward projection outside the axle gate even
    # when both observed lines converge. Keep the original axle gate on the
    # fixed, independently confirmed strip and require both forward projections.
    if reference is not None:
        if not _outlet_alignment(entry_yaw, pose, reference, half_width)[0]:
            return False, near_error
    if abs(lateral) > half_width*MAX_AXLE_FRACTION:
        if (reference is None or along >= 0 or abs(far_error) >= abs(near_error)
                or abs(near_error) >= abs(lateral)):
            return False, near_error
        rx, ry = reference['point']
        h = reference['heading']
        ref_lateral = (pose[1]-ry)*math.cos(h) - (pose[0]-rx)*math.sin(h)
        if abs(lateral-ref_lateral) > .20*half_width:
            return False, near_error
    return max(abs(near_error), abs(far_error)) <= CENTERED_FRACTION*half_width, near_error


def _inspect_outlet(mod, crossing, junction, s, lane, polyline):
    crossing.remember_move(s.odom)
    if crossing.terminal_before_update() or crossing.reacq.active:
        return False
    if (not crossing.guard.update(s.odom[2], s.t) or crossing.guard.bad_since is not None
            or not crossing.have_route or crossing.guard.progress < mod.R6_MIN_TURN):
        return False

    committed = crossing.exit_gate is not None
    if committed and s.t-crossing.exit_accept_time > OUTLET_WAIT_S:
        crossing.lock('same outlet not reacquired while stationary')
        return False
    token = getattr(lane, 'frame_ns', 0)
    sequence = getattr(getattr(lane, 'final_observation', None), 'frame_seq', None)
    old_sequence = getattr(crossing, 'fm_outlet_seq', None)
    proposal = _outlet(crossing, s, lane, mod.HALF_W)
    previous = crossing.exit_pending
    # Tie every later observation to the original strip in odom so that the
    # controller cannot follow a parallel line that gradually walks sideways.
    agrees = proposal is not None and (not committed or
        (mod.same_exit(crossing.exit_gate, proposal, mod.HALF_W) and
         mod.same_exit(crossing.exit_last, proposal, mod.HALF_W)))
    if (not agrees or sequence is None or
            (crossing.r6_token is not None and token < crossing.r6_token) or
            (old_sequence is not None and sequence < old_sequence)):
        crossing.r6_frames = crossing.exit_count = 0
        crossing.exit_pending = crossing.last_exit_result = None
        crossing.exit_reason = 'waiting for current observed outlet boundary'
        return False
    if token == crossing.r6_token or sequence == old_sequence:
        return False
    crossing.r6_token, crossing.fm_outlet_seq = token, sequence
    continuous = (previous is not None and 0 < s.t-crossing.pending_time <= MAX_AGE
                  and mod.same_exit(previous, proposal, mod.HALF_W))
    crossing.r6_frames = crossing.r6_frames+1 if continuous else 1
    crossing.exit_pending, crossing.pending_time = proposal, s.t
    centered, near_error = _outlet_alignment(crossing.entry[2], s.odom, proposal, mod.HALF_W,
                                            reference=crossing.exit_gate)
    crossing.exit_count = ((crossing.exit_count+1 if continuous else 1) if centered else 0)
    crossing.r6_last = dict(r6_lane_deg=round(math.degrees(proposal['yaw']), 1),
                            r6_centre_cm=round(100*proposal['offset'], 1),
                            outlet_end_odom=proposal['end'], outlet_frame_seq=sequence,
                            outlet_near_error_cm=None if near_error is None else round(100*near_error, 1),
                            r6_frames=crossing.r6_frames, centered_frames=crossing.exit_count)
    if (not committed and getattr(crossing,'z19_north',False) and not centered
            and crossing.support_meta.get('method') == 'live_inner_arc'
            and abs(proposal['offset']) > .60*mod.HALF_W
            and crossing.guard.progress < math.radians(88)):
        # Keep the finite curve. No vote for this premature centreline can
        # count towards the next three-frame confirmation.
        crossing.exit_reason = 'z19 north: waiting for a better aligned outlet'
        crossing.r6_last['z19_defer'] = True
        crossing.r6_frames = crossing.exit_count = 0
        crossing.exit_pending = crossing.last_exit_result = None
        return False
    if crossing.r6_frames < ALIGN_FRAMES:
        crossing.last_exit_result = None
        return False
    if not committed:
        crossing.exit_gate = proposal
        mod._log(f"final-map V2L observed outlet: centre {100*proposal['offset']:+.1f} cm; centering")
    elif getattr(crossing, 'fm_waiting_outlet', False):
        mod._log("final-map V2L: same outlet reacquired")
        crossing.fm_waiting_outlet = False
    crossing.exit_last = crossing.last_exit_result = proposal
    crossing.exit_accept_time = s.t
    crossing.exit_reason = 'following current measured outlet centre'
    crossing.mode = 'r4_exit_join'
    crossing.approve(junction, s, proposal['route'], polyline)
    # The lane keeper can take a centred, continuously observed straight while
    # its first measured pixels are still ahead of the axle.
    if crossing.exit_count >= ALIGN_FRAMES:
        mod._log(f"final-map V2L outlet aligned: projected offset {100*proposal['offset']:+.1f} cm, "
                 f"visible strip error {100*near_error:+.1f} cm, "
                 f"{math.degrees(proposal['yaw']):+.1f} deg, {crossing.exit_count} frames")
        return True
    return False


def install_left(mod, keeper, side, runs):
    """Called once inside r6b install_brain_side, after camera_exit_cross is installed."""
    original_start, original_step, original_cross = keeper.start, keeper.step, keeper._cross
    original_exit, original_drive = mod._LeftCrossing.consider_exit, mod._LeftCrossing.drive

    def start(driver, stops, odom, name='LK'):
        driver.final_map_left = name == 'V2L'
        driver.final_map_right = name == 'V2R'
        driver.fm_last_marks_ns = None
        driver.fm_last_marks_seq = -1
        driver.fm_watch_edge = False
        driver.fm_guide_wait = None
        driver.fm_west_anchor = None
        driver.fm_alignment = LeftAlignment() if name == 'V2L' else None
        driver.fm_retry = driver.fm_line_wait = driver.fm_start_t = None
        driver.fm_camera_ready = False
        driver.z19_memory = None
        driver.z20_memory = None
        return original_start(driver, stops, odom, name)

    def reject(driver, why):
        mod._LEFT_STOP.lock(why)
        return replace(driver._idle('turn_locked'), estop=True, info=mod._LEFT_STOP.status())

    def step(driver, s):
        if not getattr(driver, 'final_map_left', False):
            return original_step(driver, s)
        if driver.fm_retry is not None:
            if not driver.fm_retry.valid(s.t):
                return reject(driver, 'stop pose no longer verified, approach again with stop line in view')
            if driver.fm_retry.scan_t < driver.fm_retry.started or driver.fm_retry.odom_t < driver.fm_retry.started:
                return replace(driver._idle('no_guide'), info={'why':'rechecking stationary pose'})
            if not driver.junction.passed:
                # The stopped stripe is below the camera. Never substitute a
                # new stripe further into the intersection for that stop.
                s = replace(s, stop=None, stop_t=-math.inf)
                runs[id(driver.junction)]['retry_at_line'] = True
        if driver.junction.passed:
            return original_step(driver, s)
        listener = side()
        goal = getattr(driver, 'final_map_left_goal_id', None)
        if (getattr(driver,'z19_west',False) and goal and driver.fm_retry is None
                and not driver.held and listener is not None):
            if driver.z19_memory is None:
                from left_z19 import WestMemory
                driver.z19_memory = WestMemory(goal)
            driver.z19_memory.collect(listener.inner_packet,driver.junction.lines.line)
        if (getattr(driver,'z20_west',False) and goal and driver.fm_retry is None
                and not driver.held and listener is not None):
            if driver.z20_memory is None:
                from west_rows_z20 import WestRows
                driver.z20_memory = WestRows(goal)
            driver.z20_memory.collect(listener.inner_packet,driver.junction.lines.line)
        if goal and not driver.held and driver.fm_retry is None and not driver.fm_camera_ready:
            # Give the new camera epoch time to see nearby paint before the
            # first command. Do not creep on each repeated RViz click.
            if driver.fm_start_t is None:
                driver.fm_start_t = s.t
            packet = listener.inner_packet if listener else None
            fresh = (packet and packet[1].get('left_goal_id') == goal
                     and 0 <= time.monotonic()-packet[0] <= .4
                     and 0 <= time.time_ns()-packet[1].get('frame_time_ns', 0) <= 400_000_000)
            if not fresh or (s.t-driver.fm_start_t < .45 and not (s.stop and 0 <= s.t-s.stop_t <= .4)):
                if s.t-driver.fm_start_t > 2.:
                    return reject(driver, 'no fresh left camera frame for this goal')
                driver.t = s.t
                return replace(driver._idle('left_guide_wait'),
                               info={'src':'left_approach_wait', 'why':'checking left approach'})
            driver.fm_camera_ready = True
        output = original_step(driver, s)
        if driver.fm_retry is not None and not driver.junction.passed and (output.v or output.w):
            return reject(driver, 'unexpected approach command while rechecking stop')
        if driver.junction.passed or driver.held or output.estop:
            return output
        if output.state == 'line' and driver.junction.lines.line is None:
            if driver.fm_line_wait is None:
                driver.fm_line_wait = s.t
            if s.t-driver.fm_line_wait >= 1.4:
                return reject(driver, 'no verified stop line, reposition upstream with stop line visible')
            output = replace(output, info={**output.info, 'why':'waiting for a confirmed stop line'})
        if (driver.junction.path is not None or output.v <= 0
                or not all(map(math.isfinite, (output.v, output.w, *s.odom)))):
            return output
        # room() updates stop-line evidence. Read its result without counting
        # the same sighting again. A raw stop can only reduce speed/steering.
        line = driver.junction.lines.line
        if line is None and 0 <= s.t-s.stop_t <= MAX_AGE:
            line = s.stop
        room = math.inf
        if line is not None:
            room = (apply(inverse(s.odom), line)[0] - driver.config.limits.half_length
                    - driver.junction.config.gap_m)
        evidence = _left_guide_evidence(driver, listener)
        aligned = None
        west = getattr(driver, 'west_approach', None)
        if getattr(driver, 'z15_west', False):
            aligned = driver.fm_alignment.apply(driver, s, output, mod.HALF_W, room)
            approach = _west_approach(driver, s, listener, evidence, room, aligned)
            if approach is not None:
                return approach
            if west is not None:
                approach = west.limit(driver, s, listener, evidence, room, aligned, mod.HALF_W, RECHECK_S)
                if approach is not None:
                    return approach
                if west.gap and evidence in ('lost', 'unknown'):
                    # A failed recheck cannot silently fall back to normal cruise.
                    driver.fm_watch_edge = True
        prior_wait = driver.fm_guide_wait
        action = _watch_marks(driver, evidence, room, output)
        if action == 'timeout':
            return reject(driver, 'left approach marks not reconfirmed before stop line')
        if action == 'wait':
            # Neither a genuine stripe stop nor a change to crossing vision.
            if west is not None and west.gap and prior_wait is None:
                west.recheck = driver.fm_guide_wait
            details = {} if west is None else {
                'z16_wait': west.reason, 'z16_support': west.support,
                'z16_stop_confirmed': driver.junction.lines.line is not None,
                'z16_move_m': round(math.dist(west.origin, s.odom[:2]), 4),
                'z16_stop_samples': west.count,
            }
            return replace(driver._idle('left_guide_wait'),
                           info={'src':'left_approach_wait', 'left_marks':evidence,
                                 'why':'waiting for fresh left dashes before the line', **details})
        if aligned is None:
            aligned = driver.fm_alignment.apply(driver, s, output, mod.HALF_W, room)
        return _approach_command(driver, aligned, evidence, room, action == 'slow')

    def cross(driver, s, dt):
        current = runs.get(id(driver.junction), {}).get('r2')
        if current is not None:
            current.final_map_left = getattr(driver, 'final_map_left', False)
            current.final_map_left_goal_id = getattr(driver, 'final_map_left_goal_id', None)
            current.z19_memory = getattr(driver,'z19_memory',None) if driver.fm_retry is None else None
            current.z19_north = getattr(driver,'z19_north',False) and driver.fm_retry is None
            current.z20_memory = getattr(driver,'z20_memory',None) if driver.fm_retry is None else None
            if (current.final_map_left and current.final_map_left_goal_id
                    and getattr(driver, 'z15_west', False)
                    and os.environ.get('AMODE_G3_Z18', '1') == '1'
                    and getattr(current, 'west_entry', None) is None):
                from west_left_z18 import WestEntry
                current.west_entry = WestEntry()
        return original_cross(driver, s, dt)

    def consider(c, j, s, lane, polyline):
        if getattr(c, 'final_map_left', False):
            return _inspect_outlet(mod, c, j, s, lane, polyline)
        return original_exit(c, j, s, lane, polyline)

    def drive(c, j, s, lim, v_now, dt, held, packet, base_drive, polyline):
        if not getattr(c, 'final_map_left', False) or c.exit_gate is None:
            return original_drive(c, j, s, lim, v_now, dt, held, packet, base_drive, polyline)
        # Recheck terminal conditions before the temporary hold: the original
        # R6 drive would otherwise discard an expired gate and revive inner paint.
        c.remember_move(s.odom)
        if not c.guard.update(s.odom[2], s.t):
            c.lock(c.guard.fault)
        room = j.room(s, .65, lim)
        if room is not None and room <= .004:
            c.lock('outlet stop line reached before centering')
        age = s.t - c.exit_accept_time
        if not 0 <= age <= OUTLET_WAIT_S:
            c.lock('same outlet not reacquired while stationary')
        if c.terminal_before_update():
            return 0., 0., 0., 'turn_locked', mod._LEFT_STOP.status()
        if held:
            return 0., 0., 0., 'hold', {'src': 'guide_hold', 'why': 'controller hold'}
        if c.last_exit_result is None or age > MAX_AGE or c.guard.bad_since is not None:
            if not getattr(c, 'fm_waiting_outlet', False):
                mod._log('final-map V2L: stopped to reacquire the same outlet')
                c.fm_waiting_outlet = True
            return 0., 0., 0., 'exit_verify', {'src': 'guide_hold', 'why': c.exit_reason}
        command = original_drive(c, j, s, lim, v_now, dt, held, packet, base_drive, polyline)
        v, w, reference, state, info = command
        if v <= 0:
            return command
        # Keep the existing measured-path curvature and stop-line braking.
        cap = min(j.config.speed, .5*lim.v_max)
        if room is not None:
            cap = min(cap, stop_cap(lim, room))
        new_v = min(v, cap)
        return new_v, w*new_v/v, min(reference, cap), state, {**info, 'outlet_centering': True}

    keeper.start, keeper.step, keeper._cross = start, step, cross
    mod._LeftCrossing.consider_exit, mod._LeftCrossing.drive = consider, drive
