"""Shared, ROS-free route classification for planning and offline reports."""

def top_stage(sequence):
    """Recognise a through movement before the upper-right corner.

    Entering from the connector skips top_in_b. Turning off skips top_in_c.
    Only the immediately following corner or a final straight owns this pass.
    Return the corner occurrence as well, so an earlier bend cannot claim it.
    """
    for i in range(1, len(sequence)):
        if (sequence[i-1] != ('road', 'top_in_b')
                or sequence[i] != ('road', 'top_in_c')):
            continue
        if i + 1 == len(sequence):
            return 'finish', 'goal', 0
        if sequence[i+1] == ('road', 'tr_in'):
            return 'bend', 'tr_in', sequence[:i].count(('road', 'tr_in'))
    return None


import math
from amode_drive.geometry import apply, compose, inverse


def top_window(sections, actions, odom_from_board, parked):
    """Use the plan once to select a stage. No planned points for steering."""
    hit = top_stage([(q.kind, q.lane) for q in sections])
    if not hit:
        return None
    kind, key, occurrence = hit
    if kind == 'finish':
        index = len(actions)
    else:
        hits = [i for i, a in enumerate(actions) if (a.kind, a.lane) == (kind, key)]
        if occurrence >= len(hits):
            return None
        index = hits[occurrence]
    frame = inverse(compose(odom_from_board, (0., 1.8925, 0.)))
    return (index + int(parked), kind, key), frame


def diagonal_edge(frame, pose, edge):
    """Reject a sustained left diagonal during the straight approach only."""
    x0, y0, yaw = compose(frame, pose)
    if not (1.00 <= x0 <= 1.43 and abs(y0) <= .055 and abs(yaw) <= math.radians(10)):
        return False
    run = []
    for p in edge:
        x, y = apply(frame, p)
        if not (.08 <= x-x0 <= .33 and x < 1.82 and math.isfinite(y)):
            run.clear()
            continue
        if run and not (-.003 <= x-run[-1][0] <= .065 and -.006 <= y-run[-1][1] <= .065):
            run.clear()
        run.append((x, y))
        if len(run) < 4 or y-y0 < .080 or y < .055:
            continue
        for j in range(len(run)-4, -1, -1):
            a, b = run[j]
            dx, dy = x-a, y-b
            if dx >= .055 and dy >= .050 and dy > .532*dx:
                return True
    return False
