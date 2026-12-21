"""Draw a simulated run on the F-17 lanes (simulated only; needs matplotlib)."""

from __future__ import annotations

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

COLOURS = ('#1f6feb', '#d1242f', '#8250df', '#1a7f37', '#9a6700')


def draw(world, scenario, path: str) -> None:
    graph = world.dmap.graph
    fig, (ax, sp) = plt.subplots(
        1, 2, figsize=(13, 5.6), gridspec_kw={'width_ratios': [1.15, 1]}
    )
    for lane in graph.lanes.values():
        xs, ys = zip(*lane.points, strict=True)
        ax.plot(xs, ys, color='#c9ced6', lw=0.8, zorder=1)
    for line in graph.stop_lines:
        (x0, y0), (x1, y1) = line.ends
        ax.plot([x0, x1], [y0, y1], color='#24292f', lw=2.2, zorder=2)
    for i, car in enumerate(world.cars):
        xs = [p[1] for p in car.trace[::10]]
        ys = [p[2] for p in car.trace[::10]]
        colour = COLOURS[i % len(COLOURS)]
        ax.plot(xs, ys, color=colour, lw=2.0 if i == 0 else 1.2, label=car.name)
        ax.plot(xs[-1:], ys[-1:], 'o', color=colour, ms=5)
    ax.set_aspect('equal')
    ax.set_xlim(0, 2.44)
    ax.set_ylim(0, 2.225)
    ax.set_title(f'{scenario.key}: {scenario.title}', fontsize=10, loc='left')
    ax.legend(loc='upper left', fontsize=8, frameon=False)
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ego = world.cars[0]
    ts = [p[0] for p in ego.trace[::10]]
    sp.plot(ts, [p[4] for p in ego.trace[::10]], color=COLOURS[0], lw=1.6)
    for t, text in ego.brain.events:
        if text != f'start {ego.name}':
            sp.axvline(t, color='#9a6700', lw=0.8, ls='--')
            sp.text(t, 0.104, text, fontsize=7, rotation=90, va='top')
    sp.set_ylim(0, 0.11)
    sp.set_xlabel('time (s)')
    sp.set_ylabel('ego speed (m/s)')
    sp.set_title('ego speed (simulated)', fontsize=10, loc='left')
    for side in ('top', 'right'):
        sp.spines[side].set_visible(False)
        ax.spines[side].set_visible(False)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
