"""Create a measured speed plot and summary from a real Pinky signal journal."""

import json
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt


def summarize(journal: Path):
    rows = [json.loads(line) for line in journal.read_text().splitlines() if line]
    controls = [row for row in rows if row.get('stage') == 'CONTROL']
    terminal = next(
        (row for row in reversed(controls) if row['drive_state'] == 'STOP'), None
    )
    if terminal is None:
        raise ValueError(
            'No terminal CONTROL record. Check the vehicle journal for a disconnect.'
        )
    stopped = next((row for row in reversed(rows) if row.get('stage') == 'STOP'), {})
    start = next((row for row in rows if row.get('stage') == 'MOTION'), controls[0])
    start_ns = start['robot_epoch_ns']
    samples = [row for row in controls if row['robot_epoch_ns'] >= start_ns]
    samples = [r for r in samples if r.get('speed_mps') is not None]
    if not samples:
        raise ValueError('No drive samples in the journal')
    duration = [(row['robot_epoch_ns'] - start_ns) / 1e9 for row in samples]
    fig, ax = plt.subplots(figsize=(9, 4.2), layout='constrained')
    for key, label, style in (
        ('speed_mps', 'Measured vehicle speed', '-'),
        ('applied_v_mps', 'Applied vehicle target', '--'),
        ('left_actual_mps', 'Measured left wheel', ':'),
        ('right_actual_mps', 'Measured right wheel', ':'),
    ):
        values = [row.get(key) for row in samples]
        if any(value is not None for value in values):
            ax.plot(
                duration,
                [float('nan') if value is None else value * 100 for value in values],
                style,
                label=label,
                linewidth=1.25,
            )
    ax.set(
        xlabel='Seconds from motor start',
        ylabel='Speed (cm/s)',
        title='Pinky Pro real-vehicle trial',
    )
    ax.grid(alpha=0.25)
    ax.legend(loc='best', frameon=False, ncols=2)
    fig.savefig(journal.with_name('speed_curve.png'), dpi=160)
    plt.close(fig)
    report = {
        'stop_reason': terminal['reason'],
        'distance_m': terminal.get('station_m'),
        'started': stopped.get('started'),
        'motor_work_s': terminal.get('motor_work_s'),
        'start_to_settled_s': terminal.get('start_to_settled_s'),
        'first_stop': next(
            (row for row in rows if row.get('stage') == 'FIRST_RED_PARKED'), None
        ),
        'final_line_gap_m': terminal.get('stop_line_m'),
        'parking_error_m': terminal.get('parking_error_m'),
        'peak_measured_speed_mps': max(abs(row['speed_mps']) for row in samples),
        'torque_off_verified': terminal.get(
            'torque_off', stopped.get('torque_off_verified')
        ),
        'fault': next(
            (row for row in reversed(rows) if row.get('stage') == 'FAULT_EVIDENCE'),
            None,
        ),
    }
    journal.with_name('summary.json').write_text(
        json.dumps(report, indent=2, allow_nan=False) + '\n'
    )
    return report
