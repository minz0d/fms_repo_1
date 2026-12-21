"""legacy summary adapter for the local stereo experiment."""

import csv
import json
from pathlib import Path
from typing import Any

import numpy as np

from settings import write_json


def summarize(args: Any) -> Any:
    trials = []
    for path in sorted(Path(args.data).glob('*.csv')):
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        valid = [r for r in rows if r['quality'] == 'GEOMETRY_VALID']
        item = {
            'file': path.name,
            'label': rows[0]['label'] if rows else 'unknown',
            'frames': len(rows),
            'valid_frames': len(valid),
            'valid_fraction': len(valid) / max(1, len(rows)),
        }
        for field in (
            'nose_protrusion_mm',
            'nonplanarity_rms_mm',
            'face_width_mm',
            'k_2d',
            'yaw_proxy_deg',
        ):
            values = [float(r[field]) for r in valid]
            item[field + '_median'] = float(np.median(values)) if values else None
            item[field + '_p05_p95'] = (
                np.percentile(values, [5, 95]).tolist() if values else None
            )
        item['phase_medians'] = {}
        for phase in sorted(set(r['challenge'] for r in valid)):
            subset = [r for r in valid if r['challenge'] == phase]
            item['phase_medians'][phase] = {
                field: float(np.median([float(r[field]) for r in subset]))
                for field in ('nose_protrusion_mm', 'yaw_proxy_deg', 'k_2d')
            }
        widths = [float(r['face_width_mm']) for r in valid]
        item['width_coefficient_of_variation'] = (
            float(np.std(widths) / np.mean(widths)) if widths else None
        )
        trials.append(item)
    result = {
        'trials': trials,
        'decision': 'NO_LIVENESS_THRESHOLD_VALIDATED',
        'note': 'Compare complete trials and hold out people/trials before tuning a threshold. Frames from one trial are not independent tests. No accuracy claim from this summary.',
    }
    write_json(Path(args.data) / 'summary.json', result)
    print(json.dumps(result, indent=2))
