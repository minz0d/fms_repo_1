"""Summarize numeric trial logs without publishing face coordinates or identities."""

import argparse
import csv
import hashlib
import io
import json
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path


def summarize_bytes(data: bytes, name: str, limit: int | None = None) -> dict:
    """Count complete CSV records; PASS proportions are not labelled accuracy."""
    complete = data[: data.rfind(b'\n') + 1]
    reader = csv.DictReader(io.StringIO(complete.decode('utf-8')))
    rows = list(reader)
    if any(None in row or any(value is None for value in row.values()) for row in rows):
        raise ValueError('Malformed CSV record; do not silently change the denominator')
    if limit is not None:
        rows = rows[:limit]
    result = {
        'source_file': name,
        'complete_csv_sha256': hashlib.sha256(complete).hexdigest(),
        'records': len(rows),
        'record_limit': limit,
        'ground_truth_counts': dict(Counter(r.get('label', 'missing') for r in rows)),
    }
    for field in (
        'status',
        'quality',
        'geometry_evidence',
        'identity_verdict',
        'liveness_verdict',
        'combined_verdict',
    ):
        if rows and field in rows[0]:
            counts = dict(Counter(r[field] for r in rows))
            result[field] = counts
            if field.endswith('_verdict'):
                result[field + '_pass_fraction'] = counts.get('PASS', 0) / len(rows)
    for field in ('pair_gap_ms', 'clock_uncertainty_ms', 'elapsed_s'):
        values = [float(r[field]) for r in rows if r.get(field) not in (None, '')]
        if values:
            result[field + '_range'] = [min(values), max(values)]
    result['accuracy_established'] = False
    return result


def main() -> None:
    """Read local numeric CSVs and write aggregate counts; never copy raw records."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = {
        'generated_at_utc': datetime.now(timezone.utc).isoformat(),
        'note': 'Repeated frames, unlabelled sessions and 15-second PASS holds are not independent authentication trials.',
        'trials': [
            summarize_bytes(p.read_bytes(), p.name)
            for p in sorted(args.data.glob('*.csv'))
        ],
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    main()
