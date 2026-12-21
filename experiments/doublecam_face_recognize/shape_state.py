"""Per-session resources and per-frame values for the stereo demo."""

from dataclasses import dataclass
from typing import Any


@dataclass
class ShapeState:
    """Mutable UI session; owned by one main loop, distances in mm, time in s/ns."""

    args: Any = None
    cal: Any = None
    accepted: Any = None
    db: Any = None
    identity: Any = None
    template: Any = None
    row: Any = None
    display_name: Any = None
    detector: Any = None
    camera: Any = None
    remote: Any = None
    midpoint: Any = None
    folder: Any = None
    session: Any = None
    label: Any = None
    scalar_keys: Any = None
    csv_path: Any = None
    json_path: Any = None
    header: Any = None
    start: Any = None
    last_log: Any = None
    last_pair: Any = None
    logging_enabled: Any = None
    fullscreen: Any = None
    evidence_frames: Any = None
    evidence_history: Any = None
    decision_engine: Any = None
    identity_scores: Any = None
    identity_quality: Any = None
    now: Any = None
    left: Any = None
    surface: Any = None
    points_l: Any = None
    points_r: Any = None
    valid: Any = None
    xyz: Any = None
    face_counts: Any = None
    good_time: Any = None
    pair_gap: Any = None
    uncertainty: Any = None
    status: Any = None
    right_frame: Any = None
    rt: Any = None
    rseq: Any = None
    lt: Any = None
    lseq: Any = None
    left_frame: Any = None
    age: Any = None
    candidates_l: Any = None
    candidates_r: Any = None
    ambiguous: Any = None
    candidate_evidence: Any = None
    evidence: Any = None
    decision: Any = None
    top: Any = None
    bottom: Any = None
    banner: Any = None
    record: Any = None
    full: Any = None
    csv_stream: Any = None
    json_stream: Any = None
    writer: Any = None
