"""Public facial delta-h API; learned landmark depth is never used."""

from dense_geometry import triangulate_dense
from face_regions import (
    ANCHORS,
    COLORS,
    EVIDENCE_THRESHOLDS,
    GROUPS,
    MEASUREMENT_IDS,
    NOSE_PROFILE,
    TARGETS,
)
from surface_evidence import geometry_evidence
from surface_metrics import summarize_surface


def color_for(name: str) -> tuple[int, int, int]:
    return COLORS.get(name.split('_')[0], (180, 180, 180))


__all__ = [
    'GROUPS',
    'NOSE_PROFILE',
    'ANCHORS',
    'TARGETS',
    'MEASUREMENT_IDS',
    'COLORS',
    'EVIDENCE_THRESHOLDS',
    'geometry_evidence',
    'triangulate_dense',
    'summarize_surface',
]
