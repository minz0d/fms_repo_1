"""Stereo facial surface height differences. Never consumes learned landmark z."""

# These are surface landmark proxies, not measurements of underlying bone.
# L/R follows the canonical mesh's positive/negative X sides, documented in README.
GROUPS = {
    'nose_tip': [1],
    'nose_apex_patch': [1, 4, 19],
    'nose_root': [168, 6],
    'nose_bridge_upper': [6, 197],
    'nose_bridge_middle': [195, 5],
    'nose_base': [2, 94],
    'nose_wing_L': [278, 279, 294, 327],
    'nose_wing_R': [48, 49, 64, 98],
    'brow_L': [293, 334, 296, 336],
    'brow_R': [63, 105, 66, 107],
    'cheek_L': [280, 330, 346, 352, 425],
    'cheek_R': [50, 101, 117, 123, 205],
    'jaw_L': [288, 397, 365, 379, 378, 400],
    'jaw_R': [58, 172, 136, 150, 149, 176],
    'chin_tip': [152],
    'chin_area': [148, 152, 377, 199, 200],
    'forehead': [9, 151],
    'eye_L': [263, 362, 386, 374],
    'eye_R': [33, 133, 159, 145],
}
NOSE_PROFILE = [168, 6, 197, 195, 5, 4, 1, 19, 94, 2]
ANCHORS = [
    'brow_L',
    'brow_R',
    'eye_L',
    'eye_R',
    'cheek_L',
    'cheek_R',
    'jaw_L',
    'jaw_R',
    'chin_area',
    'forehead',
]
TARGETS = [
    'brow_L',
    'brow_R',
    'cheek_L',
    'cheek_R',
    'jaw_L',
    'jaw_R',
    'chin_tip',
    'nose_root',
    'nose_bridge_upper',
    'nose_bridge_middle',
    'nose_base',
    'nose_wing_L',
    'nose_wing_R',
]
MEASUREMENT_IDS = sorted(set(sum(GROUPS.values(), []) + NOSE_PROFILE))
COLORS = {
    'nose': (0, 160, 255),
    'brow': (255, 220, 50),
    'cheek': (220, 70, 220),
    'jaw': (80, 230, 120),
    'chin': (80, 80, 255),
    'forehead': (200, 200, 120),
    'eye': (255, 180, 80),
}
EVIDENCE_THRESHOLDS = {
    'flat_rms_max_mm': 3.0,
    'flat_relief_max_mm': 10.0,
    'flat_median_abs_delta_max_mm': 5.0,
    'flat_max_abs_delta_max_mm': 8.0,
    'nonplanar_rms_min_mm': 5.0,
    'nonplanar_relief_min_mm': 15.0,
    'nonplanar_median_abs_delta_min_mm': 10.0,
}
