"""Tests run without ROS; the shared map package comes from the repository."""

import sys
from pathlib import Path

MAPS = Path(__file__).resolve().parents[6] / 'maps'
if str(MAPS) not in sys.path:
    sys.path.insert(0, str(MAPS))
