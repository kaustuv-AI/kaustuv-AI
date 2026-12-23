"""AeroInspect: UAV aircraft inspection - YOLOv8 defect detection, defect
localisation on the aircraft, inspection sessions and reports."""
import os as _os
import sys as _sys

_ROOT = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))
if _ROOT not in _sys.path:
    _sys.path.insert(0, _ROOT)
