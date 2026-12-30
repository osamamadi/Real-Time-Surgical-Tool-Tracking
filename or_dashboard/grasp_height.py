"""grasp_height.py - what the "grasp height" is and which values are allowed (one place, no hidden clamping).

Meaning: dz is the height, in whole mm, of the TCP point above the calibrated table plane `TABLE_Z` (robot/versions/v9/setup.script: "the fingertip's
base Z when it touches the table") at the bottom of the guarded descent. dz = 0 would be the TCP point ON the plane: not acceptable (lab measurement).

Allowed in LIVE and in DRY RUN alike: whole mm, PICK_DZ_MIN_MM (1) ... PICK_DZ_MAX_MM (60), default 3 (robot/motion_constants.py). Anything else is
REFUSED with the reason: it is never clamped or rounded. The 3 mm floor of v9/v10 was a precaution chosen when PICK was written (commit 1ca43c0), not a
measurement; the lab measurement of 22 Dec 2026 replaced it by 1 mm.

Margins below about 3 mm (no warning is shown: the user measured the low heights in the lab, 28 Dec 2026, and asked for none):
  - TABLE_Z is the MEAN base Z of the nine calibration touch points. The saved data shows NO raised-block points (all z within 2.45 mm; a block point
    would be 30-60 mm higher; the "raised block included" note inside hand_eye.json is stale boilerplate). The local table can still differ from TABLE_Z by
    about the +-1.2 mm scatter of those touch points: to be measured in the lab.
  - where the pad's lowest edge is relative to the TCP point ('pen' TCP, taught) is not measured.
  So at 1-2 mm the TCP may in fact be touching or slightly under the surface, or a mm above it. The force guard (|Fz| > 15 N, stop, 20 mm up) is the protection.
"""
import math

from robot.motion_constants import PICK_DZ_DEFAULT_MM, PICK_DZ_MAX_MM, PICK_DZ_MIN_MM

MIN_MM, MAX_MM, DEFAULT_MM = PICK_DZ_MIN_MM, PICK_DZ_MAX_MM, PICK_DZ_DEFAULT_MM
AMBIGUOUS_BELOW_MM = 3      # the old floor: below this the robot script must have the 1 mm floor (arm_move.py)

# the height used when the field is left empty ("auto"), per tool: 2 mm for all (first real Auto run, 30 Dec 2026: at 3 mm
# the stick and the large scissors slipped out twice each, at 1 mm the fingers touch the table).
CLASS_MM = {"scissors": 1, "scissors_small": 2, "scissors_large": 1, "stick": 2, "tweezers": 2, "round box": 2}
RAISE_MM = 2                # the one automatic try after "caught more than one" or a contact goes this much higher ...
LOWER_MM = 1                # ... and the one after a tool slipped out this much lower
PUT_MIN_MM = 3              # a put-down never goes lower than this (robot/versions/v9/setup.script DZ_PUT_MIN, the same number)


RAISE_BY_CLASS = {"scissors": 1, "scissors_large": 1}      # held at the thin blades: 1 mm, then 2 mm


def raise_for(name):
    return RAISE_BY_CLASS.get(name, RAISE_MM)


def for_class(name):
    return CLASS_MM.get(name, DEFAULT_MM)


MEANING = ("Grasp height = how high above the calibrated table plane (TABLE_Z) the TCP point stops at the bottom of the descent, in whole mm. "
           "Where the pads' lowest edge is relative to the TCP is not measured yet.")


def resolve(value, z_error_mm=None):
    """-> dict: valid, requested (int or None), status (short sentence when refused), detail (for the log), ambiguity (always '').
    Empty / None means the default. z_error_mm: the calibration's worst z error (hand_eye.json max_z_mm), not used now."""
    out = {"requested": None, "valid": False, "status": "", "detail": "", "ambiguity": "", "min_mm": MIN_MM, "max_mm": MAX_MM, "default_mm": DEFAULT_MM}
    if value is None or value == "":
        v = DEFAULT_MM
    else:
        try:
            v = float(value)
        except (TypeError, ValueError):
            v = None
    if v is None or not math.isfinite(v) or v != int(v) or not MIN_MM <= v <= MAX_MM:
        out["status"] = "Grasp height must be %d to %d mm" % (MIN_MM, MAX_MM)
        out["detail"] = "grasp height must be a whole number of mm from %d to %d (got %r; never clamped)" % (MIN_MM, MAX_MM, value)
        return out
    v = int(v)
    out.update(valid=True, requested=v)
    return out
