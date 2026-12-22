"""grasp_height.py - what the "grasp height" is and which values are allowed (one place, no hidden clamping).

Meaning: dz is the height, in whole mm, of the TCP point above the calibrated table plane `TABLE_Z` (robot/versions/v9/setup.script: "the fingertip's
base Z when it touches the table") at the bottom of the guarded descent. dz = 0 would be the TCP point ON the plane: not acceptable (lab measurement).

Allowed in LIVE and in DRY RUN alike: whole mm, PICK_DZ_MIN_MM (1) ... PICK_DZ_MAX_MM (60), default 3 (robot/motion_constants.py). Anything else is
REFUSED with the reason: it is never clamped or rounded. The 3 mm floor of v9/v10 was a precaution chosen when PICK was written (commit 1ca43c0), not a
measurement; the lab measurement of 22 Dec 2026 replaced it by 1 mm.

What is still ambiguous below about 3 mm (reported as `ambiguity` on every plan with dz < 3):
  - TABLE_Z is the MEAN base Z of the calibration points, and hand_eye.json says that raised-block points are included: the real table can be lower
    or higher than TABLE_Z by about the calibration's z error (mean_z_mm / max_z_mm in hand_eye.json, about 1 / 2.4 mm).
  - where the pad's lowest edge is relative to the TCP point ('pen' TCP, taught) is not measured.
  So at 1-2 mm the TCP may in fact be touching or slightly under the surface, or a mm above it. The force guard (|Fz| > 15 N, stop, 20 mm up) is the protection.
"""
import math

from robot.motion_constants import PICK_DZ_DEFAULT_MM, PICK_DZ_MAX_MM, PICK_DZ_MIN_MM

MIN_MM, MAX_MM, DEFAULT_MM = PICK_DZ_MIN_MM, PICK_DZ_MAX_MM, PICK_DZ_DEFAULT_MM
AMBIGUOUS_BELOW_MM = 3      # the old floor: below this the unmeasured margins above matter

MEANING = ("Grasp height = how high above the calibrated table plane (TABLE_Z) the TCP point stops at the bottom of the descent, in whole mm. "
           "Where the pads' lowest edge is relative to the TCP is not measured yet.")


def resolve(value, z_error_mm=None):
    """-> dict: valid, requested (int or None), status (short sentence when refused), detail (for the log), ambiguity (text, '' when none).
    Empty / None means the default. z_error_mm: the calibration's worst z error (hand_eye.json max_z_mm), used only for the ambiguity text."""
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
    if v < AMBIGUOUS_BELOW_MM:
        out["ambiguity"] = ("%d mm is inside the unmeasured margin: the calibrated table height is only good to about %s mm and the pad's lowest edge "
                            "vs the TCP is unknown - the force guard is what protects it" % (v, "%.1f" % z_error_mm if z_error_mm else "1-2.5"))
    return out
