"""grasp_height.py - what the "grasp height" is, which values may be PLANNED and which may be EXECUTED (one place, no hidden clamping).

Meaning (current implementation): dz is the height, in whole mm, of the TCP point above the calibrated table plane `TABLE_Z`
(robot/versions/v9/setup.script: "the fingertip's base Z when it touches the table"). The grasp point (x, y) and dz together are where
the TCP goes at the bottom of the guarded descent. dz = 0 therefore means "TCP exactly ON the table plane"; the fingertip pad's real lowest
edge relative to the TCP, the true table plane (a few tenths of a mm of flatness / the 'pen' TCP length 200 mm) and the measurement
uncertainty of both are NOT measured yet. The live floor of 3 mm is the safety margin for all of that.

    requested   what the person typed (0 ... 60, whole mm)
    executable  what may be sent to the arm: 3 ... 60 only (LIVE_MIN_MM / LIVE_MAX_MM, the same limits as the robot script and the guard)
    dry-run     0 ... 60 may be planned, drawn and checked offline; nothing is ever sent, and the page says so

A requested value is NEVER changed silently: it is accepted as typed, or refused with the reason. (The robot script keeps its own clamp to 3 ... 60
as a last defence and reports `dz_clamped_from=` if it ever acts; the PC and the guard refuse first, so that clamp is not reached from the dashboard.)
"""
import math

LIVE_MIN_MM = 3                 # the existing physical limit: keep until table plane, TCP, finger geometry and uncertainty are validated
LIVE_MAX_MM = 60
DRY_MIN_MM = 0                  # offline planner / visualisation: the thinnest instruments
DEFAULT_MM = 5

MEANING = ("Grasp height = how high above the calibrated table plane (TABLE_Z) the TCP point stops at the bottom of the descent, in whole mm. "
           "0 = the TCP point on the table plane. Where the pads' lowest edge is relative to the TCP is not measured yet.")


def resolve(value, dry_run):
    """-> dict: requested (int or None), valid, executable (may be sent to the arm), executable_mm (the value the arm would be given, or None),
    dry_only (planned offline only), status (a short sentence for the page), detail (for the log)."""
    out = {"requested": None, "valid": False, "executable": False, "executable_mm": None, "dry_only": False, "status": "", "detail": "",
           "live_min_mm": LIVE_MIN_MM, "live_max_mm": LIVE_MAX_MM, "dry_min_mm": DRY_MIN_MM}
    lo = DRY_MIN_MM if dry_run else LIVE_MIN_MM
    if value is None or value == "":
        v = DEFAULT_MM
    else:
        try:
            v = float(value)
        except (TypeError, ValueError):
            v = None
    if v is None or not math.isfinite(v) or v != int(v) or not lo <= v <= LIVE_MAX_MM:
        out["status"] = "Grasp height must be %d to %d mm" % (lo, LIVE_MAX_MM)
        out["detail"] = "grasp height must be a whole number of mm from %d to %d%s" % (
            lo, LIVE_MAX_MM, "" if dry_run else " (live limit; a dry run accepts %d to %d)" % (DRY_MIN_MM, LIVE_MAX_MM))
        if v is not None and math.isfinite(v) and v == int(v) and DRY_MIN_MM <= v < LIVE_MIN_MM and not dry_run:
            out["requested"] = int(v)
            out["status"] = "Grasp height %d mm is below the live limit of %d mm" % (v, LIVE_MIN_MM)
        return out
    v = int(v)
    out.update(requested=v, valid=True)
    if v >= LIVE_MIN_MM:
        out.update(executable=True, executable_mm=v, status="" if dry_run else "")
    else:
        out.update(dry_only=True, status="requested %d mm: dry run only (live minimum %d mm - not validated below that)" % (v, LIVE_MIN_MM),
                   detail="%d mm is below the live limit %d mm: planned and drawn, never sent to the arm" % (v, LIVE_MIN_MM))
    return out
