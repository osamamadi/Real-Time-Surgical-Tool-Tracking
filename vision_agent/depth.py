"""Distance of a detected tool from a depth picture."""
import cv2
import numpy as np

MIN_PIXELS = 25          # fewer valid depth pixels inside the mask than this = no trustworthy distance


def distance_m(depth_m, mask, min_pixels=MIN_PIXELS):
    """Distance in metres from the camera to the tool, or None.

    depth_m : float array (H x W) in metres, 0 / NaN = no reading, aligned to the colour picture.
    mask    : bool array, True on the tool.
    Uses the MEDIAN of the valid depth pixels under the mask (the mask edge mixes in the table behind the
    tool, so the mask is shrunk by a few pixels first; a few bad pixels cannot move a median).
    """
    if depth_m is None or mask is None:
        return None
    if mask.shape != depth_m.shape:
        mask = cv2.resize(mask.astype(np.uint8), (depth_m.shape[1], depth_m.shape[0]),
                          interpolation=cv2.INTER_NEAREST).astype(bool)
    core = cv2.erode(mask.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
    if core.sum() < min_pixels:                  # a thin tool (the stick) vanishes when shrunk: use the full mask
        core = mask
    vals = depth_m[core]
    vals = vals[np.isfinite(vals) & (vals > 0)]
    if vals.size < min_pixels:
        return None
    return float(np.median(vals))
