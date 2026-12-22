# Independent review of v10 (21 Dec 2026)

Kept from the temporary review folder (the pictures `out_*/pics` and the `cache/*.npz` were regenerable and are not kept; re-create them with the scripts here,
which read `data/raw_usb` and the saved calibration read-only).

- `FINAL_REVIEW_c8b9f9e.md` - verdict on v10 (c8b9f9e). Its open point (1), live ring-tool pick not refused while `jaw_axis_verified` is false, is fixed in v11 (`arm_move.py`, tests `RingToolGuard`).
- `PRELIMINARY_FINDINGS.md` - the review's first findings.
- `out_0381500/`, `out_c8b9f9e/` - the A/B/C evaluation tables (csv / json / summary) for the two commits.
- `eval_abc.py`, `eval_views.py`, `summarize.py`, `quick_scissors_generic.py` - the evaluation scripts.
