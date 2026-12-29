# Models

One folder per training version. The weights (`*.pt`) are **not in git** (too big): back them up yourself.

| folder | weights | classes | trained on | status |
|---|---|---|---|---|
| `v3/` | `surgical_v3_overlap_winner.pt` (+ `surgical_v3_overlap_last.pt`) | the 6 tools | v2 fine-tuned with the Overlap pictures | **default**: `v3/README.md` |
| `v2/` | `surgical_v2_best.pt` | the 6 tools | USB RealSense D415, 565x356 crops | fallback |
| `v1/` | `surgical_v1_best.pt` (+ `surgical_v3_stick.pt`) | stick, scissors, round box | OnRobot Eyes camera (old view) | old, for comparison |

The app always starts with `v3/surgical_v3_overlap_winner.pt` (`or_dashboard/paths.py`). On another PC, copy that file into
`models/v3/` first. The main page's **Model** menu lists every `models/<version>/*.pt` and loads one in the background.
- A model is accepted when each of its class names is one of the 6 tools (any order).
- A model that knows fewer tools gets an orange warning, and "-" in the count rows it cannot see.
- A name that is not one of the 6 tools is refused.

**Going back to v2:** pick `v2/surgical_v2_best.pt` in the Model menu (until the next start), or set `DEFAULT_WEIGHTS` back to
it in `or_dashboard/paths.py`.

**Adding a new version:**
1. Make `models/<version>/`.
2. Put the weights and a `README.md` there (date, data used, key numbers, like `v3/README.md`).
3. Open the Model menu: the new file is in the list.
4. To make it the default, change `DEFAULT_WEIGHTS` in `or_dashboard/paths.py`.

If a model was trained on a different crop than `39,31,604,387`, change `TRAIN_CROP` in `or_dashboard/detector.py` too.
