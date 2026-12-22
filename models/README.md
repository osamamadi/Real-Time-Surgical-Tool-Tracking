# Models

One folder per training version. The weights (`*.pt`) are **not in git** (too big): back them up yourself.

| folder | weights | classes | trained on | status |
|---|---|---|---|---|
| `v2/` | `surgical_v2_best.pt` | the 6 tools | USB RealSense D415, 565x356 crops | **default** |
| `v3/` | (not trained yet) | the 6 tools | v2 + the Overlap pictures | plan + Colab notebook: `v3/README.md` |
| `v1/` | `surgical_v1_best.pt` (+ `surgical_v3_stick.pt`) | stick, scissors, round box | OnRobot Eyes camera (old view) | old, for comparison |

The app always starts with `v2/surgical_v2_best.pt` (`or_dashboard/paths.py`). The main page's **Model** menu lists every
`models/<version>/*.pt` and loads one in the background.
- A model is accepted when each of its class names is one of the 6 tools (any order).
- A model that knows fewer tools gets an orange warning, and "-" in the count rows it cannot see.
- A name that is not one of the 6 tools is refused.

**Adding v3:**
1. Make `models/v3/`.
2. Put the weights and a `README.md` there (date, data used, key numbers, like `v2/README.md`).
3. Open the Model menu: `v3/...pt` is in the list.
4. To make it the default, change `DEFAULT_WEIGHTS` in `or_dashboard/paths.py`.

If v3 was trained on a different crop than `39,31,604,387`, change `TRAIN_CROP` in `or_dashboard/detector.py` too.
