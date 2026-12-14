# vision/ - SAM 3 teacher, YOLO26-seg student

SAM 3 (`facebook/sam3`, gated) labels the tray pictures offline (slow is OK). A YOLO26n-seg trained on those
labels is the fast live model. The dashboard and the rest of tray_brain stay standard-library only; everything
here runs in its own venv.

## Setup (done once)
```
cd tray_brain\vision
python -m venv .venv
.venv\Scripts\python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
.venv\Scripts\python -m pip install -r requirements.txt
copy config.example.py config.py      # then put the token in (config.py is git-ignored)
```
Later, on the PC with the RTX 5070 Ti (Blackwell, sm_120 - needs CUDA 12.8+ wheels, older ones do not run on it):
```
.venv\Scripts\python -m pip install --force-reinstall torch torchvision --index-url https://download.pytorch.org/whl/cu128
.venv\Scripts\python -c "import torch; print(torch.cuda.get_device_name(0), torch.cuda.get_arch_list())"   # must list sm_120
```

## Scripts (run with `.venv\Scripts\python`)
| Script | What |
|---|---|
| `hf_access.py` | whoami + access status of facebook/sam3 (approved / pending / not_requested / rejected) |
| `wait_and_download.py` | checks every 5 min; when approved downloads to `models/sam3`, verifies, prints **SAM 3 READY** |
| `capture.py` | lab: LOCATE (via robot_guard, same safety as advisor.py) -> Eyes picture + Eyes items + your scene label -> `dataset/raw/<date>/` |
| `make_exemplars.py` | one crop per tool from a picture where it lies alone -> `exemplars/` |
| `sam_test.py` | SAM 3 on a folder: text + exemplar prompts, overlays, polygons JSON, scores, time, report |
| `label_common.py` | inventory (clean pictures per category / scene, checked from the pixels), same-picture check, card-vs-SAM comparison, review store, summary numbers |
| `label_sam.py` | STEP 1: SAM 3 pre-labels, ONE run per scene, labels copied to the scene's matching clean shots |
| `label_tool.py` + `label_tool.html` | STEP 2: review tool (local web page, SAM 2.1 small for clicks), progress, summary |
| `to_yolo.py` | STEP 3: ONLY human-reviewed labels -> YOLO-seg, train/val/test split BY SCENE, `data.yaml` |
| `yolo_train.py` | `train` YOLO26n-seg, `bench` ms per picture on this CPU, `overlay` predictions drawn on test pictures |
| `make_colab_zip.py --train` + `colab_train_yolo.ipynb` | train YOLO26n-seg on the free Colab GPU (the old `colab_sam3_label_and_train.ipynb` is superseded) |
| `service.py` | SAM 3 live for the OR dashboard: `http://127.0.0.1:8090`, newest picture only (see or_dashboard/README.md) |

Dry run without the model: `--fake` on `capture.py` and `sam_test.py`; tests: `.venv\Scripts\python -m unittest discover -s tests`.

## Memory
SAM 3 F32 is ~3.5 GB of weights; plan ~6 GB free RAM on CPU. This laptop has 15.7 GB total but often only
2-4 GB free: close the browser/IDE first. Fallbacks: `--dtype bf16` (half the memory; slower here, the i7-1165G7
has no native bf16), `--modes text` (one image encoding per picture instead of two), or Colab.

## Labelling (2 Dec 2026 clean pictures, `dataset/raw/20261202`; the 23 Nov pictures with Eyes' drawing are in `archive/`)
/collect saves every shot as `shot_k.jpg` (original, with Eyes' yellow frame + corner numbers) and `shot_k_crop.jpg` (the
rectangle just inside the frame, from `dataset/raw/<day>/frame.json`). The chain labels and exports the **crop**
(`label_common.pic_file`); a live YOLO must be fed the same crop (`or_dashboard.clean_guard.crop(jpeg, rect)`, rect from
`frame.json`). A crop counts as clean when /collect's guard said so (capture tag + `clean_check`): shiny-metal glare is not a
drawing, so the old pixel re-check is skipped for crops (it stays for old pictures). All scripts default to the newest
`dataset/raw/<day>`; `--raw` overrides. Everything is saved in `dataset/labelling/<day>/`.
```
.venv\Scripts\python label_common.py                      inventory: clean pictures / scenes per category -> inventory.json
.venv\Scripts\python label_sam.py --dtype bf16 --size 672 STEP 1: SAM 3, one run per scene (~40 s each), resumable
.venv\Scripts\python make_sam_zip.py                      STEP 1 on COLAB: dataset\sam_colab.zip (7 MB, holds your token) -> colab_sam3_label.ipynb
.venv\Scripts\python make_sam_zip.py --unpack <zip>         the prelabels zip from Colab -> dataset\labelling\<day>\prelabels
.venv\Scripts\python auto_accept.py                         STEP 1b: how many pictures SAM got exactly right (writes nothing)
.venv\Scripts\python label_gallery.py                       gallery at http://127.0.0.1:8096: green = auto-accepted, red = needs review
.venv\Scripts\python roboflow_io.py export                  STEP 2 option a: the red pictures + SAM masks -> dataset\roboflow_upload(.zip)
.venv\Scripts\python roboflow_io.py import <zip>            ... the corrected labels back (human-reviewed)
.venv\Scripts\python label_tool.py                        STEP 2: review tool at http://127.0.0.1:8095 (resumes where you stopped)
.venv\Scripts\python label_tool.py --summary              numbers for the report (also in the tool: Summary button)
.venv\Scripts\python to_yolo.py                           STEP 3: human-reviewed labels -> dataset\yolo (split by scene)
.venv\Scripts\python make_colab_zip.py --train            dataset\yolo_colab.zip for colab_train_yolo.ipynb
```
Review tool (mouse-first): big counter "N left of 34"; pick Scissors / Stick / Round box / Eraser on the right and paint
over a tool with the left mouse button (wheel = brush size). A tool painted over another takes that area from it. Click a
mask, then a tool button = change its class. [On top] / [Through another tool] mark the selected tool (only one per
picture). Lasso = draw around a tool; Magic click = optional SAM 2.1 click (left adds, right removes, then press a tool
button). [Done - next] / Enter saves and the picture leaves the queue (Done tab: reopen to fix); [Skip] = end of the queue;
Ctrl+Z undo. Pictures where SAM disagrees with the card come first.
SAM 2.1 small (`facebook/sam2.1-hiera-small`, not gated, ~180 MB) lives in `models/sam2_small`:
`.venv\Scripts\python -c "from huggingface_hub import snapshot_download as d; d('facebook/sam2.1-hiera-small', local_dir='models/sam2_small', allow_patterns=['*.json','*.safetensors','*.txt'])"`.
The 3 shots of a scene are near-identical (a blur + blob pixel difference checks it): SAM runs once on the cleanest shot and
your reviewed labels are copied to the matching shots (marked `via` in the label json); a shot that does not match is
labelled separately. Labels of copied shots are counted once in the summary.

### Colab SAM 3 + auto-accept + review (the 82 runs of 2 Dec)
1. **Colab**: `make_sam_zip.py` -> upload `dataset\sam_colab.zip` in `colab_sam3_label.ipynb` (T4 GPU, f32, 672 px = the settings the
   score limits were measured with) -> download `prelabels_<day>.zip` -> `make_sam_zip.py --unpack <zip>`.
   Local fallback: `label_sam.py --dtype bf16 --size 672` (~2.2 GB RAM peak, ~40 s per run, resumable; same output files).
2. **Auto-accept** (`auto_accept.py`, shown by `label_gallery.py`): a picture is green when SAM's tools equal the card's (same
   tools, same counts), the on-top tool is the card's, every score is >= the threshold (slider, default 0.6) and no mask is
   "unsure class". The gallery shows all pictures with masks; click one to flip it; [Save green pictures] writes
   `reviewed/<scene>__shot_<n>.json` with `auto_accepted: true, reviewed_by_human: false` (the copied shots too). A picture a
   human reviewed is never overwritten or taken back; your flips are kept in `auto_accept.json`.
3. **Review the red ones**: (a) Roboflow - `roboflow_io.py export` (COCO; `--format yolo` for YOLO-seg), upload the folder
   `dataset\roboflow_upload`, correct the masks, export the version in COCO (or YOLO) WITHOUT resize / augmentation, then
   `roboflow_io.py import <zip>`. Free Roboflow projects are public: the pictures are visible to others. Names must stay
   `<scene>__shot_<n>...`. (b) `label_tool.py` (paint mode): the red pictures come first, the green ones are marked reviewed.
4. `to_yolo.py` takes the human-reviewed AND the auto-accepted pictures (`--no-auto` = human only), splits by scene and
   exports the crops; `make_colab_zip.py --train`; train with `colab_train_yolo.ipynb`.

### Annotator pack (CVAT, no token)
`python make_annotation_pack.py` -> `Desktop\annotation_pack_<day>.zip` (82 pictures, cards.csv, CVAT labels, README_FOR_ANNOTATOR.md).
The annotator draws polygons in CVAT and sends back the **COCO 1.0** export; `python roboflow_io.py import <zip>` turns it into
human-reviewed labels (polygons of one tool are joined, on-top comes from the card, the 240 shots are covered). Works without SAM pre-labels.
