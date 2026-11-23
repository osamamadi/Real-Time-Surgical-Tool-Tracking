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
| `to_yolo.py` | reviewed SAM 3 masks -> YOLO-seg labels, train/val split, `data.yaml` |
| `yolo_train.py` | `train` YOLO26n-seg, `bench` ms per picture on this CPU |
| `make_colab_zip.py` + `colab_sam3_label_and_train.ipynb` | the same chain on the free Colab GPU |
| `service.py` | SAM 3 live for the OR dashboard: `http://127.0.0.1:8090`, newest picture only (see or_dashboard/README.md) |

Dry run without the model: `--fake` on `capture.py` and `sam_test.py`; tests: `.venv\Scripts\python -m unittest discover -s tests`.

## Memory
SAM 3 F32 is ~3.5 GB of weights; plan ~6 GB free RAM on CPU. This laptop has 15.7 GB total but often only
2-4 GB free: close the browser/IDE first. Fallbacks: `--dtype bf16` (half the memory; slower here, the i7-1165G7
has no native bf16), `--modes text` (one image encoding per picture instead of two), or Colab.

## Review
`sam_test.py` writes `out/<folder>/overlays/`. Delete the overlay of every picture whose masks are wrong;
`to_yolo.py` only uses the pictures whose overlay is still there (`--all` skips the review).
