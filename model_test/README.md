# Surgical tool detector - local test app

A small Streamlit app to try the YOLO segmentation weights in `FirstWeightsTest\` on images
(classes: stick, scissors, round box). It reuses `load_model` / `predict_clean` from
`FirstWeightsTest\infer_robot.py`.

## Setup (Windows PowerShell, run once, from the project root)

```powershell
cd "C:\Users\Osama Madi\Desktop\Real-Time-Surgical-Tool-Tracking"
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r model_test\requirements.txt
```

If PowerShell blocks the activate script, run
`Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass` first, or skip activation and call
`.\.venv\Scripts\python.exe` directly.

## Run

```powershell
streamlit run app.py
```

(`app.py` in the project root is a small launcher for `model_test\app.py`; running
`streamlit run model_test\app.py` directly works too.)

It opens at http://localhost:8501. Pick a model and confidence in the sidebar, then upload
images or choose some under "Try a test image". Any `.pt` file placed in `FirstWeightsTest\`
shows up in the dropdown automatically. The app finds its files relative to itself, so it also
works if you launch it from another folder.
