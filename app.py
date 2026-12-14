"""Launcher: `streamlit run app.py` from the project root starts the model test app in model_test/app.py."""
import runpy
from pathlib import Path

runpy.run_path(str(Path(__file__).resolve().parent / "model_test" / "app.py"), run_name="__main__")
