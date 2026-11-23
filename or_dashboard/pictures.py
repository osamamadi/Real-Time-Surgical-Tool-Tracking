"""Offline: the main screen on SAVED pictures, without the robot (standard library only).

    python -m or_dashboard --source pictures                  the pictures in or_dashboard/data/frames
    python -m or_dashboard --source pictures <folder>         another frames folder

A list at the top of the main screen: pick a saved picture -> it is shown with the Eyes items saved with it ->
"SAM on this picture" (the SAM service must be running). The SAM result is added to that picture's .json and to
data/sam_accuracy.csv / sam_offsets.json, exactly as in the lab. There is NO robot link: no command can be sent.
"""
import json
import os

from brain import Detection


class PictureSource:
    """Stands in for the robot: never ready (so Start, Grab and AUTO stay off), no robot link."""
    kind = "pictures"
    version = None

    def __init__(self, root, log):
        self.root, self.log = root, log

    def state(self):
        return {"ready": False, "word": "Offline pictures"}

    def shots(self, *a, **k):
        raise RuntimeError("offline pictures: no camera looks")

    def arm(self, cmd):
        raise RuntimeError("offline pictures: no robot")

    def close(self):
        pass

    def pictures(self):
        """[{"key": "run43_.../look_0002", "label", "eyes": n, "sam": bool}] newest run first."""
        out = []
        if not os.path.isdir(self.root):
            return out
        for run in sorted(os.listdir(self.root), reverse=True):
            d = os.path.join(self.root, run)
            if not os.path.isdir(d):
                continue
            for f in sorted(os.listdir(d)):
                if not f.endswith(".jpg") or f.endswith("_clean.jpg"):
                    continue
                stem = f[:-4]
                meta = self.meta(run + "/" + stem) or {}
                eyes = meta.get("eyes") or []
                out.append({"key": run + "/" + stem,
                            "label": "%s · %s · %s · Eyes %d%s" % (
                                run.split("_")[0], stem.replace("look_", "look "), (meta.get("time") or "")[11:19],
                                len(eyes), " · SAM done" if meta.get("sam") else ""),
                            "eyes": len(eyes), "sam": bool(meta.get("sam"))})
        return out

    def _path(self, key, ext):
        key = str(key).replace("\\", "/")
        if ".." in key or key.startswith("/") or key.count("/") != 1:
            raise ValueError("bad picture key")
        return os.path.join(self.root, *key.split("/")) + ext

    def meta(self, key):
        try:
            with open(self._path(key, ".json"), "r", encoding="utf-8") as f:
                return json.load(f)
        except (OSError, ValueError):
            return None

    def load(self, key):
        """(jpeg bytes, [Detection] Eyes saw, meta)."""
        with open(self._path(key, ".jpg"), "rb") as f:
            jpeg = f.read()
        meta = self.meta(key) or {}
        eyes = [Detection(e["type"], e["x"], e["y"], e.get("z", 10.0), e.get("yaw", 0.0)) for e in meta.get("eyes") or []]
        return jpeg, eyes, meta


class StaticCamera:
    """The camera interface the monitor uses, showing one saved picture."""

    def __init__(self):
        self.jpeg, self.n, self.taken, self.url = None, 0, None, None

    def show(self, jpeg, taken):
        self.jpeg, self.taken = jpeg, taken
        self.n += 1

    def grab(self, *a, **k):
        return self.jpeg is not None

    def latest(self):
        return (self.jpeg, self.n) if self.jpeg is not None else (None, None)

    def page_url(self):
        return "/camera.jpg?n=%d" % self.n if self.jpeg is not None else None

    def start(self):
        return self

    def close(self):
        pass
