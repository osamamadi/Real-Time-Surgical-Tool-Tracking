"""Plain words for the OR screen: the next tool and why, where something is, how each tool is drawn.

No percentages here. The numbers live on the engineer page.
"""

PICK_KINDS = ("pick", "extract", "push", "human")


def where(x, y, tray):
    """'near the top left of the tray', in the same orientation the screen draws the tray."""
    cx, cy, w, h = tray["cx"], tray["cy"], tray["w"], tray["h"]
    u, v = (x - cx) / max(w, 1.0), (y - cy) / max(h, 1.0)          # -0.5 .. 0.5
    rot = int(tray.get("rotate", 0)) % 360
    for _ in range(rot // 90):
        u, v = -v, u
    lr = "left" if u < -0.17 else ("right" if u > 0.17 else "")
    tb = "top" if v > 0.17 else ("bottom" if v < -0.17 else "")
    if not lr and not tb:
        return "near the middle of the tray"
    return "near the %s of the tray" % " ".join(p for p in (tb, lr) if p)


def label(tid, name):
    return "#%d %s" % (tid, name)


def next_tool(brain, rep, name_of, phase):
    """(title, one-sentence reason) for the 'Next' card."""
    if phase == "idle":
        return "", "Start a run to count the tray."
    if phase == "start":
        return "Wait", "Counting what is on the tray. Please do not move anything yet."
    if rep is None:
        return "Wait", "Waiting for the first look at the tray."
    act = rep.action
    if act.kind == "done":
        return "Tray is empty", "Everything has left the tray. Check the end count."
    if act.kind == "look":
        return "Looking again", "The camera was not sure, so it looks once more before choosing."
    if act.kind not in PICK_KINDS or act.track_id is None:
        return "Wait", "Waiting for a clear look at the tray."
    rel, w = rep.rel, brain.world
    i = rel.index.get(act.track_id)
    name = name_of(w.tracks[act.track_id].type)
    title = "%s (#%d)" % (name, act.track_id)
    if i is None:
        return title, "This one can come out now."
    t = w.tracks[act.track_id]
    on, lock, touch = [], [], []
    for j in range(rel.n):
        if j == i or not rel.overlap[i][j]:
            continue
        other = name_of(w.tracks[rel.ids[j]].type)
        if rel.plock[i][j] >= 0.2:
            lock.append(other)
        elif rel.pab[i][j] >= 0.6:
            on.append(other)
        else:
            touch.append(other)
    if t.reach != "ok":
        return title, "The robot cannot reach it, so it is taken by hand."
    if lock:
        return title, "It may be hooked into the %s: lift it slowly and check the %s does not come with it." % (
            " and ".join(lock), lock[0])
    if on:
        return title, "It lies on top of the %s, so it comes off first." % " and ".join(on)
    if touch:
        return title, "It touches the %s. Lift it gently so the other stays in place." % " and ".join(touch)
    return title, "Nothing lies on it, so it can come out now."


def tool_style(brain, rep, tid, check_ids):
    """next / check / unseen / covered / free. The page draws each with a different line shape."""
    w = brain.world
    t = w.tracks[tid]
    act = rep.action if rep is not None else None
    if tid in check_ids:
        return "check"
    if act is not None and act.kind in PICK_KINDS and act.track_id == tid and t.status == "present":
        return "next"
    if t.status == "unseen":
        return "unseen"
    if rep is not None and rep.rel is not None and tid in rep.rel.index:
        rel = rep.rel
        i = rel.index[tid]
        for j in range(rel.n):
            if j != i and rel.overlap[i][j] and (rel.pab[j][i] >= 0.6 or rel.plock[i][j] >= 0.2):
                return "covered"
    return "free"


STYLE_WORDS = {"next": "Next", "covered": "Covered, waits", "free": "Free", "unseen": "Not seen",
               "check": "Please check"}
