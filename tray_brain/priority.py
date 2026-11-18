"""priority.py - what to remove next and why, as plain data. Used by live_priority.py (prints it) and by the
OR dashboard (sends it as JSON). It only READS the brain's report: no decision is made here.

Every function takes the Brain and its last Report. name_of(type) -> tool name; default: the brain's own names
(tools.json), so both programs show the same names.
"""
import math

from brain.planner import explain
from brain.world import merge_shots

SAFE_R = 400.0
ACTION_WORD = {"pick": "pick", "extract": "slide-out", "push": "push", "human": "ask a human"}
PICK_KINDS = ("pick", "extract", "push", "human")


def _names(brain, name_of):
    return name_of or brain.lib.name


def label(brain, tid, name_of=None):
    return "#%d %s" % (tid, _names(brain, name_of)(brain.world.tracks[tid].type))


def items(brain, shots, name_of=None):
    """Every detection of every shot, in the camera's order."""
    nm = _names(brain, name_of)
    rows = []
    for s, dets in enumerate(shots):
        for d in dets:
            r = math.hypot(d.x, d.y)
            rows.append({"shot": s + 1, "idx": (d.index if d.index is not None else 0) + 1, "type": d.type,
                         "name": nm(d.type), "x": d.x, "y": d.y, "z": d.z, "yaw": d.yaw, "dist": r,
                         "zone": "in" if r <= SAFE_R else "OUT", "reach": d.reach})
    return rows


def fused(brain, shots, name_of=None):
    """All shots merged into tools, as the brain sees them before tracking."""
    nm = _names(brain, name_of)
    return [{"type": d.type, "name": nm(d.type), "x": d.x, "y": d.y, "z": d.z, "yaw": d.yaw, "hits": d.hits,
             "shots": d.shots, "last": d.index is not None}
            for d in merge_shots(shots, brain.lib, brain.world.cfg)]


def world(brain, rep, name_of=None):
    """Tracked tools with their state words, the change lists, and the pair beliefs."""
    nm = _names(brain, name_of)
    lab = lambda tid: label(brain, tid, name_of)        # noqa: E731
    w, rel, diff = brain.world, rep.rel, rep.diff
    tracks = []
    for tid in rel.ids:
        t = w.tracks[tid]
        st = []
        if diff is not None:
            if tid in diff.appeared:
                st.append("NEW")
            if tid in diff.moved:
                st.append("MOVED %.0fmm" % diff.moved[tid][0])
            if tid in diff.unchanged:
                st.append("unchanged")
            if tid in diff.found:
                st.append("found again")
            if tid in diff.back:
                st.append("BACK (not removed)")
        if t.status == "unseen":
            st.append("UNSEEN")
        if t.tentative:
            st.append("not confirmed yet")
        if t.maybe_taken:
            st.append("not sure yet: maybe taken")
        nz = brain.mem.nominal_z(t.type)
        tracks.append({"id": tid, "type": t.type, "name": nm(t.type), "states": st, "x": t.x, "y": t.y, "z": t.z,
                       "rise": (t.z - nz) if nz is not None and t.status == "present" else None, "yaw": t.yaw,
                       "hits": t.hits, "shots": max(t.shots, 1), "taught": brain.lib.get(t.type).calibrated,
                       "status": t.status, "tentative": t.tentative, "maybe_taken": t.maybe_taken})
    lists = []
    if diff is not None:
        for name, ids in (("REMOVED", diff.removed), ("LOST (not seen for several looks)", diff.lost),
                          ("NOT SURE YET (not visible, may be hidden or blinking)", diff.unsure),
                          ("CONFIRMED GONE NOW (was 'not sure')", diff.late),
                          ("VANISHED TOGETHER with the removed tool - check!", diff.double)):
            if ids:
                lists.append({"label": name, "ids": list(ids), "text": ", ".join(lab(t) for t in ids)})
    pairs = []
    for i in range(rel.n):
        for j in range(i + 1, rel.n):
            if not rel.overlap[i][j]:
                continue
            a, b = rel.ids[i], rel.ids[j]
            top, bot, p = (a, b, rel.pab[i][j]) if rel.pab[i][j] >= 0.5 else (b, a, rel.pab[j][i])
            pairs.append({"top": top, "bottom": bot, "p": p, "sure": p >= 0.6, "a": a, "b": b,
                          "clues": dict(sorted(rel.cues.get((i, j), {}).items())), "lock": rel.plock[i][j],
                          "text": "%s lies on %s: %.0f%%" % (lab(top), lab(bot), 100 * p)})
    fingers = [{"id": rel.ids[i], "other": rel.ids[j]} for i in range(rel.n) for j in range(rel.n)
               if i != j and rel.fb[i][j]]
    grips = [{"id": rel.ids[i], "deg": rel.grip_deg[i]} for i in range(rel.n)
             if brain.lib.get(w.tracks[rel.ids[i]].type).kind == "round" and rel.grip_deg[i] is not None]
    return {"tracks": tracks, "lists": lists, "pairs": pairs, "fingers": fingers, "grips": grips}


def ranking(brain, rep, name_of=None):
    """Every tool, best first: expected total cost, action type, one-line reason. Plus tie and LOW CONFIDENCE."""
    lab = lambda tid: label(brain, tid, name_of)        # noqa: E731
    rel, plan = rep.rel, rep.plan
    out = {"status": plan.status, "rows": [], "unranked": [], "tie": None, "low": ""}
    if plan.status != "act":
        return out
    pr = brain._problem(rel)
    per_tool = {}
    for q, kind, i, p in plan.ranking:
        per_tool.setdefault(i, []).append((q, kind, p))
    order = list(per_tool)                 # the planner's own order: by cost, ties already broken
    for k, i in enumerate(order):
        q, kind, p = per_tool[i][0]
        act = [j for j in range(rel.n) if j != i and (pr.overlap[i][j] or pr.fb[i][j] or pr.plock[i][j] > 1e-3)]
        out["rows"].append({"rank": k + 1, "id": rel.ids[i], "label": lab(rel.ids[i]), "cost": q, "kind": kind,
                            "action": ACTION_WORD[kind], "p": p, "why": brain._names(explain(pr, i, kind, act), rel),
                            "also": [{"action": ACTION_WORD[kk], "cost": qq} for qq, kk, _ in per_tool[i][1:]]})
    for i, tid in enumerate(rel.ids):
        if i not in per_tool:
            t = brain.world.tracks[tid]
            why = ("not confirmed yet (seen in one shot only)" if t.tentative else
                   "not seen in the last shot - look again" if t.index is None or t.status != "present" else
                   "out of reach" if t.reach != "ok" else "not rankable now")
            out["unranked"].append({"id": tid, "label": lab(tid), "why": why})
    if plan.tie:
        out["tie"] = {"ids": [rel.ids[i] for i in plan.tie[0]], "rule": plan.tie[1],
                      "text": "TIE between %s -> broken by %s" % (", ".join(lab(rel.ids[i]) for i in plan.tie[0]),
                                                                  plan.tie[1])}
    if len(order) >= 2:
        q1, q2 = per_tool[order[0]][0][0], per_tool[order[1]][0][0]
        if q1 > 0 and (q2 - q1) / q1 < 0.10:
            out["low"] = "LOW CONFIDENCE: %s costs only %.0f%% more" % (lab(rel.ids[order[1]]), 100 * (q2 - q1) / q1)
            out["low_pct"] = 100 * (q2 - q1) / q1
    return out


def planned_order(rep):
    """{track id: 1, 2, 3 ...}: the planner's most likely removal sequence."""
    if rep is None or rep.plan is None or rep.rel is None:
        return {}
    out = {}
    for st in rep.plan.steps:
        tid = rep.rel.ids[st.i]
        if tid not in out:
            out[tid] = len(out) + 1
    return out


def next_step(brain, rep, name_of=None):
    """{'kind': remove | look | done, 'id', 'text'}: the NEXT line, the same words in both programs."""
    a = rep.action
    if a.kind == "done":
        return {"kind": "done", "id": None, "text": "NEXT: tray is empty - DONE"}
    if a.kind == "look":
        return {"kind": "look", "id": None, "why": a.why,
                "text": "NEXT: nothing to remove yet - press Enter to look again (%s)" % a.why}
    return {"kind": "remove", "id": a.track_id, "name": _names(brain, name_of)(brain.world.tracks[a.track_id].type),
            "text": "NEXT: remove %s by hand" % label(brain, a.track_id, name_of)}


def reason(rank):
    """The one-line reason for the chosen tool."""
    if not rank["rows"]:
        return ""
    why = rank["rows"][0]["why"]
    if rank["tie"]:
        why += "; TIE -> %s" % rank["tie"]["rule"]
    return why


def check_answer(brain, said, rep, pending_checks, name_of=None):
    """What the person said they removed vs what the camera saw. [{'level': ok | disagree | unsure, 'text'}]"""
    lab = lambda tid: label(brain, tid, name_of)        # noqa: E731
    diff, notes = rep.diff, []
    for tid in diff.late:
        if tid in pending_checks:
            pending_checks.discard(tid)
            notes.append({"level": "ok", "id": tid, "text": "CHECK OK (late): camera now confirms %s left" % lab(tid)})
    if said is not None:
        t = brain.world.tracks[said]
        if said in diff.removed:
            notes.append({"level": "ok", "id": said, "text": "CHECK OK: camera agrees %s left the tray" % lab(said)})
        elif t.status == "present":
            notes.append({"level": "disagree", "id": said,
                          "text": "DISAGREE: you said you removed %s, but the camera still sees it at x=%.0f y=%.0f "
                                  "(%d/%d shots)" % (lab(said), t.x, t.y, t.hits, t.shots)})
        elif t.status in ("unseen", "lost"):
            pending_checks.add(said)
            notes.append({"level": "unsure", "id": said,
                          "text": "NOT SURE YET: %s is not seen, but could be hidden or blinking - will confirm on a "
                                  "later look" % lab(said)})
    for tid in diff.removed:
        if tid != said:
            notes.append({"level": "disagree", "id": tid, "text": "DISAGREE: camera says %s left the tray too (you said %s)"
                          % (lab(tid), lab(said) if said is not None else "nothing")})
    return notes


def tool_state(brain, rep, tid, next_id=None):
    """next | waiting | removed | unsure | lost - one word per tool for the colours on the map."""
    t = brain.world.tracks[tid]
    if t.status == "gone":
        return "removed"
    if t.status == "lost":
        return "lost"
    if t.status == "unseen" or t.tentative or t.maybe_taken:
        return "unsure"
    if next_id == tid:
        return "next"
    return "waiting"


def count_line(brain, rep, name_of=None):
    nm = _names(brain, name_of)
    live = [t for t in rep.tracks if not t.tentative]
    return "COUNT  removed: %d (%s) | still on tray: %d%s | unaccounted: %d | glimpsed: %d" % (
        sum(brain.removed.values()),
        ", ".join("%d x %s" % (n, nm(t)) for t, n in sorted(brain.removed.items()) if n) or "none",
        len(live), " (+%d unconfirmed)" % (len(rep.tracks) - len(live)) if len(rep.tracks) > len(live) else "",
        len(brain.unaccounted), len(brain.glimpsed))


def tools_json(lib):
    """The tools snapshot written at the start of every session (names + taught shapes)."""
    from brain.tools import GRIPPER
    return {"gripper": dict(GRIPPER), "tools": {str(k): s.to_dict() for k, s in sorted(lib.specs.items())
                                                if s.name != "type%d" % k or s.calibrated}}


def memory_json(mem):
    return {"counts": mem.counts, "z": {str(k): v for k, v in mem.z.items()}}


CHECK_BY_EYE = "Check by eye"


def plain_reason(brain, rep, name_of=None, notes=()):
    """ONE short reason in plain words for the main screen, or "Check by eye" whenever anything is unsure:
    who is on top is unclear, something may lie on it or be hooked to it, it was not seen clearly, the top two
    choices are almost equal while it is not free, or the camera disagreed with the last answer.
    Returns (text, unsure). No numbers."""
    nm = _names(brain, name_of)
    a = rep.action
    if a.kind == "done":
        return "Tray empty", False
    if a.kind not in PICK_KINDS or a.track_id is None:
        return CHECK_BY_EYE, True
    if any(n.get("level") == "disagree" for n in notes):
        return CHECK_BY_EYE, True
    rel, w = rep.rel, brain.world
    t = w.tracks[a.track_id]
    if t.status != "present" or t.tentative or t.maybe_taken or a.track_id not in rel.index:
        return CHECK_BY_EYE, True
    i = rel.index[a.track_id]
    lies_on = []
    for j in range(rel.n):
        if j == i or not rel.overlap[i][j]:
            continue
        if rel.plock[i][j] >= 0.2 or rel.pab[j][i] >= 0.4:
            return CHECK_BY_EYE, True            # hooked, or something may lie on it / order unclear
        lies_on.append(nm(w.tracks[rel.ids[j]].type))
    if not lies_on:
        return "free, nothing on it", False
    rank = ranking(brain, rep, name_of)
    if rank["low"]:
        return CHECK_BY_EYE, True                # not free and the next best is almost as good
    return "lies on " + " and ".join(lies_on), False
