"""The instrument count: start count, running count, end count. Pure functions, no brain, no web.

Words used everywhere:
    kit       what should be on the tray: [{"name", "type", "count"}]
    on_tray   {type: n} tools the brain believes are on the tray now (confirmed ones only)
    moved     {type: n} tools that left the tray (seen leaving by the camera, or confirmed by staff)
    how       {type: {"robot": n, "staff": n}} how each removal was counted
This assists the manual count; it never replaces it. The count is final only when a person confirms it.
"""
from collections import Counter

# The camera numbers are tools.json's (stick 1, scissors 2, round box 3). The saved kit of the store, if any, wins over this
# default. The main screen still works with the first 3 tools; ALL_TOOLS is the 9-tool set of the data collection
# (YOLO class id + 1 = camera number): the kit page can add the 6 new ones with one button.
DEFAULT_KIT = [
    {"name": "scissors", "type": 2, "count": 1},
    {"name": "stick", "type": 1, "count": 1},
    {"name": "round box", "type": 3, "count": 1},
]
ALL_TOOLS = DEFAULT_KIT + [
    {"name": "scissors_large", "type": 4, "count": 1},
    {"name": "scissors_small", "type": 5, "count": 1},
    {"name": "tweezers", "type": 6, "count": 1},
    {"name": "gauze_ball", "type": 7, "count": 1},
    {"name": "dressing_pack", "type": 8, "count": 1},
    {"name": "sterile_wrap_blue", "type": 9, "count": 1},
]


def clean_kit(items):
    """Validate a kit list from the editor. Returns (kit, error). Types must be unique, counts 1..20."""
    kit, seen = [], set()
    if not isinstance(items, list) or not items:
        return None, "The kit list needs at least one tool."
    for k, it in enumerate(items):
        try:
            name = str(it.get("name", "")).strip()
            typ = int(it.get("type"))
            cnt = int(it.get("count", 1))
        except (TypeError, ValueError, AttributeError):
            return None, "Row %d: the camera number and how many must be whole numbers." % (k + 1)
        if not name:
            return None, "Row %d: the tool needs a name." % (k + 1)
        if len(name) > 40:
            return None, "Row %d: the name is too long (40 letters at most)." % (k + 1)
        if typ in seen:
            return None, "Camera number %d is used twice. Each tool needs its own number." % typ
        if not 1 <= cnt <= 20:
            return None, "Row %d: how many must be between 1 and 20." % (k + 1)
        seen.add(typ)
        kit.append({"name": name, "type": typ, "count": cnt})
    return kit, None


def kit_name(kit, typ):
    for it in kit:
        if it["type"] == typ:
            return it["name"]
    return "unknown tool (camera number %d)" % typ


def kit_total(kit):
    return sum(it["count"] for it in kit)


def _plural(n, word):
    return "%d %s" % (n, word if n == 1 else word + "s")


def _list_names(pairs):
    """[(name, n)] -> 'stick' / '2 x stick, round box'"""
    return ", ".join(name if n == 1 else "%d x %s" % (n, name) for name, n in pairs)


def start_count(kit, on_tray):
    """Compare what is on the tray at the start with the kit list, before anything moves."""
    on_tray = Counter(on_tray)
    missing, extra, found = [], [], 0
    kit_types = set()
    for it in kit:
        kit_types.add(it["type"])
        have = on_tray.get(it["type"], 0)
        found += min(have, it["count"])
        if have < it["count"]:
            missing.append((it["name"], it["count"] - have))
        elif have > it["count"]:
            extra.append((it["name"], have - it["count"]))
    for typ, n in sorted(on_tray.items()):
        if typ not in kit_types and n > 0:
            extra.append((kit_name(kit, typ), n))
    total = kit_total(kit)
    text = "%d of %d found" % (found, total)
    parts = []
    if missing:
        parts.append("Missing: " + _list_names(missing))
    if extra:
        parts.append("Not in the kit: " + _list_names(extra))
    return {"found": found, "expected": total, "missing": missing, "extra": extra,
            "ok": not missing and not extra, "text": text, "detail": ". ".join(parts)}


def live_count(kit, on_tray, moved, open_checks=0):
    """The three big numbers and one sentence saying whether they add up."""
    on_tray, moved = Counter(on_tray), Counter(moved)
    kit_types = set(it["type"] for it in kit)
    total = kit_total(kit)
    n_on = sum(v for t, v in on_tray.items() if t in kit_types)
    n_out = sum(v for t, v in moved.items() if t in kit_types)
    extra_on = sum(v for t, v in on_tray.items() if t not in kit_types)
    extra_out = sum(v for t, v in moved.items() if t not in kit_types)
    short = [(it["name"], it["count"] - on_tray[it["type"]] - moved[it["type"]]) for it in kit
             if on_tray[it["type"]] + moved[it["type"]] < it["count"]]
    over = [(it["name"], on_tray[it["type"]] + moved[it["type"]] - it["count"]) for it in kit
            if on_tray[it["type"]] + moved[it["type"]] > it["count"]]
    adds_up = not short and not over and not extra_on and not extra_out
    if adds_up and not open_checks:
        sentence = "Adds up: %d on the tray + %d moved out = %d, the whole kit." % (n_on, n_out, total)
    elif adds_up:
        sentence = "Adds up so far, but %s checking (see Please check)." % (
            "1 thing needs" if open_checks == 1 else "%d things need" % open_checks)
    else:
        why = []
        if short:
            why.append("not seen: " + _list_names(short))
        if over:
            why.append("more than the kit: " + _list_names(over))
        if extra_on or extra_out:
            why.append("%s not in the kit" % _plural(extra_on + extra_out, "tool"))
        sentence = "Does not add up: %d on the tray + %d moved out = %d, the kit has %d (%s)." % (
            n_on, n_out, n_on + n_out, total, "; ".join(why))
    return {"on_tray": n_on, "moved_out": n_out, "in_kit": total, "adds_up": adds_up, "sentence": sentence,
            "extra_on_tray": extra_on}


def kit_rows(kit, on_tray, moved, next_type=None, check_types=(), started=True):
    """One status per kit tool: On tray / Next / Moved out / Check / Missing."""
    on_tray, moved = Counter(on_tray), Counter(moved)
    rows = []
    for it in kit:
        t, c = it["type"], it["count"]
        on, out = on_tray[t], moved[t]
        if t in check_types:
            status = "Check"
        elif next_type == t and on > 0:
            status = "Next"
        elif on > 0:
            status = "On tray"
        elif out >= c:
            status = "Moved out"
        elif not started:
            status = "Not counted yet"
        else:
            status = "Missing"
        detail = ""
        if c > 1 or on + out > c:
            bits = []
            if on:
                bits.append("%d on tray" % on)
            if out:
                bits.append("%d moved out" % out)
            if on + out < c and started:
                bits.append("%d missing" % (c - on - out))
            detail = ", ".join(bits)
        rows.append({"name": it["name"], "type": t, "count": c, "on_tray": on, "moved_out": out,
                     "status": status, "detail": detail})
    kit_types = set(it["type"] for it in kit)
    for t in sorted(set(on_tray) | set(moved)):
        if t not in kit_types and (on_tray[t] or moved[t]):
            rows.append({"name": kit_name(kit, t), "type": t, "count": 0, "on_tray": on_tray[t],
                         "moved_out": moved[t], "status": "Check", "detail": "not in the kit list"})
    return rows


def end_count(kit, start, moved, how, open_checks, on_tray=None):
    """Everything a person must look at before confirming the final count.

    start: result of start_count() (or None). moved / how: as at the top of this file.
    open_checks: list of check dicts still unanswered (the brain is unsure about them).
    Returns rows per tool, a list of problems in plain words, and the headline."""
    moved = Counter(moved)
    on_tray = Counter(on_tray or {})
    rows, problems = [], []
    total, counted = kit_total(kit), 0
    for it in kit:
        t = it["type"]
        n = moved[t]
        counted += min(n, it["count"])
        h = how.get(t, {})
        ways = []
        if h.get("robot"):
            ways.append("Robot" if not h.get("staff") else "Robot (%d)" % h["robot"])
        if h.get("staff"):
            ways.append("Staff confirmed" if not h.get("robot") else "Staff confirmed (%d)" % h["staff"])
        ok = n == it["count"]
        rows.append({"name": it["name"], "type": t, "in_kit": it["count"], "counted": n,
                     "how": " + ".join(ways) or "-", "ok": ok})
        if n < it["count"]:
            left = it["count"] - n
            if on_tray[t]:
                problems.append("%s: %s still on the tray." % (it["name"], "1 is" if left == 1 else "%d are" % left))
            else:
                problems.append("%s: %s not counted. Find %s and count by hand." % (
                    it["name"], "1" if left == 1 else str(left), "it" if left == 1 else "them"))
        elif n > it["count"]:
            problems.append("%s: %d counted but the kit has %d. Check the kit list and the count." % (
                it["name"], n, it["count"]))
    kit_types = set(it["type"] for it in kit)
    for t, n in sorted(moved.items()):
        if t not in kit_types and n > 0:
            rows.append({"name": kit_name(kit, t), "type": t, "in_kit": 0, "counted": n,
                         "how": "Robot", "ok": False})
            problems.append("%s: %d left the tray but it is not in the kit list." % (kit_name(kit, t), n))
    notes = []
    if start is not None and start.get("missing"):
        line = "At the start the camera did not find: %s." % _list_names(start["missing"])
        short = [name for name, _ in start["missing"]
                 if any(it["name"] == name and moved[it["type"]] < it["count"] for it in kit)]
        (problems if short else notes).append(line)
    if start is not None and start.get("extra"):
        notes.append("At the start there was also: %s (not in the kit list)." % _list_names(start["extra"]))
    for c in open_checks:
        problems.append("Please check: " + c["question"])
    headline = "%d of %d instruments counted" % (counted, total)
    return {"rows": rows, "problems": problems, "notes": notes, "ok": not problems, "counted": counted,
            "total": total, "headline": headline}
