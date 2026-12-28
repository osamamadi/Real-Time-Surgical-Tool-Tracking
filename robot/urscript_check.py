"""Static check of our URScript files before a deploy (no robot needed).

Catches what stopped Play on 18 Nov ("Syntax error ... end"):
  * every if / while / def / thread must be closed by exactly one `end`; elif / else only inside an if
  * if / elif / while / def / thread / else lines must end with ':'
  * an `end` at the wrong indentation (each block's end must line up with its opener)
  * functions we call that this PolyScope may not have (a short allow-list of the ones we use)
Returns a list of "file:line: problem" strings; empty = OK.
"""
import re

OPENERS = ("if", "while", "def", "thread")
try:                                                    # when run as a script (python robot/urscript_check.py) or imported as robot.urscript_check
    from urscript_builtins import BUILTINS, KEYWORDS, NOT_URSCRIPT
except ImportError:                                     # pragma: no cover
    from robot.urscript_builtins import BUILTINS, KEYWORDS, NOT_URSCRIPT
# Our own functions (defined in setup.script, called from the other three files, which are checked one by one by deploy.py). Everything
# ELSE that is called must be a real URScript builtin (robot/urscript_builtins.py = the 5.22 manual) or defined in the text itself.
OURS = {"say", "check_pose", "guide_check", "clean", "reachable", "line_ok", "at_camera_pose", "near_camera", "gripper_move",
        "gripper_do", "rq_read", "taught_q", "pick_reachable", "pick_line_ok", "pick_check", "pick_up", "pick_sequence", "pick_test",
        "arm_halt", "arm_run", "gripper_ready", "tcp_ok", "plan_above", "why_unreachable", "arm_pre", "mv_limit", "mv_line", "ref_dev", "dig", "parse_xy", "near_turn",
        "do_moveabove", "do_lower", "do_home", "stop_thread", "motion_thread",
        "force_thread", "gripper_run", "gripper_holding", "cmd_begin", "parse_nums", "with_z", "add_leg", "add_down", "find_above",
        "rep_tail", "descend", "pick_run", "do_pick", "do_place_at", "turn_count", "add_turns", "home_error", "joints_text", "view_load", "view_at", "view_start", "do_view"}
KNOWN = BUILTINS | OURS                                 # (kept: older callers import it)
THREAD_CALL = re.compile(r"\b(start_thread|kill_thread|join_thread)\b")


def strip_comment(line):
    out, q = [], False
    for ch in line:
        if ch == '"':
            q = not q
        if ch == "#" and not q:
            break
        out.append(ch)
    return "".join(out).rstrip()


def defined_names(text):
    """(functions and threads defined in this text, just the threads)."""
    defs, thr = set(), set()
    for raw in text.splitlines():
        m = re.match(r"\s*(def|thread)\s+([A-Za-z_]\w*)\s*\(", strip_comment(raw))
        if m:
            defs.add(m.group(2))
            if m.group(1) == "thread":
                thr.add(m.group(2))
    return defs, thr


def defined_args(text):
    """{name: number of parameters} of the functions and threads defined in this text."""
    out = {}
    for raw in text.splitlines():
        m = re.match(r"\s*(?:def|thread)\s+([A-Za-z_]\w*)\s*\((.*)\)\s*:\s*$", strip_comment(raw))
        if m:
            out[m.group(1)] = len([a for a in m.group(2).split(",") if a.strip()])
    return out


def call_counts(code, name):
    """The number of arguments of every call `name(...)` on a line (brackets and nested calls counted properly)."""
    out = []
    for m in re.finditer(r"(?<![\w.])%s\(" % re.escape(name), code):
        depth, commas, i, seen = 1, 0, m.end(), False
        while i < len(code) and depth:
            ch = code[i]
            if ch in "([":
                depth += 1
            elif ch in ")]":
                depth -= 1
            elif ch == "," and depth == 1:
                commas += 1
            elif not ch.isspace():
                seen = True
            i += 1
        out.append(commas + 1 if seen else 0)
    return out


def check_text(name, text, defined=None, threads=None, nargs=None):
    """`defined` / `threads` / `nargs`: names (and parameter counts) defined in the OTHER files of the same program (deploy.py passes
    them), added to this text's own."""
    own, own_threads = defined_names(text)
    nargs = dict(nargs or {}, **defined_args(text))
    defined = set(defined or ()) | own
    threads = set(threads or ()) | own_threads
    problems, stack = [], []          # stack of (keyword, indent, line number)
    for n, raw in enumerate(text.splitlines(), 1):
        if "\t" in raw:
            problems.append("%s:%d: TAB character" % (name, n))
        line = strip_comment(raw)
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip(" "))
        word = re.match(r"\s*([A-Za-z_]+)", line)
        word = word.group(1) if word else ""
        body = line.strip()
        if word in OPENERS or word in ("elif", "else"):
            if not body.endswith(":"):
                problems.append("%s:%d: '%s' line must end with ':'" % (name, n, word))
        if word in OPENERS:
            stack.append((word, indent, n))
        elif word in ("elif", "else"):
            if not stack or stack[-1][0] != "if":
                problems.append("%s:%d: '%s' without an open 'if'" % (name, n, word))
            elif stack[-1][1] != indent:
                problems.append("%s:%d: '%s' not lined up with its 'if' (line %d)" % (name, n, word, stack[-1][2]))
        elif word == "end" and body == "end":
            if not stack:
                problems.append("%s:%d: 'end' with nothing open" % (name, n))
            else:
                kw, ind, start = stack.pop()
                if ind != indent:
                    problems.append("%s:%d: 'end' not lined up with its '%s' (line %d)" % (name, n, kw, start))
        code = re.sub(r'"[^"]*"', '""', line)          # text inside quotes is not code
        if line.lstrip().startswith(("def ", "thread ")):
            continue
        for fn, want in nargs.items():                  # a merge can be textually clean and still call a function with the old arguments
            for got in call_counts(code, fn):
                if got != want:
                    problems.append("%s:%d: %s() called with %d argument(s), it takes %d" % (name, n, fn, got, want))
        for fn in re.findall(r"\b([A-Za-z_][A-Za-z0-9_]*)\s*\(", code):
            if fn in KEYWORDS or fn in BUILTINS or fn in OURS or fn in defined:
                continue
            hint = " - not URScript: use `%s`" % NOT_URSCRIPT[fn] if fn in NOT_URSCRIPT else ""
            problems.append("%s:%d: unknown function '%s'%s" % (name, n, fn, hint))
        m = re.match(r"\s*(?:[A-Za-z_]\w*\s*=\s*)?run\s+([A-Za-z_]\w*)\s*\(\s*\)\s*$", code)
        if re.search(r"\brun\b", code) and not code.lstrip().startswith("#"):
            if not m or m.group(1) not in threads:
                if re.match(r"\s*[A-Za-z_]\w*\s*=\s*run\b", code) or code.lstrip().startswith("run "):
                    problems.append("%s:%d: `run` must be `handle = run <thread defined in this program>()`" % (name, n))
        if re.match(r"\s*(kill|join)\b", code) and not re.match(r"\s*(kill|join)\s+[A-Za-z_]\w*\s*$", code):
            problems.append("%s:%d: `kill` / `join` take a thread handle variable: `kill thrd`" % (name, n))
    for kw, ind, start in stack:
        problems.append("%s:%d: '%s' is never closed with 'end'" % (name, start, kw))
    return problems


def check_files(paths):
    texts = []
    for p in paths:
        with open(p, "r", encoding="utf-8") as f:
            texts.append((p.replace("\\", "/").split("/")[-1], f.read()))
    defs, thr, nargs = set(), set(), {}
    for _n, text in texts:
        nargs.update(defined_args(text))
        d, th = defined_names(text)
        defs |= d
        thr |= th
    out = []
    for n, text in texts:
        out += check_text(n, text, defs, thr, nargs)
    return out


if __name__ == "__main__":
    import sys
    probs = check_files(sys.argv[1:])
    print("\n".join(probs) or "OK - no problems found")
    sys.exit(1 if probs else 0)
