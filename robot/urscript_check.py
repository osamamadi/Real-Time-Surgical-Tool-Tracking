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
KNOWN = {"socket_open", "socket_close", "socket_send_line", "socket_read_string", "textmsg", "halt", "sync",
         "str_cat", "str_find", "str_len", "str_at", "str_sub", "sqrt", "norm", "pose_trans", "pose_add",
         "movej", "movel", "get_actual_tcp_pose", "get_actual_joint_positions", "interpolate_pose",
         "get_inverse_kin_has_solution", "p", "pose_inv", "sleep", "set_tcp", "get_tcp_offset", "get_forward_kin", "socket_get_var", "socket_read_byte_list",
         # our own functions (setup.script)
         "say", "check_pose", "guide_check", "clean", "reachable", "line_ok", "at_camera_pose",
         "near_camera", "gripper_move",
         "start_thread", "kill_thread", "stopl", "get_inverse_kin", "arm_halt", "arm_run", "gripper_ready", "arm_pre", "mv_limit", "mv_line",
         "ref_dev", "tcp_ok", "dig", "parse_xy", "near_turn", "do_moveabove", "do_lower", "do_home", "stop_thread", "motion_thread",
         "gripper_do", "rq_read", "taught_q", "pick_reachable", "pick_line_ok", "pick_check", "pick_up",
         "pick_sequence", "pick_test"}
KEYWORDS = {"if", "elif", "else", "while", "def", "thread", "end", "return", "not", "and", "or", "True", "False",
            "global", "local", "halt"}


def strip_comment(line):
    out, q = [], False
    for ch in line:
        if ch == '"':
            q = not q
        if ch == "#" and not q:
            break
        out.append(ch)
    return "".join(out).rstrip()


def check_text(name, text):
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
        for fn in re.findall(r"\b([A-Za-z_][A-Za-z0-9_]*)\s*\(", code):
            if fn not in KNOWN and fn not in KEYWORDS and not line.lstrip().startswith(("def ", "thread ")):
                problems.append("%s:%d: unknown function '%s'" % (name, n, fn))
    for kw, ind, start in stack:
        problems.append("%s:%d: '%s' is never closed with 'end'" % (name, start, kw))
    return problems


def check_files(paths):
    out = []
    for p in paths:
        with open(p, "r", encoding="utf-8") as f:
            out += check_text(p.replace("\\", "/").split("/")[-1], f.read())
    return out


if __name__ == "__main__":
    import sys
    probs = check_files(sys.argv[1:])
    print("\n".join(probs) or "OK - no problems found")
    sys.exit(1 if probs else 0)
