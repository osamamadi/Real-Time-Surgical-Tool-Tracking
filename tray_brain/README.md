# Tray brain

Decides which tool to take next so a tray is cleared in the fewest steps, checks after every step what really
changed, and plans again. Runs on the PC. Python 3.7+, standard library only.

## What is in here

| Path | What it is |
|---|---|
| `brain/` | The brain: tracking between looks, who-is-on-top beliefs, the planner, what it learns |
| `live_priority.py` | **Use this one live.** Camera only; you remove each tool by hand; it checks the camera agrees |
| `advisor.py` | Older live advisor. Camera only (`p` = pointing is disabled) |
| `robot_guard.py` | The only code allowed to write to the robot: `PING`, `LOCATE`, `QUIT`, exact match |
| `tools.json` | Names and estimated sizes per camera type (one file for both programs; no measuring) |
| (moved to `../robot/versions/v2/`) | Robot scripts with `POINT#k#`. **Not deployed, not to be used now** (safety rule) |
| `sim/` | A simulated tray, used to test the brain: `demo.py`, `benchmark.py` |
| `priority.py` | Next tool and why, as data: ranking, reasons, tie, LOW CONFIDENCE, CHECK OK / DISAGREE. Shared by `live_priority.py` and the OR dashboard |
| `ports.py` | One owner of port 50007; a busy port names the program holding it (PID via netstat) |
| `tests/` | 42 automatic checks, including full sessions against a fake robot over a real socket (the OR dashboard has 85 more) |

## Try it without the robot

    python -m sim.demo                 watch it clear a simulated tray, step by step
    python -m sim.demo --extract       same, with a robot that can slide a tool out of a ring
    python -m unittest discover -s tests
    python -m sim.benchmark --quick    compare with simple rules (full run: drop --quick, ~3 min)

## Safety rule (Nov 2026)

These PC programs do not use the gripper (a Robotiq, see `../robot/README.md`). They send the robot only `PING`, `LOCATE`, `QUIT`
(`robot_guard.py` refuses everything else, before a byte is sent). Each `LOCATE` moves the arm to its saved
camera capture pose; one look = 3 LOCATEs (up to 6). Keep a hand on the E-stop.
See the WARNING in `../robot/README.md`: the robot matches commands by substring.

## Live priority (hand removal)

    python live_priority.py          then press Play on test.urp
    python live_priority.py --replay brain_log_20261117.txt      re-run the last recorded session

Run it **or** the OR dashboard, never both: they share port 50007 (a busy port prints
`Port 50007 busy - another program (PID ...) holds it. Close it.`). Its `--replay` also reads the dashboard's
look logs (`or_dashboard/data/looks_*.txt`). Tool names: `tools.json` (lab: scissors = 2, stick = 1, round box = 3).

Enter = look. It prints every raw robot line, the parsed items, the world state, the ranking with the reason
for each tool, `NEXT: remove ... by hand` and the count. Remove the tool, press Enter, say which one you took
(Enter = the recommended one); it looks again and prints any disagreement with the camera. New camera type
numbers are named once and saved in `tools.json`. `o A B`, `t`, `m` as below.

## Run it on the real camera (advisor.py)

    python advisor.py        then press Play on test.urp

Nothing on the robot has to change for this: it uses the LOCATE command the robot already has.
Press Enter to look. It prints what it sees, what changed since the last look, and the plan.
Take the tool it names (or any other) by hand and press Enter again.

First session, in this order:

1. **Nothing to measure or teach.** `tools.json` holds estimated typical sizes (marked `"estimated"`):
   scissors = camera 2, ring handle, 140 x 8 mm, rings 25 mm; stick = camera 1, straight, 150 x 8 mm;
   round box = camera 3, 55 mm across. Resting heights in `brain_memory.json` come from the camera's own z of
   17 Nov (scissors 5.7, stick 8.1, box 26.7 mm). The camera angle is taken as the tool's direction.
2. **Check the clues.** Lay one tool across another, press Enter, and tell it the truth: `o 2 1` means
   "#2 lies on #1". Swap them and repeat, a few times with different tools. `m` then shows how often each clue
   (height, camera order, ...) was right. This is the most important unknown: see "What is not known yet".
3. **A normal run.** Three tools, some overlapping. Enter, take one, Enter, until it says DONE and prints the count.

Everything is saved in `brain_log_YYYYMMDD.txt`. That file can be replayed without the robot:
`python advisor.py --replay brain_log_20261117.txt`. Send it along when something looks wrong.

Other options: `--want 1,3` only fetch tool types 1 and 3 (tools lying on them are moved first);
`--expect 1:1,2:1,3:2` a kit list, so it can say what is missing.

### Robot pointing (disabled)

`p` is disabled while the gripper does not work (`POINT#k#` is refused by `robot_guard.py`). The `robot/versions/v2/`
scripts are kept for later and have never run on the robot.

## How it decides

1. **Look.** Three camera shots are fused, so a tool the camera misses in one shot is still there. If the
   shots disagree it takes up to three more.
2. **Track.** Each tool keeps its identity between looks. From that: removed, moved, new, unseen.
3. **Who is on top.** For every touching pair it combines clues: height above the tool's resting height, how
   reliably each is detected, camera list order, a tool the robot just knocked, and what earlier failed picks
   showed. Each clue is graded against what later turned out to be true, so a clue that does not work on this
   camera fades out by itself.
4. **Plan.** With at most ~10 tools, every subset of remaining tools can be evaluated exactly:
   `steps(S) = min over tool i, action a of  cost(a) / P(a works on i | S) + steps(S without i)`.
   The minimum takes piles from the top, slides a threaded tool out of a ring if the robot can, and asks a
   person only after real failed attempts. A round tool may be gripped at any angle: its fingers count as
   blocked only if every angle (15 deg steps) is blocked. Equal costs (within 0.01) are broken by: fewest
   contacts, then most margin inside the 40 cm safe zone, then id - and printed as `TIE between ...`.
5. **Verify.** After acting it looks again. "Worked" is only declared when the camera would almost certainly
   have seen the tool had it stayed; otherwise it says "not sure yet" and settles it on later looks.

## What the simulation showed, and what it cannot show

Full output: `sim/RESULTS.txt` (200 simulated trays per row). Cost = robot steps + 5 per human assist; the
floor is one step per tool. "Count wrong" = trays where the program's own count of removed tools was off.

| 8 tools on a crowded tray, camera lists tools in no particular order | Cost | Failed picks | Count wrong |
|---|---|---|---|
| Take the first tool the camera lists | 16.0 | 5.8 | 15% |
| Take the highest tool | 12.5 | 3.2 | 10% |
| Brain | 11.2 | 3.0 | 13% |
| Brain + gripper that reports whether it holds something | 11.2 | 2.9 | 3.5% |
| *Best possible with straight picks (knows the pile exactly)* | *10.5* | *1.3* | - |
| Brain + gripper signal + slide-out pick | 10.4 | 2.3 | 1% |
| *Best possible with slide-out* | *9.6* | *1.3* | - |

Where it does not help: with 3 tools on a roomy tray every method needs about 3.4 steps, the floor being 3.
And if the camera already lists the most visible tool first, "take the first" is as good or slightly better
on step count (10.5 vs 11.1). The brain's step-count advantage exists only when that order is not reliable.

These numbers depend on a simulator whose physics are guesses. What the simulation does establish: the
tracking, verdicts and planner work together; the plan is the true optimum for its own model (checked against
brute force); the percentages it states are honest (when it says 80-100% it is right 90% of the time); and
the result does not collapse when the simulator's assumptions are changed (camera noise, blinking, gripper
quality, shapes not taught).

## What is not known yet

- **Is the camera's height (z) good enough to tell which of two thin tools is on top?** In simulation this is
  the strongest clue. Step 2 above measures it on the real camera in a few minutes.
- **In what order does the camera list tools?** If the best match comes first, that order is a clue too.
  The brain finds out by itself from step 2.
- **How the real gripper fails.** The pick/slide-out success rates start as guesses and are replaced by counts
  from real attempts (`brain_memory.json`).
- **Gripper finger size.** `tools.json` holds a guess (18 x 8 mm pads). Measure the Robotiq fingertips and
  correct it; it decides when a neighbouring tool counts as "in the way of a finger".
- **Images are not used yet.** The brain accepts outside hints (`brain.hint_above(top, bottom, p)`), which is
  where a segmentation model would plug in.

## Wiring a real gripper in later

    action = report.action                  # action.index = tool number in the camera's last list
    ... robot picks ...
    action.held = True / False              # if the gripper can tell whether it closed on something
    brain.commit(action)
    report = brain.observe(shots)

`held` matters more than anything else for the count: without it, a look-alike tool hidden under the one just
picked is indistinguishable from a failed pick.
