# robot

Everything that connects this PC to the UR3e. The four `.script` files here are the **deployed** version (v7 = v4 +
GRIP / RELEASE (Robotiq) / NUDGE, deployed 14 Dec 2026, first run pending; try it with `python gripper_test.py`) and the
single source of truth; the copies on the robot are overwritten from here by `deploy.py`.
**Since 21 Dec 2026 the robot holds v9** (`versions/v9`, deployed with `python deploy.py --from versions/v9`, lab test pending); the four files in THIS
folder are still v7. Roll back with `python deploy.py --from versions/v7`.

| File | Runs on | What it is |
|---|---|---|
| `setup.script`, `wait_cmd.script`, `collect.script`, `report.script` | robot | The four Script(File) nodes of `test.urp` |
| `deploy.py` | this PC | Puts the four scripts on the robot |
| `config.py` | this PC | Shared settings; reads `.env` |
| `.env` | this PC | IPs and the SSH login. **Never commit it.** |
| `versions/v2 ... v8/` | - | Every robot script version (v2 never deployed, v3, v4, v5 = SNAP, prepared, not deployed, v6 = OnRobot gripper path, **wrong device, do not deploy**, v7 = Robotiq gripper, deployed, v8 = pick test, **not deployed yet**, v9 = click-to-move MOVEABOVE / LOWER / HOME + STOP channel + one-click PICK / PLACEAT: read `docs/ARM_MOVE_V9.md` first; it says what is deployed). To deploy one, copy its 4 files up into this folder, then run `deploy.py`. |
| `gripper_test.py` | this PC | Menu for the gripper / pick test, and `teach` (needs v8 on the robot for the menu) |
| `program_backup/test.urp` | - | The newest copy of the robot program `test.urp`, downloaded 18 Nov 2026. The program only exists on the robot, so keep this. (`deploy.py` makes a fresh `backups/` folder before each deploy; it is git-ignored.) |

## Gripper: Robotiq (not OnRobot 2FG7)

Found 14 Dec 2026: the gripper on the arm is a **Robotiq** on the wrist connector (model: not yet read from its
label). The robot's Robotiq driver (127.0.0.1:63352) answered activated and fault free; the OnRobot controller
(192.168.1.1) sees no 2FG. So v6's `GRIP` / `RELEASE` (which ask OnRobot) can only answer `ERR no_gripper`.
v7 uses the Robotiq driver: lowest force, speed 128 of 255, position 0 = open, 255 = closed. It never activates
the gripper (activation moves the fingers): activate it on the tablet first. Once the model is known, set
`GRIP_STROKE_MM` in `setup.script` to get millimetres in the reply.

## Pick test (v8): one tool from a taught, taped spot

1. Deploy v8. Set `RQ_TCP_OK = True` in `setup.script` only after the flange-to-fingertip distance is measured
   (`RQ_TCP`, 0.174 m now); until then `PICKTEST` is refused.
2. Program stopped: Freedrive the open fingers around the tool, `python gripper_test.py teach`, type `T`.
   Freedrive straight up 10-15 cm, then `python deploy.py`.
3. `python gripper_test.py`, Play, `p`, `yes`. Check the camera mount above the tray is clear before every motion.

The spot must be 20-40 cm from the base centre, the gripper within 10 degrees of vertical, and the pick starts only
from above the spot (8-20 cm up, within 10 cm sideways).

On the robot the scripts live in `/programs/surgical_tracking/` (internal storage, no USB stick).

## First-time setup

1. Copy `.env.example` to `.env` and fill it in. The robot's SSH user is `root` (`admin` is rejected).
2. Give this PC's cable adapter a fixed address: Windows Settings > Network > Ethernet > IP assignment >
   Edit > Manual, IPv4 `192.168.1.142`, mask `255.255.255.0`. It must equal `PC_IP` in `.env`
   **and** in `setup.script`; `deploy.py` refuses to run if the three differ.
3. Allow inbound TCP 50007 through Windows Firewall.
4. Press Stop on the tablet, then run `python deploy.py`. The first run uploads the files and then stops
   with "ACTION NEEDED", because `test.urp` still points at the USB stick.
5. On the tablet, once: open `test.urp`, tap each of the four Script nodes, choose the file of the same
   name from `/programs/surgical_tracking/`, and save the program.
6. Run `python deploy.py` again. All nine steps should say OK.

## Daily loop

1. Edit a `.script` file here.
2. Make sure the program is stopped on the tablet, then: `python deploy.py`
3. `.venv\Scripts\python -m or_dashboard` (from the repository folder)
4. Press Play on the tablet.

`deploy.py` never presses Play for you. `python deploy.py --check` runs the checks and changes nothing.

Every deploy first saves the robot's current files to `backups/<date-time>/`.

## What deploy.py does

1. Reads `.env`
2. Checks this PC's real address = `PC_IP` in `.env` = `PC_IP` in `setup.script`
3. Reads the four scripts (converts Windows line endings, rejects TAB characters)
4. Refuses unless the robot reports the program STOPPED
5. Logs in over SSH
6. Downloads a backup
7. Uploads each changed file under a temporary name and swaps it in only once its checksum matches
8. Reads all four checksums back from the robot
9. Checks the Script nodes in `test.urp` point at `/programs/surgical_tracking/`

That is all that is needed: **the robot reads the script files again every time Play is pressed**
(tested 2026-11-16: changed a text message, uploaded, pressed Play, the new text arrived). No reload,
no re-selecting files.

`python deploy.py --reload` additionally asks the dashboard to reload `test.urp`. The robot only accepts
that in Remote Control mode, and in that mode the tablet's own Play button is locked, so it is off by default.

## Troubleshooting

| Message | Cause | Fix |
|---|---|---|
| `this PC's address on the robot network is ...173, but ... say ...142` | The cable adapter is still on automatic (DHCP) addressing, or the static address was set on Wi-Fi instead | Set the static address on the **Ethernet** adapter (setup step 2). Check with `ipconfig`. |
| `a program is running on the robot (PLAYING test.urp)` | The program was not stopped. Unplugging the controlling PC does not stop it; it keeps waiting. | Press Stop on the tablet. |
| `SSH login rejected` | Wrong user or password in `.env` | User is `root`. |
| ssh "hangs" when typed by hand | It is waiting at a hidden password prompt | Use `deploy.py`, which never prompts. |
| `the robot's SSH identity changed` | Controller reinstalled, or another device has the robot's IP | If expected, delete `known_hosts` in this folder. |
| `ACTION NEEDED ... /programs/usbdisk/...` | `test.urp` still points at the USB stick | Setup step 5. |
| `the robot refused to reload the program: 'Command is not allowed due to safety reasons, please switch robot to Remote Control mode...'` | `--reload` was used with the tablet in Local mode | Nothing to fix: the upload is done and the next Play uses it. Leave `--reload` off. |
| the PC program says "Robot did not connect" | Wrong PC address, firewall, or Play not pressed | Run `python deploy.py --check`; check the firewall rule for TCP 50007. |

## Robot scripts v3 (deployed 18 Nov 2026, stage 1)

Exact command match, framed as `<WORD>`: PING, LOCATE, QUIT, HOME, HOVER#k#L<look>#, PLACE#n# (no slots yet, so
every PLACE is refused). The old MOVE is gone. First run: `or_dashboard/FIRST_ARM_RUN.md`.

## (History) WARNING: commands were matched by substring (scripts before v3)

`wait_cmd.script` checks commands with `str_find(cmd, "MOVE") >= 0`, i.e. "contains", not "equals".
Any line that merely *contains* `MOVE` starts the full pick-and-place motion: `REMOVE`, `LOCATE MOVE`,
`MOVE_X`, etc. The same holds for `PING`, `LOCATE`, `QUIT` (and `POINT` in `robot/versions/v2/`). Checks run in
the order PING, LOCATE, (POINT), MOVE, QUIT, so the first match wins.

The robot script is intentionally NOT changed now. Until it is, every PC program must send only exact,
whitelisted words. `robot/robot_guard.py` does this (only `PING`, `LOCATE`, `QUIT`, exact match; the gripper only `GET <word>`;
RTDE only the read-only packet types). `or_dashboard/robot_link.py`, `or_dashboard/brain/advisor.py`, `brain/live_priority.py`,
`gripper_test.py` and `tcp_offset.py` all send through it. (The old `pc_controller.py` with its MOVE menu was removed long ago.)

## Good to know

- `test.urp` stores a cached copy of each script inside itself. If the file a node points to is missing
  (for example the USB stick was pulled out), the robot silently runs the cached, possibly old, copy.
  That is why the files now live on internal storage.
- The script text shown on the tablet's Program tab may lag behind until the program is opened again;
  what runs at Play is the file on the robot.
- URScript is not Python: no `abs()` (use `norm()`), blocks close with `end`, `else:` needs the colon.
  Compile errors only show on the tablet at Play.

## Python helpers in this folder

| file | what | run |
|---|---|---|
| `robot_guard.py` | **every** message to the robot goes through it (exact whitelists) | imported by everything else |
| `ports.py` | port 50007 has ONE owner (this app or gripper_test): a clear message with the PID when it is busy | imported |
| `config.py` | settings + `.env` reading (`robot_ip()` reads only ROBOT_IP) | imported |
| `deploy.py` | uploads the scripts (program must be STOPPED; never presses Play) | `python robot/deploy.py [--check]` |
| `gripper_test.py` | the staged Robotiq gripper test (one owner of 50007) | `python robot/gripper_test.py` |
| `urscript_check.py` | static checks of the .script files | `python robot/urscript_check.py robot/versions/v8/*.script` |
| `tcp_offset.py` | stage 3 TCP check (read only, below) | `.venv\Scripts\python -m robot.tcp_offset --measured 0 0 174` |
| `tests/` | guard, gripper, URScript, tcp_offset tests (fake robot) | `.venv\Scripts\python -m unittest discover -s robot -t .` |

## Stage 3 rule: the TCP is checked by numbers (read only)

The calibration reads the robot's TCP pose, so the active TCP must be the measured gripper TCP, not the pen. The wizard will ask for the
**measured flange-to-fingertip offset (x y z, mm)** and **refuse to start if the active offset differs by more than 2 mm**.
`tcp_offset.py` does the reading (read only) and the comparison:
- **Main source: RTDE (port 30004), output field `tcp_offset`** = the robot's own active TCP offset, exact. Only OUTPUTS are set up,
  no inputs, nothing goes to the robot program; the only packets sent are protocol-version, setup-outputs, start and pause, through
  `robot_guard.guarded_rtde_send`. Whether PolyScope 5.22 has `tcp_offset` is only known on the robot: if not, it answers `NOT_FOUND`.
- **Fallback, always labelled ESTIMATE:** port 30013 (joints + TCP pose) and the nominal UR3e kinematics, good to about 1-2 mm.
  The command prints which source it used and why RTDE was not used.
