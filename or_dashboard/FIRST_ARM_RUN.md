# First Arm-guide run - stage 1 (HOVER + HOME only)

Stage 1 robot scripts (`tray_brain/robot_v3/`, `N_SLOTS = 0`): the arm can only stop ABOVE a tool (HOVER) and go back
to the camera pose (HOME). Every PLACE is refused. It never descends to touch, never grips.
Values: hover 100 mm above the table, never below 50 mm (and never closer than 50 mm above the tool),
200-400 mm from the base, movej 0.25 rad/s (0.4 rad/s^2), movel 0.05 m/s (0.2 m/s^2).

**Every step: one person at the tablet, hand on the E-stop. Nobody leans over the table while a countdown runs.**

## 0. Before Play
- [ ] Deploy done (`python deploy.py`, backup + checksums OK), only after the diff was approved.
- [ ] Tablet: speed slider **30 %**.
- [ ] Nothing on the table under the arm's path except what each step below says.
- [ ] Start `python -m or_dashboard --source robot`, open http://localhost:8080 and /engineer. Then Play.
- [ ] Engineer robot log: `<- HELLO test.urp ready v3-armguide`. If Play shows a compile error on the tablet: Stop,
      write the message down, nothing has moved. (First real check of `socket_read_string(prefix="<", suffix=">")`.)
- [ ] Main screen: mode switch shows **Hand only** selected; **Arm guide** can be chosen (v3 seen).

## 1. Look only (no tools)
- [ ] Hand only, press **Look**: 3 s countdown, arm goes to the camera pose, chip "Taking a picture", then "Ready" or
      "No picture" and the picture time. Robot log: `OK LOCATE ... look=1` (or `ERR LOCATE no_object look=1`).

## 2. Table height by eye (no tools, paper marks)
- [ ] Put 3 paper marks (crosses, flat) where the tools usually lie. Look: they will not be detected; that is fine.
- [ ] Put ONE flat tool (stick) on a mark. Look. Arm guide. Press **Arm -> above stick**.
- [ ] Watch: up -> across at camera height -> straight down, stops ~100 mm above the table. Measure the gap with a ruler.
      If it is clearly not ~100 mm (table not at z = 0): **Back**, stop the run, report the measured height. Do not continue.
- [ ] Press **Back**: arm goes up and returns to the camera pose. Look works again.
- [ ] Repeat with the stick on each paper mark.

## 3. With tools
- [ ] Three tools apart. Arm guide: **Arm -> above <next>** -> take it by hand -> **Picked** -> arm returns, one Look,
      "CHECK OK" on /engineer. Repeat until the tray is empty.
- [ ] Try a tool beyond 400 mm from the base: the screen must say why and the arm must not move.

## 4. Stops during a move (no tools under the arm)
- [ ] Countdown running: press **Cancel** -> nothing moves.
- [ ] During HOVER press **Stop** on the tablet -> screen "Robot stopped", the step shows "Arm stopped: press Look";
      only Look is possible after Play. Look first lifts the arm straight up if it is below 200 mm.
- [ ] During HOVER press **Pause** / cause a protective stop (only if safe) -> "Safety stop" chip, step interrupted.
      Prefer **Stop + Play** over Resume (Resume would finish the old move); then Look.
- [ ] E-stop during HOVER -> same, after releasing and resetting: Play, Look.

Write down anything unexpected with the time; /engineer "Robot log" and `or_dashboard/data/looks_robot_*.txt` keep it all.
Stage 2 (PLACE slots) only after stage 1 is complete.
