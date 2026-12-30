"""make_v14.py - robot script v14 = v13, only faster (asked for by the user, 30 Dec 2026). Every change is listed in CHANGES; each must match exactly once.

    .venv\\Scripts\\python -m robot.tools.make_v14         robot/versions/v13 -> robot/versions/v14 (refuses when v14 exists)

Not touched: STOP, the heartbeat, F_LIMIT, the reach, path, joint and zone checks, V_SLOW, HOME, the tray. Nothing is sent to the robot, and v14 is not the
script this PC works with until robot/current.py says so.
"""
import os
import shutil
import sys

VERSIONS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "versions")

CHANGES = [
    ("-homeB9758\"", "-homeB9758-fast1\""),
    # ---- speeds
    ("global V_MOVE    = 0.10       # m/s travel moves\n", "global V_MOVE    = 0.30       # m/s travel moves (v13: 0.10)\n"),
    ("global A_MOVE    = 0.3        # m/s^2\n", "global A_MOVE    = 0.8        # m/s^2 (v13: 0.3)\n"
     "global V_DOWN    = 0.10       # m/s: the upper part of every descent, and A_DOWN: as V_MOVE / A_MOVE were in v13\n"
     "global A_DOWN    = 0.3        # m/s^2\n"
     "global V_LIFT    = 0.10       # m/s: straight up after a grasp, so that nothing is jerked out of the fingers (with A_DOWN)\n"),
    ("global V_CAP     = 0.15 ", "global V_CAP     = 0.30 "),
    ("global JV_HOME   = 0.3 ", "global JV_HOME   = 1.0 "),
    ("global JV_CAP    = 0.3 ", "global JV_CAP    = 1.0 "),
    ("global JA_HOME   = 0.3        # rad/s^2\n", "global JA_HOME   = 1.2        # rad/s^2 (v13: 0.3)\n"
     "global JV_HELD   = 0.7        # rad/s: no joint move is faster than this while a tool is held\n"),
    ("global DZ_SLOW   = 0.030 ", "global DZ_SLOW   = 0.015 "),
    ("global V_ROT     = 0.10 ", "global V_ROT     = 0.30 "),
    ("global A_ROT     = 0.2\n", "global A_ROT     = 0.6\n"),
    ("    movej(mv_q, a=JA_HOME, v=mt_j)\n", "    if st[S_HELD] == 1 and mt_j > JV_HELD:\n      mt_j = JV_HELD\n    end\n    movej(mv_q, a=JA_HOME, v=mt_j)\n"),
    # ---- descents: the upper part as before
    ("    add_leg(with_z(ad_to, ad_to[2] + DZ_SLOW), V_MOVE, A_MOVE)\n", "    add_leg(with_z(ad_to, ad_to[2] + DZ_SLOW), V_DOWN, A_DOWN)\n"),
    ("def descend(dc_from, dc_to):\n  zero_ftsensor()\n", "def descend(dc_from, dc_to):\n  sleep(0.15)                                        # v14: the arm comes faster, let it settle before the sensor is zeroed\n  zero_ftsensor()\n"),
    ("              add_leg(with_z(pr_to, lift_z(pr_to[2])), V_MOVE, A_MOVE)\n", "              add_leg(with_z(pr_to, lift_z(pr_to[2])), V_LIFT, A_DOWN)\n"),
    # ---- grip force by the expected closing
    ("global GRIP_SPEED     = 128 ", "global GRIP_FORCE_THIN = 120      # v14: a PICK that expects a thin tool (m at least THIN_POS). At 60 the large scissors slipped out 5 of 5 times, 30 Dec 2026\n"
     "global THIN_POS       = 120      # gripper position: the round box closes at about 105, every other tool beyond 165\n"
     "global gf             = [60]     # the force of the next closing\n"
     "global GRIP_SPEED     = 128 "),
    ("    gr_cmd = str_cat(gr_cmd, str_cat(\" FOR \", GRIP_FORCE))\n", "    gr_cmd = str_cat(gr_cmd, str_cat(\" FOR \", gf[0]))\n"),
    ("\ndef gripper_move(word, closing):\n  gm_err = gripper_run(closing)\n", "\ndef gripper_move(word, closing):\n  gf[0] = GRIP_FORCE\n  gm_err = gripper_run(closing)\n"),
    ("def pick_run(pr_x, pr_y, pr_to, pr_info, pr_deg, pr_m):\n", "def pick_run(pr_x, pr_y, pr_to, pr_info, pr_deg, pr_m):\n  gf[0] = GRIP_FORCE\n  if pr_m >= THIN_POS:\n    gf[0] = GRIP_FORCE_THIN\n  end\n"),
    # ---- across, down and turning in one go
    ("# the legs to above (x, y): at TABLE_Z + 100 mm, else", """# v14: from a pose at least as high as dr_h straight to the above-point, turning on the way (equal legs of at most ROT_LEG). It is only used when the whole
# line is inside the limits and reachable AND the joints can follow it (mv_follow: J_LIM, J_STEP). "" or the reason; then plan_above goes as in v13.
def plan_direct(dr_c, dr_x, dr_y, dr_h, dr_f, dr_d):
  pl[0] = 0
  dr_e = at_turn(dr_x, dr_y, dr_h, dr_d)
  dr_n = turn_count(dr_d - dr_f)
  dr_k = 1
  while dr_k <= dr_n:
    dr_s = 1.0 * dr_k / dr_n
    dr_o = at_turn(dr_x, dr_y, dr_h, dr_f + (dr_d - dr_f) * dr_s)
    add_leg(p[dr_c[0] + (dr_e[0] - dr_c[0]) * dr_s, dr_c[1] + (dr_e[1] - dr_c[1]) * dr_s, dr_c[2] + (dr_e[2] - dr_c[2]) * dr_s, dr_o[3], dr_o[4], dr_o[5]], V_MOVE, A_MOVE)
    dr_k = dr_k + 1
  end
  dr_q = get_actual_joint_positions()
  dr_j = 0
  while dr_j < 6:
    fq[dr_j] = dr_q[dr_j]
    dr_j = dr_j + 1
  end
  dr_r = ""
  dr_p = dr_c
  dr_i = 0
  while dr_i < pl[0] and dr_r == "":
    dr_r = mv_line(dr_p, mv_pts[dr_i], 1)
    if dr_r == "":
      dr_r = mv_follow(dr_p, mv_pts[dr_i])
    end
    dr_p = mv_pts[dr_i]
    dr_i = dr_i + 1
  end
  return dr_r
end

# the legs to above (x, y): at TABLE_Z + 100 mm, else"""),
    ("  hh[0] = Z_ABOVE\n  fa_r = plan_above(", "  hh[0] = Z_ABOVE\n  if fa_cur[2] >= hh[0] - 0.002:                     # v14: in one go where every check allows it\n"
     "    if plan_direct(fa_cur, fa_x, fa_y, hh[0], fa_f, fa_d) == \"\":\n      return \"\"\n    end\n  end\n  fa_r = plan_above("),
]


def script(text):
    for old, new in CHANGES:
        if text.count(old) != 1:
            raise ValueError("%d places for %r" % (text.count(old), old[:70]))
        text = text.replace(old, new)
    return text


def main():
    src, dst = os.path.join(VERSIONS, "v13"), os.path.join(VERSIONS, "v14")
    if os.path.exists(dst):
        raise SystemExit("%s exists already: nothing written" % dst)
    with open(os.path.join(src, "setup.script"), encoding="utf-8", newline="") as f:
        text = script(f.read().replace("\r\n", "\n"))
    shutil.copytree(src, dst)
    with open(os.path.join(dst, "setup.script"), "w", encoding="utf-8", newline="") as f:
        f.write(text.replace("\n", "\r\n"))
    print("written: %s" % dst)


if __name__ == "__main__":
    sys.exit(main())
