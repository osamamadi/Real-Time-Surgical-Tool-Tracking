"""Tweezers are put down straight, whichever end is up: never a half turn only because of the end (tray.ENDS). Fake robot, script v12."""
import unittest
from unittest import mock

from or_dashboard import grasp as G
from or_dashboard import tray as TR
from or_dashboard.tests import fake_stack as F
from or_dashboard.tests.test_v12_integration import ERR_MM, TABLE, WholeDay as _Day

ANGLES = (0, 45, 90, 135, 180, -45)
OLD = {"tweezers": "handles bottom"}


class Ends(_Day):
    def look(self, spot, z):
        """[(angle, joined end this way round, old plan, new plan)] for tweezers lying at `spot`."""
        rows = []
        for angle in ANGLES:
            for flip in (0, 180):
                t = F.Tool("tweezers", spot[0], spot[1], angle + flip, tips=True)
                self.cam.tools = [t]
                self.wait_still()
                got = []
                for ends in (OLD, {}):
                    with mock.patch.dict(TR.ENDS, ends):
                        got.append(self.arm.plan(*self.pixel(t.base(25.0), z)))
                rows.append((angle, "joined" if flip else "tips", got[0], got[1]))
        return rows

    def table(self, title, rows, normal):
        print("\n  %s: tool angle, end | old: turn, wrist travel in all | new" % title)
        for angle, end, old, new in rows:
            cell = lambda p: "%+4d %5.0f" % (p["rot_deg"], p["travel"].get("total", 0)) if p["allowed"] else "refused (%s)" % p["refused"][:50]       # noqa: E731
            print("  %5d %-6s | %s | %s" % (angle, end, cell(old), cell(new)))
        for angle, end, old, new in rows:
            self.assertTrue(new["allowed"], (angle, end, new["refused"]))
            if old["allowed"]:
                self.assertLessEqual(new["travel"]["total"], old["travel"]["total"] + 0.5, (angle, end))
            self.assertLessEqual(new["travel"]["place"], 190.0 if title == "tray -> table" else 95.0,      # (tray -> table: there and back)
                                 "a put-down turned for the end")
        for (a, _e, _o, tips), (_a, _e2, _o2, joined) in zip(rows[::2], rows[1::2]):
            self.assertLess(abs(tips["travel"]["total"] - joined["travel"]["total"]), 40.0, "%d deg: the end changes the turning" % a)

    def test_from_the_table(self):
        self.day([F.Tool("tweezers", -330.0, 150.0, 0.0, tips=True)])
        self.table("table", self.look((-330.0, 150.0), TABLE + 4), 0)

    def test_in_the_tray(self):
        self.day([F.Tool("tweezers", -294.0, -100.0, 90.0, tips=True)])
        self.arm.tray()
        self.assertTrue(self.wait_done())
        self.table("tray", self.look((-294.0, -100.0), TABLE + 12), 89)

    def test_tray_to_table(self):
        self.day([F.Tool("tweezers", -294.0, -100.0, 90.0, tips=True)])
        self.arm.direction = "tray_to_table"
        self.arm.tray()
        self.assertTrue(self.wait_done())
        self.table("tray -> table", self.look((-294.0, -100.0), TABLE + 12), 89)

    def wait_done(self):
        from or_dashboard.tests.test_arm_move import wait_until
        return wait_until(lambda: not self.arm.busy() and self.arm.at_tray(), 20.0)

    def test_put_down_straight_in_the_slot_and_flip_still_turns_it(self):
        ends = []
        for flip in (0, 180):
            self.day([F.Tool("tweezers", -330.0, 150.0, 60.0, tips=True)])
            self.go(self.click(self.cam.tools[0].base(25.0), TABLE + 4))
            self.assertTrue(self.arm.held and self.arm.at_tray(), self.arm.cycle.result)
            self.wait_still()
            p = self.arm.plan(*self.arm.slot_pixel((-300.0, -100.0)))
            if flip:                                               # the other way up it needs the fingers on the other side of the slot's middle
                lim, T, intr, _q = self.arm._tray_view()
                u, v = G.pixel_of([-600.0 - p["x_mm"], -200.0 - p["y_mm"], lim["table_z_mm"]], T, intr)
                p = self.arm.plan(float(u), float(v), turn=180)
            self.assertTrue(p["allowed"], p["refused"])
            self.go(p)
            put = self.cam.tools[0]
            self.assertLess(abs((put.deg - 2.02 - 90.0 + 90.0) % 180.0 - 90.0), 5.0, "not straight: %.1f" % put.deg)
            if not flip:
                self.assertLess(max(abs(put.xy[0] - ERR_MM[0] + 300.0), abs(put.xy[1] - ERR_MM[1] + 100.0)), 6.0, put.xy)
            ends.append(put.deg)
        self.assertGreater(abs((ends[0] - ends[1] + 180.0) % 360.0 - 180.0), 170.0)

    def test_a_long_turn_says_why(self):
        self.day([F.Tool("scissors_small", -330.0, 150.0, 0.0)])
        long = 0
        for deg in range(0, 360, 45):
            self.cam.tools = [F.Tool("tweezers", -330.0, 150.0, deg, tips=True)]
            self.wait_still()
            seen = []
            with mock.patch.dict(TR.ENDS, OLD), mock.patch.object(self.arm, "_event", lambda e, **kw: seen.append((e, kw))):
                p = self.arm.plan(*self.pixel(self.cam.tools[0].base(25.0), TABLE + 4))
            why = [kw for e, kw in seen if e == "plan"][0]["long_turn_why"]
            if p["allowed"]:
                self.assertEqual(abs(p["rot_deg"]) > 120, bool(why), (deg, p["rot_deg"], why))
                if why:
                    long += 1
                    print("\n  a tool with a handles end at %d deg, turn %+d: %s" % (deg, p["rot_deg"], why))
        self.assertGreater(long, 0)


for name in [n for n in dir(_Day) if n.startswith("test_")]:
    setattr(Ends, name, None)
del _Day

if __name__ == "__main__":
    unittest.main()
