"""/collect with the 6 rigid tools on the USB camera (fake): step 0 (every tool alone, measured against the empty tray), the
balanced sampler, coverage over all days, cards that FIT in the crop, the dark matte sheet for low-contrast tools, two items of
the same kind refused. The fake camera draws what the CARD shows, so the whole chain (sketch -> arrangement -> pictures ->
measuring -> truth on disk) runs for real. (Ported 2026-12-19 from the robot-mode test_collect6.py to the USB collector.)"""
import json
import os
import random
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401
from or_dashboard.collect import plan as P                   # noqa: E402
from or_dashboard.collect.usb import UsbCollector            # noqa: E402
from or_dashboard.tests.helpers import BGR, CROP, FakeUsbCam, Log, seed_profiles   # noqa: E402


class CollectCards(unittest.TestCase):
    def setUp(self):
        self.cam = FakeUsbCam()
        self.root = tempfile.mkdtemp()
        with open(os.path.join(self.root, "crop.json"), "w") as f:       # the tray area was drawn in an earlier session
            json.dump({"rect": CROP, "image": [640, 480]}, f)
        self.ppath = os.path.join(tempfile.mkdtemp(), "tool_profiles_usb.json")
        self.c = self.make(rng=1)

    def tearDown(self):
        shutil.rmtree(self.root, ignore_errors=True)
        shutil.rmtree(os.path.dirname(self.ppath), ignore_errors=True)

    def make(self, rng=1, enabled=False, seeded=False):
        c = UsbCollector(self.cam, Log(), root=self.root, profiles_path=self.ppath, countdown=0.0, gap=0.0,
                         rng=random.Random(rng), plan_enabled=enabled)
        if seeded:
            seed_profiles(c.profiles)
            c.profiles.save()
        return c

    def shoot(self, c=None):
        """Arrange the tray as the card says, READY, take the pictures."""
        c = c or self.c
        self.cam.arrange(c.card)
        self.assertEqual(c.ready(), (True, ""), c.message)
        c.step()

    def begin(self, c=None):
        c = c or self.c
        c.start()
        c.step()
        self.assertEqual(c.state, "ready", c.message)

    def step0(self, c=None):
        c = c or self.c
        self.begin(c)
        n = 0
        while c.card and c.card["category"] == "step0":
            n += 1
            self.assertLess(n, 40)
            self.shoot(c)
            if c.state == "confirm0":
                self.assertEqual(c.keep_same(True), (True, ""))
            self.assertEqual(c.state, "ready", c.message)
        return n

    # ------------------------------------------------------------------ step 0
    def test_step0_measures_every_tool_alone(self):
        n = self.step0()
        prof = self.c.profiles
        self.assertIsNone(prof.next_step0())
        self.assertTrue(prof.ref("light"))
        self.assertIsNone(prof.ref("dark"))                          # every tool is easy to see: no dark sheet needed
        for t in P.ORDER:
            e = prof.entry(t)
            self.assertTrue(e and not e.get("failed"), (t, e))
            L, W = float(P.TOOLS[t]["L"]), float(P.TOOLS[t]["W"])
            self.assertAlmostEqual(e["length"], L, delta=0.15 * L, msg=t)
            self.assertAlmostEqual(e["width"], W, delta=max(5, 0.2 * W), msg=t)
            self.assertTrue(e["polygon"] and len(e["hull"]) >= 3)
            self.assertIn(prof.level(t), ("good", "ok"))
        self.assertEqual(n, 1 + 6)                                   # an empty tray + the 6 tools
        self.assertTrue(os.path.isfile(self.ppath))
        s = self.c.snapshot()
        self.assertTrue(s["step0"]["complete"])
        self.assertFalse(any("dark matte" in w for w in s["warnings"]), s["warnings"])
        self.assertEqual(self.c.cov.empty, 1)                       # the empty reference counts as an empty tray
        self.assertEqual(self.c.cov.seen["stick"], 0)               # step 0 pictures are not scenes
        day = os.path.join(self.root, self.c.day)
        d1 = sorted(x for x in os.listdir(day) if x.startswith("scene_"))
        self.assertTrue(d1[0].endswith("_step0"))
        with open(os.path.join(day, d1[1], "scene.json")) as f:
            sj = json.load(f)
        self.assertEqual(sj["truth"]["step0"]["tool"], "stick")                  # the first tool of step 0
        self.assertEqual([t["tool"] for t in sj["truth"]["on_tray"]], ["stick"])

    def test_step0_a_low_contrast_tool_is_found_and_gets_the_dark_sheet(self):
        keep = BGR["tweezers"]
        BGR["tweezers"] = (196, 193, 190)                            # pale tweezers on the light grey tray
        try:
            n = self.step0()
            prof = self.c.profiles
            self.assertIn(prof.level("tweezers"), P.LOW_LEVELS)
            self.assertEqual([t for t in P.ORDER if prof.level(t) in P.LOW_LEVELS], ["tweezers"])
            d = prof.entry("tweezers", None, "dark")
            self.assertTrue(d and d["dark_helps"] is True)
            self.assertTrue(prof.ref("dark"))
            self.assertEqual(n, 1 + 6 + 1 + 1)                       # + the empty dark sheet + the tweezers on it
            self.assertTrue(any("tweezers" in w and "dark matte sheet" in w for w in self.c.snapshot()["warnings"]))
            self.assertEqual(self.c.cov.empty, 2)
        finally:
            BGR["tweezers"] = keep

    def test_step0_retake_keeps_nothing_and_undo_forgets_the_measurement(self):
        self.begin()
        self.shoot()                                                # the empty tray
        self.assertEqual(self.c.card["step0"]["tool"], "stick")
        self.shoot()
        self.assertEqual(self.c.state, "confirm0")
        self.assertTrue(self.c.snapshot()["confirm"]["ok"])
        self.assertTrue(self.c.picture("_outline", "shot_1.jpg").startswith(b"\xff\xd8"))   # the outline picture to check
        self.assertEqual(self.c.keep_same(False), (True, ""))       # Retake
        self.assertEqual((self.c.state, len(self.c.scenes)), ("ready", 1))
        self.assertIsNone(self.c.profiles.entry("stick"))
        self.assertEqual(self.c.card["step0"]["tool"], "stick")  # the same card again
        self.shoot()
        self.c.keep_same(True)
        self.assertIsNotNone(self.c.profiles.entry("stick"))
        self.assertEqual(self.c.undo(), (True, ""))
        self.assertIsNone(self.c.profiles.entry("stick"))
        self.assertEqual(self.c.card["step0"]["tool"], "stick")
        self.assertFalse(self.c.skip()[0])                          # step 0 cannot be skipped

    def test_step0_a_tool_that_cannot_be_told_from_the_tray_is_flagged_not_trusted(self):
        BGR["tweezers"], keep = (176, 173, 169), BGR["tweezers"]    # exactly the tray colour
        try:
            self.begin()
            while self.c.card["step0"]["tool"] != "tweezers":
                self.shoot()
                if self.c.state == "confirm0":
                    self.c.keep_same(True)
            self.shoot()
            self.assertEqual(self.c.state, "confirm0")
            cf = self.c.snapshot()["confirm"]
            self.assertFalse(cf["ok"])
            self.assertEqual(cf["level"], "very_low")
            self.c.keep_same(True)                                  # kept: default size, very low contrast
            e = self.c.profiles.entry("tweezers")
            self.assertTrue(e["failed"])
            self.assertEqual(P.footprint("tweezers", self.c.profiles), (190.0, 24.0))
            self.assertEqual(self.c.profiles.levels()["tweezers"], ("very_low", 0.8))
        finally:
            BGR["tweezers"] = keep

    def test_redo_step0_keeps_the_old_file(self):
        self.step0()
        self.assertEqual(self.c.redo_step0(), (True, ""))
        self.assertEqual(self.c.card["step0"]["n"], 1)
        old = [x for x in os.listdir(os.path.dirname(self.ppath)) if "_OLD_" in x]
        self.assertEqual(len(old), 1)
        self.assertIsNone(self.c.profiles.ref("light"))

    # ------------------------------------------------------------------ the sampler
    def test_sampler_fills_every_target_with_cards_that_fit_and_obey_the_rules(self):
        c = self.make(rng=4, seeded=True)
        for k, v in dict(seen=5, top=2, under=2, alone=1, empty=1).items():
            c.set_target(k, v)
        for k in P.CAT_MIN:
            c.set_target(k, 0)
        self.begin(c)
        area = c.area()
        seen_cards, n = [], 0
        while c.card is not None:
            n += 1
            self.assertLess(n, 60, "the targets are never reached")
            card = c.card
            self.assertEqual(P.check_card(card), "")
            self.assertEqual(len(set(card["tools"])), len(card["tools"]))            # never two of the same kind
            self.assertEqual(sorted(i["tool"] for i in card["sketch"]), sorted(card["tools"]))
            for i in card["sketch"]:
                poly = P.place(P.hull_poly(i["tool"], c.profiles, i.get("face")), i["u"], i["v"], i["angle"])
                self.assertTrue(P._poly_in(poly, area, 0.6), (card["title"], i["tool"]))
            seen_cards.append(card)
            self.shoot(c)
            if c.state == "same":
                c.keep_same(True)
            self.assertEqual(c.state, "ready", c.message)
        cov = c.cov
        for t in P.ORDER:
            self.assertGreaterEqual(cov.seen[t], 5, t)
            self.assertGreaterEqual(cov.top[t], 2, t)
            self.assertGreaterEqual(cov.under[t], 2, t)
        self.assertEqual(cov.need_alone(c.targets), [])
        self.assertGreaterEqual(cov.empty, 1)
        cats = {x["category"] for x in seen_cards}
        self.assertTrue({"alone", "empty"} <= cats)
        # the counters equal what a fresh scan of the disk finds (resume across days)
        fresh = P.Coverage.scan(self.root)
        self.assertEqual(fresh.snapshot(c.targets), cov.snapshot(c.targets))
        # the truth on disk: relations, layers, background
        day = os.path.join(self.root, c.day)
        stacked = None
        for d in sorted(os.listdir(day)):
            if not d.startswith("scene_"):
                continue
            with open(os.path.join(day, d, "scene.json")) as f:
                sj = json.load(f)
            tr = sj["truth"]
            self.assertEqual(sorted(x["tool"] for x in tr["on_tray"]), sorted(sj["card"]["tools"]))
            self.assertEqual(set(tr["layers"]), set(sj["card"]["tools"]))
            for x in tr["on_tray"]:
                self.assertEqual(x["type"], P.TYPES[x["tool"]])
                self.assertEqual(x["yolo"], x["type"] - 1)
            if sj["category"] in ("stacked", "clutter"):
                stacked = sj
        self.assertIsNotNone(stacked)
        self.assertTrue(any(r["kind"] == "on" for r in stacked["truth"]["relations"]))
        self.assertEqual(max(stacked["truth"]["layers"].values()) >= 1, True)
        with open(os.path.join(day, "index.csv")) as f:
            head = f.readline().strip().split(",")
        self.assertIn("relations", head)
        self.assertIn("background", head)

    def test_the_sampler_balances_tops_unders_and_pairs_without_trying_all_combinations(self):
        rng = random.Random(9)
        cov = P.Coverage()
        spec_n = 0
        targets = dict(P.DEFAULT_TARGETS)
        caps = {}
        while True:
            cat = P.choose_category(cov, targets, P.CAT_MIN, rng, caps)
            if cat is None:
                break
            spec_n += 1
            self.assertLess(spec_n, 400)
            if cat == "alone":
                sp = P.alone_spec(cov, targets, rng)
            elif cat == "empty":
                sp = P.Spec("empty", [])
            else:
                sp = P.candidates(cat, cov, targets, rng, 120)[0]
            P._apply(cov, sp)
        for t in P.ORDER:
            self.assertGreaterEqual(cov.seen[t], 60, t)
            self.assertGreaterEqual(cov.top[t], 12, t)
            self.assertGreaterEqual(cov.under[t], 12, t)
        self.assertEqual(cov.need_alone(targets), [])
        self.assertTrue(120 <= spec_n <= 200, spec_n)                # about 150 scenes for the 6 tools
        self.assertTrue(all(P.can_top(a, b) for a in P.ORDER for b in P.ORDER if a != b))   # rigid tools: any on any
        self.assertFalse(P.can_top("stick", "stick"))

    def test_two_items_of_the_same_kind_are_refused(self):
        self.assertIn("same kind", P.check_card({"category": "apart", "tools": ["stick", "stick"], "relations": [],
                                                  "faces": {}, "sketch": [1, 2]}))
        c = self.make(rng=2, seeded=True)
        self.begin(c)
        c.card = dict(c.card, tools=["stick", "stick"], sketch=[{"tool": "stick", "u": 300, "v": 200, "angle": 0, "layer": 0}] * 2)
        ok, why = c.ready()
        self.assertFalse(ok)
        self.assertIn("same kind", c.message)
        self.assertEqual(c.state, "ready")
        self.assertEqual(P.check_card(c.card), "")                   # a fresh, valid card replaced it
        with self.assertRaises(ValueError):                          # and nothing would be written for it either
            c._write({"card": dict(c.card, tools=["stick", "stick"]), "shots": [], "moved": 0})
        self.assertEqual(c.scenes, [])
        for bad, word in (({"category": "through", "tools": ["stick", "tweezers"],
                            "relations": [{"a": "stick", "b": "tweezers", "kind": "through"}], "faces": {}}, "no ring"),
                          ({"category": "apart", "tools": ["stick", "nonsense"], "relations": [], "faces": {}}, "unknown tool"),
                          ({"category": "on_top", "tools": ["stick", "scissors"],
                            "relations": [{"a": "stick", "b": "round box", "kind": "on"}], "faces": {}}, "not on the card")):
            self.assertIn(word, P.check_card(dict(bad, sketch=bad["tools"])))

    # ------------------------------------------------------------------ coverage over all days
    def test_old_three_tool_scenes_and_other_days_count(self):
        old = os.path.join(self.root, "20261202")
        for i, (cat, tools, top, under, rel) in enumerate([
                ("on_top", ["round box", "scissors"], "round box", "scissors", "on"),
                ("through", ["stick", "scissors"], "stick", "scissors", "through"),
                ("touching", ["scissors", "stick", "round box"], None, None, "touching"),
                ("alone", ["stick"], None, None, "alone"), ("empty", [], None, None, "empty")], 1):
            d = os.path.join(old, "scene_%03d_%s" % (i, cat))
            os.makedirs(d)
            with open(os.path.join(d, "scene.json"), "w") as f:       # the OLD format: no relations, no layers
                json.dump({"n": i, "category": cat, "card": {"tools": tools, "top": top, "under": under, "relation": rel},
                           "truth": {"on_tray": [{"type": P.TYPES[t], "tool": t} for t in tools], "top": None,
                                     "top_tool": top, "under_tool": under, "relation": rel}, "shots": []}, f)
        c = self.make(seeded=True)                                    # a new day, a new collector
        cov = c.cov
        self.assertEqual((cov.seen["scissors"], cov.seen["stick"], cov.seen["round box"]), (3, 3, 2))
        self.assertEqual((cov.top["round box"], cov.under["scissors"], cov.top["stick"]), (1, 2, 1))
        self.assertEqual(cov.alone["stick"], 1)
        self.assertEqual(cov.empty, 1)
        self.assertEqual(cov.pairs[frozenset(("stick", "scissors"))], [1, 1])
        self.assertEqual(cov.seen["tweezers"], 0)
        self.assertEqual(c.scenes, [])                               # but today's list (undo / strip) is only today's

    # ------------------------------------------------------------------ fit rules
    def test_big_tools_only_get_cards_that_fit_and_a_category_that_cannot_fit_is_warned(self):
        prof = self.make(seeded=True).profiles
        giant = dict(length=640.0, width=420.0, hull=[[-320, -210], [320, -210], [320, 210], [-320, 210]])
        prof.data["tools"]["scissors_large"]["light"].update(giant)
        area = tuple(CROP)
        rng = random.Random(5)
        sp = P.Spec("apart", ["scissors_large", "stick"])
        self.assertIsNone(P.layout(sp, area, prof, rng))             # it does not fit: the card is never used
        c = self.make(seeded=True)
        c.profiles.data["tools"]["scissors_large"]["light"].update(giant)
        self.begin(c)
        for _ in range(25):
            card = c.next_card()
            self.assertNotIn("scissors_large", card["tools"] if card else [])
        # everything giant: no multi-tool card fits at all -> a warning for every category, not a crash
        for t in P.ORDER:
            prof.data["tools"][t]["light"].update(length=500.0, width=300.0,
                                                  hull=[[-250, -150], [250, -150], [250, 150], [-250, 150]])
        info, warns = P.fit_study(area, prof, random.Random(1), samples=3, tries=6)
        self.assertEqual([w.split(":")[0] for w in warns if "NO card fits" in w][:6],
                         ["All apart", "Touching", "On top", "Stacked (3 levels)", "Through a ring", "Cluttered"])
        self.assertEqual(info["clutter"]["max"], 0)
        # a normal tray: the study says how much fits
        info, warns = P.fit_study(area, self.make(seeded=True).profiles, random.Random(1), samples=6, tries=14)
        self.assertGreater(info["apart"]["max"], 3)
        self.assertEqual(set(info), set(P.MULTI))

    def test_the_plan_is_computed_in_the_background_and_the_page_gets_it(self):
        c = self.make(seeded=True, enabled=True)
        self.begin(c)
        c.wait_plan(90)
        s = c.snapshot()
        self.assertTrue(120 <= s["estimate"]["scenes"] <= 200, s["estimate"])
        self.assertEqual(s["estimate"]["pictures"], 3 * s["estimate"]["scenes"])
        self.assertGreaterEqual(s["estimate"]["sessions"], 2)
        self.assertEqual(set(c.fit_info), set(P.MULTI))
        self.assertEqual([x["key"] for x in s["categories"]], list(P.MULTI) + ["alone", "empty"])
        self.assertEqual(s["coverage"]["tools"][3]["key"], "scissors_large")
        self.assertEqual(len(s["coverage"]["pairs"]), 6)
        self.assertEqual(s["silhouettes"].keys(), {i["tool"] for i in s["card"]["sketch"]} & set(s["silhouettes"]))
        # stale profiles (another camera view) are said out loud
        c.profiles.data["crop_rect"] = [10, 10, 700, 400]
        self.assertTrue(any("another camera view" in w for w in c.snapshot()["warnings"]))

    # ------------------------------------------------------------------ the dark sheet (only if step 0 finds a low-contrast tool)
    def test_dark_sheet_share_follows_the_contrast_level_measured_in_step_0(self):
        c = self.make(rng=6, seeded=True)
        self.assertTrue(all(sh == 0.0 for _, sh in c.profiles.levels().values()))          # all good: never a dark sheet
        cov = P.Coverage()
        self.assertEqual(P.pick_background(["tweezers", "stick"], cov, c.profiles.levels()), "light")
        c.profiles.data["tools"]["tweezers"]["light"]["contrast"] = {"dE": 6.0, "level": "very_low", "glare": 0.0}
        c.profiles.data["refs"]["dark"] = {"day": "x", "scene": "y"}
        c.profiles.data["tools"]["tweezers"]["dark"] = {"contrast": {"dE": 60.0, "level": "good"}, "dark_helps": True}
        self.assertIsNone(c.profiles.next_step0())
        bgs = []
        for _ in range(40):
            bg = P.pick_background(["tweezers", "stick"], cov, c.profiles.levels())
            bgs.append(bg)
            cov.seen["tweezers"] += 1
            cov.bg["tweezers"][bg] += 1
        self.assertAlmostEqual(bgs.count("dark") / 40.0, 0.8, delta=0.06)      # very low contrast: 80 % on the dark sheet
        self.assertEqual(P.pick_background(["stick", "scissors"], cov, c.profiles.levels()), "light")
        self.begin(c)
        c.card = c._card(P.Spec("alone", ["tweezers"]), [{"tool": "tweezers", "u": 300.0, "v": 240.0, "angle": 30.0, "layer": 0}])
        self.assertEqual(c.card["title"], "TWEEZERS ALONE")
        self.shoot(c)
        with open(os.path.join(c.day_dir, c.scenes[0]["dir"], "shot_2", "shot.json")) as f:
            tr = json.load(f)["truth"]
        self.assertEqual((tr["on_tray"][0]["tool"], tr["on_tray"][0]["yolo"]), ("tweezers", 5))
        self.assertIn(tr["background"], ("light", "dark"))
        self.assertEqual(c.cov.alone["tweezers"], 1)


if __name__ == "__main__":
    unittest.main()
