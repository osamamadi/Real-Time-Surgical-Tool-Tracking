"""/collect with 9 tools on the fake robot: step 0 (every tool alone, measured against the empty tray), the balanced sampler,
coverage over all days, cards that FIT in the crop, the dark matte sheet for low-contrast tools, the dressing faces, a gauze
ball that rolls, two items of the same kind refused. The camera draws what the CARD shows (CardCam), so the whole chain
(sketch -> arrangement -> clean pictures -> measuring -> truth on disk) runs for real."""
import json
import os
import random
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

import or_dashboard                                          # noqa: E402,F401
from or_dashboard import collect_plan as P                   # noqa: E402
from or_dashboard.collect import Collector                   # noqa: E402
from or_dashboard.tests import test_main_screen as TMS       # noqa: E402
from or_dashboard.tests.test_collect import PicCam, seed_profiles   # noqa: E402
import cv2                                               # noqa: E402
import numpy as np                                       # noqa: E402

BGR = {"stick": (70, 70, 75), "scissors": (80, 80, 85), "round box": (90, 110, 20), "scissors_large": (60, 60, 70),
       "scissors_small": (95, 95, 100), "tweezers": (50, 50, 55), "gauze_ball": (197, 197, 197),
       "dressing_pack": (228, 228, 228), "sterile_wrap_blue": (200, 100, 30)}


class CardCam(PicCam):
    """A real jpeg of what is arranged: `items` = the card's sketch (tool, u, v, angle, layer, face) drawn with the tools'
    default outlines on a light grey tray (or the dark matte sheet). `roll` px: the gauze ball moves that much per picture."""

    def __init__(self):
        PicCam.__init__(self, {})
        self.items, self.dark, self.roll, self._rolled = [], False, 0.0, 0.0

    def arrange(self, card):
        self.items = [dict(i) for i in card["sketch"]]
        self.dark = card.get("background") == "dark"
        self._rolled = 0.0

    def _render(self):
        img = np.full((480, 853, 3), (30, 30, 30) if self.dark else (175, 172, 168), np.uint8)
        for it in sorted(self.items, key=lambda i: i["layer"]):
            t = it["tool"]
            dx = self._rolled if t == "gauze_ball" else 0.0
            poly = P.place(P.hull_poly(t, None, it.get("face")), it["u"] + dx, it["v"], it["angle"])
            pts = np.array([[int(round(x)), int(round(y))] for x, y in poly], np.int32)
            cv2.fillPoly(img, [pts], BGR[t])
            cv2.polylines(img, [pts], True, tuple(int(c * 0.8) for c in BGR[t]), 1)
        self._rolled += self.roll
        corners = [(43, 24), (810, 24), (810, 456), (36, 451)]
        cv2.polylines(img, [np.array(corners, np.int32)], True, (60, 220, 230), 2)
        for q in corners:
            cv2.circle(img, q, 5, (60, 220, 230), -1)
        for t, pos in (("1", (50, 18)), ("2", (818, 18)), ("3", (818, 450)), ("4", (14, 448))):
            cv2.putText(img, t, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        img = np.clip(img.astype(np.int16) + self.rng.normal(0, 1.5, img.shape).astype(np.int16), 0, 255).astype(np.uint8)
        return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes()


class Collect9(unittest.TestCase):
    tearDown_ = TMS.MainScreen.tearDown

    def setUp(self):
        TMS.MainScreen.setUp(self)
        self.cam.observe = lambda: []                                # Eyes lists nothing (the clean task)
        self.pic = CardCam()
        self.root = tempfile.mkdtemp()
        self.ppath = os.path.join(tempfile.mkdtemp(), "tool_profiles.json")
        self.c = self.make(rng=1)

    def make(self, rng=1, enabled=False, seeded=False):
        c = Collector(self.src, lambda: self.pic, monitor=self.m, root=self.root, countdown=0.0, gap=0.0,
                      rng=random.Random(rng), pic_pause=0.0, profiles_path=self.ppath, plan_enabled=enabled)
        if seeded:
            seed_profiles(c.profiles)
            c.profiles.save()
        self.m.collector = c
        return c

    def tearDown(self):
        self.tearDown_()
        shutil.rmtree(self.root, ignore_errors=True)

    def shoot(self, c=None):
        """Arrange the tray as the card says, READY, take the pictures."""
        c = c or self.c
        self.pic.arrange(c.card)
        self.assertEqual(c.ready(), (True, ""), c.message)
        c.step()

    def step0(self, c=None):
        c = c or self.c
        c.start()
        c.step()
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
    def test_step0_measures_every_tool_alone_and_plans_the_dark_sheet_for_the_white_ones(self):
        n = self.step0()
        prof = self.c.profiles
        self.assertIsNone(prof.next_step0())
        self.assertTrue(prof.ref("light") and prof.ref("dark"))
        for t in P.ORDER:
            for f in (P.TOOLS[t]["faces"] or (None,)):
                e = prof.entry(t, f)
                self.assertTrue(e and not e.get("failed"), (t, f, e))
                L, W = float(P.TOOLS[t]["L"]), float(P.TOOLS[t]["W"])
                self.assertAlmostEqual(e["length"], L, delta=0.15 * L, msg=t)
                self.assertAlmostEqual(e["width"], W, delta=max(5, 0.2 * W), msg=t)
                self.assertTrue(e["polygon"] and len(e["hull"]) >= 3)
        self.assertEqual(prof.level("stick"), "good")
        lows = [t for t in P.ORDER if prof.level(t) in P.LOW_LEVELS]
        self.assertIn("gauze_ball", lows)                          # white on light grey: low contrast
        self.assertNotIn("sterile_wrap_blue", lows)
        d = prof.entry("gauze_ball", None, "dark")
        self.assertTrue(d and d["dark_helps"] is True and d["contrast"]["dE"] > prof.entry("gauze_ball")["contrast"]["dE"])
        # 1 empty tray + 10 tool cards (dressing: both faces) + 1 empty dark sheet + the low-contrast tools on dark
        self.assertEqual(n, 1 + 10 + 1 + sum(len(P.TOOLS[t]["faces"] or (None,)) for t in lows))
        self.assertTrue(os.path.isfile(self.ppath))
        s = self.c.snapshot()
        self.assertTrue(s["step0"]["complete"])
        self.assertTrue(any("gauze ball" in w and "dark matte sheet" in w for w in s["warnings"]), s["warnings"])
        self.assertEqual(self.c.cov.empty, 2)                       # both empty references count as empty trays
        self.assertEqual(self.c.cov.seen["stick"], 0)               # step 0 pictures are not scenes
        day = os.path.join(self.root, self.c.day)
        d1 = sorted(x for x in os.listdir(day) if x.startswith("scene_"))
        self.assertTrue(d1[0].endswith("_step0"))
        with open(os.path.join(day, d1[1], "scene.json")) as f:
            sj = json.load(f)
        self.assertEqual(sj["truth"]["step0"]["tool"], "stick")                  # the first tool of step 0
        self.assertEqual([t["tool"] for t in sj["truth"]["on_tray"]], ["stick"])

    def test_step0_retake_keeps_nothing_and_undo_forgets_the_measurement(self):
        self.c.start()
        self.c.step()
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
        BGR["gauze_ball"], keep = (176, 173, 169), BGR["gauze_ball"]    # exactly the tray colour
        try:
            self.c.start()
            self.c.step()
            while self.c.card["step0"]["tool"] != "gauze_ball":
                self.shoot()
                if self.c.state == "confirm0":
                    self.c.keep_same(True)
            self.shoot()
            self.assertEqual(self.c.state, "confirm0")
            cf = self.c.snapshot()["confirm"]
            self.assertFalse(cf["ok"])
            self.assertEqual(cf["level"], "very_low")
            self.c.keep_same(True)                                  # kept: default size, very low contrast
            e = self.c.profiles.entry("gauze_ball")
            self.assertTrue(e["failed"])
            self.assertEqual(P.footprint("gauze_ball", self.c.profiles), (55.0, 55.0))
            self.assertEqual(self.c.profiles.levels()["gauze_ball"], ("very_low", 0.8))
        finally:
            BGR["gauze_ball"] = keep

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
        c.start()
        c.step()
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
            if "dressing_pack" in card["tools"]:
                self.assertIn(card["faces"]["dressing_pack"], ("A", "B"))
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
        self.assertEqual({k: v[0] for k, v in dict(alone=(1,), empty=(1,)).items()}, {"alone": 1, "empty": 1})
        for tl, face, miss in [(t, f, m) for t, f, m in cov.need_alone(c.targets)]:
            self.fail("alone still missing: %s %s" % (tl, face))
        self.assertGreaterEqual(cov.alone_face["A"], 1)
        self.assertGreaterEqual(cov.alone_face["B"], 1)
        self.assertGreaterEqual(cov.empty, 1)
        cats = {x["category"] for x in seen_cards}
        self.assertTrue({"alone", "empty"} <= cats)
        # the counters equal what a fresh scan of the disk finds (resume across days)
        fresh = P.Coverage.scan(self.root)
        self.assertEqual(fresh.snapshot(c.targets), cov.snapshot(c.targets))
        # the truth on disk: relations, layers, faces, background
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
                if x["tool"] == "dressing_pack":
                    self.assertIn(x["face"], ("A", "B"))
            if sj["category"] in ("stacked", "clutter"):
                stacked = sj
        self.assertIsNotNone(stacked)
        self.assertTrue(any(r["kind"] == "on" for r in stacked["truth"]["relations"]))
        self.assertEqual(max(stacked["truth"]["layers"].values()) >= 1, True)
        with open(os.path.join(day, "index.csv")) as f:
            head = f.readline().strip().split(",")
        self.assertIn("relations", head)
        self.assertIn("dressing_face", head)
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
        self.assertTrue(150 <= spec_n <= 260, spec_n)                # the estimate the plan promised: about 200 scenes
        # the sampler never emits a physically impossible pair
        self.assertTrue(all(P.can_top(a, b) for a in P.ORDER for b in P.ORDER if a != b and a != "gauze_ball"
                            and b != "gauze_ball"))
        self.assertFalse(P.can_top("gauze_ball", "stick"))
        self.assertFalse(P.can_top("tweezers", "gauze_ball"))
        self.assertTrue(P.can_top("sterile_wrap_blue", "gauze_ball"))

    def test_two_items_of_the_same_kind_are_refused(self):
        self.assertIn("same kind", P.check_card({"category": "apart", "tools": ["stick", "stick"], "relations": [],
                                                  "faces": {}, "sketch": [1, 2]}))
        c = self.make(rng=2, seeded=True)
        c.start()
        c.step()
        c.card = dict(c.card, tools=["stick", "stick"], sketch=[{"tool": "stick", "u": 300, "v": 200, "angle": 0, "layer": 0}] * 2)
        ok, why = c.ready()
        self.assertFalse(ok)
        self.assertIn("same kind", c.message)
        self.assertEqual(c.state, "ready")
        self.assertEqual(P.check_card(c.card), "")                   # a fresh, valid card replaced it
        with self.assertRaises(ValueError):                          # and nothing would be written for it either
            c._write({"card": dict(c.card, tools=["stick", "stick"]), "shots": [], "moved": 0})
        self.assertEqual(c.scenes, [])
        for bad, word in (({"category": "on_top", "tools": ["gauze_ball", "stick"],
                            "relations": [{"a": "gauze_ball", "b": "stick", "kind": "on"}], "faces": {}}, "cannot lie"),
                          ({"category": "through", "tools": ["stick", "tweezers"],
                            "relations": [{"a": "stick", "b": "tweezers", "kind": "through"}], "faces": {}}, "no ring"),
                          ({"category": "apart", "tools": ["dressing_pack"], "relations": [], "faces": {}}, "face"),
                          ({"category": "on_top", "tools": ["sterile_wrap_blue", "stick", "tweezers"],
                            "relations": [{"a": "sterile_wrap_blue", "b": "stick", "kind": "on"},
                                          {"a": "sterile_wrap_blue", "b": "tweezers", "kind": "on"}], "faces": {}},
                           "ONE tool")):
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
        c = self.make(seeded=True)                                    # a new day, a new Collector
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
        for f in ("A", "B"):
            prof.data["tools"]["dressing_pack:" + f]["light"].update(length=640.0, width=420.0, hull=[[-320, -210], [320, -210],
                                                                                                       [320, 210], [-320, 210]])
        area = (73, 54, 780, 421)
        rng = random.Random(5)
        sp = P.Spec("apart", ["dressing_pack", "stick"], faces={"dressing_pack": "A"})
        self.assertIsNone(P.layout(sp, area, prof, rng))             # it does not fit: the card is never used
        c = self.make(seeded=True)
        for f in ("A", "B"):
            c.profiles.data["tools"]["dressing_pack:" + f]["light"].update(
                length=640.0, width=420.0, hull=[[-320, -210], [320, -210], [320, 210], [-320, 210]])
        c.start()
        c.step()
        for _ in range(25):
            self.assertNotIn("dressing_pack", c.next_card()["tools"] if c.next_card() else [])
        # everything giant: no multi-tool card fits at all -> a warning for every category, not a crash
        for t in P.ORDER:
            for f in (P.TOOLS[t]["faces"] or (None,)):
                prof.data["tools"][t if not f else "%s:%s" % (t, f)]["light"].update(
                    length=500.0, width=300.0, hull=[[-250, -150], [250, -150], [250, 150], [-250, 150]])
        info, warns = P.fit_study(area, prof, random.Random(1), samples=3, tries=6)
        self.assertEqual([w.split(":")[0] for w in warns if "NO card fits" in w][:6],
                         ["All apart", "Touching", "On top", "Stacked (3 levels)", "Through a ring", "Cluttered"])
        self.assertEqual(info["clutter"]["max"], 0)
        # a normal tray: clutter (5-6 tools) fits only sometimes; the study says how much
        info, warns = P.fit_study(area, self.make(seeded=True).profiles, random.Random(1), samples=6, tries=14)
        self.assertGreater(info["apart"]["max"], 3)
        self.assertEqual(set(info), set(P.MULTI))

    def test_the_plan_is_computed_in_the_background_and_the_page_gets_it(self):
        c = self.make(seeded=True, enabled=True)
        c.start()
        c.step()
        c.wait_plan(90)
        s = c.snapshot()
        self.assertTrue(150 <= s["estimate"]["scenes"] <= 260, s["estimate"])
        self.assertEqual(s["estimate"]["pictures"], 3 * s["estimate"]["scenes"])
        self.assertGreaterEqual(s["estimate"]["sessions"], 2)
        self.assertEqual(set(c.fit_info), set(P.MULTI))
        self.assertEqual([x["key"] for x in s["categories"]], list(P.MULTI) + ["alone", "empty"])
        self.assertEqual(s["coverage"]["tools"][3]["key"], "scissors_large")
        self.assertEqual(len(s["coverage"]["pairs"]), 9)
        self.assertEqual(s["silhouettes"].keys(), {i["tool"] for i in s["card"]["sketch"]} & set(s["silhouettes"]))
        # stale profiles (another camera view) are said out loud
        c.profiles.data["crop_rect"] = [10, 10, 700, 400]
        self.assertTrue(any("another camera view" in w for w in c.snapshot()["warnings"]))

    # ------------------------------------------------------------------ the gauze ball rolls
    def test_a_rolling_gauze_ball_never_stops_or_discards_a_scene_and_the_same_scene_check_still_works(self):
        c = self.make(rng=3, seeded=True)
        c.start()
        c.step()
        c.card = c._card(P.Spec("alone", ["gauze_ball"]), [{"tool": "gauze_ball", "u": 300.0, "v": 240.0, "angle": 0.0,
                                                             "layer": 0}])
        self.assertTrue(any("can roll" in n for n in c.card["notes"]))
        self.pic.roll = 10.0                                         # it rolls 10 px between two pictures
        self.shoot(c)
        self.assertEqual((c.state, len(c.scenes)), ("ready", 1), c.message)
        self.assertIn("moved a little", c.message)
        with open(os.path.join(c.day_dir, c.scenes[0]["dir"], "scene.json")) as f:
            self.assertGreater(json.load(f)["moved_tiles"], 0)
        self.assertEqual(len(os.listdir(os.path.join(c.day_dir, c.scenes[0]["dir"]))), 10)   # all 3 pictures + files
        # the same arrangement again, rolling the same way: still recognised as the same scene (no crash, no stop)
        c.card = c._card(P.Spec("alone", ["gauze_ball"]), [{"tool": "gauze_ball", "u": 300.0, "v": 240.0, "angle": 0.0,
                                                             "layer": 0}])
        self.shoot(c)
        self.assertEqual(c.state, "same")
        c.keep_same(False)
        # a ball put somewhere else is a new scene even though it rolls
        c.card = c._card(P.Spec("alone", ["gauze_ball"]), [{"tool": "gauze_ball", "u": 520.0, "v": 300.0, "angle": 0.0,
                                                             "layer": 0}])
        self.shoot(c)
        self.assertEqual((c.state, len(c.scenes)), ("ready", 2))
        # the ball scene is a normal alone scene for the counters
        self.assertEqual(c.cov.alone["gauze_ball"], 2)

    def test_dark_sheet_and_dressing_faces_are_balanced_and_written(self):
        c = self.make(rng=6, seeded=True)
        c.profiles.data["tools"]["gauze_ball"]["light"]["contrast"] = {"dE": 6.0, "level": "very_low", "glare": 0.0}
        c.profiles.data["refs"]["dark"] = {"day": "x", "scene": "y"}
        c.profiles.data["tools"]["gauze_ball"]["dark"] = {"contrast": {"dE": 60.0, "level": "good"}, "dark_helps": True}
        self.assertIsNone(c.profiles.next_step0())
        cov = P.Coverage()
        bgs = []
        for _ in range(40):
            bg = P.pick_background(["gauze_ball", "stick"], cov, c.profiles.levels())
            bgs.append(bg)
            cov.seen["gauze_ball"] += 1
            cov.bg["gauze_ball"][bg] += 1
        self.assertAlmostEqual(bgs.count("dark") / 40.0, 0.8, delta=0.06)      # very low contrast: 80 % on the dark sheet
        self.assertEqual(P.pick_background(["stick", "scissors"], cov, c.profiles.levels()), "light")
        c.start()
        c.step()
        c.card = c._card(P.Spec("alone", ["dressing_pack"], faces={"dressing_pack": "B"}),
                         [{"tool": "dressing_pack", "u": 300.0, "v": 240.0, "angle": 30.0, "layer": 0, "face": "B"}])
        self.assertEqual(c.card["title"], "DRESSING ALONE")
        self.assertIn("face B up", c.card["lines"][0]["text"])
        self.shoot(c)
        with open(os.path.join(c.day_dir, c.scenes[0]["dir"], "shot_2.json")) as f:
            tr = json.load(f)["truth"]
        self.assertEqual((tr["dressing_face"], tr["on_tray"][0]["face"], tr["on_tray"][0]["yolo"]), ("B", "B", 7))
        self.assertEqual(c.cov.alone_face, {"A": 0, "B": 1})


if __name__ == "__main__":
    unittest.main()
