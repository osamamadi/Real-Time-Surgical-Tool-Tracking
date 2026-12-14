"""The 9-tool chain: class ids, the ring-tool family (class from the card + the size), 9-tool cards (several tops), the
YOLO export names, tools.json / the /collect registry agree."""
import json
import os
import sys
import unittest

import numpy as np

VISION = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, VISION)
sys.path.insert(0, os.path.dirname(os.path.dirname(VISION)))

import common  # noqa: E402
import family  # noqa: E402
import label_common as L  # noqa: E402
import make_annotation_pack  # noqa: E402
import sam3_engine as E  # noqa: E402

NAMES = ["stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers", "gauze_ball", "dressing_pack",
         "sterile_wrap_blue"]


def blob(length, h=12):
    m = np.zeros((200, 500), bool)
    m[90:90 + h, 20:20 + length] = True
    return m


class Registry(unittest.TestCase):
    def test_class_ids_old_unchanged_new_3_to_8(self):
        self.assertEqual(common.YOLO_NAMES, NAMES)
        self.assertEqual([common.TOOLS[t]["yolo"] for t in NAMES], list(range(9)))
        self.assertEqual([common.TOOLS[t]["type"] for t in NAMES], list(range(1, 10)))

    def test_tools_json_and_the_collect_registry_agree(self):
        from or_dashboard import collect_plan as P
        with open(os.path.join(os.path.dirname(VISION), "tools.json")) as f:
            tj = json.load(f)["tools"]
        for t in NAMES:
            self.assertEqual(tj[str(common.TOOLS[t]["type"])]["name"], t)
            self.assertEqual(P.TOOLS[t]["yolo"], common.TOOLS[t]["yolo"])
            self.assertEqual(P.TYPES[t], common.TOOLS[t]["type"])
        self.assertEqual(list(P.ORDER), NAMES)

    def test_the_ring_tools_share_one_sam_prompt_and_the_others_have_their_own(self):
        self.assertEqual(common.FAMILY["scissors"], ["scissors", "scissors_large", "scissors_small"])
        self.assertEqual(common.TOOLS["scissors_large"]["prompts"], [])
        for t in ("tweezers", "gauze_ball", "dressing_pack", "sterile_wrap_blue"):
            self.assertTrue(common.TOOLS[t]["prompts"])
        seg = E.FakeSegmenter()                                         # the loops over TOOLS cope with empty prompt lists
        from PIL import Image
        dets, _ = E.detect(seg, Image.new("RGB", (400, 300)), None, modes=("text",))
        self.assertEqual(sorted(d["tool"] for d in dets), sorted(E.FakeSegmenter.DEFAULT))


class Family(unittest.TestCase):
    LEN = {"scissors": 160.0, "scissors_large": 230.0, "scissors_small": 110.0}

    def dets(self, *lengths):
        return [{"tool": "scissors", "score": 0.9 - 0.1 * i, "_mask": blob(n)} for i, n in enumerate(lengths)]

    def test_one_ring_tool_on_the_card_gets_its_class_from_the_card(self):
        d = family.reassign(self.dets(228), ["stick", "scissors_large"], self.LEN)
        self.assertEqual(d[0]["tool"], "scissors_large")
        d = family.reassign(self.dets(108), ["scissors_small"], self.LEN)
        self.assertEqual(d[0]["tool"], "scissors_small")

    def test_two_ring_tools_are_told_apart_by_length(self):
        d = family.reassign(self.dets(112, 226), ["scissors_large", "scissors_small", "tweezers"], self.LEN)
        self.assertEqual([x["tool"] for x in d], ["scissors_small", "scissors_large"])
        self.assertFalse(any(x.get("unsure_class") for x in d))
        self.assertIn("card + size", d[0]["class_from"])
        d = family.reassign(self.dets(165, 108, 228), ["scissors", "scissors_large", "scissors_small"], self.LEN)
        self.assertEqual([x["tool"] for x in d], ["scissors", "scissors_small", "scissors_large"])

    def test_close_sizes_or_missing_step0_mark_the_class_unsure(self):
        d = family.reassign(self.dets(165), ["scissors", "scissors_small"], dict(self.LEN, scissors_small=150.0))
        self.assertTrue(d[0].get("unsure_class"))
        d = family.reassign(self.dets(165, 110), ["scissors", "scissors_small"], {})
        self.assertTrue(all(x.get("unsure_class") for x in d))

    def test_nothing_changes_without_a_ring_tool_on_the_card(self):
        d = family.reassign(self.dets(165), ["stick"], self.LEN)
        self.assertEqual(d[0]["tool"], "scissors")                        # the disagreement with the card shows as before


class NineToolCards(unittest.TestCase):
    CARD = {"title": "STACK OF THREE", "category": "stacked", "tools": ["sterile_wrap_blue", "dressing_pack", "gauze_ball"],
            "top": None, "under": None, "relation": "stacked", "tops": ["dressing_pack", "gauze_ball"],
            "unders": ["sterile_wrap_blue", "dressing_pack"]}

    def test_card_of_reads_the_9_tool_truth_and_the_old_one(self):
        sj = {"category": "stacked", "card": {"title": "STACK OF THREE"},
              "truth": {"on_tray": [{"tool": "stick"}, {"tool": "gauze_ball"}], "top_tool": None, "under_tool": None,
                        "relation": "stacked", "relations": [{"a": "gauze_ball", "b": "stick", "kind": "on"}],
                        "tops": ["gauze_ball"], "unders": ["stick"], "faces": {}, "background": "dark"}}
        c = L.card_of(sj)
        self.assertEqual((c["tops"], c["unders"], c["background"]), (["gauze_ball"], ["stick"], "dark"))
        old = L.card_of({"category": "on_top", "card": {}, "truth": {"on_tray": [{"tool": "stick"}], "top_tool": "stick",
                                                                      "under_tool": "scissors", "relation": "on"}})
        self.assertNotIn("tops", old)

    def test_sam_may_miss_a_top_but_not_name_a_wrong_one(self):
        tools = self.CARD["tools"]
        self.assertTrue(L.compare(self.CARD, tools, None, [])["top_ok"] is True)                     # saw no top: fine
        self.assertTrue(L.compare(self.CARD, tools, "gauze_ball", ["gauze_ball"])["top_ok"])
        bad = L.compare(self.CARD, tools, "sterile_wrap_blue", ["sterile_wrap_blue"])
        self.assertFalse(bad["top_ok"])
        self.assertTrue(bad["disagree"])
        old = {"tools": ["stick", "scissors"], "top": "stick", "under": "scissors", "relation": "on"}      # old cards: exact
        self.assertFalse(L.compare(old, old["tools"], None)["top_ok"])
        self.assertTrue(L.compare(old, old["tools"], "stick")["top_ok"])

    def test_categories_include_the_new_ones(self):
        for c in ("stacked", "clutter", "step0"):
            self.assertIn(c, L.CATEGORIES)

    def test_the_annotation_pack_names_all_9_classes(self):
        self.assertEqual(list(make_annotation_pack.COLORS), NAMES)
        text = make_annotation_pack.README.format(n=3, day="x", classes=" - ".join("`%s` (%s)" % kv
                                                                                    for kv in make_annotation_pack.CLASS_HELP))
        for t in NAMES:
            self.assertIn("`%s`" % t, text)


if __name__ == "__main__":
    unittest.main()
