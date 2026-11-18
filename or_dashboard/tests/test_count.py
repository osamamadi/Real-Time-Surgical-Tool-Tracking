"""The count rules on their own: start count, running count, kit status, end count, kit editor checks."""
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from or_dashboard import count as C          # noqa: E402

KIT = [{"name": "scissors", "type": 1, "count": 1},
       {"name": "stick", "type": 2, "count": 1},
       {"name": "round box", "type": 3, "count": 1}]


class StartCount(unittest.TestCase):
    def test_all_found(self):
        r = C.start_count(KIT, {1: 1, 2: 1, 3: 1})
        self.assertEqual(r["text"], "3 of 3 found")
        self.assertTrue(r["ok"])
        self.assertEqual(r["detail"], "")

    def test_missing_tool(self):
        r = C.start_count(KIT, {1: 1, 3: 1})
        self.assertEqual(r["text"], "2 of 3 found")
        self.assertEqual(r["detail"], "Missing: stick")
        self.assertFalse(r["ok"])

    def test_extra_tool_not_in_kit_and_one_too_many(self):
        r = C.start_count(KIT, {1: 2, 2: 1, 3: 1, 7: 1})
        self.assertEqual(r["text"], "3 of 3 found")
        self.assertFalse(r["ok"])
        self.assertIn("scissors", r["detail"])
        self.assertIn("camera number 7", r["detail"])

    def test_counts_above_one(self):
        kit = [{"name": "swab", "type": 5, "count": 3}]
        r = C.start_count(kit, {5: 2})
        self.assertEqual((r["text"], r["detail"]), ("2 of 3 found", "Missing: swab"))


class DuringTheRun(unittest.TestCase):
    def test_adds_up(self):
        r = C.live_count(KIT, {1: 1, 3: 1}, {2: 1})
        self.assertEqual((r["on_tray"], r["moved_out"], r["in_kit"]), (2, 1, 3))
        self.assertTrue(r["adds_up"])
        self.assertTrue(r["sentence"].startswith("Adds up: 2 on the tray + 1 moved out = 3"))

    def test_adds_up_but_something_to_check(self):
        r = C.live_count(KIT, {1: 1, 3: 1}, {2: 1}, open_checks=1)
        self.assertIn("1 thing needs checking", r["sentence"])

    def test_does_not_add_up_names_the_tool(self):
        r = C.live_count(KIT, {1: 1}, {2: 1})
        self.assertFalse(r["adds_up"])
        self.assertIn("not seen: round box", r["sentence"])

    def test_extra_tool_breaks_the_sum(self):
        r = C.live_count(KIT, {1: 1, 2: 1, 3: 1, 9: 1}, {})
        self.assertFalse(r["adds_up"])
        self.assertIn("1 tool not in the kit", r["sentence"])

    def test_kit_status_per_tool(self):
        rows = C.kit_rows(KIT, {1: 1, 2: 1}, {3: 1}, next_type=1, check_types={2})
        self.assertEqual([r["status"] for r in rows], ["Next", "Check", "Moved out"])
        rows = C.kit_rows(KIT, {1: 1}, {}, next_type=None)
        self.assertEqual([r["status"] for r in rows], ["On tray", "Missing", "Missing"])
        rows = C.kit_rows(KIT, {1: 1, 4: 1}, {})
        self.assertEqual(rows[-1]["status"], "Check")
        self.assertEqual(rows[-1]["detail"], "not in the kit list")


class EndCount(unittest.TestCase):
    def test_everything_counted_by_the_robot(self):
        start = C.start_count(KIT, {1: 1, 2: 1, 3: 1})
        r = C.end_count(KIT, start, {1: 1, 2: 1, 3: 1}, {1: {"robot": 1}, 2: {"robot": 1}, 3: {"robot": 1}}, [])
        self.assertEqual(r["headline"], "3 of 3 instruments counted")
        self.assertTrue(r["ok"])
        self.assertEqual([x["how"] for x in r["rows"]], ["Robot"] * 3)

    def test_staff_confirmed_is_shown(self):
        r = C.end_count(KIT, None, {1: 1, 2: 1, 3: 1}, {1: {"robot": 1}, 2: {"staff": 1}, 3: {"robot": 1}}, [])
        self.assertEqual(r["rows"][1]["how"], "Staff confirmed")
        self.assertTrue(r["ok"])

    def test_missing_tool_is_a_problem(self):
        start = C.start_count(KIT, {1: 1, 3: 1})
        r = C.end_count(KIT, start, {1: 1, 3: 1}, {}, [])
        self.assertEqual(r["headline"], "2 of 3 instruments counted")
        self.assertFalse(r["ok"])
        self.assertTrue(any("stick: 1 not counted" in p for p in r["problems"]))
        self.assertTrue(any("did not find: stick" in p for p in r["problems"]))

    def test_missed_at_start_but_counted_later_is_only_a_note(self):
        start = C.start_count(KIT, {1: 1, 3: 1})
        r = C.end_count(KIT, start, {1: 1, 2: 1, 3: 1}, {}, [])
        self.assertTrue(r["ok"])
        self.assertTrue(any("did not find: stick" in n for n in r["notes"]))

    def test_unanswered_check_blocks_a_clean_count(self):
        chk = [{"question": "The stick (#2) has not been seen for several looks ..."}]
        r = C.end_count(KIT, None, {1: 1, 2: 1, 3: 1}, {}, chk)
        self.assertFalse(r["ok"])
        self.assertTrue(r["problems"][0].startswith("Please check: The stick"))

    def test_extra_tool_left_the_tray(self):
        r = C.end_count(KIT, None, {1: 1, 2: 1, 3: 1, 8: 1}, {}, [])
        self.assertFalse(r["ok"])
        self.assertEqual(r["headline"], "3 of 3 instruments counted")
        self.assertTrue(any("not in the kit list" in p for p in r["problems"]))

    def test_too_many_of_one_tool(self):
        r = C.end_count(KIT, None, {1: 2, 2: 1, 3: 1}, {}, [])
        self.assertFalse(r["ok"])
        self.assertTrue(any("scissors: 2 counted but the kit has 1" in p for p in r["problems"]))

    def test_still_on_the_tray(self):
        r = C.end_count(KIT, None, {1: 1, 2: 1}, {}, [], on_tray={3: 1})
        self.assertTrue(any("round box: 1 is still on the tray" in p for p in r["problems"]))


class KitEditor(unittest.TestCase):
    def test_valid_kit(self):
        kit, err = C.clean_kit([{"name": " scissors ", "type": "4", "count": "2"}])
        self.assertIsNone(err)
        self.assertEqual(kit, [{"name": "scissors", "type": 4, "count": 2}])

    def test_rejects_bad_rows(self):
        self.assertIsNotNone(C.clean_kit([])[1])
        self.assertIsNotNone(C.clean_kit([{"name": "", "type": 1, "count": 1}])[1])
        self.assertIsNotNone(C.clean_kit([{"name": "a", "type": None, "count": 1}])[1])
        self.assertIsNotNone(C.clean_kit([{"name": "a", "type": 1, "count": 0}])[1])
        self.assertIn("used twice", C.clean_kit([{"name": "a", "type": 1, "count": 1},
                                                 {"name": "b", "type": 1, "count": 1}])[1])


if __name__ == "__main__":
    unittest.main()
