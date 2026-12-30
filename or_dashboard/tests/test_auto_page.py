"""The Auto page's files: STOP and Space, only the allowed POSTs, no HTML from the API, and the drawing shared (not copied) with Manual."""
import os
import re
import unittest

STATIC = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "static")


def read(name):
    with open(os.path.join(STATIC, name), encoding="utf-8") as f:
        return f.read()


class AutoPage(unittest.TestCase):
    def test_it_posts_only_to_auto_and_the_arm_stop(self):
        js = read("auto.js")
        self.assertEqual(set(re.findall(r'"(/api/[^"]+)"', js)),
                         {"/api/control/state", "/api/auto/state", "/api/auto/start", "/api/auto/pause", "/api/auto/stop", "/api/auto/handover",
                          "/api/auto/save_layout", "/api/auto/direction", "/api/arm/stop"})
        self.assertNotIn('$("video").addEventListener', js)          # a click on the picture does nothing

    def test_view_js_only_reads(self):
        js = read("view.js")
        self.assertNotIn("POST", js)
        self.assertEqual(set(re.findall(r'fetch\("(/[^"?]+)', js)), {"/api/arm/reach", "/control/stream.mjpg", "/control/frame.jpg"})

    def test_text_never_goes_in_as_html(self):
        for name in ("view.js", "auto.js", "control.js"):
            for bad in ("innerHTML", "insertAdjacentHTML", "document.write"):
                self.assertNotIn(bad, read(name), name)

    def test_the_drawing_is_shared_not_copied(self):
        for name in ("control.js", "auto.js"):
            js = read(name)
            self.assertIn("window.View", js)
            for part in ("createElementNS", "stream.mjpg", "function drawPlan", "#4f9dff"):
                self.assertNotIn(part, js, name)

    def test_the_page_has_stop_and_every_id_the_script_uses(self):
        html = read("auto.html")
        self.assertRegex(html, r'<button[^>]*id="stop"(?![^>]*(disabled|hidden))[^>]*>')
        self.assertIn('<a class="menu-link" href="/">Menu</a>', html)
        self.assertLess(html.index("/static/view.js"), html.index("/static/auto.js"))
        ids = set(re.findall(r'id="([^"]+)"', html))
        for js in (read("auto.js"), read("view.js")):
            for used in re.findall(r'\$\("([^"]+)"\)', js) + re.findall(r'\bput\("([^"]+)"', js):
                self.assertTrue(used in ids or used == "st-", used)


if __name__ == "__main__":
    unittest.main()
