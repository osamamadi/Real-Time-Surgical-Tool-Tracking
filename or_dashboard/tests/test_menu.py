"""The start menu and the page routes: "/" is the menu, "/manual" the main page, every page links back to the menu, and
/api/menu/* and /api/auto/* reach the control object. A stub control and a free port: no camera, no robot."""
import http.client
import json
import os
import threading
import types
import unittest
from unittest import mock

from or_dashboard import server

MENU_LINK = '<a class="menu-link" href="/">Menu</a>'
STATE = {"modes": [{"key": k, "title": k, "href": "/" + k, "ok": k == "auto", "why": "" if k == "auto" else "Auto is running"}
                   for k in ("manual", "auto", "collect", "calib")], "busy": "Auto is running", "robot": "link up"}


class StubControl:
    def __init__(self):
        self.seen = []

    def http_get(self, h, path, query):
        self.seen.append(("GET", path))
        return h._json(STATE if path == "/api/menu/state" else {"state": "idle"})

    def http_post(self, h, path):
        body = h.rfile.read(int(h.headers.get("Content-Length") or 0))
        self.seen.append(("POST", path, json.loads(body or b"{}")))
        return h._json({"ok": True, "error": "", "message": ""})


class MenuTest(unittest.TestCase):
    def setUp(self):
        self.control = StubControl()
        self.engine = types.SimpleNamespace(control=self.control, usb=object(), collector=object())
        self.httpd = server.serve(self.engine, host="127.0.0.1", port=0)
        self.port = self.httpd.server_address[1]
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def tearDown(self):
        self.httpd.shutdown()
        self.httpd.server_close()

    def req(self, path, method="GET", body=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        try:
            c.request(method, path, body=None if body is None else json.dumps(body))
            r = c.getresponse()
            return r.status, r.read().decode("utf-8"), r.getheader("Content-Type")
        finally:
            c.close()

    def test_the_menu_is_the_start_page_with_the_four_modes(self):
        for path in ("/", "/index.html", "/?x=1"):
            st, html, ctype = self.req(path)
            self.assertEqual(st, 200)
            self.assertTrue(ctype.startswith("text/html"))
            at = [html.index('data-mode="%s" href="%s"' % (k, href)) for k, href in
                  (("manual", "/manual"), ("auto", "/auto"), ("collect", "/collect"), ("calib", "/calib"))]
            self.assertEqual(at, sorted(at))
            self.assertEqual(html.count('class="mode"'), 4)
        for name in ("menu.js", "menu.css"):
            self.assertEqual(self.req("/static/" + name)[0], 200, name)

    def test_the_menu_page_never_sends_a_command_and_shows_api_text_as_text(self):
        js = self.req("/static/menu.js")[1]
        self.assertIn("/api/menu/state", js)
        for bad in ("innerHTML", "insertAdjacentHTML", "POST", "/api/arm", "/api/auto"):
            self.assertNotIn(bad, js, bad)

    def test_manual_is_the_main_page(self):
        st, html, _ = self.req("/manual")
        self.assertEqual(st, 200)
        self.assertIn("<title>Control</title>", html)
        self.assertLess(html.index('src="/static/view.js"'), html.index('src="/static/control.js"'))

    def test_every_page_has_the_menu_link(self):
        for path in ("/manual", "/collect", "/calib", "/usb"):
            st, html, _ = self.req(path)
            self.assertEqual((st, html.count(MENU_LINK), html.count('href="/"')), (200, 1, 1), path)

    def test_files_that_are_missing_are_a_clean_404(self):
        with mock.patch.dict(server.PAGES, {"/auto": "not_made_yet.html"}), mock.patch.dict(server.FILES, {"not_made_yet.js": "text/css"}):
            self.assertEqual(self.req("/auto")[:2], (404, "not found"))
            self.assertEqual(self.req("/static/not_made_yet.js")[0], 404)
        self.assertEqual(server.PAGES["/auto"], "auto.html")
        for name in ("auto.js", "auto.css", "view.js"):
            self.assertIn(name, server.FILES)
            self.assertEqual(self.req("/static/" + name)[0], 200 if os.path.exists(os.path.join(server.STATIC, name)) else 404, name)

    def test_menu_and_auto_calls_reach_control(self):
        st, body, _ = self.req("/api/menu/state")
        self.assertEqual((st, json.loads(body)), (200, STATE))
        self.assertEqual(json.loads(self.req("/api/auto/state")[1]), {"state": "idle"})
        for act in ("start", "pause", "stop", "handover", "save_layout"):
            self.assertTrue(json.loads(self.req("/api/auto/" + act, "POST", {})[1])["ok"], act)
        self.req("/api/auto/direction", "POST", {"direction": "tray_to_table"})
        self.assertEqual(self.control.seen[:2], [("GET", "/api/menu/state"), ("GET", "/api/auto/state")])
        self.assertEqual(self.control.seen[-1], ("POST", "/api/auto/direction", {"direction": "tray_to_table"}))
        self.assertEqual(len(self.control.seen), 8)

    def test_the_menu_state_is_read_only_and_without_control_it_is_a_404(self):
        self.assertEqual(self.req("/api/menu/state", "POST", {})[0], 404)
        self.engine.control = None
        for path in ("/api/menu/state", "/api/auto/state"):
            self.assertEqual(self.req(path)[0], 404, path)
        self.assertEqual(self.req("/api/auto/start", "POST", {})[0], 404)


if __name__ == "__main__":
    unittest.main()
