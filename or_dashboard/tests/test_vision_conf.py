"""The /vision confidence sliders (All tools + one per tool): page -> dashboard -> (answer to every frame) -> agent.
No camera, no model needed."""
import http.client
import json
import threading
import unittest
from http.server import ThreadingHTTPServer
from types import SimpleNamespace

from or_dashboard import server
from or_dashboard.vision_hub import CONF_MAX, CONF_MIN, VisionHub


class HubTests(unittest.TestCase):
    def test_default_is_none_and_value_is_clamped_and_rounded(self):
        h = VisionHub()
        self.assertIsNone(h.conf)
        self.assertEqual(h.set_conf(0.8), 0.8)
        self.assertEqual(h.set_conf("0.9"), 0.9)
        self.assertEqual(h.set_conf(0.123456), 0.12)
        self.assertEqual(h.set_conf(5), CONF_MAX)
        self.assertEqual(h.set_conf(-1), CONF_MIN)
        self.assertEqual(h.snapshot()["conf_set"], CONF_MIN)

    def test_garbage_is_refused(self):
        h = VisionHub()
        for bad in (None, "abc", float("nan"), float("inf"), [1]):
            with self.assertRaises(ValueError):
                h.set_conf(bad)
        self.assertIsNone(h.conf)


INFO = {"info": {"classes": [{"id": 0, "name": "stick", "color": "#3caaff"}, {"id": 1, "name": "scissors", "color": "#78dc5a"},
                             {"id": 2, "name": "round box", "color": "#ff8c3c"}]}}


class PerToolHubTests(unittest.TestCase):
    def hub(self):
        h = VisionHub()
        h.ingest(dict(INFO), None)
        return h

    def test_a_tool_has_its_own_value_and_all_tools_resets_them(self):
        h = self.hub()
        self.assertEqual(h.set_conf(0.9, "stick"), 0.9)
        self.assertEqual(h.set_conf(0.6, "scissors"), 0.6)
        self.assertIsNone(h.conf)
        self.assertEqual(h.conf_cls, {"stick": 0.9, "scissors": 0.6})
        self.assertEqual(h.snapshot()["conf_cls"], {"stick": 0.9, "scissors": 0.6})
        h.set_conf(0.5)                                          # "All tools"
        self.assertEqual((h.conf, h.conf_cls), (0.5, {}))

    def test_unknown_tool_is_refused_once_the_agent_has_reported_its_tools(self):
        h = self.hub()
        with self.assertRaises(ValueError):
            h.set_conf(0.8, "hammer")
        self.assertEqual(h.conf_cls, {})

    def test_before_the_agent_reports_any_tool_name_is_kept_but_limited(self):
        h = VisionHub()
        self.assertEqual(h.set_conf(0.8, "stick"), 0.8)
        with self.assertRaises(ValueError):
            h.set_conf(0.8, "x" * 100)
        with self.assertRaises(ValueError):
            h.set_conf(0.8, 5)


class HttpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.hub = VisionHub()
        cls.hub.ingest(dict(INFO), None)
        cls.srv = ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(SimpleNamespace(vision=cls.hub)))
        cls.port = cls.srv.server_address[1]
        threading.Thread(target=cls.srv.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.srv.shutdown()
        cls.srv.server_close()

    def post(self, path, body, headers=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        c.request("POST", path, body, headers or {})
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, json.loads(data)

    def test_slider_value_reaches_the_hub_and_comes_back_in_the_ingest_answer(self):
        st, j = self.post("/api/vision/conf", json.dumps({"conf": 0.8}))
        self.assertEqual((st, j["ok"], j["conf"]), (200, True, 0.8))
        meta = json.dumps({"info": {}}).encode()
        jpeg = b"\xff\xd8\xff\xd9"
        st, j = self.post("/api/vision/ingest", meta + jpeg, {"X-Meta-Length": str(len(meta))})
        self.assertEqual((st, j["ok"], j["conf"]), (200, True, 0.8))          # what the agent reads
        c = http.client.HTTPConnection("127.0.0.1", self.port)
        c.request("GET", "/api/vision/state")
        self.assertEqual(json.loads(c.getresponse().read())["conf_set"], 0.8)

    def test_one_tool_slider_over_http(self):
        self.post("/api/vision/conf", json.dumps({"conf": 0.5}))
        st, j = self.post("/api/vision/conf", json.dumps({"class": "stick", "conf": 0.9}))
        self.assertEqual((st, j["ok"], j["conf"], j["conf_cls"]), (200, True, 0.9, {"stick": 0.9}))
        meta = json.dumps({"info": dict(INFO["info"])}).encode()
        st, j = self.post("/api/vision/ingest", meta + b"\xff\xd8\xff\xd9", {"X-Meta-Length": str(len(meta))})
        self.assertEqual((j["conf"], j["conf_cls"]), (0.5, {"stick": 0.9}))      # what the agent reads
        st, j = self.post("/api/vision/conf", json.dumps({"class": "hammer", "conf": 0.9}))
        self.assertEqual((st, j["ok"]), (400, False))

    def test_bad_input_is_a_400_and_changes_nothing(self):
        self.hub.set_conf(0.5)
        for body in ('{"conf": "abc"}', "not json", "[1]", '{"nope": 1}'):
            st, j = self.post("/api/vision/conf", body)
            self.assertEqual((st, j["ok"]), (400, False), body)
        self.assertEqual(self.hub.conf, 0.5)

    def test_only_this_pc_may_change_it(self):
        saved = server.LOCAL_ONLY
        server.LOCAL_ONLY = ("10.0.0.99",)                  # pretend 127.0.0.1 is another screen
        try:
            self.hub.set_conf(0.5)
            st, j = self.post("/api/vision/conf", json.dumps({"conf": 0.9}))
            self.assertEqual(st, 403)
            self.assertEqual(self.hub.conf, 0.5)
        finally:
            server.LOCAL_ONLY = saved


class AgentSideTests(unittest.TestCase):
    def test_sink_reads_the_threshold_from_the_dashboards_answer(self):
        from vision_agent.sinks import DashboardSink
        hub = VisionHub()
        srv = ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(SimpleNamespace(vision=hub)))
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        sink = DashboardSink("http://127.0.0.1:%d" % srv.server_address[1])
        self.addCleanup(sink.close)
        sink.submit({"info": {}}, b"\xff\xd8\xff\xd9")
        self.wait(lambda: sink.ok)
        self.assertEqual((sink.conf_all, sink.conf_cls), (None, {}))      # nothing chosen yet: the agent keeps its own
        hub.set_conf(0.9)
        sink.submit(dict(INFO), b"\xff\xd8\xff\xd9")
        self.wait(lambda: sink.conf_all == 0.9)
        hub.set_conf(0.6, "stick")
        sink.submit(dict(INFO), b"\xff\xd8\xff\xd9")
        self.wait(lambda: sink.conf_cls == {"stick": 0.6})
        self.assertEqual((sink.conf_all, sink.conf_cls), (0.9, {"stick": 0.6}))

    def wait(self, cond, secs=5.0):
        import time
        end = time.time() + secs
        while time.time() < end and not cond():
            time.sleep(0.02)

    def agent(self, all_=None, cls=None, base=0.35):
        import numpy as np
        from vision_agent.agent import Agent
        a = Agent.__new__(Agent)
        a.base_conf, a.thresholds, a.default_thr = None, {}, None
        a.detector = SimpleNamespace(conf=base, names={0: "stick", 1: "scissors", 2: "round box"})
        a.sink = SimpleNamespace(conf_all=all_, conf_cls=cls or {})
        a.jpeg_quality, a.stream_width, a.frames = 80, 960, 0
        return a

    def test_agent_uses_each_tools_own_value_and_runs_the_model_at_the_lowest(self):
        a = self.agent(all_=0.5, cls={"stick": 0.9, "scissors": 0.3})
        a.apply_threshold()
        self.assertEqual(a.thresholds, {"stick": 0.9, "scissors": 0.3, "round box": 0.5})
        self.assertEqual(a.detector.conf, 0.3)                  # nothing a slider could still show is lost
        a.sink.conf_cls = {}                                    # "All tools" moved: the own values are gone
        a.apply_threshold()
        self.assertEqual(a.thresholds, {"stick": 0.5, "scissors": 0.5, "round box": 0.5})
        self.assertEqual(a.detector.conf, 0.5)

    def test_nothing_chosen_keeps_the_agents_own_conf_and_no_dashboard_works(self):
        a = self.agent(base=0.4)
        a.apply_threshold()
        self.assertEqual(set(a.thresholds.values()), {0.4})
        a.sink = None                                           # --no-dashboard
        a.apply_threshold()
        self.assertEqual(a.detector.conf, 0.4)

    def test_process_drops_detections_under_their_own_tools_value(self):
        import numpy as np
        from vision_agent.agent import Agent
        from vision_agent.sources import Frame
        mask = np.zeros((40, 60), bool); mask[5:20, 5:20] = True
        raw = [{"class_id": 0, "class_name": "stick", "conf": 0.8, "box": [5., 5., 20., 20.], "mask": mask},
               {"class_id": 1, "class_name": "scissors", "conf": 0.8, "box": [5., 5., 20., 20.], "mask": mask},
               {"class_id": 2, "class_name": "round box", "conf": 0.45, "box": [5., 5., 20., 20.], "mask": mask}]
        a = self.agent(all_=0.4, cls={"stick": 0.9})
        a.detector = lambda img: [dict(d) for d in raw]
        a.detector.conf, a.detector.names = 0.35, {0: "stick", 1: "scissors", 2: "round box"}
        a.apply_threshold()
        small, counts, jpeg, _ = a.process(Frame(np.zeros((40, 60, 3), np.uint8), None, "t", 0.0))
        self.assertEqual(counts, {"scissors": 1, "round box": 1})         # stick 0.80 < its own 0.90
        self.assertEqual(a.class_info()[0], {"id": 0, "name": "stick", "color": "#3caaff"})


if __name__ == "__main__":
    unittest.main()
