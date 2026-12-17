#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Unit checks of tools/sim_agent.py: validation, CORS / Private Network Access
rules, and a real HTTP round trip with a stand-in simulator (no network to the Pi).

Usage: python tools/test_sim_agent.py
"""

import http.client
import json
import pathlib
import sys
import tempfile
import threading
import time
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import sim_agent  # noqa: E402
from sim_agent import control  # noqa: E402

ORIGIN = "http://10.24.99.215:8080"
ORIGINS = sim_agent.dashboard_origins("10.24.99.215", 8080)
PREFLIGHT = {"host": "127.0.0.1:8765", "origin": ORIGIN, "access-control-request-method": "POST",
             "access-control-request-headers": "content-type,x-motion-dashboard"}
DUMMY = '''import signal, sys, time
print("dummy", *sys.argv[1:], flush=True)
try:
    while True:
        time.sleep(0.05)
except KeyboardInterrupt:
    print("dummy final line", flush=True)
'''


class Pure(unittest.TestCase):
    def test_parse_pi(self):
        self.assertEqual(sim_agent.parse_pi("10.24.99.215"), ("10.24.99.215", 8080))
        self.assertEqual(sim_agent.parse_pi("10.24.99.215:8081"), ("10.24.99.215", 8081))
        for bad in ("", "pi.local", "10.24.99.215:0", "10.24.99.215:x", "10.24.99.256"):
            with self.assertRaises(control.ValidationError, msg=bad):
                sim_agent.parse_pi(bad)

    def test_build_argv(self):
        argv, _ = sim_agent.build_argv("py", "controllers", {"rate_hz": 100}, [1, 2], "10.24.99.215")
        self.assertEqual(argv[3:], ["--pi-host", "10.24.99.215", "--ids", "1,2", "--rate", "100",
                                    "--serve-every", "4", "--duration-s", "0", "--quiet"])
        self.assertTrue(argv[2].endswith("fake_controller.py"))
        argv, _ = sim_agent.build_argv("py", "camera", {}, None, "10.24.99.215")
        self.assertEqual(argv[3:], ["--pi-host", "10.24.99.215", "--rate", "30"])
        argv, _ = sim_agent.build_argv("py", "unity", {"drop_rate": 0.1}, None, "10.24.99.215")
        self.assertIn("--drop-rate", argv)
        for sim, opts, ids in (("shell", {}, None), ("camera", {"rate_hz": "30; rm -rf /"}, None),
                               ("controllers", {}, []), ("controllers", {}, [1, 1]),
                               ("controllers", {}, [0]), ("controllers", {}, ["1,2"]),
                               ("controllers", {}, [1, 2, 3, 4, 5]), ("unity", {"drop_rate": 2}, None)):
            with self.assertRaises(control.ValidationError, msg=(sim, opts, ids)):
                sim_agent.build_argv("py", sim, opts, ids, "10.24.99.215")

    def test_preflight_with_private_network(self):
        code, h = sim_agent.cors_decision("OPTIONS", dict(PREFLIGHT, **{
            "access-control-request-private-network": "true"}), ORIGINS)
        self.assertEqual(code, 204)
        self.assertEqual(h["Access-Control-Allow-Origin"], ORIGIN)
        self.assertEqual(h["Access-Control-Allow-Private-Network"], "true")
        self.assertIn("X-Motion-Dashboard", h["Access-Control-Allow-Headers"])
        code, h = sim_agent.cors_decision("OPTIONS", PREFLIGHT, ORIGINS)
        self.assertNotIn("Access-Control-Allow-Private-Network", h)

    def test_refusals(self):
        bad = [("OPTIONS", dict(PREFLIGHT, origin="http://evil.example")),
               ("OPTIONS", dict(PREFLIGHT, origin="http://10.24.99.215:8081")),
               ("OPTIONS", dict(PREFLIGHT, **{"access-control-request-method": "DELETE"})),
               ("OPTIONS", dict(PREFLIGHT, **{"access-control-request-headers": "authorization"})),
               ("OPTIONS", {k: v for k, v in PREFLIGHT.items() if k != "origin"}),
               ("POST", {"host": "127.0.0.1:8765", "origin": ORIGIN}),               # no header
               ("POST", {"host": "evil.example:8765", "origin": ORIGIN, "x-motion-dashboard": "1"}),
               ("GET", {"host": "127.0.0.1:8765", "origin": "null", "x-motion-dashboard": "1"})]
        for method, headers in bad:
            code, _ = sim_agent.cors_decision(method, headers, ORIGINS)
            self.assertIn(code, (403, 405), msg=(method, headers))
        self.assertEqual(sim_agent.cors_decision("PUT", {"host": "127.0.0.1", "x-motion-dashboard": "1"},
                                                 ORIGINS)[0], 405)
        code, h = sim_agent.cors_decision("POST", {"host": "localhost:8765", "origin": ORIGIN,
                                                   "x-motion-dashboard": "1"}, ORIGINS)
        self.assertIsNone(code)
        self.assertEqual(h["Access-Control-Allow-Origin"], ORIGIN)

    def test_extra_origin(self):
        origins = sim_agent.dashboard_origins("10.24.99.215", 8080, ["http://10.24.99.216:8080/"])
        self.assertIn("http://10.24.99.216:8080", origins)


class Http(unittest.TestCase):
    """The real server on a random port, with a stand-in simulator script."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        dummy = pathlib.Path(cls.tmp.name) / "dummy.py"
        dummy.write_text(DUMMY)
        cls.saved = dict(sim_agent.SCRIPTS)
        for k in sim_agent.SCRIPTS:
            sim_agent.SCRIPTS[k] = str(dummy)       # absolute: replaces tools/<name>
        cls.agent = sim_agent.Agent("127.0.0.1")
        cls.server = sim_agent.serve(cls.agent, ORIGINS, 0)
        cls.port = cls.server.server_address[1]
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.agent.stop("all")
        cls.server.shutdown()
        cls.server.server_close()
        sim_agent.SCRIPTS.update(cls.saved)
        cls.tmp.cleanup()

    def req(self, method, path, body=None, headers=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10)
        h = {"Origin": ORIGIN, "X-Motion-Dashboard": "1", "Content-Type": "application/json"}
        h.update(headers or {})
        h = {k: v for k, v in h.items() if v is not None}
        c.request(method, path, json.dumps(body) if body is not None else None, h)
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, dict(r.getheaders()), json.loads(data) if data else None

    def test_preflight_over_http(self):
        code, h, _ = self.req("OPTIONS", "/start", headers={
            "X-Motion-Dashboard": None, "Content-Type": None, "Access-Control-Request-Method": "POST",
            "Access-Control-Request-Headers": "content-type, x-motion-dashboard",
            "Access-Control-Request-Private-Network": "true"})
        self.assertEqual(code, 204)
        self.assertEqual(h["Access-Control-Allow-Origin"], ORIGIN)
        self.assertEqual(h["Access-Control-Allow-Private-Network"], "true")
        code, h, _ = self.req("OPTIONS", "/start", headers={
            "Origin": "http://evil.example", "Access-Control-Request-Method": "POST"})
        self.assertEqual(code, 403)
        self.assertNotIn("Access-Control-Allow-Origin", h)

    def test_refused_without_header_or_foreign_origin(self):
        self.assertEqual(self.req("GET", "/status", headers={"X-Motion-Dashboard": None})[0], 403)
        self.assertEqual(self.req("POST", "/stop", {"sim": "all"}, {"Origin": "http://evil.example"})[0], 403)
        self.assertEqual(self.req("DELETE", "/status")[0], 405)

    def test_start_status_stop(self):
        code, _, r = self.req("POST", "/start", {"sim": "controllers", "options": {"rate_hz": 50},
                                                  "ids": [3]})
        self.assertEqual(code, 200, r)
        deadline = time.time() + 5
        while time.time() < deadline:
            code, h, st = self.req("GET", "/status")
            if any("dummy --pi-host" in line for line in st["sims"]["controllers"]["output"]):
                break
            time.sleep(0.1)
        self.assertEqual(h["Access-Control-Allow-Origin"], ORIGIN)
        c = st["sims"]["controllers"]
        self.assertEqual(c["state"], "running")
        self.assertIn("--ids", c["args"])
        self.assertEqual(st["laptop_ip"], "127.0.0.1")
        self.assertEqual(self.req("POST", "/stop", {"sim": "all"})[0], 200)
        st = self.req("GET", "/status")[2]["sims"]["controllers"]
        self.assertEqual(st["state"], "stopped")
        time.sleep(0.2)
        self.assertIn("dummy final line", self.req("GET", "/status")[2]["sims"]["controllers"]["output"])

    def test_bad_start(self):
        code, _, r = self.req("POST", "/start", {"sim": "camera", "options": {"rate_hz": 5}})
        self.assertEqual(code, 400)
        self.assertIn("between", r["error"])
        self.assertEqual(self.req("POST", "/start", "[]")[0], 400)


if __name__ == "__main__":
    unittest.main(verbosity=1)
