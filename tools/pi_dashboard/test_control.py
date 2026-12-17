#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Unit checks of the dashboard's process control: validation, argv building,
env files and the start/stop rules (systemctl is replaced by a fake; no root).

Usage: python tools/pi_dashboard/test_control.py
"""

import pathlib
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import control  # noqa: E402

GOOD = {"unity_host": "10.24.99.20",
        "controllers": [{"id": 1, "slot": 1, "person": 1, "hand": "R"},
                        {"id": 7, "slot": 2, "person": 0, "hand": "l"}],
        "result_timeout_ms": 40, "cue_cutoff_ms": 35, "shoulder_width_m": 0.4,
        "grip_forward_m": 0.35}


def cfg(**changes):
    out = {k: (list(v) if isinstance(v, list) else v) for k, v in GOOD.items()}
    out.update(changes)
    return out


class Validation(unittest.TestCase):
    def test_good_config_and_argv(self):
        c = control.validate_pi_node(cfg())
        self.assertEqual(c["controllers"][1]["hand"], "L")
        self.assertEqual(control.pi_node_argv(c), [
            "--unity-host", "10.24.99.20", "--controller", "1:1:1:R", "--controller", "7:2:0:L",
            "--result-timeout-ms", "40", "--cue-cutoff-ms", "35", "--shoulder-width-m", "0.4",
            "--grip-forward-m", "0.35"])

    def test_numbers_as_strings(self):
        c = control.validate_pi_node(cfg(controllers=[{"id": "3", "slot": "4", "person": "2",
                                                       "hand": "R"}]))
        self.assertEqual(c["controllers"][0], {"id": 3, "slot": 4, "person": 2, "hand": "R"})

    def test_bad_ips(self):
        for ip in ("", "10.24.99", "10.24.99.256", "010.1.1.1", "10.0.0.1; rm -rf /",
                   "host.local", "0.0.0.0", "224.0.0.1", "255.255.255.255", "::1", None):
            with self.assertRaises(control.ValidationError, msg=ip):
                control.validate_pi_node(cfg(unity_host=ip))
        self.assertEqual(control.validate_pi_node(cfg(unity_host=" 127.0.0.1 "))["unity_host"],
                         "127.0.0.1")

    def test_bad_controllers(self):
        bad = [[], [{"id": 0, "slot": 1, "person": 0, "hand": "R"}],
               [{"id": 1, "slot": 5, "person": 0, "hand": "R"}],
               [{"id": 1, "slot": 0, "person": 0, "hand": "R"}],
               [{"id": 1, "slot": 1, "person": 0, "hand": "X"}],
               [{"id": 1.5, "slot": 1, "person": 0, "hand": "R"}],
               [{"id": "1:1", "slot": 1, "person": 0, "hand": "R"}],
               [{"id": True, "slot": 1, "person": 0, "hand": "R"}],
               [{"id": 1, "slot": 1, "person": -1, "hand": "R"}],
               [{"id": 1, "slot": 1, "person": 0, "hand": "R"},
                {"id": 1, "slot": 2, "person": 0, "hand": "R"}],
               [{"id": i, "slot": 1, "person": 0, "hand": "R"} for i in range(1, 6)],
               "1:1:1:R", [None]]
        for rows in bad:
            with self.assertRaises(control.ValidationError, msg=repr(rows)):
                control.validate_pi_node(cfg(controllers=rows))

    def test_duplicate_message_names_id(self):
        rows = [{"id": 4, "slot": 1, "person": 0, "hand": "R"},
                {"id": 4, "slot": 2, "person": 0, "hand": "R"}]
        with self.assertRaisesRegex(control.ValidationError, "ID 4 is used twice"):
            control.validate_pi_node(cfg(controllers=rows))

    def test_bad_numbers(self):
        for key, value in (("result_timeout_ms", 0), ("result_timeout_ms", "nan"),
                           ("result_timeout_ms", "40ms"), ("cue_cutoff_ms", -1),
                           ("shoulder_width_m", 0), ("grip_forward_m", 9), ("grip_forward_m", None)):
            with self.assertRaises(control.ValidationError, msg=(key, value)):
                control.validate_pi_node(cfg(**{key: value}))

    def test_sim_argv(self):
        u = control.validate_sim("unity", {"hit_every_s": "2", "miss_every_s": 3.1, "drop_rate": 0})
        self.assertEqual(control.sim_argv("unity", u), [
            "--hit-every", "2", "--miss-every", "3.1", "--drop-rate", "0", "--quiet"])
        c = control.validate_sim("controllers", {})
        self.assertEqual(control.sim_argv("controllers", c, [1, 7]), [
            "--pi-host", "127.0.0.1", "--ids", "1,7", "--rate", "200", "--serve-every", "4",
            "--duration-s", "0", "--quiet"])
        cam = control.validate_sim("camera", {"rate_hz": 60})
        self.assertEqual(control.sim_argv("camera", cam), ["--pi-host", "127.0.0.1", "--rate", "60"])
        for kind, opts in (("camera", {"rate_hz": 10}), ("unity", {"drop_rate": 1}),
                           ("controllers", {"rate_hz": 0}), ("nope", {})):
            with self.assertRaises(control.ValidationError):
                control.validate_sim(kind, opts)

    def test_env_file(self):
        text = control.env_file_text("PI_NODE_ARGS", control.pi_node_argv(
            control.validate_pi_node(cfg())))
        self.assertTrue(text.startswith('PI_NODE_ARGS="--unity-host 10.24.99.20 '))
        for tok in ("a b", "$(id)", "x;y", '"', "`id`", "a\nb", ""):
            with self.assertRaises(control.ValidationError, msg=tok):
                control.env_file_text("X", ["--ok", tok])


class FakeSystemd:
    """Records systemctl calls and answers `systemctl show` like systemd."""

    def __init__(self):
        self.calls = []
        self.active = set()
        self.fail_start = False

    def __call__(self, argv, timeout=10.0):
        self.calls.append(argv)
        if argv[0] == "journalctl":
            return 0, "line 1\nbind failed: address in use\n", ""
        if argv[1] == "show":
            units = [a for a in argv if a.endswith(".service")]
            blocks = []
            for u in units:
                on = u in self.active
                failed = self.fail_start and u == control.PI_UNIT
                blocks.append(f"Id={u}\nLoadState=loaded\n"
                              f"ActiveState={'active' if on else 'failed' if failed else 'inactive'}\n"
                              f"SubState=running\nResult={'exit-code' if failed else 'success'}\n"
                              "ExecMainStatus=0\nActiveEnterTimestamp=@1700000000\nInvocationID=ab\n")
            return 0, "\n".join(blocks), ""
        verb, unit = argv[-2], argv[-1]
        if verb in ("start", "restart"):
            if not (self.fail_start and unit == control.PI_UNIT):
                self.active.add(unit)
        elif verb == "stop":
            self.active.discard(unit)
        return 0, "", ""

    def verbs(self):
        return [(a[-2], a[-1]) for a in self.calls if a[0] == "systemctl" and a[1] != "show"]


class Flow(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.sd = FakeSystemd()
        self.info = {}
        self.devs = {"controllers": [], "unity": {}, "camera": {}}
        self.ctl = control.Control(config_dir=self.tmp.name, runner=self.sd,
                                   sysinfo=lambda: self.info, devices=lambda: self.devs)
        self.dir = pathlib.Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def run_pi(self, cfg_):
        self.info = {"pi_node": {"running": True, "pid": 999999,
                                 "config": {"unity_host": cfg_["unity_host"],
                                            "controllers": {c["id"]: c for c in cfg_["controllers"]}}}}

    def test_start_writes_env_and_starts_unit(self):
        self.ctl.pi_node("start", cfg())
        env = (self.dir / "pi_node.env").read_text()
        self.assertIn("--controller 7:2:0:L", env)
        self.assertIn(("start", control.PI_UNIT), self.sd.verbs())
        self.assertEqual(self.ctl.saved_pi()["unity_host"], "10.24.99.20")

    def test_invalid_config_starts_nothing(self):
        with self.assertRaises(control.ValidationError):
            self.ctl.pi_node("start", cfg(unity_host="10.24.99.300"))
        self.assertEqual(self.sd.verbs(), [])
        self.assertFalse((self.dir / "pi_node.env").exists())

    def test_immediate_exit_is_reported(self):
        self.sd.fail_start = True
        with self.assertRaisesRegex(control.ControlError, "address in use"):
            self.ctl.pi_node("start", cfg())

    def test_stop_with_real_controllers_needs_confirmation(self):
        self.ctl.pi_node("start", cfg())
        self.devs["controllers"] = [{"id": 1, "state": "connected", "ip": "10.24.99.31"}]
        with self.assertRaises(control.ControlError) as ctx:
            self.ctl.pi_node("stop")
        self.assertTrue(ctx.exception.extra.get("need_confirm"))
        self.ctl.pi_node("stop", confirm=True)
        self.assertNotIn(control.PI_UNIT, self.sd.active)

    def test_simulated_controllers_need_no_confirmation(self):
        self.ctl.pi_node("start", cfg())
        self.devs["controllers"] = [{"id": 1, "state": "connected", "ip": "127.0.0.1"}]
        self.ctl.pi_node("stop")

    def test_second_start_refused(self):
        self.ctl.pi_node("start", cfg())
        with self.assertRaises(control.ControlError):
            self.ctl.pi_node("start", cfg())

    def test_fake_unity_only_for_loopback(self):
        self.run_pi(cfg())
        with self.assertRaisesRegex(control.ControlError, "127.0.0.1"):
            self.ctl.sim("unity", "start", {})
        self.run_pi(cfg(unity_host="127.0.0.1"))
        self.ctl.sim("unity", "start", {})
        self.assertIn(("restart", "motion-sim@fake_unity.service"), self.sd.verbs())

    def test_demo_starts_and_stops_what_it_started(self):
        self.sd_start_hook()
        result = self.ctl.run_demo()
        self.assertTrue(result["started_pi_node"])
        self.assertIn("--unity-host 127.0.0.1", (self.dir / "pi_node.env").read_text())
        env = (self.dir / "sim-fake_controller.env").read_text()
        self.assertIn("--pi-host 127.0.0.1 --ids 1,2", env)
        self.assertEqual(self.ctl.summary()["demo"], True)
        self.ctl.stop_demo()
        self.assertEqual(self.sd.active, set())
        self.assertFalse(self.ctl.demo()["active"])

    def test_demo_keeps_a_pi_node_it_did_not_start(self):
        self.ctl.pi_node("start", cfg(unity_host="127.0.0.1"))
        self.run_pi(cfg(unity_host="127.0.0.1"))
        self.assertFalse(self.ctl.run_demo()["started_pi_node"])
        self.ctl.stop_demo()
        self.assertEqual(self.sd.active, {control.PI_UNIT})

    def test_demo_asks_before_replacing_a_real_test(self):
        self.ctl.pi_node("start", cfg())
        self.run_pi(cfg())
        with self.assertRaises(control.ControlError) as ctx:
            self.ctl.run_demo()
        self.assertTrue(ctx.exception.extra.get("need_force"))
        self.devs["controllers"] = [{"id": 1, "state": "connected", "ip": "10.24.99.31"}]
        with self.assertRaisesRegex(control.ControlError, "Real controllers"):
            self.ctl.run_demo(force=True)

    def test_sim_controllers_skip_real_ids(self):
        self.run_pi(cfg(unity_host="127.0.0.1"))
        self.devs["controllers"] = [{"id": 1, "state": "connected", "ip": "10.24.99.31"}]
        self.ctl.sim("controllers", "start", {})
        self.assertIn("--ids 7 ", (self.dir / "sim-fake_controller.env").read_text())

    def test_laptop_demo_starts_pi_node_for_the_laptop_only(self):
        self.sd_start_hook(unity_host="10.27.97.196")
        r = self.ctl.run_demo(laptop_ip="10.27.97.196")
        self.assertTrue(r["started_pi_node"])
        self.assertEqual(r["ids"], [1, 2])
        self.assertIn("--unity-host 10.27.97.196", (self.dir / "pi_node.env").read_text())
        self.assertEqual(self.sd.active, {control.PI_UNIT})       # no simulator on the Pi
        self.assertFalse((self.dir / "pi_node.json").exists())    # the real settings stay
        self.ctl.set_remote(True, "10.27.97.196", ["unity", "controllers", "camera"])
        s = self.ctl.summary()
        self.assertTrue(s["simulation"] and s["demo"])
        self.assertEqual(s["demo_where"], "laptop")
        self.ctl.stop_demo()
        self.assertEqual(self.sd.active, set())
        self.assertFalse(self.ctl.summary()["simulation"])

    def test_laptop_demo_asks_before_replacing_another_unity(self):
        self.ctl.pi_node("start", cfg(unity_host="127.0.0.1"))
        self.run_pi(cfg(unity_host="127.0.0.1"))
        with self.assertRaises(control.ControlError) as ctx:
            self.ctl.run_demo(laptop_ip="10.27.97.196")
        self.assertTrue(ctx.exception.extra.get("need_force"))
        with self.assertRaises(control.ValidationError):
            self.ctl.run_demo(laptop_ip="10.27.97.300")

    def test_remote_report_expires_and_is_validated(self):
        self.ctl.set_remote(True, "10.27.97.196", ["unity"])
        self.assertTrue(self.ctl.remote()["active"])
        self.ctl._remote["t"] -= control.REMOTE_TTL_S + 1
        self.assertFalse(self.ctl.remote()["active"])
        for ip, sims in (("10.27.97.999", []), ("10.27.97.196", ["rm -rf"])):
            with self.assertRaises(control.ValidationError):
                self.ctl.set_remote(True, ip, sims)

    def test_laptop_controllers_are_not_real(self):
        self.ctl.pi_node("start", cfg())
        self.ctl.set_remote(True, "10.27.97.196", ["controllers"])
        self.devs["controllers"] = [{"id": 1, "state": "connected", "ip": "10.27.97.196"}]
        self.ctl.pi_node("stop")      # no confirmation needed

    def sd_start_hook(self, unity_host="127.0.0.1"):
        """When the fake systemd starts pi-node, the fake sysinfo sees the process."""
        orig = self.sd.__call__

        def runner(argv, timeout=10.0):
            res = orig(argv, timeout)
            if argv[-2:] == ["start", control.PI_UNIT]:
                self.run_pi(control.validate_pi_node({**control.DEFAULT_PI,
                                                      "unity_host": unity_host}))
            if argv[-2:] == ["stop", control.PI_UNIT]:
                self.info = {}
            return res
        self.ctl.run = runner


if __name__ == "__main__":
    unittest.main(verbosity=1)
