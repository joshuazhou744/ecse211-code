"""Unit and integration tests for devtools server, controller, worker, and script_options."""

from __future__ import annotations

import http.client
import json
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest
import sys

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
PROJECT_DIR = PACKAGE_ROOT.parent

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

from final_project.devtools.controller import (  # noqa: E402
    RobotController,
    available_scripts,
    missing_configuration,
)
from final_project.devtools.script_options import (  # noqa: E402
    MAP_STREET_SCRIPT,
    panel_options,
    parse_script_options,
)
from final_project.devtools.server import (  # noqa: E402
    MAX_BODY_BYTES,
    create_server,
    is_allowed_host,
)
from final_project.mapping import results as map_results  # noqa: E402


class TestStaticAnalysisAndDiscovery(unittest.TestCase):
    """Tests for AST missing_configuration(), available_scripts(), and script_options.py."""

    def test_missing_configuration_reads_config_via_ast(self) -> None:
        missing = missing_configuration(PACKAGE_ROOT / "config.py")
        self.assertIsInstance(missing, list)
        self.assertEqual(missing, [])
        for name in missing:
            self.assertTrue(name.isupper())

        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / "config.py"
            cfg.write_text(
                "CALIBRATED = 42\n"
                "NEEDS_CAL = None\n"
                "ANNOTATED_NONE: float | None = None\n"
                "_PRIVATE = None\n"
                "lowercase_var = None\n",
                encoding="utf-8",
            )
            self.assertEqual(missing_configuration(cfg), ["NEEDS_CAL", "ANNOTATED_NONE"])

    def test_available_scripts_excludes_devtools_mapping_tests_and_outside_symlinks(self) -> None:
        scripts = available_scripts(PACKAGE_ROOT)
        self.assertIn("scripts/check_environment.py", scripts)
        self.assertIn("scripts/map_street.py", scripts)
        for s in scripts:
            self.assertFalse(s.startswith("devtools/"), f"Unexpected devtools script: {s}")
            self.assertFalse(s.startswith("mapping/"), f"Unexpected mapping script: {s}")
            self.assertFalse(s.startswith("tests/"), f"Unexpected tests script: {s}")
            self.assertNotIn(s, {"config.py", "drive.py", "odometer.py", "movement.py"})

        # Verify symlinks pointing outside root are excluded
        with tempfile.TemporaryDirectory() as tmp_root, tempfile.TemporaryDirectory() as tmp_out:
            root = Path(tmp_root)
            (root / "scripts").mkdir()
            good = root / "scripts" / "good.py"
            good.write_text("print('ok')\n", encoding="utf-8")

            outside = Path(tmp_out) / "escape.py"
            outside.write_text("print('escape')\n", encoding="utf-8")
            os.symlink(outside, root / "scripts" / "link_outside.py")

            discovered = available_scripts(root)
            self.assertEqual(discovered, ["scripts/good.py"])

    def test_script_options_parsing_and_map_street_filtering(self) -> None:
        map_path = PACKAGE_ROOT / MAP_STREET_SCRIPT
        all_opts = parse_script_options(map_path)
        all_names = {opt["name"] for opt in all_opts}
        for expected in ("--scenario", "--budget", "--start-at-entrance", "--hardware"):
            self.assertIn(expected, all_names)

        demo_opts = panel_options(MAP_STREET_SCRIPT, map_path, simulate=True)
        self.assertEqual(
            [opt["name"] for opt in demo_opts],
            ["--scenario", "--budget", "--start-at-entrance"],
        )
        scenario_opt = demo_opts[0]
        self.assertEqual(scenario_opt["kind"], "choice")
        self.assertIn("default", scenario_opt["choices"])

        live_opts = panel_options(MAP_STREET_SCRIPT, map_path, simulate=False)
        self.assertEqual(
            [opt["name"] for opt in live_opts],
            ["--s1", "--s2", "--traverse"],
        )
        self.assertTrue(all(not opt["required"] and opt["count"] == 2 for opt in live_opts[:2]))
        self.assertEqual(live_opts[-1]["kind"], "flag")

    def test_is_allowed_host(self) -> None:
        self.assertTrue(is_allowed_host("localhost"))
        self.assertTrue(is_allowed_host("localhost:8765"))
        self.assertTrue(is_allowed_host("127.0.0.1"))
        self.assertTrue(is_allowed_host("127.0.0.1:8766"))
        self.assertFalse(is_allowed_host(None))
        self.assertFalse(is_allowed_host(""))
        self.assertFalse(is_allowed_host("evil.example.com"))
        self.assertFalse(is_allowed_host("192.168.50.5:8765"))
        self.assertFalse(is_allowed_host("localhost:notaport"))


class TestWorkbenchHTTPServer(unittest.TestCase):
    """Integration tests against a live local ControlHTTPServer in demo mode."""

    def setUp(self) -> None:
        self.token = "test-token-0123456789abcdef"
        self.controller = RobotController(simulate=True, root=PACKAGE_ROOT)
        self.server = create_server(
            port=0,
            simulate=True,
            controller=self.controller,
            token=self.token,
        )
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(
            target=self.server.serve_forever,
            kwargs={"poll_interval": 0.05},
            daemon=True,
        )
        self.thread.start()

    def tearDown(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self.controller.shutdown()
        self.thread.join(timeout=3.0)

    def _request(
        self,
        method: str,
        path: str,
        body: bytes | dict | None = None,
        headers: dict[str, str] | None = None,
        use_token: bool = True,
        host: str | None = None,
    ) -> tuple[int, dict[str, str], bytes]:
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10)
        req_headers: dict[str, str] = {}
        if host is not None:
            req_headers["Host"] = host
        if method == "POST" and use_token:
            req_headers["X-Control-Token"] = self.token
        if isinstance(body, dict):
            raw_body = json.dumps(body).encode("utf-8")
            req_headers["Content-Type"] = "application/json"
        elif isinstance(body, bytes):
            raw_body = body
        else:
            raw_body = b""
        if headers:
            req_headers.update(headers)

        try:
            conn.request(method, path, body=raw_body, headers=req_headers)
            resp = conn.getresponse()
            data = resp.read()
            resp_headers = {k.lower(): v for k, v in resp.getheaders()}
            return resp.status, resp_headers, data
        finally:
            conn.close()

    def _wait_idle(self, timeout: float = 10.0) -> dict:
        deadline = time.monotonic() + timeout
        last_state: dict = {}
        while time.monotonic() < deadline:
            status, _, data = self._request("GET", "/api/state")
            self.assertEqual(status, 200)
            last_state = json.loads(data.decode("utf-8"))
            if not last_state["running"]:
                return last_state
            time.sleep(0.1)
        self.fail(f"Task did not finish within {timeout}s; last state: {last_state}")

    def test_security_headers_host_token_and_body_limit(self) -> None:
        # Static GET + token injection + security headers
        status, hdrs, body = self._request("GET", "/")
        self.assertEqual(status, 200)
        self.assertEqual(hdrs.get("cache-control"), "no-store")
        self.assertEqual(hdrs.get("x-content-type-options"), "nosniff")
        self.assertEqual(hdrs.get("x-frame-options"), "DENY")
        html = body.decode("utf-8")
        self.assertIn(self.token, html)
        self.assertNotIn("__TOKEN__", html)

        # Static assets
        for asset in ("/app.js", "/style.css"):
            st, ah, _ = self._request("GET", asset)
            self.assertEqual(st, 200)
            self.assertEqual(ah.get("x-frame-options"), "DENY")

        # Forbidden Host header
        st, _, _ = self._request("GET", "/api/state", host="evil.example.com")
        self.assertEqual(st, 403)
        st, _, _ = self._request("POST", "/api/heartbeat", body={}, host="evil.example.com")
        self.assertEqual(st, 403)

        # Missing or wrong X-Control-Token on POST
        st, _, _ = self._request("POST", "/api/heartbeat", body={}, use_token=False)
        self.assertEqual(st, 403)
        st, _, _ = self._request(
            "POST",
            "/api/heartbeat",
            body={},
            headers={"X-Control-Token": "wrong-token"},
        )
        self.assertEqual(st, 403)

        # Body size limit (> 8192 bytes)
        oversized = b"{" + b" " * (MAX_BODY_BYTES + 10) + b"}"
        st, _, _ = self._request(
            "POST",
            "/api/start",
            body=oversized,
            headers={"Content-Type": "application/json"},
        )
        self.assertEqual(st, 413)

    def test_api_state_and_heartbeat(self) -> None:
        st, _, data = self._request("POST", "/api/heartbeat", body={})
        self.assertEqual(st, 200)
        self.assertEqual(json.loads(data.decode("utf-8")), {"ok": True})

        st, _, data = self._request("GET", "/api/state")
        self.assertEqual(st, 200)
        state = json.loads(data.decode("utf-8"))
        for key in (
            "simulate",
            "running",
            "task",
            "elapsed",
            "exit",
            "pose",
            "logs",
            "scripts",
            "script_options",
            "missing_config",
            "mapping",
            "mapping_running",
            "mapping_error",
        ):
            self.assertIn(key, state)
        self.assertTrue(state["simulate"])
        self.assertFalse(state["running"])

    def test_drive_turn_validation_and_stop(self) -> None:
        # Invalid drive/turn values
        st, _, _ = self._request("POST", "/api/start", body={"action": "drive", "value": 150})
        self.assertEqual(st, 400)
        st, _, _ = self._request("POST", "/api/start", body={"action": "turn", "value": 270})
        self.assertEqual(st, 400)
        st, _, _ = self._request("POST", "/api/start", body={"action": "drive", "value": 0})
        self.assertEqual(st, 400)

        # Valid drive
        st, _, _ = self._request("POST", "/api/start", body={"action": "drive", "value": 25})
        self.assertEqual(st, 200)
        state = self._wait_idle()
        self.assertEqual(state["exit"], 0)
        self.assertEqual(state["pose"], {"x": 25.0, "y": 0.0, "heading": 0.0})

        # Valid turn
        st, _, _ = self._request("POST", "/api/start", body={"action": "turn", "value": -90})
        self.assertEqual(st, 200)
        state = self._wait_idle()
        self.assertEqual(state["exit"], 0)
        self.assertEqual(state["pose"], {"x": 0.0, "y": 0.0, "heading": -90.0})

        # Start drive and immediately stop it
        st, _, _ = self._request("POST", "/api/start", body={"action": "drive", "value": 10})
        self.assertEqual(st, 200)
        st, _, stop_data = self._request("POST", "/api/stop", body={})
        self.assertEqual(st, 200)
        stop_json = json.loads(stop_data.decode("utf-8"))
        self.assertTrue(stop_json["ok"])
        state = self._wait_idle()
        self.assertFalse(state["running"])

    def test_map_street_demo_and_latest_map_json(self) -> None:
        # --hardware must be rejected in demo mode
        st, _, _ = self._request(
            "POST",
            "/api/start",
            body={
                "action": "script",
                "script": MAP_STREET_SCRIPT,
                "argv": ["--hardware"],
                "timeout": 30,
            },
        )
        self.assertEqual(st, 400)

        # Run map_street.py in demo mode
        st, _, _ = self._request(
            "POST",
            "/api/start",
            body={
                "action": "script",
                "script": MAP_STREET_SCRIPT,
                "argv": ["--scenario", "default", "--budget", "25"],
                "timeout": 30,
            },
        )
        self.assertEqual(st, 200)
        state = self._wait_idle(timeout=15.0)
        self.assertEqual(state["exit"], 0, f"map_street failed; logs: {state['logs']}")
        self.assertIsNone(state["mapping_error"])

        mapping = state["mapping"]
        self.assertIsInstance(mapping, dict)
        for key in ("status", "summary", "mode", "scenario", "bounds", "tiles", "walls", "origin", "pose", "exits"):
            self.assertIn(key, mapping)
        self.assertEqual(mapping["scenario"], "default")
        self.assertEqual(mapping["bounds"], {"min_x": -1, "max_x": 7, "min_y": -1, "max_y": 3})
        self.assertTrue(len(mapping["tiles"]) > 0)

        # Verify runtime/latest-map.json was written on disk
        disk_result = map_results.load_result()
        self.assertIsNotNone(disk_result)
        self.assertEqual(disk_result["scenario"], "default")

    def test_hardware_only_script_blocked_in_demo_mode(self) -> None:
        st, _, _ = self._request(
            "POST",
            "/api/start",
            body={
                "action": "script",
                "script": "scripts/test_intake.py",
                "argv": [],
                "timeout": 15,
            },
        )
        self.assertEqual(st, 200)
        state = self._wait_idle()
        self.assertEqual(state["exit"], 2)
        self.assertTrue(
            any("Blocked in demo mode" in line for line in state["logs"]),
            f"Expected demo block message in logs: {state['logs']}",
        )


if __name__ == "__main__":
    unittest.main()
