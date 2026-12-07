"""Tests for launch.py Python <3.9 compatibility, interpreter probing, and macOS-safe imports."""

from __future__ import annotations

import ast
import importlib
import os
from pathlib import Path
import subprocess
import sys
import unittest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
PROJECT_DIR = PACKAGE_ROOT.parent
WORKSPACE_ROOT = PROJECT_DIR.parent.parent

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))


class TestLaunchPythonCompatibility(unittest.TestCase):
    """Verify launch.py and devtools/__init__.py are Python 3.7 syntax safe."""

    def test_launch_and_init_parse_as_python_37(self) -> None:
        for rel in ("devtools/__init__.py", "devtools/launch.py"):
            path = PACKAGE_ROOT / rel
            self.assertTrue(path.is_file(), f"Missing {path}")
            source = path.read_text(encoding="utf-8")
            tree = ast.parse(source, filename=str(path), feature_version=(3, 7))
            self.assertIsInstance(tree, ast.Module)

            # Ensure no walrus operator or PEP 563 future annotations
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.module == "__future__":
                    names = [alias.name for alias in node.names]
                    self.assertNotIn("annotations", names, f"{rel} should not rely on future annotations")

    def test_candidate_interpreters_and_extra_paths(self) -> None:
        from final_project.devtools import launch

        candidates = launch.candidate_interpreters(str(PROJECT_DIR))
        self.assertTrue(len(candidates) >= 1, "Expected at least one candidate interpreter")
        self.assertEqual(len(candidates), len(set(candidates)), "Candidates must be deduplicated")
        for exe in candidates:
            self.assertTrue(os.path.isfile(exe), f"Candidate does not exist: {exe}")
            self.assertTrue(os.access(exe, os.X_OK), f"Candidate is not executable: {exe}")

        extra = launch.extra_python_paths(str(PROJECT_DIR))
        self.assertIn(str(PROJECT_DIR.resolve()), extra)

    def test_probe_interpreter_simulate_mode(self) -> None:
        from final_project.devtools import launch

        ok = launch.probe_interpreter(sys.executable, extra_paths=[str(PROJECT_DIR)], require_hardware=False)
        self.assertTrue(ok, "Current Python >=3.9 interpreter should pass simulate probe")

        bad = launch.probe_interpreter("/nonexistent/python3-fake", require_hardware=False)
        self.assertFalse(bad)

    def test_find_robot_python_simulate_mode(self) -> None:
        from final_project.devtools import launch

        exe, env = launch.find_robot_python(project_root=str(PROJECT_DIR), require_hardware=False)
        self.assertIsNotNone(exe)
        self.assertIsInstance(env, dict)
        self.assertIn(str(PROJECT_DIR.resolve()), env.get("PYTHONPATH", ""))


class TestCoreRobotImportsWithoutHardware(unittest.TestCase):
    """Verify all core robot and mapping modules import cleanly without BrickPi3."""

    MODULES = (
        "final_project",
        "final_project.config",
        "final_project.drive",
        "final_project.odometer",
        "final_project.movement",
        "final_project.sensors",
        "final_project.touch",
        "final_project.navigation",
        "final_project.intake",
        "final_project.outtake",
        "final_project.main",
        "final_project.mapping",
        "final_project.mapping.results",
        "final_project.mapping.grid",
        "final_project.mapping.backend",
        "final_project.mapping.sensing",
        "final_project.mapping.explorer",
        "final_project.mapping.simulation",
        "final_project.mapping.hardware",
        "final_project.scripts",
        "final_project.scripts.check_environment",
        "final_project.scripts.read_line_sensors",
        "final_project.scripts.test_intake",
        "final_project.scripts.map_street",
    )

    def test_modules_import_cleanly(self) -> None:
        for mod_name in self.MODULES:
            with self.subTest(module=mod_name):
                mod = importlib.import_module(mod_name)
                self.assertIsNotNone(mod)

    def test_config_stop_motors_safe_when_uninitialized(self) -> None:
        from final_project import config

        # Should not raise when hardware is absent/uninitialized
        config.stop_motors()

    def test_tools_scripts_exist_executable_and_valid_bash(self) -> None:
        for name in ("control-robot", "sync-robot"):
            script = WORKSPACE_ROOT / "tools" / name
            self.assertTrue(script.is_file(), f"Missing {script}")
            self.assertTrue(os.access(script, os.X_OK), f"Not executable: {script}")
            res = subprocess.run(
                ["bash", "-n", str(script)],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 0, f"bash -n failed for {name}: {res.stderr}")


if __name__ == "__main__":
    unittest.main()
