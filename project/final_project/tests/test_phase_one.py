"""Hardware-free regressions; safe to run on the Pi without moving motors."""
from __future__ import annotations
import math
import time
import unittest
from unittest.mock import Mock, patch

from final_project import config
from final_project.mapping.phase_one import PhaseOneMapper, entrance_cells
from final_project.mapping.phase_simulation import PhaseOneSimulator
from final_project.mapping.left_sonar import LeftSonarBackend
from final_project.mapping.grid import Pose
from final_project.scripts.map_street import main

class PhaseOneTests(unittest.TestCase):
    def test_all_layouts_map_branches_and_return(self):
        for name in ("default", "straight", "corner", "two-exits"):
            with self.subTest(name=name):
                b = PhaseOneSimulator(name)
                r = PhaseOneMapper(b, budget=25).run()
                self.assertEqual(r["status"], "complete")
                self.assertTrue(r["returned_to_origin"])
                self.assertTrue(r["awaiting_phase_2"])
                self.assertTrue(b.closed)
                self.assertEqual(b.pose_cm(), {"x": 0.0, "y": 0.0, "heading": 90.0})
                if name in ("default", "two-exits"):
                    self.assertEqual({e["side"] for e in r["exits"]}, {"N", "S"})
                    self.assertIn([4, 1], r["street_tiles"])

    def test_junction_is_not_exit_without_wide_square(self):
        b = PhaseOneSimulator()
        m = PhaseOneMapper(b)
        for side in ("N", "E", "S", "W"):
            m._record((3, 1), side, False)
        m._find_wide_area()
        self.assertEqual(m.wide, set())

    def test_exit_requires_all_four_observed_square_edges(self):
        m = PhaseOneMapper(PhaseOneSimulator())
        for edge in ((3, 1, "E"), (3, 1, "N"), (4, 1, "N")):
            m._record(edge[:2], edge[2], False)
        m._find_wide_area()
        self.assertFalse(m.wide)
        m._record((3, 2), "E", False)
        m._find_wide_area()
        self.assertEqual(m.wide, {(3, 1), (4, 1), (3, 2), (4, 2)})

    def test_budget_returns_partial_map(self):
        b = PhaseOneSimulator()
        r = PhaseOneMapper(b, budget=1).run()
        self.assertEqual(r["status"], "incomplete")
        self.assertTrue(r["returned_to_origin"])
        self.assertFalse(r["awaiting_phase_2"])
        self.assertEqual(r["steps"], 1)

    def test_unknown_sensor_is_never_an_open_edge(self):
        b = PhaseOneSimulator()
        b.scan = lambda sides: {}
        r = PhaseOneMapper(b).run()
        self.assertEqual(r["status"], "failed")
        self.assertEqual(b.moves, [])
        self.assertTrue(b.closed)
        self.assertFalse(r["mapping_complete"])

    def test_failed_move_does_not_advance_or_invent_wall(self):
        b = PhaseOneSimulator()
        b.move_to_neighbor = lambda side: False
        r = PhaseOneMapper(b).run()
        self.assertEqual(r["status"], "failed")
        self.assertEqual(r["steps"], 0)
        self.assertEqual(b.get_pose().tile_xy, b.entry)
        self.assertFalse(r["returned_to_origin"])

    def test_deadline_includes_approach(self):
        now = [0.0]
        b = PhaseOneSimulator()
        b.start = lambda deadline: now.__setitem__(0, 120.0)
        r = PhaseOneMapper(b, clock=lambda: now[0]).run()
        self.assertEqual(r["status"], "failed")
        self.assertEqual(b.moves, [])
        self.assertTrue(b.closed)

    def test_return_failure_cannot_be_complete(self):
        b = PhaseOneSimulator()
        b.finish = Mock(side_effect=RuntimeError("return failed"))
        r = PhaseOneMapper(b).run()
        self.assertEqual(r["status"], "failed")
        self.assertFalse(r["returned_to_origin"])
        self.assertFalse(r["awaiting_phase_2"])

    def test_interrupt_saves_partial_and_closes(self):
        b = PhaseOneSimulator()
        b.scan = Mock(side_effect=KeyboardInterrupt)
        saved = []
        with self.assertRaises(KeyboardInterrupt):
            PhaseOneMapper(b, on_update=saved.append).run()
        self.assertEqual(saved[-1]["status"], "interrupted")
        self.assertTrue(b.closed)

    def test_coordinate_free_mode_explores_instead_of_exiting_at_apron(self):
        b = PhaseOneSimulator("straight")
        b.auto_origin = True
        b.outside = None
        b.free.discard((0, 1))
        r = PhaseOneMapper(b).run()
        self.assertEqual(r["status"], "complete")
        visited = {(t["x"], t["y"]) for t in r["tiles"] if t["visited"]}
        self.assertEqual(visited, b.free)
        self.assertEqual(r["discovery_mode"], "from-origin")

    def test_return_reserve_stops_exploration(self):
        b = PhaseOneSimulator()
        b.estimate_work = lambda path, sides: 120 if sides else 0
        r = PhaseOneMapper(b, clock=lambda: 0).run()
        self.assertEqual(r["status"], "incomplete")
        self.assertTrue(r["returned_to_origin"])
        self.assertEqual(b.moves, [])

    def test_four_entrance_orientations(self):
        cases = [(((1, 2), (1, 1)), ((0, 1), (1, 1))),
                 (((1, 1), (1, 2)), ((1, 1), (0, 1))),
                 (((1, 1), (2, 1)), ((1, 0), (1, 1))),
                 (((2, 1), (1, 1)), ((1, 1), (1, 0)))]
        for endpoints, expected in cases:
            self.assertEqual(entrance_cells(*endpoints), expected)

    def test_invalid_entrance_rejected_before_hardware(self):
        with self.assertRaises(ValueError):
            LeftSonarBackend((1, 1), (3, 1))
        with patch.object(config, "initialize") as initialize:
            with self.assertRaises(SystemExit):
                main(["--hardware", "--s1", "1", "1"])
            initialize.assert_not_called()

    def test_origin_mode_has_zero_pose_and_no_hardware_initialization(self):
        with patch.object(config, "initialize") as initialize:
            b = LeftSonarBackend()
            self.assertTrue(b.auto_origin)
            self.assertIsNone(b.outside)
            self.assertEqual(b.pose_cm(), {"x": 0.0, "y": 0.0, "heading": 90.0})
            initialize.assert_not_called()

    def test_bumper_and_missing_bumper_stop(self):
        b = LeftSonarBackend()
        b.deadline = time.monotonic() + 120
        b.odom = Mock()
        b.odom.pose.return_value = {"x": 0, "y": 0, "heading": 90}
        touch = Mock()
        b.sensors = {"touch": touch}
        for value in (True, None):
            touch.read_raw.return_value = value
            with self.assertRaises(RuntimeError):
                b._guard()

    def test_invalid_sonar_stops_without_guessing(self):
        b = LeftSonarBackend()
        b.odom = Mock()
        b.odom.pose.return_value = {"x": 15.24, "y": 15.24, "heading": 90}
        b.sensors = {"ultrasonic": Mock()}
        b.sensors["ultrasonic"].read_cm.return_value = None
        with patch.object(b, "_guard"), patch.object(b, "_turn"):
            with self.assertRaises(RuntimeError):
                b.scan(["N"])

    def test_auto_origin_reserve_leaves_room_for_a_first_scan(self):
        b = LeftSonarBackend()
        b.approach_points = [(0., 0.), (0., 15.24), (15.24, 15.24)]
        self.assertLess(b.estimate_work([], ["N", "E", "S", "W"]), 120)
        # This checks scheduler feasibility, NOT the real robot's timing accuracy.

if __name__ == "__main__":
    unittest.main()
