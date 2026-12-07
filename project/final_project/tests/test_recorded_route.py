"""Return navigation uses only recorded paths and never claims a full street map."""
from __future__ import annotations
import unittest
import json
import tempfile
from pathlib import Path
from final_project.mapping.contact_motion import load_straight_resume
from unittest.mock import patch
from final_project.mapping.contact_motion import ContactMappingRun
from final_project.mapping.recorded_route import RecordedRoute
from final_project.mapping.contact_motion import FORWARD_DPS, TURN_DPS, TURN_TOLERANCE_DEG
from final_project.tests import test_contact_motion as fixtures

class RecordedRouteTests(unittest.TestCase):
    setUp = fixtures.ContactMotionTests.setUp
    drive = fixtures.ContactMotionTests.drive
    turn = fixtures.ContactMotionTests.turn

    def test_one_verified_corner_returns_to_original_pose(self):
        route = RecordedRoute()
        start = self.odom.pose()
        self.nav.contact_and_turn()
        route.append(start, self.odom.pose(), 90)
        route.go_home(self.nav, drive_speed=FORWARD_DPS)
        self.assertAlmostEqual(self.odom.p["x"], 0)
        self.assertAlmostEqual(self.odom.p["y"], 0)
        self.assertEqual(self.nav.heading, 90)
        self.assertEqual(self.nav.phase, "paused")
        self.assertEqual(self.nav.events[-1]["event"], "returned_to_origin")

    def test_two_corners_reverse_both_known_legs(self):
        route = RecordedRoute()
        start = self.odom.pose()
        self.nav.contact_and_turn()
        route.append(start, self.odom.pose(), 90)
        self.touch.read_raw.side_effect = lambda: self.odom.p["x"] >= 40 or self.odom.p["y"] >= 40
        self.ranges = {180: 60., 90: 8., 0: 12., 270: 60.}
        start = self.odom.pose()
        self.nav.contact_and_turn()
        route.append(start, self.odom.pose(), 0)
        self.assertEqual(len(route.legs), 2)
        route.go_home(self.nav, drive_speed=FORWARD_DPS)
        self.assertAlmostEqual(self.odom.p["x"], 0)
        self.assertAlmostEqual(self.odom.p["y"], 0)
        self.assertEqual(self.nav.heading, 90)

    def test_time_reserve_can_stop_mid_leg_and_return(self):
        route = RecordedRoute()
        start = self.odom.pose()
        result = self.nav.contact_and_turn(lambda p, scan: p["y"] >= 10)
        self.assertTrue(result["return_due"])
        self.assertEqual(result["backup_cm"], 0)
        self.assertFalse(any(c[0] == "turn" for c in self.commands))
        route.append(start, self.odom.pose(), 90)
        route.go_home(self.nav, drive_speed=FORWARD_DPS)
        self.assertAlmostEqual(self.odom.p["y"], 0)

    def test_contact_near_time_reserve_backs_up_before_return(self):
        route = RecordedRoute()
        start = self.odom.pose()
        # Trigger the reserve at contact, independent of stationary sensor-read time.
        result = self.nav.contact_and_turn(lambda p, scan: scan)
        self.assertTrue(result["return_due"])
        self.assertGreaterEqual(result["backup_cm"], 8.)
        self.assertFalse(any(c[0] == "turn" for c in self.commands))
        route.append(start, self.odom.pose(), 90)
        route.go_home(self.nav, drive_speed=FORWARD_DPS)
        self.assertAlmostEqual(self.odom.p["y"], 0)

    def test_wrong_current_waypoint_cannot_trigger_return_motion(self):
        route = RecordedRoute()
        route.append({"x": 0, "y": 0}, {"x": 0, "y": 30}, 90)
        with self.assertRaisesRegex(RuntimeError, "recorded return waypoint"):
            route.go_home(self.nav, drive_speed=FORWARD_DPS)
        self.assertEqual(self.commands, [])

    def test_diagonal_shortcut_is_rejected(self):
        route = RecordedRoute()
        route.append({"x": 0, "y": 0}, {"x": 5, "y": 30}, 90)
        self.odom.p.update(x=5, y=30)
        with self.assertRaisesRegex(RuntimeError, "not aligned"):
            route.go_home(self.nav, drive_speed=FORWARD_DPS)
        self.assertFalse(any(c[0] == "drive" for c in self.commands))

    def test_discontinuous_record_is_rejected(self):
        route = RecordedRoute()
        with self.assertRaisesRegex(RuntimeError, "discontinuous"):
            route.append({"x": 10, "y": 0}, {"x": 10, "y": 30}, 90)

    def test_global_deadline_stops_return(self):
        route = RecordedRoute()
        route.append({"x": 0, "y": 0}, {"x": 0, "y": 30}, 90)
        self.odom.p["y"] = 30
        self.clock.now = 120
        with self.assertRaises(TimeoutError):
            route.go_home(self.nav, drive_speed=FORWARD_DPS)
        self.assertFalse(any(c[0] == "drive" for c in self.commands))

    def test_one_corner_return_runner_reports_check_success_not_full_map(self):
        run = ContactMappingRun(return_after_turns=1)
        with patch("final_project.mapping.contact_motion.ContactNavigator", return_value=self.nav), \
             patch("final_project.mapping.contact_motion.Odometer", return_value=self.odom), \
             patch("final_project.mapping.contact_motion.config.initialize", return_value={"sensors": self.nav.sensors}):
            result = run.run()
        self.assertEqual(result["status"], "return_check_complete")
        self.assertTrue(result["returned_to_origin"])
        self.assertFalse(result["mapping_complete"])
        self.assertFalse(result["awaiting_phase_2"])
        self.assertEqual(len(result["path_legs"]), 1)

    def test_budget_too_short_for_initial_read_stops_without_motion(self):
        self.nav.deadline = .1
        run = ContactMappingRun()
        with patch("final_project.mapping.contact_motion.ContactNavigator", return_value=self.nav), \
             patch("final_project.mapping.contact_motion.Odometer", return_value=self.odom), \
             patch("final_project.mapping.contact_motion.config.initialize", return_value={"sensors": self.nav.sensors}):
            result = run.run()
        self.assertEqual(result["status"], "failed")
        self.assertIn("time limit", result["summary"])
        self.assertFalse(result["returned_to_origin"])
        self.assertFalse(result["mapping_complete"])
        self.assertEqual(self.commands, [])

    def test_relative_origin_does_not_invent_a_board_edge(self):
        self.odom.p["y"] = 150.
        self.touch.read_raw.side_effect = lambda: False
        self.assertFalse(self.nav.guard())

    def test_resume_counts_previously_travelled_space_for_backup(self):
        self.odom.p["y"] = 35.
        result = self.nav.contact_and_turn(known_forward_before=35.)
        self.assertAlmostEqual(result["forward_cm"], 40.)
        self.assertGreaterEqual(result["backup_cm"], 8.)
        self.assertAlmostEqual(self.odom.p["y"], 32.)

    def checkpoint(self):
        return {
            "mode": "hardware", "scenario": "contact-mapping", "status": "failed",
            "phase": "forward", "summary": "Reached the board edge margin; stopped.",
            "turns": [], "path_legs": [], "elapsed_s": 1.,
            "origin_cm": {"x": 0., "y": 0., "heading": 90.},
            "pose_cm": {"x": 0., "y": 35., "heading": 90.},
            "observations": [{"event": "driving_forward", "pose_cm": {"x": 0., "y": 0., "heading": 90.}}],
            "trace": [{"pose_cm": {"x": 0., "y": 35., "heading": 90.}}]
        }

    def test_resumed_trial_returns_to_original_not_restart_origin(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "saved.json"
            path.write_text(json.dumps(self.checkpoint()))
            run = ContactMappingRun(return_after_turns=1, resume_from=path)
        self.odom.p["y"] = 35.
        with patch("final_project.mapping.contact_motion.ContactNavigator", return_value=self.nav), \
             patch("final_project.mapping.contact_motion.Odometer", return_value=self.odom), \
             patch("final_project.mapping.contact_motion.config.initialize", return_value={"sensors": self.nav.sensors}):
            result = run.run()
        self.assertEqual(result["status"], "return_check_complete")
        self.assertEqual(result["path_legs"][0]["start"], {"x": 0., "y": 0.})
        self.assertAlmostEqual(self.odom.p["y"], 0.)
        self.assertTrue(result["returned_to_origin"])
        self.assertTrue(result["diagnostic_resume"])
        self.assertEqual(result["prior_active_elapsed_s"], 1.)

    def test_uncertain_checkpoint_rejected_before_hardware(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "saved.json"
            for key, value in (("turns", [{}]), ("phase", "scanning"),
                               ("pose_cm", {"x": 0, "y": 35, "heading": 0}),
                               ("observations", [])):
                data = self.checkpoint()
                data[key] = value
                path.write_text(json.dumps(data))
                with self.subTest(field=key), self.assertRaises(ValueError):
                    load_straight_resume(path)

    def test_model_reserves_time_for_route_and_final_heading(self):
        route = RecordedRoute()
        empty = route.estimate_home(self.odom.pose(), 90, drive_speed=FORWARD_DPS,
                                    turn_speed=TURN_DPS, turn_tolerance=TURN_TOLERANCE_DEG)
        route.append({"x": 0, "y": 0}, {"x": 0, "y": 30}, 90)
        estimate = route.estimate_home({"x": 0, "y": 30}, 0, drive_speed=FORWARD_DPS,
                                       turn_speed=TURN_DPS, turn_tolerance=TURN_TOLERANCE_DEG)
        self.assertEqual(empty, 0)
        self.assertGreater(estimate, 0)

if __name__ == "__main__":
    unittest.main()
