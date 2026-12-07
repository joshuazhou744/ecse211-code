"""Check that the gap test continues after a corner and stops on live left readings."""
from __future__ import annotations
import unittest
from unittest.mock import patch
from final_project.mapping.contact_motion import ContactMappingRun, OPEN_RAY_CM
from final_project.tests import test_contact_motion as fixtures

class SideOpeningTests(unittest.TestCase):
    setUp = fixtures.ContactMotionTests.setUp
    drive = fixtures.ContactMotionTests.drive
    turn = fixtures.ContactMotionTests.turn

    def _wall_then_gap_after_corner(self):
        ray = round((self.odom.p["heading"] + 90) % 360)
        if ray == 90:
            return 12. if self.odom.p["x"] < 20. else 60.
        return {180: 8., 0: 60., 270: 60.}[ray]

    def test_drive_through_corner_then_stop_when_left_wall_ends(self):
        self.sonar.read_cm.side_effect = self._wall_then_gap_after_corner
        self.nav.contact_and_turn()
        result = self.nav.contact_and_turn(stop_when_left_open=True)
        self.assertTrue(result["side_opening"])
        self.assertTrue(result["side_wall_seen"])
        self.assertEqual(result["backup_cm"], 0.)
        self.assertEqual(self.nav.heading, 0.)
        self.assertGreaterEqual(self.odom.p["x"], 20.)
        self.assertTrue(all(v >= OPEN_RAY_CM for v in self.nav.samples))
        self.assertEqual(self.nav.events[-1]["event"], "left_wall_ended")

    def test_already_open_side_stops_without_claiming_wall_end(self):
        self.sonar.read_cm.side_effect = lambda: 60.
        result = self.nav.contact_and_turn(stop_when_left_open=True)
        self.assertTrue(result["side_opening"])
        self.assertFalse(result["side_wall_seen"])
        self.assertGreaterEqual(result["forward_cm"], OPEN_RAY_CM)
        self.assertEqual(self.nav.events[-1]["event"], "no_left_wall_at_leg_start")
        self.assertFalse(any(c[0] == "turn" for c in self.commands))

    def test_single_high_reading_does_not_end_the_wall(self):
        readings = iter([8., 8., 8.] + [60., 8., 8.] * 20)
        self.sonar.read_cm.side_effect = lambda: next(readings)
        self.nav.drive_until_contact(stop_when_left_open=True)
        self.assertFalse(self.nav.side_opening_found)
        self.assertEqual(self.nav.events[-1]["event"], "front_contact")

    def test_missing_readings_are_not_a_gap(self):
        readings = iter([8., 8., 8.] + [None] * 100)
        self.sonar.read_cm.side_effect = lambda: next(readings)
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            self.nav.drive_until_contact(stop_when_left_open=True)
        self.assertFalse(self.nav.side_opening_found)

    def test_front_contact_takes_priority_over_side_readings(self):
        self.touch.read_raw.side_effect = lambda: True
        self.sonar.read_cm.side_effect = lambda: 60.
        self.nav.drive_until_contact(stop_when_left_open=True)
        self.assertFalse(self.nav.side_opening_found)
        self.assertEqual(self.nav.events[-1]["event"], "front_contact")

    def test_runner_continues_after_first_turn_and_stops_at_gap(self):
        self.sonar.read_cm.side_effect = self._wall_then_gap_after_corner
        run = ContactMappingRun(stop_at_side_opening=True)
        with patch("final_project.mapping.contact_motion.ContactNavigator", return_value=self.nav), \
             patch("final_project.mapping.contact_motion.Odometer", return_value=self.odom), \
             patch("final_project.mapping.contact_motion.config.initialize", return_value={"sensors": self.nav.sensors}):
            result = run.run()
        self.assertEqual(result["status"], "side_opening_check_complete")
        self.assertEqual(result["phase"], "paused")
        self.assertEqual(len(result["path_legs"]), 2)
        self.assertTrue(result["side_wall_seen"])
        self.assertIsNotNone(result["opening_pose_cm"])
        self.assertFalse(result["returned_to_origin"])
        self.assertFalse(result["mapping_complete"])
        self.assertFalse(result["awaiting_phase_2"])

if __name__ == "__main__":
    unittest.main()
