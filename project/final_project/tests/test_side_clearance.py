"""Left-side clearance checks with fake motors; no hardware is initialized."""
import math
import unittest
from unittest.mock import patch
from final_project.mapping.contact_motion import (
    BACKUP_MIN_CM, FORWARD_DPS, SIDE_BUFFER_CM, ContactMappingRun, SideClearanceStop,
)
from final_project.mapping.recorded_route import RecordedRoute
from final_project.tests import test_contact_motion as fixtures


class SideClearanceTests(unittest.TestCase):
    setUp = fixtures.ContactMotionTests.setUp
    drive = fixtures.ContactMotionTests.drive
    turn = fixtures.ContactMotionTests.turn

    def constant_range(self, value):
        self.sonar.read_cm.side_effect = lambda: value

    def test_buffer_boundary_and_larger_ranges_are_not_too_close(self):
        for distance in (SIDE_BUFFER_CM, SIDE_BUFFER_CM + .1, 60., 255.):
            with self.subTest(distance_cm=distance):
                self.nav.samples = [distance] * 3
                self.nav._check_side_clearance()
        self.assertFalse(any(e["event"] == "side_buffer_breach" for e in self.nav.events))

    def test_large_gap_does_not_stop_normal_forward_travel(self):
        self.constant_range(60.)
        travelled = self.nav.drive_until_contact()
        self.assertAlmostEqual(travelled, 40.)
        self.assertFalse(self.nav.side_opening_found)
        self.assertEqual(self.nav.events[-1]["event"], "front_contact")
        self.assertFalse(any(e["event"] == "side_buffer_breach" for e in self.nav.events))

    def test_close_wall_before_turn_prevents_motor_command(self):
        self.constant_range(SIDE_BUFFER_CM - 1)
        with self.assertRaises(SideClearanceStop):
            self.nav._turn(180)
        self.assertEqual(self.commands, [])

    def test_close_wall_at_start_does_not_reverse_into_unknown_ground(self):
        self.constant_range(SIDE_BUFFER_CM - 1)
        with self.assertRaises(SideClearanceStop):
            self.nav.drive_until_contact()
        self.assertEqual(self.commands, [])
        self.assertEqual(self.odom.p["y"], 0)

    def test_missing_initial_range_never_starts_turn(self):
        self.constant_range(None)
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            self.nav._turn(180)
        self.assertEqual(self.commands, [])

    def test_one_low_sample_does_not_trigger_a_backoff(self):
        values = iter([12, SIDE_BUFFER_CM - 1, 12])
        self.sonar.read_cm.side_effect = lambda: next(values, 12)
        self.nav.drive_until_contact()
        self.assertFalse(any(c[0] == "drive" and c[1] < 0 for c in self.commands))
        self.assertFalse(any(e["event"] == "side_buffer_breach" for e in self.nav.events))

    def test_forward_breach_backs_once_remeasures_and_pauses(self):
        self.sonar.read_cm.side_effect = lambda: 12 if self.odom.p["y"] < 15 else SIDE_BUFFER_CM - 1
        with self.assertRaisesRegex(SideClearanceStop, "Paused for realignment"):
            self.nav.drive_until_contact()
        reverse = [c[1] for c in self.commands if c[0] == "drive" and c[1] < 0]
        self.assertEqual(reverse, [-BACKUP_MIN_CM])
        self.assertFalse(any(c[0] == "turn" for c in self.commands))
        self.assertEqual(self.nav.phase, "paused")
        self.assertEqual(self.nav.last_side_clearance_cm, 12)
        breach = next(e for e in self.nav.events if e["event"] == "side_buffer_breach")
        self.assertAlmostEqual(breach["pose_cm"]["y"] - self.odom.p["y"], BACKUP_MIN_CM)
        self.assertEqual(self.nav.events[-1]["event"], "side_clearance_remeasured")

    def test_early_breach_limits_backup_to_current_leg(self):
        self.sonar.read_cm.side_effect = lambda: 12 if self.odom.p["y"] < 1 else SIDE_BUFFER_CM - 1
        with self.assertRaises(SideClearanceStop):
            self.nav.drive_until_contact()
        backoff = next(e for e in self.nav.events if e["event"] == "side_clearance_backoff")
        self.assertLess(backoff["distance_cm"], BACKUP_MIN_CM)
        self.assertGreaterEqual(self.odom.p["y"], 0)
        self.assertAlmostEqual(self.odom.p["y"], 0)

    def test_persistent_close_wall_pauses_after_one_backup(self):
        self.sonar.read_cm.side_effect = lambda: (
            SIDE_BUFFER_CM - 1
            if self.nav.phase == "clearance_backoff" or self.odom.p["y"] >= 15 else 12)
        with self.assertRaises(SideClearanceStop):
            self.nav.drive_until_contact()
        self.assertEqual(self.nav.phase, "paused")
        self.assertLess(self.nav.last_side_clearance_cm, SIDE_BUFFER_CM)
        self.assertEqual(len([c for c in self.commands if c[0] == "drive" and c[1] < 0]), 1)

    def test_turn_breach_stops_at_partial_heading_without_reverse(self):
        self.constant_range(12)
        def rotating(target, odom, *, stop_when, **kwargs):
            self.commands.append(("turn", target))
            for _ in range(10):
                odom.p["heading"] += 5
                self.clock.sleep(.1)
                self.constant_range(SIDE_BUFFER_CM - 1)
                stop_when()
        with patch("final_project.mapping.contact_motion.movement.turn_to", side_effect=rotating):
            with self.assertRaises(SideClearanceStop):
                self.nav._turn(180)
        self.assertGreater(self.odom.p["heading"], 90)
        self.assertLess(self.odom.p["heading"], 180)
        self.assertFalse(any(c[0] == "drive" for c in self.commands))

    def test_return_reverse_also_checks_clearance(self):
        self.odom.p["y"] = 30
        route = RecordedRoute()
        route.append({"x": 0, "y": 0}, self.odom.pose(), 90)
        self.sonar.read_cm.side_effect = lambda: 12 if self.odom.p["y"] > 20 else SIDE_BUFFER_CM - 1
        with self.assertRaises(SideClearanceStop):
            route.go_home(self.nav, drive_speed=FORWARD_DPS)
        self.assertGreater(self.odom.p["y"], 0)
        self.assertFalse(any(e["event"] == "returned_to_origin" for e in self.nav.events))

    def test_runner_saves_clearance_stop_and_partial_route(self):
        self.sonar.read_cm.side_effect = lambda: 12 if self.odom.p["y"] < 15 else SIDE_BUFFER_CM - 1
        run = ContactMappingRun(check_one_corner=True)
        with patch("final_project.mapping.contact_motion.ContactNavigator", return_value=self.nav), \
             patch("final_project.mapping.contact_motion.Odometer", return_value=self.odom), \
             patch("final_project.mapping.contact_motion.config.initialize", return_value={"sensors": self.nav.sensors}):
            result = run.run()
        self.assertEqual(result["status"], "clearance_stop")
        self.assertFalse(result["mapping_complete"])
        self.assertEqual(result["side_buffer_cm"], SIDE_BUFFER_CM)
        self.assertEqual(result["path_legs"][0]["end"]["y"], self.odom.p["y"])


if __name__ == "__main__":
    unittest.main()
