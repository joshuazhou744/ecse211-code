"""Safe fake-sensor/motor tests for the user's contact/backup/scan sequence."""
from __future__ import annotations
import contextlib
import itertools
import io
import math
import unittest
from unittest.mock import Mock, patch
from final_project import config
from final_project.mapping.contact_motion import ContactNavigator, ContactMappingRun

class FakeClock:
    def __init__(self):
        self.now = 0.
    def __call__(self):
        return self.now
    def sleep(self, seconds):
        self.now += seconds

class FakeOdom:
    def __init__(self):
        self.p = {"x": 0., "y": 0., "heading": 90.}
    def pose(self):
        return dict(self.p)
    update = pose

@patch("final_project.mapping.contact_motion.BACKUP_MIN_CM", 8.0)
class ContactMotionTests(unittest.TestCase):
    def setUp(self):
        self.clock, self.odom = FakeClock(), FakeOdom()
        self.commands = []
        self.touch = Mock()
        self.touch.read_raw.side_effect = lambda: self.odom.p["y"] >= 40.
        self.sonar = Mock()
        self.ranges = {180: 8., 90: 12., 0: 60., 270: 60.}
        self.sonar.read_cm.side_effect = lambda: self.ranges[
            round((self.odom.p["heading"] + 90) % 360)]
        self.nav = ContactNavigator(
            self.odom, {"touch": self.touch, "ultrasonic": self.sonar}, 120.,
            clock=self.clock, sleep=self.clock.sleep)
        self.patches = contextlib.ExitStack()
        self.patches.enter_context(contextlib.redirect_stdout(io.StringIO()))
        self.patches.enter_context(patch.object(config, "stop_motors"))
        self.patches.enter_context(patch(
            "final_project.mapping.contact_motion.movement.drive_distance",
            side_effect=self.drive))
        self.patches.enter_context(patch(
            "final_project.mapping.contact_motion.movement.turn_to",
            side_effect=self.turn))
        self.addCleanup(self.patches.close)

    def drive(self, distance, odom, *, stop_when, **kwargs):
        self.commands.append(("drive", distance))
        walked = 0.
        while abs(walked) < abs(distance):
            odom.update()
            if stop_when():
                break
            step = math.copysign(min(.5, abs(distance) - abs(walked)), distance)
            theta = math.radians(odom.p["heading"])
            odom.p["x"] += step * math.cos(theta)
            odom.p["y"] += step * math.sin(theta)
            walked += step
            self.clock.sleep(.02)
        return odom.pose()

    def turn(self, target, odom, *, stop_when, **kwargs):
        if stop_when():
            return odom.pose()
        error = (target - odom.p["heading"] + 180) % 360 - 180
        if abs(error) <= kwargs.get("tolerance_deg", .5):
            return odom.pose()
        self.commands.append(("turn", target % 360))
        odom.p["heading"] = target % 360
        self.clock.sleep(.1)
        stop_when()
        return odom.pose()

    def test_straight_first_then_contact_backup_scan_and_face_opening(self):
        result = self.nav.contact_and_turn()
        self.assertEqual(self.commands[0][0], "drive")
        self.assertGreater(self.commands[0][1], 0)
        self.assertLess(self.commands[1][1], 0)
        self.assertEqual([c[1] for c in self.commands if c[0] == "turn"], [0, 270, 0])
        names = [e["event"] for e in self.nav.events]
        self.assertLess(names.index("front_contact"), names.index("backing_up"))
        self.assertLess(names.index("backup_complete"), names.index("scan_left"))
        self.assertGreaterEqual(result["backup_cm"], 8.)
        self.assertEqual(result["next_heading_deg"], 0.)
        self.assertEqual(self.odom.p["heading"], 0.)

    def test_clear_left_ray_gets_plus_90_not_minus_90(self):
        self.ranges[180] = 60
        self.nav.scan_and_face_opening()
        self.assertEqual(self.commands, [("turn", 180)])
        self.assertEqual(self.nav.heading, 180.)

    def test_front_wall_not_mistaken_for_open_after_reversing(self):
        self.ranges[90] = 60.  # Misleading open range must not override known front contact.
        result = self.nav.contact_and_turn()
        self.assertEqual(result["next_heading_deg"], 0.)
        skipped = [e for e in self.nav.events if e["event"] == "skip_known_front_wall"]
        self.assertEqual(skipped[0]["ray_heading_deg"], 90.)
        chosen = [e["heading_deg"] for e in self.nav.events if e["event"] == "facing_opening"]
        self.assertNotIn(90., chosen)

    def test_bumper_must_release_before_any_turn(self):
        self.odom.p["y"] = 40.  # Begin at the simulated contact point, after a known forward leg.
        self.touch.read_raw.side_effect = lambda: True
        with self.assertRaisesRegex(RuntimeError, "released bumper"):
            self.nav.back_up(40)
        self.assertFalse(any(c[0] == "turn" for c in self.commands))

    def test_backup_never_reverses_into_untravelled_space(self):
        with self.assertRaisesRegex(RuntimeError, "previously travelled"):
            self.nav.back_up(4)
        self.assertEqual(self.commands, [])

    def test_missing_sonar_cannot_select_opening(self):
        self.sonar.read_cm.side_effect = None
        self.sonar.read_cm.return_value = None
        with self.assertRaisesRegex(RuntimeError, "scan failed"):
            self.nav.scan_and_face_opening()
        self.assertEqual(self.commands, [])

    def test_one_large_sonar_spike_does_not_select_direction(self):
        self.sonar.read_cm.side_effect = itertools.cycle([60, 8, 60])
        with self.assertRaisesRegex(RuntimeError, "No clear direction"):
            self.nav.scan_and_face_opening()
        self.assertEqual(len([c for c in self.commands if c[0] == "turn"]), 3)
        self.assertNotIn("facing_opening", [e["event"] for e in self.nav.events])

    def test_four_blocked_sides_stop_the_scan(self):
        self.ranges = dict.fromkeys(self.ranges, 8)
        with self.assertRaisesRegex(RuntimeError, "all four sides"):
            self.nav.scan_and_face_opening()

    def test_bumper_press_during_turn_stops_before_next_move(self):
        self.ranges[180] = 60.
        original = self.turn
        def touch_on_turn(target, odom, **kwargs):
            self.touch.read_raw.side_effect = lambda: True
            return original(target, odom, **kwargs)
        with patch("final_project.mapping.contact_motion.movement.turn_to",
                   side_effect=touch_on_turn):
            with self.assertRaisesRegex(RuntimeError, "during a turn"):
                self.nav.scan_and_face_opening()
        self.assertFalse(any(c[0] == "drive" for c in self.commands))

    def test_missing_bumper_stops(self):
        self.touch.read_raw.side_effect = lambda: None
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            self.nav.drive_until_contact()

    def test_deadline_also_applies_during_backup(self):
        self.clock.now = 120
        with self.assertRaises(TimeoutError):
            self.nav.back_up(40)
        self.assertFalse(any(c[0] == "turn" for c in self.commands))

    def test_new_forward_leg_keeps_the_chosen_heading(self):
        self.nav.contact_and_turn()
        seen = []
        def stop_drive(distance, odom, **kwargs):
            seen.append(kwargs["heading_reference_deg"])
            self.touch.read_raw.side_effect = lambda: True
            kwargs["stop_when"]()
            return odom.pose()
        with patch("final_project.mapping.contact_motion.movement.drive_distance",
                   side_effect=stop_drive):
            self.nav.drive_until_contact()
        self.assertEqual(seen, [0.])

    def test_left_gap_at_contact_is_checked_and_used_before_search_turns(self):
        def distance():
            ray = round((self.odom.p["heading"] + 90) % 360)
            if ray == 180:
                return 60. if self.odom.p["y"] >= 35. else 8.
            return {90: 60., 0: 8., 270: 60.}[ray]
        self.sonar.read_cm.side_effect = distance
        result = self.nav.contact_and_turn()
        self.assertEqual(result["next_heading_deg"], 180.)
        self.assertGreater(result["backup_cm"], 0.)
        self.assertGreaterEqual(result["backup_cm"], 8.)
        self.assertEqual([c for c in self.commands if c[0] == "turn"], [("turn", 180.)])
        contact = next(e for e in self.nav.events if e["event"] == "front_contact")
        self.assertTrue(contact["left_open"])
        names = [e["event"] for e in self.nav.events]
        self.assertLess(names.index("front_contact"), names.index("backing_up"))
        self.assertLess(names.index("backup_complete"), names.index("using_left_gap_seen_at_contact"))

    def test_full_backup_retained_when_gap_moves_out_of_sensor_view(self):
        self.odom.p["y"] = 40.
        self.nav.left_open_at_contact = True
        self.sonar.read_cm.side_effect = lambda: 8.
        backed = self.nav.back_up(40.)
        self.assertGreaterEqual(backed, 8.)
        self.assertFalse(any(c[0] == "turn" for c in self.commands))

    def test_contact_gap_direction_is_retained_after_long_backup(self):
        self.nav.left_open_at_contact = True
        self.nav.blocked_heading = 90.
        self.sonar.read_cm.side_effect = lambda: 8.
        self.nav.scan_and_face_opening()
        self.assertEqual(self.commands, [("turn", 180.)])

    def test_motion_check_does_not_claim_map_completion(self):
        run = ContactMappingRun(check_one_corner=True)
        run.started = self.clock()
        run.odom = self.odom
        run.navigator = self.nav
        data = run.snapshot("motion_check_complete", "Done")
        self.assertFalse(data["mapping_complete"])
        self.assertFalse(data["returned_to_origin"])
        self.assertFalse(data["awaiting_phase_2"])

if __name__ == "__main__":
    unittest.main()
