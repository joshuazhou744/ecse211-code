"""Trajectory persistence and replay tests; all motors are simulated."""
import contextlib
import copy
import io
import json
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock,patch
from final_project import config
from final_project.odometer import Odometer
from final_project.mapping.trajectory import (
    TrajectoryRecorder,from_map_result,load_trajectory,save_trajectory,validate)
from final_project.mapping.replay import TrajectoryReplay,motion_plan
from final_project.mapping.traversal import TraversalRun,TraversalNavigator


class Motor:
    def __init__(self):
        self.position=0.
        self.speed=0.
        self.commands=[]
        self.factor=1.
    def get_position(self):
        return self.position
    def set_dps(self,speed):
        self.speed=speed
        self.commands.append(speed)
    def stop(self):
        self.speed=0.


class Clock:
    def __init__(self,left,right):
        self.now=0.
        self.left,self.right=left,right
    def __call__(self):
        return self.now
    def sleep(self,dt):
        self.left.position+=self.left.speed*dt*self.left.factor
        self.right.position+=self.right.speed*dt*self.right.factor
        self.now+=dt


def recorded_route(increments=None):
    left,right=Motor(),Motor()
    clock=Clock(left,right)
    odom=Odometer(left,right,x=0.,y=0.,heading=90.)
    recorder=TrajectoryRecorder(clock=clock)
    phase=["origin"]
    odom.set_update_observer(lambda p,l,r:recorder.observe(p,l,r,phase[0]))
    increments=increments or ([(100,100,"forward")]*5+
                              [(-50,50,"scanning")]*3+
                              [(80,100,"forward")]*5+
                              [(-70,-70,"backing_up")]*3)
    for dl,dr,name in increments:
        phase[0]=name
        left.position+=dl
        right.position+=dr
        clock.now+=.1
        odom.update()
    return recorder.finish({"status":"clearance_stop","summary":"Synthetic partial route.","observations":[]})


class TrajectoryTests(unittest.TestCase):
    def test_direct_recording_preserves_curves_turns_and_reverse(self):
        data=recorded_route()
        kinds={g["kind"] for g in motion_plan(data)}
        self.assertEqual(kinds,{"forward","turn","reverse"})
        self.assertEqual(data["recording"],"measured_wheel_encoders")
        self.assertEqual(data["source_status"],"clearance_stop")
        self.assertFalse(data["mapping_complete"])
        self.assertTrue(any((b["left_deg"]-a["left_deg"])!=(b["right_deg"]-a["right_deg"])
                            for a,b in zip(data["points"],data["points"][1:])))

    def test_import_of_old_pose_trace_retains_the_endpoint_and_directions(self):
        original=recorded_route()
        result={"mode":"hardware","scenario":"continuous-traversal",
                "origin_cm":original["origin_cm"],"pose_cm":original["points"][-1]["pose_cm"],
                "status":"clearance_stop","observations":[],
                "trace":[{"pose_cm":p["pose_cm"],"phase":p["phase"]} for p in original["points"]]}
        imported=from_map_result(result)
        self.assertEqual(imported["points"][-1]["pose_cm"],original["points"][-1]["pose_cm"])
        self.assertEqual({g["kind"] for g in motion_plan(imported)},{"forward","turn","reverse"})
        self.assertEqual(imported["recording"],"reconstructed_from_sampled_odometry")

    def test_heading_wrap_is_a_short_turn(self):
        data=recorded_route([(-400,400,"scanning"),(-80,80,"scanning")])
        imported=from_map_result({"mode":"hardware","scenario":"continuous-traversal",
            "origin_cm":data["origin_cm"],"pose_cm":data["points"][-1]["pose_cm"],
            "trace":[{"pose_cm":p["pose_cm"],"phase":p["phase"]} for p in data["points"]],
            "observations":[]})
        self.assertLess(abs(imported["points"][-1]["right_deg"]),500)

    def test_atomic_replacement_and_invalid_data_preserve_previous_file(self):
        first=recorded_route()
        second=recorded_route([(100,100,"forward")])
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"route.json"
            save_trajectory(first,path)
            save_trajectory(second,path)
            self.assertEqual(load_trajectory(path),second)
            old=path.read_bytes()
            broken=copy.deepcopy(second)
            broken["points"][1]["left_deg"]=math.nan
            with self.assertRaises(ValueError):
                save_trajectory(broken,path)
            self.assertEqual(path.read_bytes(),old)
            self.assertEqual(list(Path(folder).glob("*.tmp")),[])

    def test_missing_malformed_and_discontinuous_routes_fail_before_motion(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"missing.json"
            with self.assertRaises(FileNotFoundError):
                load_trajectory(path)
            path.write_text("broken")
            with self.assertRaises(ValueError):
                load_trajectory(path)
        data=recorded_route()
        data["points"][1]["pose_cm"]["x"]+=100
        with self.assertRaisesRegex(ValueError,"inconsistent"):
            validate(data)

    def test_zero_wheel_ticks_preserve_contact_approach_and_reverse(self):
        data=recorded_route([(100,100,"forward")]*5+
                            [(1,0,"forward"),(0,1,"forward"),(6,5,"backing_up"),
                             (-1,0,"backing_up"),(-1,-1,"backing_up"),(-100,-100,"backing_up")])
        data["points"][7]["front_contact"]=True
        plan=motion_plan(data)
        self.assertEqual([g["kind"] for g in plan],["forward","reverse"])
        self.assertTrue(plan[0]["end"]["front_contact"])
        self.assertTrue(plan[1]["contact_backup"])

    def test_single_wheel_turn_ticks_do_not_split_same_turn_direction(self):
        data=recorded_route([(-50,50,"scanning"),(-1,0,"scanning"),(0,1,"scanning"),
                             (50,-50,"scanning")])
        plan=motion_plan(data)
        self.assertEqual([g["kind"] for g in plan],["turn","turn"])
        self.assertNotEqual(plan[0]["key"],plan[1]["key"])

    def test_large_forward_travel_after_contact_is_not_silently_discarded(self):
        data=recorded_route([(100,100,"forward"),(100,100,"backing_up"),
                            (-100,-100,"backing_up")])
        data["points"][1]["front_contact"]=True
        with self.assertRaisesRegex(ValueError,"Forward travel after contact"):
            motion_plan(data)

    def test_geometry_change_rejected(self):
        data=recorded_route()
        with patch.object(config,"TRACK_WIDTH_CM",config.TRACK_WIDTH_CM+1):
            with self.assertRaisesRegex(ValueError,"geometry changed"):
                TrajectoryReplay(data)

    def test_empty_recorder_cannot_publish_a_route(self):
        with self.assertRaises(ValueError):
            TrajectoryRecorder().finish({})

    def test_traversal_automatically_replaces_saved_memory_after_moving(self):
        left,right=Motor(),Motor()
        clock=Clock(left,right)
        odom=Odometer(left,right,x=0.,y=0.,heading=90.)
        touch,sonar=Mock(),Mock()
        touch.read_raw.return_value=False
        sonar.read_cm.return_value=60
        nav=TraversalNavigator(odom,{"touch":touch,"ultrasonic":sonar},120.,
                               clock=clock,sleep=clock.sleep)
        def travel(**kwargs):
            left.position+=100
            right.position+=100
            odom.update()
            return {"side_opening":True,"forward_cm":3.75}
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"route.json"
            with contextlib.redirect_stdout(io.StringIO()), \
                 patch.object(config,"initialize",return_value={"sensors":nav.sensors}), \
                 patch.object(config,"stop_motors"), \
                 patch("final_project.mapping.traversal.Odometer",return_value=odom), \
                 patch("final_project.mapping.traversal.TraversalNavigator",return_value=nav), \
                 patch.object(nav,"contact_and_turn",side_effect=travel), \
                 patch.object(nav,"inspect_open_area",return_value=True):
                result=TraversalRun(trajectory_path=path).run()
            saved=load_trajectory(path)
            self.assertEqual(saved["points"][-1]["left_deg"],100)
            self.assertEqual(saved["source_status"],result["status"])
            old=path.read_bytes()
            with contextlib.redirect_stdout(io.StringIO()),patch.object(config,"initialize",side_effect=RuntimeError("offline")),patch.object(config,"stop_motors"):
                result=TraversalRun(trajectory_path=path).run()
            self.assertEqual(result["status"],"failed")
            self.assertEqual(path.read_bytes(),old)


class ReplayTests(unittest.TestCase):
    def setUp(self):
        self.left,self.right=Motor(),Motor()
        self.clock=Clock(self.left,self.right)
        self.odom=Odometer(self.left,self.right,x=0.,y=0.,heading=90.)
        self.touch=Mock()
        self.touch.read_raw.return_value=False

    def replay(self,data):
        return TrajectoryReplay(data,odom=self.odom,left=self.left,right=self.right,
                                touch=self.touch,clock=self.clock,sleep=self.clock.sleep)

    def test_replays_curves_turns_reverse_and_finishes_stopped(self):
        data=recorded_route()
        result=self.replay(data).run()
        self.assertEqual(result["status"],"replay_complete",result["summary"])
        self.assertEqual(result["completed_motions"],result["total_motions"])
        self.assertFalse(result["collection_enabled"])
        self.assertEqual((self.left.speed,self.right.speed),(0,0))

    def test_encoder_feedback_handles_unequal_wheel_speed(self):
        self.left.factor=.8
        result=self.replay(recorded_route()).run()
        self.assertEqual(result["status"],"replay_complete",result["summary"])

    def test_unexpected_bumper_contact_stops_without_retry(self):
        self.touch.read_raw.side_effect=lambda:self.odom.pose()["y"]>3
        result=self.replay(recorded_route()).run()
        self.assertEqual(result["status"],"failed")
        self.assertIn("Unexpected front contact",result["summary"])
        self.assertEqual((self.left.speed,self.right.speed),(0,0))

    def test_recorded_contact_can_continue_directly_into_reverse(self):
        data=recorded_route([(100,100,"forward")]*5+[(-100,-100,"backing_up")]*2)
        data["points"][5]["front_contact"]=True
        target=data["points"][5]["pose_cm"]["y"]
        self.touch.read_raw.side_effect=lambda:self.odom.pose()["y"]>=target-.4
        result=self.replay(data).run()
        self.assertEqual(result["status"],"replay_complete",result["summary"])
        self.assertIn("recorded_contact_reached",[e["event"] for e in result["events"]])

    def test_recorded_contact_crosses_encoder_ticks_and_settling_without_forward_push(self):
        data=recorded_route([(100,100,"forward")]*5+
                            [(1,0,"forward"),(0,1,"forward"),(6,5,"backing_up"),
                             (-1,0,"backing_up"),(-1,-1,"backing_up"),(-100,-100,"backing_up")])
        data["points"][7]["front_contact"]=True
        target=data["points"][7]["pose_cm"]["y"]
        command_counts=[]
        def touch():
            pressed=self.odom.pose()["y"]>=target-.4
            if pressed and not command_counts:
                command_counts.extend([len(self.left.commands),len(self.right.commands)])
            return pressed
        self.touch.read_raw.side_effect=touch
        result=self.replay(data).run()
        self.assertEqual(result["status"],"replay_complete",result["summary"])
        self.assertTrue(command_counts)
        for motor,count in zip((self.left,self.right),command_counts):
            self.assertTrue(all(v<=0 for v in motor.commands[count:]))
        self.assertIn("recorded_contact_reached",[e["event"] for e in result["events"]])

    def test_sensor_latency_is_included_in_replay_clock(self):
        data=recorded_route([(100,100,"forward")]*75)
        def touch():
            self.clock.sleep(4*config.CONTROL_DT)
            return False
        self.touch.read_raw.side_effect=touch
        result=self.replay(data).run()
        self.assertEqual(result["status"],"replay_complete",result["summary"])
        self.assertEqual((self.left.speed,self.right.speed),(0,0))

    def test_recorded_wall_contact_with_drift_continues_through_backup_and_turn(self):
        data=recorded_route([(100,100,"forward")]*5+
                            [(-100,-100,"backing_up")]*2+[(-100,100,"scanning")]*2)
        data["points"][5]["front_contact"]=True
        target=data["points"][5]["pose_cm"]["y"]
        drift=config.MAP_POSITION_TOLERANCE_CM+config.POSITION_TOLERANCE_CM
        self.touch.read_raw.side_effect=lambda:self.odom.pose()["y"]>=target-drift
        result=self.replay(data).run()
        self.assertEqual(result["completed_motions"],result["total_motions"])
        event=next(e for e in result["events"] if e["event"]=="recorded_contact_reached")
        self.assertFalse(event["within_saved_tolerance"])
        # Completing the movement sequence does not conceal endpoint drift.
        self.assertIn("saved endpoint tolerance",result["summary"])

    def test_contact_without_recorded_backup_cannot_jump_to_an_unrelated_turn(self):
        data=recorded_route([(100,100,"forward")]*5+[(-100,100,"scanning")]*2)
        data["points"][5]["front_contact"]=True
        target=data["points"][5]["pose_cm"]["y"]
        self.touch.read_raw.side_effect=lambda:self.odom.pose()["y"]>=target-.4
        result=self.replay(data).run()
        self.assertEqual(result["completed_motions"],0)
        self.assertIn("Unexpected front contact",result["summary"])

    def test_pressed_start_and_missing_button_never_start_motion(self):
        for value in (True,None):
            self.touch.read_raw.return_value=value
            result=self.replay(recorded_route()).run()
            self.assertEqual(result["status"],"failed")
            self.assertEqual(self.left.commands,[])
            self.assertEqual(self.right.commands,[])

    def test_stalled_wheel_times_out_and_stops(self):
        self.left.factor=0.
        result=self.replay(recorded_route()).run()
        self.assertEqual(result["status"],"failed")
        self.assertIn("time limit",result["summary"])
        self.assertEqual((self.left.speed,self.right.speed),(0,0))

    def test_interruption_stops_both_motors(self):
        replay=self.replay(recorded_route())
        def interrupt(dt):
            raise KeyboardInterrupt()
        replay.sleep=interrupt
        with self.assertRaises(KeyboardInterrupt):
            replay.run()
        self.assertEqual((self.left.speed,self.right.speed),(0,0))

    def test_replay_does_not_rewrite_saved_route_or_initialize_collection(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"route.json"
            save_trajectory(recorded_route(),path)
            before=path.read_bytes()
            with patch.object(config,"initialize") as initialize:
                result=self.replay(load_trajectory(path)).run()
            self.assertEqual(result["status"],"replay_complete")
            initialize.assert_not_called()
            self.assertEqual(path.read_bytes(),before)


if __name__=="__main__":
    unittest.main()
