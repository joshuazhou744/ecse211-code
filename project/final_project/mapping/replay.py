"""Feedback-controlled replay of a saved measured wheel trajectory."""
from __future__ import annotations
import math
import time
from pathlib import Path
from final_project import config, movement
from final_project.odometer import Odometer
from final_project.mapping.trajectory import load_trajectory, validate, geometry
from final_project.mapping.contact_motion import FORWARD_DPS, BACKUP_DPS, TURN_DPS, PHASE_LIMIT_S, RANGE_SAMPLE_S


def motion_plan(data):
    validate(data)
    groups=[]
    contact=None
    turn_phases={"scanning","facing_opening","undoing_tight_turn","checking_open_area"}
    for a,b in zip(data["points"],data["points"][1:]):
        if a.get("front_contact",False):
            contact=a
        dl,dr=b["left_deg"]-a["left_deg"],b["right_deg"]-a["right_deg"]
        if abs(dl)+abs(dr)<1e-6:
            continue
        turning=dl*dr<0 or (dl*dr==0 and b["phase"] in turn_phases)
        kind="turn" if turning else ("reverse" if dl+dr<0 else "forward")
        if contact is not None and kind=="forward" and b["phase"]=="backing_up":
            # Encoder settling after the recorded button press is not a
            # command to push farther into that wall before starting reverse.
            p,q=contact["pose_cm"],b["pose_cm"]
            if (math.hypot(p["x"]-q["x"],p["y"]-q["y"])>config.MAP_POSITION_TOLERANCE_CM
                or abs(movement.heading_error(p["heading"],q["heading"]))>config.MAP_HEADING_TOLERANCE_DEG):
                raise ValueError("Forward travel after contact exceeds the recorded-contact tolerance.")
            continue
        contact_backup=contact is not None and kind=="reverse"
        if contact is not None and kind!="forward":
            contact=None
        # A stationary wheel between encoder ticks must not split a contact
        # from its approach. Opposite turn directions still stay separate.
        direction=math.copysign(1,dr-dl) if kind=="turn" else None
        key=(kind,direction,b["phase"])
        speed={"turn":TURN_DPS,"reverse":BACKUP_DPS,"forward":FORWARD_DPS}[kind]
        if not groups or groups[-1]["key"] != key or a.get("front_contact",False):
            groups.append({"key":key,"kind":kind,"speed_dps":speed,"segments":[],
                           "start":a,"end":b,"duration_s":0.,
                           "contact_backup":contact_backup})
        g=groups[-1]
        duration=max(abs(dl),abs(dr))/speed
        g["segments"].append({"a":a,"b":b,"start_s":g["duration_s"],"duration_s":duration})
        g["duration_s"]+=duration
        g["end"]=b
    for i,g in enumerate(groups):
        following=groups[i+1] if i+1<len(groups) else None
        g["contact_transition"]=(g["kind"]=="forward" and g["end"].get("front_contact",False)
                                 and (following is None or
                                      (following["kind"]=="reverse" and following.get("contact_backup"))))
    return groups


def reference(group,elapsed):
    segments=group["segments"]
    for part in segments:
        if elapsed < part["start_s"]+part["duration_s"]:
            f=max(0.,(elapsed-part["start_s"])/part["duration_s"])
            a,b=part["a"],part["b"]
            return (
                (a["left_deg"]+f*(b["left_deg"]-a["left_deg"]),
                 a["right_deg"]+f*(b["right_deg"]-a["right_deg"])),
                ((b["left_deg"]-a["left_deg"])/part["duration_s"],
                 (b["right_deg"]-a["right_deg"])/part["duration_s"]))
    end=group["end"]
    return (end["left_deg"],end["right_deg"]),(0.,0.)


class TrajectoryReplay:
    def __init__(self,data,*,odom=None,left=None,right=None,touch=None,
                 clock=time.monotonic,sleep=time.sleep,on_update=None):
        self.data=validate(data)
        if any(abs(data["geometry"][k]-v)>1e-9 for k,v in geometry().items()):
            raise ValueError("Wheel geometry changed since recording; refusing replay.")
        self.plan=motion_plan(data)
        self.odom,self.left,self.right,self.touch=odom,left,right,touch
        self.clock,self.sleep=clock,sleep
        self.on_update=on_update
        self.completed=0
        self.events=[]
        self.offset=[0.,0.]
        self.started=None
        self.baseline=None
        # Both wheel errors within this bound imply at most the existing
        # straight-distance and heading tolerances in the odometry model.
        cm_per_deg=math.pi*config.WHEEL_RADIUS_CM/180.
        self.wheel_tolerance=min(config.POSITION_TOLERANCE_CM/cm_per_deg,
                                 config.MAP_HEADING_TOLERANCE_DEG*config.TRACK_WIDTH_CM/
                                 (2*config.WHEEL_RADIUS_CM))
        # Correct encoder tracking error over one existing sensor-recording
        # interval; wheel-speed caps still apply to every command.
        self.encoder_gain=1./RANGE_SAMPLE_S

    def snapshot(self,status,summary):
        data={"status":status,"summary":summary,"mode":"trajectory-replay",
              "pose_cm":self.odom.pose() if self.odom else self.data["origin_cm"],
              "origin_cm":self.data["origin_cm"],"saved_endpoint_cm":self.data["points"][-1]["pose_cm"],
              "completed_motions":self.completed,"total_motions":len(self.plan),
              "source_status":self.data.get("source_status"),
              "source_recording":self.data.get("recording"),
              "elapsed_s":round(self.clock()-self.started,3) if self.started is not None else 0.,
              "collection_enabled":False,"events":list(self.events)}
        if self.on_update:
            self.on_update(data)
        return data

    def _positions(self):
        values=(self.left.get_position()-self.baseline[0],self.right.get_position()-self.baseline[1])
        if not all(math.isfinite(v) for v in values):
            raise RuntimeError("Wheel encoder unavailable during replay.")
        return values

    def _guard(self,deadline):
        if self.clock()>=deadline:
            raise TimeoutError("Replay time limit reached; stopped.")
        p=self.odom.update()
        if not all(math.isfinite(p[k]) for k in ("x","y","heading")):
            raise RuntimeError("Odometry unavailable during replay.")
        touch=self.touch.read_raw()
        if touch is None:
            raise RuntimeError("Front button reading unavailable during replay.")
        return bool(touch)

    def _contact_expected(self,group):
        # On an unchanged course, the recorded forward/contact/backup sequence
        # supplies the transition. Wheel-odometry drift is logged, not used to
        # reject the physical wall and terminate an otherwise valid handoff.
        return bool(group.get("contact_transition"))

    def _play(self,group,deadline):
        elapsed=0.
        previous_time=None
        pace=1.
        # Same duration-based bound as the existing drive/turn primitives.
        motion_deadline=min(deadline,self.clock()+3.+3.*group["duration_s"])
        while True:
            pressed=self._guard(motion_deadline)
            current=self._positions()
            end=(group["end"]["left_deg"]+self.offset[0],group["end"]["right_deg"]+self.offset[1])
            if pressed and group["kind"]!="reverse":
                if self._contact_expected(group):
                    self.left.stop()
                    self.right.stop()
                    # Anchor the following reverse to the actual contact instead
                    # of briefly driving forward to recover a missed endpoint.
                    self.offset=[current[0]-group["end"]["left_deg"],
                                 current[1]-group["end"]["right_deg"]]
                    actual=self.odom.pose()
                    expected=group["end"]["pose_cm"]
                    position_error=math.hypot(actual["x"]-expected["x"],actual["y"]-expected["y"])
                    heading_error=abs(movement.heading_error(actual["heading"],expected["heading"]))
                    self.events.append({"event":"recorded_contact_reached","pose_cm":actual,
                                        "position_error_cm":position_error,"heading_error_deg":heading_error,
                                        "within_saved_tolerance":position_error<=config.MAP_POSITION_TOLERANCE_CM
                                          and heading_error<=config.MAP_HEADING_TOLERANCE_DEG})
                    self.snapshot("running","Recorded front contact reached; continuing into its saved backup.")
                    return
                raise RuntimeError("Unexpected front contact during replay; stopped.")
            # Advance to the present time before comparing encoder tracking.
            # Sensor reads also take time; assuming each loop is exactly DT
            # compares today's wheel position with yesterday's reference and
            # needlessly slows an accurately tracking robot.
            now=self.clock()
            if previous_time is not None:
                elapsed=min(group["duration_s"],elapsed+max(0.,now-previous_time)*pace)
            previous_time=now
            desired,feed=reference(group,elapsed)
            tracking=max(abs(desired[i]+self.offset[i]-current[i]) for i in (0,1))
            if elapsed>=group["duration_s"] and max(abs(end[i]-current[i]) for i in (0,1))<=self.wheel_tolerance:
                return
            pace=max(0.,1.-tracking/self.wheel_tolerance)
            rates=[feed[i]*pace+
                   self.encoder_gain*(desired[i]+self.offset[i]-current[i]) for i in (0,1)]
            peak=max(abs(v) for v in rates)
            if peak>group["speed_dps"]:
                rates=[v*group["speed_dps"]/peak for v in rates]
            self.left.set_dps(rates[0])
            self.right.set_dps(rates[1])
            self.sleep(config.CONTROL_DT)

    def run(self):
        self.started=self.clock()
        try:
            if self.odom is None:
                devices=config.initialize(phase="mapping",mapping_line_sensors=False)
                self.left,self.right=config.get_left_motor(),config.get_right_motor()
                self.touch=devices["sensors"]["touch"]
                self.odom=Odometer(**self.data["origin_cm"])
            self.baseline=(self.left.get_position(),self.right.get_position())
            if self._guard(self.started+PHASE_LIMIT_S):
                raise RuntimeError("Release the front button before replay.")
            self.snapshot("running","Replaying the saved trajectory from (0,0), facing north.")
            for group in self.plan:
                if group.get("contact_backup"):
                    # Anchor reverse at the stopped robot, skipping the small
                    # passive encoder settling that followed recorded contact.
                    current=self._positions()
                    self.offset=[current[i]-group["start"][key]
                                 for i,key in enumerate(("left_deg","right_deg"))]
                try:
                    self._play(group,self.started+PHASE_LIMIT_S)
                finally:
                    self.left.stop()
                    self.right.stop()
                self.odom.update()
                self.completed+=1
                self.snapshot("running","Replayed movement %d of %d."%(self.completed,len(self.plan)))
            actual=self.odom.update()
            expected=self.data["points"][-1]["pose_cm"]
            if (math.hypot(actual["x"]-expected["x"],actual["y"]-expected["y"])>config.MAP_POSITION_TOLERANCE_CM
                or abs(movement.heading_error(actual["heading"],expected["heading"]))>config.MAP_HEADING_TOLERANCE_DEG):
                raise RuntimeError("Replay ended outside the saved endpoint tolerance.")
            return self.snapshot("replay_complete","Saved movement path replayed; motors stopped.")
        except KeyboardInterrupt:
            self.snapshot("interrupted","Replay stopped by operator.")
            raise
        except (RuntimeError,TimeoutError,OSError,ValueError) as exc:
            return self.snapshot("failed",str(exc))
        finally:
            if self.left:
                self.left.stop()
            if self.right:
                self.right.stop()
