"""Replaceable measured trajectory memory; loading never initializes hardware."""
from __future__ import annotations
import json
import math
import time
from pathlib import Path
from final_project import config, movement
from final_project.mapping.results import save_result

TRAJECTORY_PATH = Path(__file__).resolve().parents[1] / "runtime" / "latest-trajectory.json"
SCHEMA = "ecse211-wheel-trajectory-v1"


def finite(value):
    return isinstance(value,(int,float)) and not isinstance(value,bool) and math.isfinite(value)


def pose(value):
    if not isinstance(value,dict) or not all(finite(value.get(k)) for k in ("x","y","heading")):
        raise ValueError("Trajectory contains an invalid pose.")
    return {k:float(value[k]) for k in ("x","y","heading")}


def geometry():
    return {"wheel_radius_cm":config.WHEEL_RADIUS_CM,"track_width_cm":config.TRACK_WIDTH_CM}


def integrate(previous, dl, dr, model):
    scale=math.pi*model["wheel_radius_cm"]/180.
    distance=(dl+dr)*scale/2
    angle=(dr-dl)*scale/model["track_width_cm"]
    mid=math.radians(previous["heading"])+angle/2
    return {"x":previous["x"]+distance*math.cos(mid),
            "y":previous["y"]+distance*math.sin(mid),
            "heading":(previous["heading"]+math.degrees(angle)+180)%360-180}


def annotate_contacts(points, observations):
    cursor=0
    for event in observations:
        if event.get("event") != "front_contact":
            continue
        contact=pose(event["pose_cm"])
        candidates=[]
        for i in range(cursor,len(points)):
            p=points[i]["pose_cm"]
            distance=math.hypot(p["x"]-contact["x"],p["y"]-contact["y"])
            angle=abs(movement.heading_error(p["heading"],contact["heading"]))
            if distance <= config.MAP_POSITION_TOLERANCE_CM and angle <= config.MAP_HEADING_TOLERANCE_DEG:
                candidates.append((distance+angle*math.pi/180.*config.TRACK_WIDTH_CM/2,i))
        if not candidates:
            raise ValueError("Cannot locate the recorded front-contact point in the trajectory.")
        _,index=min(candidates)
        points[index]["front_contact"]=True
        cursor=index+1


def validate(data):
    if not isinstance(data,dict) or data.get("schema") != SCHEMA:
        raise ValueError("Unsupported trajectory file.")
    model=data.get("geometry",{})
    if not all(finite(model.get(k)) and model[k]>0 for k in ("wheel_radius_cm","track_width_cm")):
        raise ValueError("Trajectory has invalid wheel geometry.")
    origin=pose(data.get("origin_cm"))
    if any(abs(origin[k]-v)>1e-6 for k,v in {"x":0.,"y":0.,"heading":90.}.items()):
        raise ValueError("Replay requires the saved origin (0,0), facing north.")
    points=data.get("points")
    if not isinstance(points,list) or len(points)<2:
        raise ValueError("No travelled trajectory is available.")
    previous=None
    moving=False
    for point in points:
        if not isinstance(point,dict) or not all(finite(point.get(k)) for k in ("left_deg","right_deg","t_s")):
            raise ValueError("Invalid trajectory wheel position or timestamp.")
        p=pose(point.get("pose_cm"))
        if not isinstance(point.get("phase"),str) or not isinstance(point.get("front_contact",False),bool):
            raise ValueError("Invalid trajectory phase or contact marker.")
        if previous:
            if point["t_s"] < previous["t_s"]:
                raise ValueError("Trajectory timestamps are out of order.")
            dl=point["left_deg"]-previous["left_deg"]
            dr=point["right_deg"]-previous["right_deg"]
            moving |= abs(dl)+abs(dr)>1e-6
            # Dense recording must not hide an unsampled half-turn.
            dtheta=(dr-dl)*model["wheel_radius_cm"]/model["track_width_cm"]
            if abs(dtheta)>=90:
                raise ValueError("Trajectory has an unsampled rotation; cannot replay it faithfully.")
            predicted=integrate(previous["pose_cm"],dl,dr,model)
            if (math.hypot(predicted["x"]-p["x"],predicted["y"]-p["y"])>config.MAP_POSITION_TOLERANCE_CM
                or abs(movement.heading_error(predicted["heading"],p["heading"]))>config.MAP_HEADING_TOLERANCE_DEG):
                raise ValueError("Wheel trajectory and recorded poses are inconsistent.")
        else:
            if abs(point["left_deg"])+abs(point["right_deg"])+abs(point["t_s"])>1e-6:
                raise ValueError("Trajectory must start at relative zero encoders and time.")
            if any(abs(p[k]-origin[k])>1e-6 for k in origin):
                raise ValueError("Trajectory start does not match the origin.")
        previous=point
    if not moving:
        raise ValueError("Trajectory contains no movement.")
    return data


def load_trajectory(path=TRAJECTORY_PATH):
    return validate(json.loads(Path(path).read_text()))


def save_trajectory(data,path=TRAJECTORY_PATH):
    validate(data)
    return save_result(data,path=path)


def from_map_result(result, *, source_name="saved mapping result"):
    if result.get("mode") != "hardware" or result.get("scenario") not in ("continuous-traversal","contact-mapping"):
        raise ValueError("Import requires a recorded hardware traversal.")
    origin=pose(result.get("origin_cm"))
    raw=[{"pose_cm":origin,"phase":"origin"}]+list(result.get("trace",[]))
    raw.append({"pose_cm":pose(result.get("pose_cm")),"phase":raw[-1]["phase"]})
    points=[]
    left=right=0.
    prior=origin
    scale=math.pi*config.WHEEL_RADIUS_CM/180.
    residual_max=0.
    for entry in raw:
        p=pose(entry["pose_cm"])
        angle=math.radians(movement.heading_error(p["heading"],prior["heading"]))
        mid=math.radians(prior["heading"])+angle/2
        dx,dy=p["x"]-prior["x"],p["y"]-prior["y"]
        ds=dx*math.cos(mid)+dy*math.sin(mid)
        cross=-dx*math.sin(mid)+dy*math.cos(mid)
        residual_max=max(residual_max,abs(cross))
        if abs(cross)>config.MAP_POSITION_TOLERANCE_CM or abs(angle)>=math.pi/2:
            raise ValueError("Saved poses contain a gap too large to reconstruct.")
        dl=(ds-config.TRACK_WIDTH_CM*angle/2)/scale
        dr=(ds+config.TRACK_WIDTH_CM*angle/2)/scale
        if points and abs(dl)+abs(dr)<1e-6:
            continue
        left+=dl
        right+=dr
        points.append({"left_deg":left,"right_deg":right,"pose_cm":p,
                       "t_s":float(len(points)),"phase":entry.get("phase","unknown")})
        prior=p
    annotate_contacts(points,result.get("observations",[]))
    data={"schema":SCHEMA,"origin_cm":origin,"geometry":geometry(),"points":points,
          "recording":"reconstructed_from_sampled_odometry",
          "timing":"sample_order_only","source_name":source_name,
          "source_status":result.get("status"),"source_summary":result.get("summary"),
          "source_elapsed_s":result.get("elapsed_s"),"mapping_complete":False,
          "reconstruction_max_lateral_residual_cm":residual_max}
    return validate(data)


class TrajectoryRecorder:
    def __init__(self,*,clock=time.monotonic):
        self.clock=clock
        self.started=None
        self.baseline=None
        self.points=[]

    def observe(self,p,left,right,phase):
        if left is None or right is None:
            return
        p=pose(p)
        if not finite(left) or not finite(right):
            raise ValueError("Cannot record invalid wheel encoders.")
        if self.baseline is None:
            self.baseline=(left,right)
            self.started=self.clock()
        l,r=left-self.baseline[0],right-self.baseline[1]
        if self.points and abs(l-self.points[-1]["left_deg"])+abs(r-self.points[-1]["right_deg"])<1e-6:
            return
        self.points.append({"left_deg":float(l),"right_deg":float(r),"pose_cm":p,
                            "t_s":self.clock()-self.started,"phase":phase})
        if len(self.points)==1:
            self.points[0]["t_s"]=0.

    def finish(self,result,*,source_name="latest traversal", rebase_to_encoders=False):
        points=[dict(p) for p in self.points]
        annotate_contacts(points,result.get("observations",[]))
        if rebase_to_encoders:
            # Keep contacts matched to localized poses, then remove tape snaps
            # from the replay frame so it agrees with the recorded wheel motion.
            model = geometry()
            for previous, current in zip(points, points[1:]):
                current["pose_cm"] = integrate(
                    previous["pose_cm"], current["left_deg"] - previous["left_deg"],
                    current["right_deg"] - previous["right_deg"], model,
                )
        return validate({"schema":SCHEMA,"origin_cm":points[0]["pose_cm"] if points else None,
                         "geometry":geometry(),"points":points,"recording":"measured_wheel_encoders",
                         "timing":"monotonic_seconds","source_name":source_name,
                         "source_status":result.get("status"),"source_summary":result.get("summary"),
                         "source_elapsed_s":result.get("elapsed_s"),"mapping_complete":False})
