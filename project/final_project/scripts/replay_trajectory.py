"""Inspect/import the saved trajectory, or replay it explicitly with --hardware."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
from final_project.mapping.trajectory import (
    TRAJECTORY_PATH,from_map_result,load_trajectory,save_trajectory)
from final_project.mapping.results import save_result
from final_project.mapping.replay import TrajectoryReplay,motion_plan

REPLAY_RESULT_PATH=Path(__file__).resolve().parents[1]/"runtime"/"latest-replay.json"


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory",type=Path,default=TRAJECTORY_PATH)
    parser.add_argument("--import-result",type=Path,help="Prepare an existing recorded traversal without moving.")
    parser.add_argument("--hardware",action="store_true",help="Move the robot along the saved route.")
    parser.add_argument("--output",type=Path,default=REPLAY_RESULT_PATH)
    args=parser.parse_args(argv)
    if args.hardware and args.import_result:
        parser.error("Import and hardware replay are separate operations.")
    if args.hardware and args.output.resolve()==args.trajectory.resolve():
        parser.error("Replay results must not overwrite the saved trajectory.")
    try:
        if args.import_result:
            result=json.loads(args.import_result.read_text())
            data=from_map_result(result,source_name=str(args.import_result))
            save_trajectory(data,args.trajectory)
            print("Saved %d trajectory points to %s."%(len(data["points"]),args.trajectory),flush=True)
            return 0
        data=load_trajectory(args.trajectory)  # Validate before touching hardware.
        if not args.hardware:
            groups=motion_plan(data)
            print(json.dumps({"trajectory":str(args.trajectory),"points":len(data["points"]),
                              "motions":len(groups),"source_status":data.get("source_status"),
                              "recording":data.get("recording"),"origin_cm":data["origin_cm"],
                              "endpoint_cm":data["points"][-1]["pose_cm"],
                              "nominal_motion_seconds":round(sum(g["duration_s"] for g in groups),2),
                              "timing_validated":False},indent=2))
            return 0
        def update(payload):
            payload["trajectory_file"]=str(args.trajectory)
            save_result(payload,args.output)
            print(payload["summary"],flush=True)
        replay=TrajectoryReplay(data,on_update=update)
        result=replay.run()
        return 0 if result["status"]=="replay_complete" else 1
    except KeyboardInterrupt:
        return 130
    except (OSError,ValueError) as exc:
        parser.error(str(exc))


if __name__=="__main__":
    raise SystemExit(main())
