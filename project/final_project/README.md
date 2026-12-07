# ECSE 211 robot: working system and agent handoff

Updated **2026-12-03 (America/Toronto)**. Start here for the robotics work.
The hardware is built. Live mapping, trajectory recording, and movement-only
replay have worked together on the physical robot, and the user confirmed the
successful replay. This is a working movement baseline, not a completed
two-phase snow-removal submission.

## Verified working baseline

| Run | Result | Evidence |
| --- | --- | --- |
| Fresh mapping | Reached a sustained open area in 80.913 s; saved 3,119 encoder/pose points | [mapping result](runtime/mapping-contact-continuation-02.json), [log](runtime/mapping-contact-continuation-02.log) |
| Replay of that mapping | `replay_complete`; all 10 movement groups finished in 99.877 s; motors stopped; collection disabled | [replay result](runtime/replay-contact-continuation-01.json), [log](runtime/replay-contact-continuation-01.log) |
| Operator observation | User confirmed that the physical replay worked | Conversation, 2026-12-03 |

Preserved successful route: [mapping-contact-continuation-02-trajectory.json](runtime/mapping-contact-continuation-02-trajectory.json).
The exact replay input is also preserved as
[replay-contact-continuation-01-source.json](runtime/replay-contact-continuation-01-source.json).

SHA-256 of that successful route:
`d5eabaa2e48527fce9de209f36d624fd0bdd71038ae3ddffdbeb5889b50e6359`.

`runtime/latest-trajectory.json` currently contains that route, but it is
replaceable working memory: a new nonempty mapping run overwrites it, including
a run interrupted or stopped by a fault. Preserve the named successful files.
Replay does not overwrite the route. At this handoff the hardware worker is idle.

A snapshot of this working version, including its documentation and run evidence,
is saved on the Pi at
`/home/pi/Desktop/ecse211-code/codex-backups/working-mapping-replay-20261203/project.tar.gz`.
Its neighboring `project.tar.gz.sha256` verifies the archive. The source-file
manifest is [working-baseline-20261203.json](runtime/working-baseline-20261203.json).

## Where to work and how to connect

- **Authoritative live code:** `/home/pi/Desktop/ecse211-code/project` on the Pi.
- **Python package:** `final_project/` under that directory.
- **Local review mirror:** `/Users/aaronshah/Desktop/TISC/moftography/robot_project`.
  Changes made only in this mirror do not reach the robot. The user explicitly
  wants robot changes made on the Pi, then mirrored locally.
- **Remote backups:** `/home/pi/Desktop/ecse211-code/codex-backups/`.
- **Original local snapshot:** `robot_setup/snapshots/20261202T014856.789605Z/`
  in the Mac workspace. Treat snapshots as historical, not the current project.
- Pi: `pi@192.168.50.5`, hostname `dpm-17`, tested Python **3.9.5**.
  `rg` and `pytest` are absent on the Pi; use `grep` and `unittest` there.
- The Pi's wall clock is wrong (files show 2021). Do not infer current versions
  from remote mtimes. Use hashes, named run records, and monotonic run timing.

The working network arrangement is Mac Wi-Fi on **dpm-17-hotspot** for the Pi,
plus **iPhone USB Personal Hotspot** for internet. This lets Codex remain on the
Mac with internet while its commands operate on the Pi over SSH. The Pi does not
need internet or a separately installed Codex. The USB cable has arrived and
this arrangement has been used successfully.

From the Mac:

```bash
ssh -tt -i "$HOME/.ssh/id_ed25519_dpm17" \
  -o IdentitiesOnly=yes -o BatchMode=yes -o StrictHostKeyChecking=yes \
  -o ConnectTimeout=8 -o ServerAliveInterval=5 -o ServerAliveCountMax=2 \
  pi@192.168.50.5
```

If SSH becomes unreachable, first check that Mac Wi-Fi still joins
`dpm-17-hotspot` and the iPhone USB internet link remains connected.
Automatic Wi-Fi reconnection failed earlier; the user rejoined it manually.
Do not change the robot's network setup or copy private key contents into logs.

## Hardware and coordinate conventions

| Device | Port / setting |
| --- | --- |
| Left drive motor | C, inverted |
| Right drive motor | B, inverted |
| Intake motor | D |
| Outtake motor | A |
| Front protruding touch bumper | S1 |
| Left-facing ultrasonic sensor | S4; physical mount +90 degrees from forward |
| Left floor sensor | S3, EV3 red, line threshold 120 |
| Right floor sensor | S2, NXT green, line threshold 380 |
| Wheel radius / axle track width | 2.15 cm / 20 cm |

Read [config.py](config.py) before changing ports or geometry. Some constants
there belong to legacy forward-sonar/grid code and are not used by the live
left-sonar traversal.

Each fresh mapping or replay process assumes the wheel axle is at **(0,0)**,
facing north (**+y, heading 90 degrees**), with the front button released.
The user physically resets it between runs. These are coordinates relative to
the starting placement, not proof of position in the assignment's global grid.
The original relative traversal takes no entrance coordinates. Supply both
`s1/s2` with `--traverse` to navigate to the entrance from the origin first.

`pose_cm` and saved trajectory poses are centimetres. The separate `@robot`
panel pose is a transformed tile/display coordinate; its initial (-0.5,-0.5)
does not mean the physical origin changed. Inspect `pose_cm` when debugging.

The left sensor was initially described as a light sensor but was confirmed to
be ultrasonic. The two floor sensors are separate. Junctions are possible; the
user reported no dead ends and an exit opening into a wider empty area.
Those reports are not hardcoded course layouts or formal instructor rulings.

## Run mapping, then replay

These commands move the robot. A user's run instruction plus established reset
readiness is sufficient; do not repeatedly ask for permission. If a previous
run is still active, stop it first. If the robot is being carried back, wait for
reset readiness before starting a new process.

Run the commands below in **Bash on the Pi**, from:

```bash
cd /home/pi/Desktop/ecse211-code/project
```

Use unused run names instead of overwriting evidence. Back up the current route
before a new mapping if it needs preserving.

Fresh mapping uses **both `--hardware --traverse`**:

```bash
cp final_project/runtime/latest-trajectory.json \
   final_project/runtime/before-next-mapping-001.json

timeout --signal=INT --kill-after=3s 125s \
  python3 -u -m final_project.devtools.worker --action script \
  --script scripts/map_street.py -- \
  --hardware --traverse \
  --output final_project/runtime/mapping-next-001.json
```

For an origin-to-entrance run, add `--s1 X Y --s2 X Y` with the actual
coordinates. Facing into the street, `s1` is the left endpoint and `s2` is the
right. The robot enters the first tile before starting traversal, and the
approach and traversal share the same 120-second deadline. The combined
mode has been checked with mocks and still needs physical validation.

The copy assumes a previous route exists; omit it for a truly empty first setup.
After a run, preserve a named copy of `latest-trajectory.json` alongside its
mapping result. Use `tee` with Bash `set -o pipefail` when capturing a log, and
retain the worker's exit status. The application has a **120-second** phase
deadline; the 125-second outer timeout is a cleanup fallback, not extra phase time.

Inspect the current saved route **without moving**:

```bash
python3 -m final_project.scripts.replay_trajectory
```

For replay, keep the course unchanged and reset the axle and heading to the same
start used for mapping. Freeze the input, then use the worker:

```bash
cp final_project/runtime/latest-trajectory.json \
   final_project/runtime/replay-next-001-source.json

timeout --signal=INT --kill-after=3s 125s \
  python3 -u -m final_project.devtools.worker --action script \
  --script scripts/replay_trajectory.py -- \
  --hardware \
  --trajectory final_project/runtime/replay-next-001-source.json \
  --output final_project/runtime/replay-next-001.json
```

This runs movement only. It neither enables intake/outtake nor starts a new map.
Starting another process resets encoder baselines; it is **not** a mid-route
resume. The legacy `--resume-contact-result` option is not a saved-trajectory
replay checkpoint.

## Stop and avoid overlapping hardware jobs

All live actions must use `final_project.devtools.worker`. It owns
`/tmp/ecse211-final-hardware-<uid>.lock`, records its PID, and stops motors in
`finally` on SIGINT/SIGTERM/SIGHUP. Do not run concurrent hardware scripts,
sensor probes, or a second controller against it.

Ctrl-C through SSH did not always stop the remote worker promptly. Use a second
SSH session and the owned PID. This stops only this project's recognized worker:

```python
import fcntl, os, signal, time
from pathlib import Path

path = Path("/tmp/ecse211-final-hardware-%d.lock" % os.getuid())
with path.open("a+") as lock:
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        print("Hardware already idle")
    except BlockingIOError:
        pid = int(path.read_text().strip())
        command = Path("/proc/%d/cmdline" % pid).read_bytes().replace(b"\0", b" ")
        if b"final_project.devtools.worker" not in command:
            raise RuntimeError("Unexpected lock owner; no signal sent")
        os.kill(pid, signal.SIGINT)
        for _ in range(50):
            time.sleep(0.1)
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                print("Worker stopped; hardware idle")
                break
            except BlockingIOError:
                pass
        else:
            raise RuntimeError("Worker has not released the hardware lock")
```

After an interrupted chat/tool call, the remote program may still be running.
Check the lock and stop/verify it before another run. Do not delete a busy lock
file or start a new process assuming the interrupted chat stopped the motors.

## How the working controller behaves

### Mapping

[scripts/map_street.py](scripts/map_street.py) with `--traverse` runs
[mapping/traversal.py](mapping/traversal.py), using
[mapping/contact_motion.py](mapping/contact_motion.py) and the measured odometer.

1. Drive forward, watching the front button and left sonar. Forward wall
   following steers toward the inherited 8.2 cm target. After stable alignment
   it holds the measured heading; a gap does not attract the wall follower.
2. On front contact, stop forward movement and back **straight 8 cm**.
   Side sonar does not steer or lengthen reverse motion. The normal backup
   follows the measured contact heading, not an old turn target.
3. Check the left ray before scanning. Otherwise scan clockwise in 90-degree
   steps, excluding the wall just contacted. Three valid readings at least
   30.48 cm select an open ray. Sensor observations choose the route.
4. Nominal left/right corners use the user's **70-degree** course-change setting.
   Sensor mounting remains physically 90 degrees. U-turns and probe rotations
   are not all 70-degree turns.
5. Continue through subsequent contacts. A sustained side opening over one tile
   triggers a three-direction open-area probe. `traversal_open_area` ends the run
   and saves it; it does not certify the official exit or all junction coverage.

**The 8 cm forward wall target must not gate turning.** During a scan the sensor
ray rotates, so a fixed side-reading requirement caused the robot to stop after
its first contact. The current traversal keeps sampling sensor health but does
not reject a turn solely because that ray reads under 8 cm.

A physical bumper hit during a turn raises `FrontContact`. Traversal undoes the
already-traversed rotations, permits bumper contact while unwinding, makes a
straight 8 cm retreat on the known incoming leg, and retries. It is bounded by
available previously travelled space and the phase deadline, not a two-attempt
counter. A stuck bumper after backup, missing sensors/odometry, no known retreat
space, no discovered opening, or the deadline can still stop motion. Do not
promise unconditional "never stops" or remove those fault/stop paths.

### Recording and replay

[mapping/trajectory.py](mapping/trajectory.py) attaches a passive odometer
observer and records actual left/right wheel encoder positions, relative poses,
monotonic times, phases, and annotated front contacts. The JSON schema is
`ecse211-wheel-trajectory-v1`. It captures curves, backups, search rotations,
and end-of-run probe motion, not just a clean collection route.

On stopping, a nonempty map atomically replaces `runtime/latest-trajectory.json`.
Failed/partial runs carry their actual source status. An empty failed startup
does not erase the previous route.

[mapping/replay.py](mapping/replay.py) follows those wheel trajectories with
encoder feedback and speed limits. Important fixes to preserve:

- Single-wheel encoder ticks must not split a forward approach away from its
  recorded contact. Turn ticks with one wheel momentarily stationary retain
  the correct turn direction.
- Small passive forward settling immediately after recorded contact is not
  replayed as a command to push into the wall. The saved reverse is anchored
  to the stopped robot. Larger unexplained forward travel is rejected.
- The reference clock includes real sensor/read-loop time. The old fixed-loop
  assumption made playback far slower and interfered with contact handling.
- A recorded forward/contact/backup sequence advances into the saved backup
  when the bumper is pressed, even when odometry is outside the old matching
  band. Position/heading discrepancies are logged; the pose is not teleported.
  An unrecorded contact or a contact without a matching continuation remains
  a fault. Final endpoint drift is still checked.

Replay validates the source and wheel geometry before motion, leaves collection
motors uninitialized, and does not rewrite the saved file.

## Code map and existing tools

| Area | Files / role |
| --- | --- |
| Hardware lifecycle and ports | [config.py](config.py), [drive.py](drive.py), [sensors.py](sensors.py), [touch.py](touch.py) |
| Motion and pose | [movement.py](movement.py), [odometer.py](odometer.py) |
| Live traversal / recording / replay | `mapping/traversal.py`, `contact_motion.py`, `trajectory.py`, `replay.py` |
| File output | [mapping/results.py](mapping/results.py), `runtime/*.json` and logs |
| Intake / disposal primitives | [intake.py](intake.py), [outtake.py](outtake.py), [scripts/test_intake.py](scripts/test_intake.py) |
| Legacy route/planner work | `mapping/recorded_route.py`, `phase_one.py`, `left_sonar.py`, `phase_simulation.py` |
| Browser control panel | `devtools/server.py`, `controller.py`, `worker.py`, `static/` |
| Direct waypoint helper | [navigation.py](navigation.py); only suitable for known-clear straight legs |

The browser panel already exists. It binds to Pi loopback on port 8766 for
hardware (8765 for simulation), uses a control token, and has heartbeat/watchdog
stops. An SSH `-L 8766:127.0.0.1:8766` tunnel can expose it locally. Its mapping
options still emphasize the legacy `s1/s2` flow; do not assume the panel launches
the current traversal/replay workflow. The SSH worker commands above are the
physically verified path. A short or missing browser heartbeat may stop panel
jobs independently of the mapping controller.

`main.py` is an environment/drive-test entry point, not the finished two-phase
mission. Running `map_street.py --hardware` without `--traverse` also selects
different behavior. With `s1/s2` alone, it uses the grid mapper. With
`s1/s2` and `--traverse`, it uses the grid mapper's entrance approach and
then hands off to continuous traversal.

The older [MAPPING.md](MAPPING.md) records development history, including
superseded 90-degree turns, long reverse steering, one-shot stop behavior, and
straight-leg return tests. Use this README for the current system. Backups
`before-replay-contact-timing-fix-20261203` and
`before-contact-continuation-20261203` preserve the relevant earlier versions;
they are not the successful baseline to restore.

## Verification without moving the robot

From the Pi project directory:

```bash
python3 -m unittest \
  final_project.tests.test_traversal \
  final_project.tests.test_trajectory \
  final_project.tests.test_contact_motion \
  final_project.tests.test_side_clearance
```

Latest execution of that command: **82 tests; 81 passed and one existing expected
failure**. The expected failure is a separate 70-degree synthetic course that
exceeds the 120-second deadline. It is not the successful physical course above.
Do not hide this limitation or assume all layouts meet the time limit.

These tests use simulated motors; traversal fixtures disable persistent route
output. Keep that separation when adding tests so they cannot overwrite a
user's saved route. The `test_robot_python` launcher-file check is Mac-specific:
its expected `tools/control-robot` and `tools/sync-robot` paths are absent on the
Pi. Do not create or assume those wrappers just to satisfy that host-only test.

## What remains for the final project

The [project brief](docs/ECSE211_F26_Project.pdf) (pp. 1-2) is copied from the
Mac workspace's `lab_docs/ECSE211_F26_Project.pdf`. Its Figure 1 is only an example,
not a course to hardcode. It specifies a 9 x 5 grid, 30.48 cm squares, and a
one-square-wide street. Only facilitator-provided `s1, s2, d1, d2` may be entered
as course-specific information.

Each official phase has **two minutes**. Phase 1 must start at the origin,
reach the supplied entrance, map the entire street, and return to the origin;
wall contact is allowed then. After a facilitator-controlled pause, Phase 2
must collect and carry the snow, avoid wall contact, deposit at `d1/d2`, and
return to the origin. Snow/container must not be dragged. The brief's current
snow material is 12.7 mm pom-poms. Track instructor clarifications separately.

Outstanding work, in practical order:

1. **Preserve this working movement baseline.** Keep the successful route,
   source hashes, logs, and short straight backup. Make focused changes and
   test new behavior without hardcoding this course.
2. **Build the collection phase.** Intake/outtake primitives exist, but
   collection is not integrated or validated with replay. Start with controlled
   mechanism tests when requested, then coordinate intake during the selected
   route and stop every motor on exit.
3. **Fix collection initialization deliberately.** Current replay initializes
   `phase="mapping"`. `config.initialize(phase="collection")` enables collection
   motors but currently creates no mapping sensors; changing only that string
   would break replay's bumper access. The lifecycle forbids changing phases
   in an initialized process. Design the combined motor/sensor setup rather
   than lazily creating unregistered intake hardware from a mapping run.
4. **Make a Phase 2 route that does not touch walls.** The working saved route
   includes exploratory scans and bumper-contact approaches. Playing it with
   the intake switched on is not yet compliant collection. Plan/contactlessly
   follow suitable approaches and turns, and preserve clearance for the entire
   chassis. One left range ray does not measure the full swept body.
5. **Finish Phase 1 navigation and map coverage.** Integrate the official
   origin-to-entrance approach, street dimensions/junction discovery, and
   coverage tracking. The current reactive trace and open-area observation do
   not prove all branches were visited. Use only observed geometry and the
   allowed entrance/drop-off inputs.
6. **Implement automatic return and drop-off.** Current runs require a manual
   reset and do not return home. The older straight-leg return helper is not
   valid for the current curved trajectory without integration. Route to the
   bucket safely, deposit the carried load, support another collection trip
   if needed, and return to the origin.
7. **Add the phase coordinator and verify timing.** Pause after mapping and wait
   for facilitator input; never auto-start collection. Budget all travel,
   collection, disposal, and return inside each phase's two minutes. The
   99.877-second movement-only replay does not include those extra operations.
8. **Validate repeatability and localization.** Floor readings are recorded,
   but the live continuous path has no completed grid-line correction/coverage
   integration. Validate varied courses, reset accuracy, battery/load effects,
   occasional missing sensor reads, and long-run wheel drift. Keep evidence
   and distinguish simulation, physical observations, and untested assumptions.

The next agent should read this file, inspect the named successful evidence,
and follow the user's next feature request. For an open-ended handoff, clarify
which remaining feature to tackle. Do not restart mapping,
overwrite the saved route, or activate collection merely to inspect the project.

