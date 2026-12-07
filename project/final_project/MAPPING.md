# Mapping development on dpm-17

> **Historical development notes.** The current working behavior, commands,
> successful run evidence, and remaining work are in [README.md](README.md).
> Sections below include superseded controllers and must not override that handoff.

The robot code is in /home/pi/Desktop/ecse211-code/project.
Changes are made on the Pi. The original code is archived under
../codex-backups/mapping-before-20261202/final_project.tar.gz.
The preceding tile-centre command is also backed up under
../codex-backups/before-contact-motion-20261202/.

## Current physical sequence

Without entrance coordinates, scripts/map_street.py now uses contact_motion.py.
Start with the axle at the chosen (0,0), facing north along the corridor, with
the front switch released. Positions are recorded in centimetres relative to
that starting pose. No example drawing, wall positions, or turn sequence is
hardcoded.

1. Drive straight until the front switch is pressed.
2. Stop, reverse straight by at least the existing 8 cm minimum, and confirm
   that the switch has released. Reverse is limited to the path just travelled
   and the existing 30 cm maximum.
3. Inspect the left ultrasonic reading. If blocked, rotate clockwise in
   90-degree steps, checking at each cardinal direction.
4. When the left sensor sees a clear direction, turn 90 degrees LEFT to point
   the front into that direction.
5. Continue forward in a normal contact survey. The one-corner check stops here.

The search order is left, previous front, right, back; sensor observations
choose the direction. A scan requires all three readings to be at least one
tile (30.48 cm). This is a geometry-based starting setting, not a validated
clearance guarantee. A short side-wall cutoff can misclassify the front wall
after backing away from it.

Bumper contact is expected only during forward exploration. Contact while
turning, missing sensor readings, a board limit, or the phase deadline stop the
motors. If all four scan directions look blocked, stop without guessing.

## One-corner test

Run from the project directory through the existing hardware-locking worker:

    python3 -u -m final_project.devtools.worker --action script \
      --script scripts/map_street.py -- --hardware --check-contact-turn

The check stops after the sensor-selected turn. It does not claim to have
mapped the whole street or returned to the origin. Reset the physical robot
before starting a new run; a new process always establishes a new origin.

Without --check-contact-turn, contact surveying continues after each turn.
It records relative poses, front contacts, left openings, backup distances,
scan directions, and each successfully traversed straight leg. Raw floor-sensor
readings are retained with the outgoing trace.

Exploration reserves estimated time to return over the recorded legs. The
estimate uses the configured motor controller and is scaled up when a motion
takes longer than that model predicted. A hard 120-second deadline still
applies. This estimate has not yet been validated as a reliable timing bound.

The return reverses along each previously traversed straight leg and undoes
turns at the recorded corner points, ending facing north. The path behind the
robot must remain clear: the front switch does not detect newly introduced
obstacles behind it. Each waypoint is checked against the existing mapping
position tolerance. No diagonal shortcuts or unobserved connections are used.

To test one corner and the return journey from a fresh start:

    python3 -u -m final_project.devtools.worker --action script \
      --script scripts/map_street.py -- --hardware --return-after-turns 1

This test's success status is return_check_complete, separate from a complete
street map. Full junction coverage and calibrated wall geometry remain
unresolved; the contact-survey mode does not certify completed Phase 1.

## Planner and simulation

phase_one.py retains the tested branch exploration/return planner. It only
traverses observed open edges and distinguishes one-tile junctions from a
wider apron using a fully observed open 2x2 square. Demo fixtures use this same
planner with hidden layouts; the planner receives wall readings, not exit
labels.

Providing both --s1 and --s2 selects the separate tile-centre hardware adapter.
That adapter is not the current motion test: its in-place scans and approach
need physical clearance verification before it can be used successfully.

The remaining integration is branch discovery/coverage and calibrated sensor
geometry. The recorded return is now implemented and tested with fake motors;
its physical validation is the next trial. There is no automatic Phase 2 start.

## Evidence and limits

The first physical run stopped on actual bumper contact during an initial
right turn, after 12.365 seconds. It mapped no tiles and did not return home.
Its result and log are preserved as runtime/mapping-test-20261202-01.json
and runtime/mapping-test-20261202-01.log. The current sequence removes that
initial coordinate-targeted turn.

The first contact-led corner check completed in 39.828 seconds. It drove about
109.42 cm to front contact, reversed 8.049 cm, saw the left wall at 4.6 cm and
the previous front wall at 19.1 cm, then selected the rightward opening. The
user confirmed the final direction and wall clearance. The robot stopped at
approximately (-0.14, 101.347) cm facing east, without returning home. These
are run observations, not values fed back as a hardcoded route.

The successful check is preserved in runtime/contact-turn-test-20261202-01.json
and its matching .log. Its code is backed up under
../codex-backups/contact-turn-verified-20261202/.

Simulation validates software decisions, not robot geometry, traction, tape
thresholds, or completion within two minutes. The 8 cm backup and scan clearance
must be checked on the assembled robot. The floor sensor calibration and motor
port configuration have not been changed.

Use Python's built-in unittest; pytest is not installed on the Pi:

    python3 -m unittest final_project.tests.test_contact_motion \
      final_project.tests.test_phase_one final_project.tests.test_recorded_route -v

No motors or sensors are initialized by these tests.


## Current continuous traversal and 70-degree trial

Run the continuous course controller with:

    python3 -u -m final_project.devtools.worker --action script \
      --script scripts/map_street.py -- --hardware --traverse

This mode steers away from a left wall below the 8 cm target instead of ending
the run at an ordinary near-wall reading. Larger ranges do not request a wall
correction. The inherited proportional gain is 8 and maximum bias is 48 dps;
the minimum active bias corresponds to the existing 2-degree heading tolerance.
These are control settings awaiting physical calibration, not clearance guarantees.

After front contact it reads the left sensor, backs at least 8 cm while correcting
clearance, then selects a direction from live readings. A tight scan can undo
its rotations, retreat farther within the previously travelled distance, and
retry once. Ineffective corrections, sensor loss, a bumper press during a turn,
and the 120-second deadline still terminate motion and save the observations.

The latest user-requested corner setting is 70 degrees relative to the incoming
course, for both left and right corners. Sensor scan angles remain tied to the
physical 90-degree left mount. Actual odometry is retained; a commanded 70-degree
turn is not relabelled as a measured 90-degree turn. This setting has software
target checks but has not yet been physically tested. The ideal square-corridor
simulation explicitly uses 90-degree geometry and is not validation of this
hardware adjustment.

Short gaps do not finish traversal. After a left opening persists for a street
width, it inspects left, ahead and right. A sufficiently open area ends this
traversal and saves the measured pose trace. This is not proof of the official
exit or full junction coverage. Automatic return is not enabled for the curved
steering path; the older straight-leg return controller is not used in this mode.

The first physical continuous run completed two corners and several automatic
clearance corrections, then ended after a correction failed to improve over a
street width and a bounded backoff. Its JSON and log are preserved as
runtime/continuous-traversal-test-01.*. It did not complete the course.


## Post-turn wall alignment

Continuous traversal now has acquiring, aligning and cruising states. After
each turn it waits for a confirmed left wall and steers in both directions
toward approximately 8 cm sensor-face clearance. The target is 8.2 cm, within
the original follower's 0.4 cm resolution above the 8 cm minimum. Range trend
damping uses the differential-drive small-angle model and the existing 8 cm
spatial smoothing length. These control settings still need physical validation.

During alignment, the old turn heading no longer fights the wall feedback.
Once the distance stays in the 8–8.4 cm band over a track-width of travel and
heading variation remains within the existing 2-degree tolerance, it holds
the observed heading and resumes ordinary forward/button/side polling.
Stationary readings cannot satisfy this moving-baseline condition. Drift
restarts alignment. Missing walls/gap readings do not attract the robot.
The front bumper remains active in all states. Contact still invokes the
minimum 8 cm backup and the next turn, then begins alignment again.

Clockwise search now uses explicit 90-degree scan steps. This avoids a nominal
180-degree command taking the opposite shortest arc because of a small initial
heading error; the known front wall is still not selected as an opening.

The hardware was stopped before installing this change. The 90-degree ideal
course simulation completes with alignment enabled. The 70-degree ideal
course aligns after its turns and reaches the open-area probe, but hits the
unchanged 120-second deadline during that scan. Its full-completion assertion
is retained as an explicit expected failure, not a claimed timing success.


## Saved trajectory and movement-only replay

The replaceable route memory is runtime/latest-trajectory.json. A traversal
records measured left/right wheel positions and poses, then atomically replaces
this file after stopping. A partial traversed route is saved with its actual
source status; it is not labelled a complete map. An empty or failed startup
does not erase the previous route. Simulation tests disable this persistence.

The initial file was prepared from runtime/wall-alignment-traversal-test-06.json.
That older run has sampled odometry rather than raw wheel positions, so its
691 movement points are explicitly marked reconstructed_from_sampled_odometry.
The saved endpoint is (77.750, 165.866) cm, heading -5.030 degrees, including
the final backoff. Future traversals use measured_wheel_encoders.

Inspect the file without moving:

    python3 -m final_project.scripts.replay_trajectory

After resetting the axle to the same (0,0) and initial forward direction,
run movement-only playback through the usual hardware-lock worker:

    python3 -u -m final_project.devtools.worker --action script \
      --script scripts/replay_trajectory.py -- --hardware

Replay initializes only drive/mapping devices, leaves collection motors
uninitialized, and writes runtime/latest-replay.json. It never overwrites
latest-trajectory.json or starts the mapper. It follows the recorded wheel
path with encoder feedback, preserving curves, search rotations and backups.
The reference slows when a wheel lags. Unexpected front contact stops replay;
a contact recorded at a forward endpoint can transition directly into the
recorded reverse movement. Sensor failure, interruption and deadlines stop
the motors. The source geometry must match the current wheel geometry.

The original route was software-replayed through all 21 movement sections to
its recorded endpoint. Evidence is runtime/trajectory-replay-software-check.json;
its mode is simulation and hardware_moved is false. This is not physical
replay validation. The user's instruction is to WAIT for "go" before the first
physical replay; no replay motor action has been performed during setup.

## Continuous clearance recovery (2026-12-03, superseded below)

Continuous traversal no longer ends after a single ineffective 8 cm clearance
backoff. It keeps reversing with left-wall correction until all three recent
valid readings reach the existing 8 cm buffer and the front bumper is released.
The full 8 cm contact backup remains a minimum. Neither the old one-shot
backoff nor the 30 cm per-backup cap ends a recoverable traversal. Actual retreat
distance is bounded by the available travelled leg and the existing 120-second
phase deadline. The front sensor does not observe rear obstacles.

Heading hold remains active during clear, straight retreat. While the side is
too close it yields to reverse steering, allowing clearance to increase.
A recovered forward leg resumes automatically; it is not counted as a completed
corner or a new origin. Tight-turn recovery can undo its turn, make more room,
and retry while enough known retreat distance remains, instead of stopping at
an arbitrary second attempt.

Sensor faults, exhausted known retreat distance, operator stop, and the phase
deadline still end motion. Open-area detection is unchanged and does not prove
complete junction coverage. These inherited control settings have software
coverage, not new physical calibration or a guaranteed completion time.

The updated tests cover continued backup beyond 8 cm and beyond the old 30 cm
cap, fresh readings and isolated spikes, reverse steering with the real motor
controller in simulation, resuming forward to the next contact, and the retreat
distance/deadline bounds. The existing 90-degree synthetic course completes;
the existing 70-degree completion-within-120-seconds test remains an expected
failure. No physical run was started during this edit.

The next user-authorized run is a fresh MAPPING run from the reset origin.
Saved-route replay is deferred. Wait for the user's "go" before any motor run.

## Simpler straight backup (current, 2026-12-03)

The user reported that extended reverse steering pushed the chassis into the
wall and misaligned it. That behavior is removed. The current contact sequence
is forward wall following, front contact, a straight 8 cm backup, then a scan
and the existing sensor-selected 70-degree corner turn.

Side range no longer steers or lengthens reverse motion. The normal backup
holds the measured heading at contact, rather than an old turn target.
Persistent low side readings during forward movement use the existing forward
wall controller without launching a reverse recovery. Bumper contact records
the actual measured body heading.

The old bounded tight-turn retry remains: undo a clipped scan rotation, make
one additional straight 8 cm retreat when previously travelled space permits,
then retry once. That retreat holds the known incoming heading to remove the
turn controller's small residual error. There is no unlimited retry loop.
Sensor failures, a bumper that stays pressed after backup, insufficient known
retreat space, and the existing 120-second deadline still stop motion.

Software checks verify that a close wall or a gap cannot extend the backup,
reverse steering is absent, an old target cannot yaw a normal backup, and a
persistent low side reading cannot trigger reverse while driving forward.
The 90-degree synthetic course still completes. The pre-existing 70-degree
120-second completion test remains an expected failure. Physical behavior of
this simplified version has not been tested yet; no motors were started during
the edit. Await the user's reset/run instruction.
