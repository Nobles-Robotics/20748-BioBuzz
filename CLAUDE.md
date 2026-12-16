# 20748 BioBuzz – notes for Claude

FTC robot code (SDK 12.0.0). Main code in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.
Uses NextFTC (`NextOpMode`, `Mechanism`, commands), Pedro Pathing, Panels telemetry, Sloth hot reload.

## How to work with this user
- Keep scope tight. When they spell out what they want ("nothing more, nothing less"), build exactly that.
- `tests/VisionTest.java` (NextOpMode) is intentionally minimal: A = AprilTag pipeline, B = ball pipeline,
  results on the Driver Station / Control Hub telemetry (via NextFTC `Telemetry.log`). Don't add extra controls or Panels output to it unasked.
- Nothing has been verified on the real robot from Claude's side (adb / 192.168.43.1 were unreachable).
  Say so when reporting; don't claim hardware results.
- Laptop-side tests come first (Limelight on USB), then the same logic moves into `Vision.java`.

## Limelight 3A
- Robot config name `limelight`. Via Control Hub: 192.168.43.1. USB to laptop: 172.29.0.1.
  Ports: 5807 REST, 5800 MJPEG video, 5801 web UI.
- Code only switches pipeline *slots*; type and camera settings live on the Limelight (web UI).
- Pipeline 0 = AprilTag (Fiducial), 36h11, 3.25" tags, full 3D on. Its image has no color.
- Pipeline 1 = Python, `tools/snapscripts/ball_detector.py` (upload: `python3 tools/ball_live.py --upload`).
  Camera settings the ball colors were tuned on: exposure 2266, gain 5.6, red bal 1000, blue bal 2000
  (`--apply-settings`). Changing them means re-tuning with `tools/tune_colors.py`.

## Vision.java (subsystems)
- NextFTC: `Robot.vision` (a `Mechanism` + `OpModeHook`). OpModes that use it pass it as a hook:
  `super(robot, BulkReadHook.INSTANCE, robot.vision)`. The Limelight is a NextFTC `NextLimelight("limelight")`
  (lazy, re-found each OpMode). The hook calls `startReading(pipeline, 100 Hz)` after the OpMode's
  constructor (so settings made there stick), calls `update()` before every init loop and loop, and on
  end stops + resets all settings. Don't call `update()` yourself in that case. Alliance follows
  `Robot.currentAlliance`. A plain LinearOpMode can still use `new Vision(hardwareMap, alliance)`.
- Test OpModes pass `new OnlyMechanisms(...)` (tests/, package-private so NextFTC's scanner ignores it)
  instead of `robot`, so only the mechanisms they use get ticked. Ticking all of Robot crashed
  when no Expansion Hub was found (Shooter.periodic reads the shooter encoder).
- `setMode(APRILTAGS|BALLS)` → `pipelineSwitch`; results only trusted when fresh (<100 ms) and from
  the current mode's pipeline (`isModeReady()`); re-sends the switch every 500 ms if not taken.
- Balls: decoded from the Python output, sorted closest-first, ignored beyond 96 in
  (`MAX_BALL_DISTANCE_IN`; keep in sync with `MAX_DISTANCE_IN` in ball_detector.py).
- Tag strip 34–37: `STRIP_OFFSETS_IN` (keep in sync with tools/limelight_live.py), SINGLE_TAG/STRIP pose modes.
- Hive target (`updateHive`, `getHive*`): currently aims at the CELL CENTER (panel frame 0, 35.5, 140 mm).
  Tries 4 rotation conventions and keeps the one consistent with camera-in-tag pose
  (`getHiveRotationCheckMm`). Not yet updated with the newer laptop findings below.
- Hive views (`setHiveRuns(firstTags...)`, `getHiveViews()`): any 4-tag run → panel center, MOUTH, and hive
  axes in camera space. Same math as `tools/hive_live.py` (mouth target, 0.25" run offset). Used by
  `tests/HiveApproachTest.java`.
- `Drive.driveRobotCentric(forward, strafeRight, turnClockwise)` drives from code with the teleop mixing.

## tests/HiveApproachTest.java (NextOpMode)
- Hold A to drive to `STANDOFF_IN` (24") in front of the UP hive half, facing it; camera-only visual servo.
- Inputs at the top: `HALF_A_FIRST_TAG`, `HALF_B_FIRST_TAG` (first tag of each half's run).
- Up = open-end axis ≥ `UP_MIN_ELEVATION_DEG` above horizontal (up half ≈ +30°). Gravity from
  `CAMERA_PITCH_DEG` (35°, ~12" above the floor, camera at robot center facing forward). Depends on `HIVE_OPEN_END_SIGN` being right.

## Hive + tag panel (measured)
- Hive CAD: panel frame origin = tag panel center; x along the 17" panel, y toward the cell's open end,
  z up into the box. Mouth center used = (0, +187.3, +140) mm. Panel 17 × 5 in.
- Panel: tags 34,35,36,37 left→right (smallest ID leftmost), gaps 0.5" / 2.25" / 0.5".
  Tag centers 2.75" above the panel's bottom edge → run center is 0.25" above panel center.
  Bottom 0.5" of the panel is a strip in the hive's color (red or blue), with "ID: n" labels and end notches.
  Hive color is fixed for a match → one-time color check is enough.

## tools/ (laptop scripts, run with ~/anaconda3/bin/python when OpenCV is needed)
- `limelight_live.py` – tag strip pose/noise. `ball_live.py` – ball detector viewer/uploader.
- `limelight_stream.py` – MJPEG viewer/recorder. `tune_colors.py` – HSV tuning from snapshots.
- `hive_live.py` – hive mouth pose from the tag run + one-time color check (key c: switch to
  pipeline 1, sample the color strip at the last tag pose, switch back, print timings).
  Keys: o = flip open-end direction, s = snapshot (hive_snaps/), q = quit.

## Open items / next steps
1. Run `hive_live.py` on the real hive: confirm tag squares and mouth outline line up, the
   open-end direction (key o → then make it the default), the rotation check is small, the color
   check reads RED/BLUE, and the pipeline switch timings.
2. Port to the robot: mouth target + 0.25" run offset into `Vision.java`; color check via
   `limelight.updatePythonInputs(strip corner pixels)` with ball_detector.py returning red/blue fractions.
3. If both cells/hives share tag IDs and can be seen together, group tags by position, not just ID.
4. Autonomous: `pedro/Constants.create()` returns null (no localizer yet); `autos/MainAuto.java` is
   the encoder template. Need: odometry hardware, game scoring in auto, start positions, hive placement.
