# NERO direct VR teleoperation

Live NERO control maps Quest controller movement to the gripper at 1:1 scale.
The external station guard is responsible for clearance protection.

## Start the station

On a fresh checkout, create the Python environment and install the pinned
hardware dependencies:

```bash
python3.10 -m venv .venv
.venv/bin/python -m pip install -r requirements-hardware.txt
```

Connect the Quest by USB, then run from the project directory:

```bash
./scripts/start_nero_vr.sh --restart
```

The launcher starts this workspace copy, sets up USB forwarding and opens
`http://127.0.0.1:18081/?nero=1&dual=1`. Choose Enter passthrough and Start for
each desired arm. Start holds its measured pose; it never returns to a preset.

- Left controller operates can1; right controller operates can0.
- Hold the corresponding side grip to follow controller position and orientation.
- Release that grip to command a measured-pose hold.
- The index trigger controls that arm's gripper.
- Y returns the left arm to its saved reset pose; B returns the right arm.
- Return-to-reset buttons are available on the page and inside the headset menu.
- Reset finishes in a powered hold. Release the side grip before following again.
- Start/Stop remain separate controls. Stop interrupts an in-progress reset.
- Left stick click recenters the display without changing the physical target.

## Record and export demonstrations

Recording is available on the dual-arm page and in its Quest menu. Start the
station with `./scripts/start_nero_vr.sh`, enter the task on the desktop page,
then select **Start recording**. In the headset, release the right side grip,
point at the menu, and select **Start recording** or **Save episode** with the
index trigger. **Discard episode** deletes the current take. Y/B retain their
existing arm-reset functions. Recording does not change any motion settings.

The recorder samples measured joints and last successfully sent joint/gripper
commands at 30 Hz in a separate thread. Each state/action vector has 16 values:
left seven joints, left gripper, right seven joints, right gripper. Joint values
are radians; gripper closure is 0=open and 1=closed. When no command has been
sent, the measured pose is used as the hold action. Actual timestamps, feedback
ages, camera frame numbers, and armed status are retained in `frames.jsonl`.

Episodes are saved under `recordings/YYYYmmdd-HHMMSS-ID/`. Normal server shutdown
saves the current take; **Save episode** should still be used before stopping.
Missing/stale feedback or cameras ends capture and marks the take incomplete,
without affecting arm control. Incomplete takes are retained for diagnosis and
refused by the exporter. Missed capture deadlines are counted and shown in the
page; the exporter refuses these takes unless `--allow-timing-gaps` is supplied.
The 30 Hz schedule is not a hard real-time guarantee or hardware camera trigger;
camera frames are sampled asynchronously and source timestamps are preserved.

`config/recording.json` maps `top`, `left_wrist`, and `right_wrist` to camera
serials. On this workstation the three D405s share USB 2 bandwidth. The tested
profile uses **480×270 color at 30 fps**, fixed 24 ms exposure and gain 64, with
depth off. All three color+depth streams at 640×480 stalled on this USB topology.
Use separate USB 3 connections before increasing capture resolution.

The recording environment and offline export environment are separate because
the hardware stack uses Python 3.10 and LeRobot requires a newer Python:

```bash
uv pip install --python .venv/bin/python -r requirements-recording.txt
uv venv --python 3.13 .venv-export
uv pip install --python .venv-export/bin/python -r requirements-export.txt \
  --extra-index-url https://download.pytorch.org/whl/cpu --index-strategy unsafe-best-match

# Export one or more saved takes; output directory must not already exist.
.venv-export/bin/python scripts/export_lerobot.py \
  recordings/EPISODE_DIRECTORY \
  --root datasets/my_demo --repo-id local/nero-teleop

# Add a different saved take to an existing local dataset (duplicates are refused).
.venv-export/bin/python scripts/export_lerobot.py \
  recordings/NEW_EPISODE_DIRECTORY \
  --root datasets/my_demo --repo-id local/nero-teleop --append
```

The output is a local **LeRobot v3** dataset with Parquet state/actions and H.264
videos at 30 fps. Capture metadata is copied into `capture_metadata/`. No upload
is performed. Run export after collection so video encoding does not compete
with teleoperation. The HTTP endpoints are `GET /recording` and `POST /recording`
with `{"action":"start","task":"pick and place"}`, `{"action":"save"}`, or
`{"action":"discard"}`.

Recording tests (fake hardware and real video encoding):

```bash
PYTHONPATH=.:tests .venv/bin/python -m unittest test_recording -v
```

## Direct following policy

The real-arm service sends valid IK joint solutions directly to the SDK. It
has no Ruckig stage, software velocity/acceleration/jerk cap, precision multiplier,
position/orientation lead clamp, target smoothing, or model clearance rejection.
The command loop targets 60 Hz; IK consumes the latest controller pose at up to
30 Hz. These frequencies are sampling rates, not joint-speed profiles.
IK uses fixed periodic deadlines so a late control tick does not lower the
subsequent solve rate. A two-arm offline benchmark delivered approximately
30 Hz IK and 60 Hz commands, including simulated 20 ms solve latency; this is
not a real-time guarantee for every pose or host load.

Gripper trigger input sends the requested opening directly, without a software
speed ramp or measured-position lead clamp. Gripper updates use the arm's
command rate (60 Hz). The physical opening stays within 0–100 mm and the
configured gripping force stays at 1 N.

The firmware speed setting is 100%. The robot's own joint-position limits and
hardware/controller protections remain applicable. This app does not alter
firmware joint limits or clear a hardware E-stop automatically.

Tracking residuals, browser focus changes, missing poses, and missed scheduling
intervals do not generate E-stops or synthetic grip releases. With no new valid
pose the last valid target is retained. Invalid joint targets and unavailable
hardware are reported without sending a replacement target. Grip release and
explicit Stop issue a measured-pose hold while preserving motor power.

Clearance is not enforced in IK, live commands, reset planning, or the browser.
Geometry remains available for rendering and optional diagnostics only.

Explicit maintenance reset/zero operations are separate from live following.
They retain their own reset profile and cancellation checks. They are never
started automatically by Start teleop.
Returning to the saved reset pose leaves the gripper opening unchanged.

To stop the station and release both arms' joint torque, support the arms and
run `.venv/bin/python scripts/release_nero_torque.py`. This leaves grippers
unchanged and reports success only after fresh feedback confirms all joint
drives are off.

## Validation

The direct-following regression suite uses fake motors and an in-memory
WebSocket transport, so it never connects to CAN:

```bash
PYTHONPATH=.:tests .venv/bin/python -m unittest test_control_timing test_direct_teleop test_hardware.HardwareTests test_motion.MotionTests test_motion_profiles test_reset_pose.ResetPoseTests test_limit_recovery test_dual_recovery test_dual.PairTests test_table_limits
.venv/lib/python3.10/site-packages/playwright/driver/node tests/test_direct_controls.mjs
.venv/lib/python3.10/site-packages/playwright/driver/node tests/test_reset_controls.mjs
.venv/bin/python scripts/benchmark_ik_cadence.py --ik-delay-ms 20
```

These checks cover direct joint delivery, removal of travel/clearance gates,
retention of the last target on missing input, actual grip-release holds,
recovery holds, and discarding IK results computed before a grip release.
Live tracking performance requires testing on the physical station.

## Offline developer rendering

```bash
python3 serve.py
```

Open **http://localhost:8443/** in Chrome or another WebGL browser. The renderer
and model are included locally. The launcher automatically uses the project
`.venv`. For a fresh installation, prepare it once:

```bash
uv venv --python 3.10 .venv
uv pip install --python .venv/bin/python -r requirements.txt
```

The browser needs an active connection to this host for motion computation.
No internet connection is needed after dependency installation. Do not open index.html
directly as a file, because browser modules and mesh fetching need an HTTP origin.

- Drag the colored target arrows; choose **Rotate target** for wrist orientation.
- W/S = forward/back, A/D = left/right, R/F = up/down, Shift = precision.
- Drag empty space to orbit; scroll to zoom. Use the gripper slider to close/open.
- **Space / Freeze** holds the current pose; **Zero pose** resets all seven arm
  joints to 0 radians and the gripper closure to 0 (open).
- Adjust table height and forward heading in the sidebar.
- **Export simulated pose** downloads seven joint angles in radians, gripper
  closure, the tool pose in robot-base coordinates, and the virtual base placement.

## Quest 3 passthrough over USB (recommended first test)

On the host running serve.py, connect the Quest by USB, enable Developer Mode,
and accept the USB debugging prompt. With Android platform-tools installed:

```bash
./scripts/quest_usb.sh
```

This runs `adb reverse tcp:18080 tcp:8443` and explicitly opens
**http://127.0.0.1:18080/?nero=1** in Quest Browser. A separate headset port keeps
this app distinct from older teleop tabs. Override the host and headset ports
with `./scripts/quest_usb.sh SERVER_PORT QUEST_PORT`. If several devices are connected,
set `ANDROID_SERIAL` to the intended Quest first. Localhost is a secure browser
context, so this route does not need a certificate. Ordinary HTTP on a LAN IP is
not a secure context and will not enable WebXR.

The launcher checks that the NERO simulation server is running before opening
the page. It also finds a local platform-tools installation under
`~/.local/share/android-platform-tools/platform-tools/` if ADB is not on PATH.

In the headset:

1. Choose **Enter passthrough** and allow the immersive session. The arm starts
   ready for control at the visible default position in front of you.
2. Release the right grip once, then hold the **right side grip** and move/rotate
   the controller to move the tool. Table alignment is optional.
3. To align the base with your table, press **left X** and aim the left controller
   down at the mounting point. The ray intersects the selected table height;
   this is manual alignment, not automatic surface detection.
4. In placement mode, the **left stick vertically** changes table height and
   horizontally changes forward heading. The green arrow indicates forward.
5. Press the **left index trigger** to place at the ray, or **right A** to accept
   the visible base position without a left ray. Left X also exits placement.
   The first engagement anchors to the current tool pose, avoiding a jump.
6. While holding the grip, squeeze the **right index trigger** to close the
   gripper. Release it to open. Release the grip to hold the arm and gripper.

The model is tinted cyan so it is easy to distinguish from a physical arm in
passthrough. If it is out of view, click the **left thumbstick** to put it back
in front of you, or point the right controller at **Recenter arm** in the headset
menu and click the trigger. Menu interaction pauses controller following.

The offline server is a separate development tool. The real-arm server has no
simulation endpoint or mode switch; old `preview` URL parameters do not change
its connection to physical feedback.

| Control | Action |
| --- | --- |
| Right grip | Clutch; hold to follow, release to hold |
| Right index trigger | Click menu buttons; away from menu with side grip held, gripper closure |
| Right A held | 0.25× translation/rotation; in placement, accept visible base |
| Right B | Freeze; release grip before re-engaging |
| Left X | Enter/toggle base placement |
| Left Y | Offline developer rendering only: reset joints and gripper |
| Left stick click | Recenter arm in front of the viewer |
| Left stick in placement | Vertical: table height; horizontal: forward heading |
| Left trigger in placement | Confirm mounting point |

Tracking loss, session interruption, and controller jumps pause following and
require release before re-engagement. A reference-space reset re-anchors the
virtual base in front of the viewer and requires grip release; it does not
reopen placement mode. Use left X to realign the base with the table afterward.
Placement is session-local; it is not a persistent spatial anchor.

## Wireless / another host

Use a trusted HTTPS origin that the Quest can reach. Supply a certificate and
private key already trusted by the headset:

```bash
python3 serve.py --host 0.0.0.0 --port 8443 --cert /path/fullchain.pem --key /path/key.pem
```

Open `https://YOUR_HOST:8443/` in Quest Browser. An untrusted self-signed
certificate is not a reliable WebXR setup; use USB localhost for initial work.
If the server runs on a different computer from the USB-connected host, forward
its port with SSH first, then run quest_usb.sh on the USB host, for example:

```bash
ssh -N -L 8443:127.0.0.1:8443 USER@SERVER
```

## Model and coordinate conventions

- Official AgileX NERO URDF, flange, parallel gripper, and CAD STL geometry are
  pinned to `agx_arm_urdf` commit `680fa925cd00db7e2628563d2edc5540963045de`.
- All seven revolute origins, axes, and limits come from that URDF. Geometry is
  official; simplified display materials are applied locally.
- Offline startup and Home use `[0, 0, 0, 0, 0, 0, 0]` radians. The exact zero pose is
  preserved while idle. The nonlinear solver uses additional NERO bend seeds
  when needed to start moving from this singular configuration.
- URDF/base frame: +X forward, +Y left, +Z up. WebXR: +Y up and -Z forward.
  All geometry uses metres. The base is mounted upright at the table surface.
- The virtual base includes the requested 180° rotation about robot +Z
  (WebXR +Y). This offset is applied at startup and after tracking resets;
  controller coordinates use the same rotated base frame.
- The virtual tool center is 180 mm along gripper-base +Z. This is a configurable
  preview convention, not a measured physical tool calibration.
- The gripper mimics the official 100 mm total opening. Trigger closure maps to
  URDF opening as `0.1 * (1 - trigger)` metres.
- CasADi 3.7.2 / IPOPT solves position and orientation with hard URDF joint bounds,
  warm starts and a previous-pose cost. Clearance is delegated to the external guard. This
  follows the nonlinear formulation in AgileX's NERO QuestArmTeleop stack;
  symbolic transforms come directly from our shared URDF metadata.
- Live following uses direct IK targets. Ruckig remains available for the
  offline simulator and explicit maintenance trajectories only.
- Grip release invalidates earlier IK results and commands a measured-pose hold.
- Infeasible poses retain the previous valid target while newer input is accepted.

## Files, reproducibility, and validation

`web/app.js` owns rendering and WebXR; `web/control.js` owns clutch/pose mapping;
`web/robot.js` owns FK and model rendering. `web/motion-client.js` connects the
browser to `/ws`. `backend/solver.py` owns nonlinear IK and Ruckig trajectories;
`backend/service.py` owns per-browser simulated state and input freshness.
`serve.py` serves the page, `/health`, and the simulation-only WebSocket.
`window.neroStatus()` exposes current backend version and motion telemetry for
debugging, including joint velocity, acceleration, solve time, and target error.

Pinned assets and their SHA-256 hashes are in `web/assets/manifest.json`.
To regenerate them (network required):

```bash
python3 scripts/prepare_assets.py
```

To run browser regressions with software rendering (development dependency):

```bash
uv pip install --python .venv/bin/python playwright
.venv/bin/python -m unittest discover -s tests -v
```

Tests use `/usr/bin/google-chrome` by default; set `CHROME_PATH` to another
Chromium executable. They cover model loading, FK/IK, zero-pose escape, joint
velocity/acceleration/jerk limits, reversals, stale-command rejection, clutch
behavior, input timeout, UI controls, and mocked XR input. The direct-following changes have offline fake-motor coverage; physical-station validation remains necessary.

See `docs/SURVEY.md` for research and the relationship to the reference checkout
at `zijin@nuc1:/home/zijin/vr_teleop`.

## Third-party licenses

Official models: MIT, `web/assets/licenses/agx_arm_urdf-LICENSE`.
Three.js: MIT, `web/assets/licenses/three-LICENSE`. No reference workstation
application code or hardware configuration was copied into this project.
