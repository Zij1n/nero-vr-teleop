> Current live control uses direct following. See [README](../README.md#direct-following-policy).
> The historical validation notes below describe the previous guarded trajectory implementation;
> its tracking-error E-stops, clearance checks and motion profiles are no longer live-control policy.

# Real NERO preparation

The default page remains a simulator. Real mode is a separate, receive-only
server unless it is launched with explicit motion permission. Starting a server
does not enable or move motors. **Start teleop** holds the current measured pose
and arms controller input without homing. The VR display and controller target
are initialized from live joint feedback.

## Prepared on this workstation

- CAN interface: `can0`, 1 Mbps.
- USB adapter identity: `002100404648570A20303731`.
- Firmware read from the arm: `1.22`; SDK driver: `NeroFW.V121`.
- SDK revision: `d90e234ba8e408cfa964b38aa9120b3131fc9f85`.
- Configuration: `config/nero_real.json`.
- Firmware and joint limits were obtained using read queries only. No enable,
  reset, or motion command was issued during preparation.

The live monitor reports current blockers and feedback age. Measured joint
positions are never clamped in the display. Small excursions beyond a soft
limit can use the checked inward recovery described below.

### Latest hardware investigation (2026-10-28)

The user repaired the CAN connection. Live joint, driver, and status feedback
are now available through `can0`; Wi-Fi is not required. After the user
confirmed physical support and a clear work area, one SDK reset cleared the
electronic stop. A subsequent Start completed a real zeroing trajectory.
All seven drives were enabled and measured joints were within 0.0003 rad of
zero. Evidence is in `artifacts/real-zero-live-result.json`.

The firmware reports `SINGULARITY_POINT` (3) at the straight zero pose, including
in `MOVE_J` (1). The bridge treats this as a kinematics warning only when CAN
joint-position mode is confirmed. It still enforces feedback freshness, drive
faults, joint limits, table clearance, command speed and target lead. Other
motion modes and all other fault statuses remain blocked. No Cartesian,
velocity, or torque commands are sent to the arm.

An unarmed bridge is distinct from disabled motor drives. When driver feedback
is stale, `/health` reports `drives_enabled: null` instead of inferring that the
motors are disabled. It must not use a historical WebSocket snapshot as current
CAN feedback. Teleop requires live, healthy CAN feedback and an explicit Start.

The Quest menu provides **Start teleop**, which starts from the current pose and
keeps control armed for the right side grip. There is no practice-mode switch or
alignment-confirmation gate. Display positioning is optional; it starts with
the configured forward-facing, 180-degree base convention.

## Receive-only monitor (running on port 8445)

```bash
python3 serve.py --mode real --port 8445
```

Open `http://localhost:8445/`. The badge must read **REAL ARM · DISARMED**.
The geometry follows measured joint feedback, not a simulated zero state.
The home button, desktop motion output, and gripper control are disabled.
The arming button is disabled in receive-only mode. `/health` and `/real-status`
report readiness, CAN status, feedback age, and transmitted command count.
The passive reader reconnects automatically after the USB adapter is unplugged
and reconnected. The SDK send connection is recreated on the next explicit
Start if it disconnected or the CAN interface index changed; firmware and
limits are queried again before control is enabled. Replugging never rearms
control automatically. Seeing the USB adapter alone does not establish arm feedback:
firmware 1.22 normally sends joint/status frames before the drives are enabled.
If no frames arrive, check arm power and the CAN connection before enabling.

When the Quest is attached and USB debugging authorized, open this monitor with:

```bash
./scripts/quest_usb.sh 8445 18081 --real
```

The simulation remains on host port 8443 / headset port 18080.

## Before a supervised physical test

1. Restore fresh CAN feedback and inspect the arm's physical emergency stop.
   Releasing an E-stop can restore actuation; do this at the arm with its area clear.
2. Resolve any measured joint-limit mismatch using the manufacturer's setup and
   encoder calibration procedure. The application does not recalibrate encoders.
3. Stand facing the arm in the configured forward direction. Left stick click
   recenters the display, and left X adjusts its placement if desired. Neither
   action is a prerequisite to Start.
4. Confirm normal CAN control and healthy drives. An explicit start can enable
   disabled drives after first loading their measured positions as the hold target.
   Server startup and receive-only viewing still cannot enable them.

When all blockers are resolved, a supervised operator can restart the real-mode
server with motion permission:

```bash
python3 serve.py --mode real --port 8445 --allow-motion
```

This still does not move the arm when the server starts. In the browser,
**Start teleop** validates the current pose, acquires the
single control owner, verifies firmware and joint limits, sets a 10% firmware
speed cap, seeds a hold from the measured pose, and enables drives if needed.
It sends the current measured joint angles as the hold target. There is no
automatic zeroing motion. The VR arm mirrors physical feedback throughout.
The same control session stays armed. Release the right side grip once,
then hold it and move the controller. B/Freeze interrupts zeroing and holds
measured position; **Stop teleop** disarms. Leaving XR disarms the session. An input timeout, stale
feedback, fault, invalid target, or command-stream stall stops/disarms control.
Electronic stops are never reset automatically. The headset offers the explicit
reset procedure below.

Sensor roundoff within the existing 0.001-radian feedback tolerance is bounded
only in planner seeds and hold commands; displayed joint readings remain raw.
Larger offsets still block Start and require recovery. A rejected planned path
holds the current valid pose and requires grip release before retrying. Actual
feedback faults and rejected hardware commands still trigger the emergency stop.

## Clearing an electronic stop

The real server records stops in `logs/real-arm-events.jsonl` (rotated at 10 MiB,
with three backups). Each software E-stop records its originating check and
reason **before** the stop command, measured joints, joint/driver/status feedback
ages, previous and rejected targets, the relevant thresholds, and recent
controller messages. A bounded history contains up to five seconds of feedback.
The 150 ms server-loop check pauses tracking on an actual scheduling overrun;
missed 90 Hz scheduling deadlines do not accumulate into a false stall. With
fresh, healthy feedback it sends a validated position hold and requires grip
release before tracking can resume. It records `control_timing_overrun`, including
the preceding loop work, state-publish time, IK time, and command lock/validation/
send times. Unsafe feedback still causes an E-stop. The independent 200 ms
command-stream watchdog remains active; a delayed command cannot resume the
stream after that deadline. UI telemetry runs at 30 Hz while actuation remains
at 90 Hz.
Disk writes run on a separate thread; a full or unavailable log cannot prevent
the stop command. `/health` and `/real-status` include `last_stop`,
`event_log_path`, and `event_log_error` for diagnosis.

`software_estop` means this process requested the stop. `arm_estop_observed`
records a transition reported by the arm, or an E-stop already present when
monitoring started; it does not prove the physical button was pressed. Ordinary
operator disarms are logged separately. Subsequent hold messages preserve the
original stop reason. An existing E-stop at startup has no recoverable historical
cause unless a previous log captured it.

Inspect recent events with:

```bash
tail -n 5 logs/real-arm-events.jsonl
```

The SDK `reset()` operation removes motor power; an unsupported raised arm may
drop. In the headset, select **Clear E-stop**, support the arm and clear its full
movement area, then click the confirmation button. One reset is sent only
while teleop is disarmed, feedback is fresh,
adapter/firmware identity matches, and no driver fault is present. This leaves
control disarmed and never enables motors or sends a motion target. Start is a
separate action. Cancel dismisses the confirmation without sending a reset.

For maintenance outside the app, only run the following after supporting the arm and clearing
its full motion range, and after stopping the real-mode monitor so the CAN lock
is free:

```bash
.venv/bin/python scripts/clear_nero_stop.py --can can0 --arm-supported-and-area-clear
```

This issues one reset and checks the resulting state. It never enables or moves
the arm. A physical stop latch may still need manual release. The result is saved
in `artifacts/clear-stop-result.json`.

The optional legacy homing mode can start outside a soft joint limit by up to 0.2 rad, provided the entire
recovery path moves inward and passes the tabletop check. While outside, the
firmware receives a bounded target at the limit in its slow position-control
mode; no out-of-range target is sent. Normal Cartesian teleoperation still
requires in-range feedback. Canceling an out-of-range recovery uses the damped
electronic stop, since a bounded position target cannot hold an out-of-range pose.
Missing feedback and a rejected tabletop path still block movement.
The deployed configuration has `home_on_start: false`; it starts from the current
pose and requires in-range measured joints without attempting this recovery.

For a small out-of-limit resting pose, `scripts/recover_joint_limits.py` prepares
an inward move for only the affected joints, ending one degree inside the
existing limits. It does not change calibration or the normal startup behavior.
First run a passive preflight:

```bash
.venv/bin/python scripts/recover_joint_limits.py
```

After reviewing the printed movement, clear the arm's movement area, stand by
its physical stop, and stop the real-mode web server to release its CAN lease.
Then run the same measured-pose plan with explicit supervision:

```bash
.venv/bin/python scripts/recover_joint_limits.py --execute --area-clear-and-supervised
```

Execution rejects a changed starting pose, stale feedback, faults, or an offset
outside the existing 0.2-radian recovery envelope. It leaves the motors holding
the recovered pose, with teleop disarmed. Restart the normal server afterward.
Recovery events are included in `logs/real-arm-events.jsonl`.

Real mode uses 0.25 rad/s, 0.5 rad/s², and 2 rad/s³ trajectory limits, validates
targets against joint limits, limits target lead over measured joints, and checks
the model table clearance. The independent host watchdog is an application
protection, not a safety-rated stop. Complete self-collision avoidance, real-world
obstacle detection, and force calibration against an external gauge are not
implemented. Gripper control uses the SDK width mode, the queried 100 mm travel,
and a conservative 1 N requested force. No zero-point or calibration writes are
performed.

While armed, hold the right side grip and squeeze the right index trigger to
close the gripper; release the index trigger to open it. Release the side grip
to hold both the arm and the measured gripper opening. Menu clicks do not also
operate the gripper. The desktop slider is available only to the armed owner.
The display shows measured CAN gripper feedback, not commanded closure.

The gateway limits gripper targets to 0–100 mm, slews them at at most 40 mm/s,
sends at most 20 commands/s, and keeps the target within 5 mm of the measured
opening. Missing, stale, wrong-mode, or faulted gripper feedback blocks further
gripper motion. It does not prevent arm-only operation. A release or re-arm is
required after a gripper error. Startup, Start teleop, and reconnect never
automatically move or calibrate the gripper. Commands, faults, and measured width
are exposed in the hardware status and stop diagnostics.

## Recheck firmware and limits without enabling motors

```bash
uv pip install --python .venv/bin/python -r requirements-hardware.txt
.venv/bin/python scripts/probe_nero.py --can can0
```

This writes `artifacts/nero-identification.json`. The probe only opens a CAN
connection, requests firmware/limits, and reads feedback, then disconnects.
Do not replace the prepared configuration automatically from a new probe without
checking any differences in model, limits, and tool/mount alignment.

## NERO USB-CAN firmware maintenance

The 2026-10-30 capture recorded an invalid `gs_usb` echo ID followed by stalled
CAN receive and transmit queues. A connected USB device or a successful earlier
`candump` session does not establish that the adapter is still exchanging frames.
The failure is consistent with the upstream candleLight USB buffer-corruption
issue; the exact cause remains unconfirmed until the replacement firmware is
tested under sustained traffic and supervised teleoperation.

The prepared firmware is the official `candleLight_fw.bin` CI build at commit
`85e5b3352db7f051aa879eeb71555dfce664c44c`, including
[upstream USB reception fixes](https://github.com/candle-usb/candleLight_fw/pull/223).
The original flash was read in full before any write. Board selection was checked
against its 128 KiB flash, 16 KiB SRAM stack pointer, USB descriptors, PC13
transceiver control, PA0/PA1 open-drain LEDs, and PB8/PB9 CAN pins. Evidence and
checksums are in `artifacts/candlelight-fix-85e5b335/compatibility.json` and
`original-backup-report.json`. The original firmware is
`artifacts/nero-can-original-20261030T235815Z.bin`.

Keep the arm physically stopped and the real-mode server stopped. The updater
is specific to NERO serial `002100404648570A20303731`, bootloader serial
`FFFFFFFEFFFF`, and USB port `3-2.1.3`. It expects the adapter to remain in the
ROM bootloader entered during backup. Preview without writing:

```bash
/usr/bin/python3 scripts/update_can_firmware.py
```

After reviewing the preview, this command authorizes the firmware write:

```bash
sudo /usr/bin/python3 scripts/update_can_firmware.py --execute --arm-stopped
```

The updater validates the backup and update hashes, takes the exclusive CAN
lease, verifies that current flash still matches the backup, programs internal
flash only, and reads all 128 KiB back. It checks the new image, erased page
padding, and unchanged flash beyond the affected pages. It does not erase option
bytes, automatically reboot, or issue arm commands. Interrupted flashing can
leave unusable firmware. If verification fails, keep the adapter in DFU and
inspect its `artifacts/nero-can-install-update-*/report.json` before proceeding.
The rollback command, while the same adapter is in DFU, is:

```bash
sudo /usr/bin/python3 scripts/update_can_firmware.py --execute --arm-stopped --restore-backup
```

Only after successful readback, unplug/replug the NERO USB adapter. Keep the
physical stop engaged. Verify the runtime serial, new firmware build descriptor,
`can0` binding and fresh arm feedback before a no-motion traffic test with the
server still stopped:

```bash
.venv/bin/python scripts/soak_can_transport.py --seconds 600 --hz 100
```

This issues read requests and never enables or resets the arm. A passing test is
preliminary evidence; supervised teleoperation is still needed to validate
motion-load reliability. The default test waits for each reply, so the measured
query rate can be lower than the requested rate. A second test sends four
nonblocking read requests per cycle to exercise the USB transmit bursts used by
joint teleoperation, while requiring continued replies from all seven joints:

```bash
.venv/bin/python scripts/soak_can_transport.py --seconds 60 --hz 100 --requests-per-burst 4 --output artifacts/can-transport-burst.json
```

This test also checks fresh joint, status, and driver feedback. Restart the
real-mode server disarmed only after the
transport checks pass. Do not automatically clear an E-stop or resume motion
after any communication fault.
