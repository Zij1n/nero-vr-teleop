"""Passive NERO feedback and an explicitly armed, single-owner SDK adapter."""
import fcntl
import json
import math
from pathlib import Path
import socket
import struct
import threading
import time

import numpy as np
from .diagnostics import StopDiagnostics
from .gripper import GripperControl
from .motion_limits import motion_profile

FEEDBACK_LIMIT_TOLERANCE = .001


class PassiveNero:
    def __init__(self, channel='can0'):
        self.channel = channel
        self.lock = threading.Lock()
        self.q = np.zeros(7)
        self.stamps = np.zeros(7)
        self.drivers = np.zeros(7, dtype=int)
        self.driver_stamps = np.zeros(7)
        self.status = None
        self.status_stamp = 0.0
        self.gripper = None
        self.gripper_stamp = 0.0
        self.running = False
        self.stop_event = threading.Event()

    def feed(self, ident, data, stamp=None):
        stamp = time.monotonic() if stamp is None else stamp
        if len(data) != 8:
            return
        with self.lock:
            if ident in (0x2A5, 0x2A6, 0x2A7):
                i = (ident-0x2A5)*2
                self.q[i:i+2] = np.radians(np.array(struct.unpack('>ii', data))/1000)
                self.stamps[i:i+2] = stamp
            elif ident == 0x2A9:
                self.q[6] = math.radians(struct.unpack('>i', data[:4])[0]/1000)
                self.stamps[6] = stamp
            elif ident == 0x2A1:
                self.status = {'control_mode': data[0], 'arm_status': data[1],
                               'motion_mode': data[2], 'errors': int.from_bytes(data[6:8], 'big')}
                self.status_stamp = stamp
            elif 0x261 <= ident <= 0x267:
                self.drivers[ident-0x261] = data[5]
                self.driver_stamps[ident-0x261] = stamp
            elif ident == 0x2A8:
                self.gripper = {'width_m':struct.unpack('>i',data[:4])[0]*1e-6,
                    'force_n':struct.unpack('>h',data[4:6])[0]*1e-3,
                    'flags':data[6], 'mode':'width' if data[7] == 0 else 'angle'}
                self.gripper_stamp = stamp

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            return {'q': self.q.copy(), 'joint_age': now-self.stamps.copy(),
                    'driver_flags': self.drivers.copy(), 'driver_age': now-self.driver_stamps.copy(),
                    'status': None if self.status is None else dict(self.status),
                    'status_age': now-self.status_stamp,
                    'gripper':None if self.gripper is None else dict(self.gripper),
                    'gripper_age':now-self.gripper_stamp}

    def start(self):
        if self.running:
            return
        self.stop_event.clear()
        self.running = True
        def read():
            while not self.stop_event.is_set():
                try:
                    # A replug creates a new network interface even when its name
                    # is unchanged. Rebind instead of leaving the reader dead.
                    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as receiver:
                        receiver.bind((self.channel,))
                        receiver.settimeout(.1)
                        index = socket.if_nametoindex(self.channel)
                        while not self.stop_event.is_set():
                            try:
                                frame = receiver.recv(16)
                            except socket.timeout:
                                if socket.if_nametoindex(self.channel) != index:
                                    break
                                continue
                            ident, dlc, data = struct.unpack('=IB3x8s', frame)
                            if not ident & (socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG | socket.CAN_ERR_FLAG):
                                self.feed(ident, data[:dlc])
                except OSError:
                    pass
                self.stop_event.wait(.1)
        self.thread = threading.Thread(target=read, daemon=True)
        self.thread.start()

    def close(self):
        self.running = False
        self.stop_event.set()
        if hasattr(self, 'thread'):
            self.thread.join(timeout=.5)


class HardwareBridge:
    """Receive-only startup; explicit ownership for arm and gripper motion."""
    def __init__(self, config, solver, allow_motion=False, feedback=None, sdk_factory=None):
        self.teleop_profile=motion_profile(config,'teleop_motion')
        self.reset_profile=motion_profile(config,'reset_motion')
        self.config, self.solver, self.allow_motion = config, solver, allow_motion
        self.feedback = feedback or PassiveNero(config['can_interface'])
        self.sdk_factory = sdk_factory
        self.sdk = None
        self.gripper = GripperControl(config.get('gripper'))
        self.sdk_ifindex = None
        self.owner = None
        self.tx_commands = 0
        self.last_command = None
        self.last_command_time = None
        self.last_command_timing = None
        self.streaming = False
        self.watchdog_running = False
        self.mutex = threading.RLock()
        self.lease = None
        self.last_fault = None
        self.homing = False
        self.resetting = False
        self.last_reset = None
        self.recovery_excess = np.zeros(7)
        self.diagnostics = StopDiagnostics(config.get('event_log_path'))
        self.last_stop = None
        self.hold_serial = 0
        self.last_hold = None
        self.observed_status = None

    def start(self):
        path = Path('/tmp') / ('vr_teleop_' + self.config['can_interface'] + '.lock')
        self.lease = path.open('a+')
        fcntl.flock(self.lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.diagnostics.start()
        self.diagnostics.emit('server_started', source='server', can_interface=self.config['can_interface'],
                              allow_motion=self.allow_motion, lower=self.solver.lower, upper=self.solver.upper)
        self.feedback.start()
        self.watchdog_running = True
        def watchdog():
            while self.watchdog_running:
                with self.mutex:
                    s = self.feedback.snapshot()
                    self.observe_feedback(s)
                    reasons = self.blockers(s, allow_recovery=self.homing)
                    # Observing a fault never synthesizes an operator stop.
                    # The controller/external guard owns emergency stopping.
                    reason = '; '.join(reasons)
                    if reason and reason != getattr(self, '_last_observed_blocker', None):
                        self.diagnostics.emit('hardware_blocked', source='watchdog', reason=reason)
                    self._last_observed_blocker = reason
                time.sleep(.02)
        self.watchdog_thread = threading.Thread(target=watchdog, daemon=True)
        self.watchdog_thread.start()

    def diagnostic_state(self, s=None):
        s = self.feedback.snapshot() if s is None else s
        return {'q': s['q'].tolist(), 'joint_age_s': s['joint_age'].tolist(),
                'driver_flags': s['driver_flags'].tolist(), 'driver_age_s': s['driver_age'].tolist(),
                'status': s['status'], 'status_age_s': s['status_age'],
                'owner': self.owner, 'streaming': self.streaming, 'homing': self.homing,
                'last_command': None if self.last_command is None else self.last_command.tolist(),
                'last_command_timing': self.last_command_timing,
                'gripper':self.gripper.status(s),
                'command_age_s': None if self.last_command_time is None else time.monotonic()-self.last_command_time,
                'tx_commands': self.tx_commands}

    def observe_feedback(self, s):
        state = self.diagnostic_state(s)
        self.diagnostics.sample(state)
        if s['status'] is None or s['status_age'] > .15:
            return
        status = s['status']['arm_status']
        if status == 1 and self.observed_status != 1:
            initial = self.observed_status is None
            event = self.diagnostics.emit('arm_estop_observed', include_history=True,
                reason='Arm already E-stopped when monitoring began' if initial else 'Arm entered E-stop',
                source='CAN feedback', previous_arm_status=self.observed_status, state=state,
                latest_software_stop=self.last_stop)
            recent_request = (self.last_stop is not None and self.last_stop['event'] == 'software_estop'
                              and time.monotonic()-self.last_stop['monotonic_s'] < 1)
            if not recent_request:
                self.last_stop = event
        self.observed_status = status

    def identity_issue(self):
        # Linux assigns a new interface index after a USB/CAN replug. Avoid
        # filesystem walks at every control tick, but revalidate every new
        # interface and every configured identity change.
        try:
            index = socket.if_nametoindex(self.config['can_interface'])
        except OSError:
            return 'CAN interface is unavailable'
        key = (self.config['can_interface'], index, self.config['usb_adapter_serial'])
        if getattr(self, '_identity_key', None) == key:
            return None
        device = (Path('/sys/class/net') / self.config['can_interface'] / 'device').resolve()
        serials = []
        for parent in (device, *device.parents):
            path = parent / 'serial'
            if path.exists():
                serials.append(path.read_text().strip())
        if self.config['usb_adapter_serial'] not in serials:
            return 'USB adapter identity does not match the prepared NERO'
        self._identity_key = key
        return None

    @staticmethod
    def joint_space_singularity(snapshot):
        status = snapshot['status']
        # A straight NERO reports SINGULARITY_POINT at the requested zero pose.
        # This is a Cartesian kinematics condition: the gateway sends only
        # bounded MOVE_J targets, with its own velocity and target-lead limits.
        # Do not extend this exception to Cartesian or torque control modes.
        return bool(status and status['arm_status'] == 3 and
                    status['control_mode'] == 1 and status['motion_mode'] == 1)

    def planning_pose(self, q):
        """Bound sensor roundoff for planning; retain larger offsets for recovery.

        Raw feedback is never changed. This uses exactly the existing feedback
        acceptance tolerance while every commanded target stays within limits.
        """
        q = np.asarray(q, dtype=float)
        bounded = np.clip(q, self.solver.lower, self.solver.upper)
        return bounded if np.all(abs(q-bounded) <= FEEDBACK_LIMIT_TOLERANCE) else q.copy()

    def hardware_blockers(self, snapshot=None, allow_disabled=False):
        s = self.feedback.snapshot() if snapshot is None else snapshot
        reasons = []
        if self.resetting:
            reasons.append('E-stop reset in progress')
        if not self.allow_motion:
            reasons.append('Receive-only mode: motion permission is off')
        issue = self.identity_issue()
        if issue:
            reasons.append(issue)
        if np.max(s['joint_age']) > .15 or s['status_age'] > .15 or np.max(s['driver_age']) > .3:
            reasons.append('Joint / status / driver feedback is missing or stale')
        driver_feedback_fresh = np.max(s['driver_age']) <= .3
        waiting_for_enable = (allow_disabled and driver_feedback_fresh and
                              any((int(v) & 0x40) == 0 for v in s['driver_flags']))
        status = s['status']
        if status is None:
            reasons.append('No NERO status')
        else:
            if status['arm_status'] == 1:
                reasons.append('Physical arm reports EMERGENCY STOP')
            elif status['arm_status'] != 0 and not (
                    (status['arm_status'] == 6 and waiting_for_enable) or
                    self.joint_space_singularity(s)):
                reasons.append(f"Arm fault/status {status['arm_status']}")
            if status['control_mode'] != 1:
                reasons.append('Arm is not in CAN control mode')
            if status['errors']:
                reasons.append('Arm reports joint limit or communication errors')
        if not allow_disabled and driver_feedback_fresh and any((int(v) & 0x40) == 0 for v in s['driver_flags']):
            reasons.append('One or more joint drives are not enabled')
        if driver_feedback_fresh and any(int(v) & 0xBF for v in s['driver_flags']):
            reasons.append('One or more joint drives report a fault')
        if np.asarray(s['q']).shape != (7,) or not np.all(np.isfinite(s['q'])):
            reasons.append('Invalid joint feedback')
        return reasons

    def blockers(self, snapshot=None, allow_disabled=False, allow_recovery=False):
        s = self.feedback.snapshot() if snapshot is None else snapshot
        reasons = self.hardware_blockers(s, allow_disabled)
        return reasons

    def reset_blockers(self, snapshot=None, include_progress=True):
        s = self.feedback.snapshot() if snapshot is None else snapshot
        reasons = []
        if not self.allow_motion:
            reasons.append('Receive-only mode: reset permission is off')
        if self.owner is not None:
            reasons.append('Stop teleop before clearing E-stop')
        if self.resetting and include_progress:
            reasons.append('E-stop reset in progress')
        issue = self.identity_issue()
        if issue:
            reasons.append(issue)
        if max(s['joint_age']) > .15 or s['status_age'] > .15 or max(s['driver_age']) > .3:
            reasons.append('Joint / status / driver feedback is missing or stale')
        status = s['status']
        if status is None or status['arm_status'] != 1:
            reasons.append('Electronic E-stop is not active')
        if status and (status['control_mode'] != 1 or status['errors']):
            reasons.append('Resolve CAN control / joint errors before reset')
        if max(s['driver_age']) <= .3 and any(int(v) & 0xBF for v in s['driver_flags']):
            reasons.append('One or more joint drives report a fault')
        return reasons

    def clear_estop(self, *, arm_supported=False, area_clear=False):
        with self.mutex:
            if arm_supported is not True or area_clear is not True:
                raise RuntimeError('Support the arm and clear its movement area before reset')
            reasons = self.reset_blockers()
            if reasons:
                raise RuntimeError('; '.join(reasons))
            self.resetting = True
            try:
                self._connect_sdk()
                # Recheck live feedback after firmware/limit queries, immediately
                # before the sole reset command. Reset never enables or moves.
                s = self.feedback.snapshot()
                reasons = self.reset_blockers(s, include_progress=False)
                if reasons:
                    raise RuntimeError('; '.join(reasons))
                sent_at = time.monotonic()
                self.sdk.reset()
                self.tx_commands += 1
                self.last_command = self.last_command_time = None
                self.streaming = self.homing = False
                time.sleep(.4)
                deadline = sent_at + 1.5
                while True:
                    s = self.feedback.snapshot()
                    fresh = (max(s['joint_age']) <= .15 and max(s['driver_age']) <= .3 and
                             s['status_age'] <= .15 and time.monotonic()-s['status_age'] > sent_at)
                    status = s['status']
                    if fresh and status and status['arm_status'] != 1:
                        break
                    if time.monotonic() >= deadline:
                        raise RuntimeError('E-stop reset not confirmed; check the physical stop and CAN feedback')
                    time.sleep(.02)
                if status['arm_status'] not in (0, 6) and not self.joint_space_singularity(s):
                    raise RuntimeError(f"Reset returned arm fault/status {status['arm_status']}")
                self.last_reset = {'cleared': True, 'arm_status': status['arm_status'],
                                   'q': s['q'].tolist(), 'timestamp': time.time()}
                self.last_fault = None
                self.diagnostics.emit('estop_reset_complete', source='operator', state=self.diagnostic_state())
                return self.last_reset
            except Exception as error:
                self.last_fault = str(error)
                raise
            finally:
                self.resetting = False

    def snapshot(self):
        s = self.feedback.snapshot()
        return {'mode': 'real', 'armed': self.owner is not None, 'allow_motion': self.allow_motion,
                'hold_serial':self.hold_serial, 'last_hold':self.last_hold,
                'firmware': self.config['firmware'], 'can_interface': self.config['can_interface'],
                'q': s['q'].tolist(), 'feedback_fresh': bool(max(s['joint_age']) <= .15),
                'feedback_age_s': float(max(s['joint_age'])), 'status_age_s': s['status_age'],
                'status': s['status'], 'blockers': self.blockers(s), 'tx_commands': self.tx_commands,
                'drives_enabled': (bool(all(int(v) & 0x40 for v in s['driver_flags']))
                                   if max(s['driver_age']) <= .3 else None),
                'start_blockers': self.blockers(s, allow_disabled=True, allow_recovery=self.config.get('home_on_start', False)),
                'home_on_start': bool(self.config.get('home_on_start', False)),
                'resetting': self.resetting, 'reset_blockers': self.reset_blockers(s),
                'last_reset': self.last_reset,
                'warnings': (['Straight-arm singularity: bounded joint-angle control only']
                             if self.joint_space_singularity(s) else []),
                'last_fault': self.last_fault, 'last_stop': self.last_stop,
                'gripper':self.gripper.status(s),
                'sdk_connected': self.sdk is not None and self.sdk.is_connected(),
                'sdk_ifindex': self.sdk_ifindex,
                'event_log_path': None if self.diagnostics.path is None else str(self.diagnostics.path),
                'event_log_error': self.diagnostics.error}

    def _connect_sdk(self):
        def interface_index():
            try:
                return socket.if_nametoindex(self.config['can_interface'])
            except OSError:
                return None
        index = interface_index()
        if self.sdk is not None:
            disconnected = not self.sdk.is_connected()
            replaced = self.sdk_ifindex != index
            if disconnected or replaced:
                if self.owner is not None:
                    raise RuntimeError('SDK connection changed; disarm before reconnecting')
                old, old_index = self.sdk, self.sdk_ifindex
                self.sdk, self.sdk_ifindex = None, None
                self.gripper.bind(None)
                old.disconnect()
                self.diagnostics.emit('sdk_reconnect', source='SDK',
                    reason='CAN interface replaced' if replaced else 'SDK transport disconnected',
                    old_ifindex=old_index, new_ifindex=index)
        if self.sdk is None:
            if self.sdk_factory:
                self.sdk = self.sdk_factory()
            else:
                from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW
                cfg = create_agx_arm_config(robot=ArmModel.NERO, firmeware_version=NeroFW.V121,
                                           channel=self.config['can_interface'])
                self.sdk = AgxArmFactory.create_arm(cfg)
            try:
                if self.gripper.enabled:
                    self.gripper.bind(self.sdk.init_effector('agx_gripper'))
                self.sdk.connect()
                firmware = self.sdk.get_firmware(timeout=1)
                if firmware is None or firmware['software_version'] != self.config['firmware']:
                    raise RuntimeError('Firmware differs from the verified configuration')
                for expected in self.config.get('queried_joint_limits', []):
                    actual = self.sdk.get_joint_angle_vel_limits(expected['joint'], timeout=.4)
                    if actual is None or abs(actual.msg.min_angle_limit-expected['lower']) > 1e-4 or abs(actual.msg.max_angle_limit-expected['upper']) > 1e-4:
                        raise RuntimeError('Firmware joint limits differ from the prepared configuration')
                if interface_index() != index:
                    raise RuntimeError('CAN interface changed during identification; retry when stable')
                self.sdk_ifindex = index
            except Exception:
                self.sdk.disconnect()
                self.sdk = None
                self.gripper.bind(None)
                self.sdk_ifindex = None
                raise

    def arm(self, owner, *, recover_limits=False, speed_percent=None, still_authorized=None):
        with self.mutex:
            if still_authorized is not None and not still_authorized():
                raise RuntimeError('Reset client disconnected before arming')
            recover_limits = bool(recover_limits or self.config.get('home_on_start', False))
            speed = self.config['speed_percent'] if speed_percent is None else speed_percent
            if not isinstance(speed, (int, float)) or not 0 < speed <= self.config['speed_percent']:
                raise ValueError('Requested speed exceeds the configured speed bound')
            if self.owner is not None and self.owner != owner:
                raise RuntimeError('Another browser owns the real arm')
            reasons = self.blockers(allow_disabled=True, allow_recovery=recover_limits)
            if reasons:
                self.diagnostics.emit('arm_rejected', source='operator', reason='; '.join(reasons),
                                      state=self.diagnostic_state())
                raise RuntimeError('; '.join(reasons))
            self._connect_sdk()
            if still_authorized is not None and not still_authorized():
                raise RuntimeError('Reset client disconnected before arming')
            q = self.feedback.snapshot()['q']
            # Recheck after the identification queries, before restoring torque.
            reasons = self.blockers(allow_disabled=True, allow_recovery=recover_limits)
            if reasons:
                raise RuntimeError('; '.join(reasons))
            self.owner = owner
            self.homing = recover_limits
            self.recovery_excess = np.maximum(self.solver.lower-q, 0) + np.maximum(q-self.solver.upper, 0)
            initial_target = np.clip(q, self.solver.lower, self.solver.upper) if self.homing else self.planning_pose(q)
            try:
                self.sdk.set_speed_percent(speed)
                # Outside a soft limit, the first bounded target is the boundary
                # toward zero. Firmware position mode enforces the low speed cap.
                self.sdk.move_j(initial_target.tolist())
                if any((int(v) & 0x40) == 0 for v in self.feedback.snapshot()['driver_flags']):
                    if not self.sdk.enable(timeout=1.5):
                        raise RuntimeError('Joint drives did not enable')
                    deadline = time.monotonic()+.5
                    while time.monotonic() < deadline and self.blockers(allow_recovery=self.homing):
                        time.sleep(.01)
                    if self.blockers(allow_recovery=self.homing):
                        raise RuntimeError('; '.join(self.blockers(allow_recovery=self.homing)))
                    # The controller may ignore speed/target settings while
                    # disabled. Reapply them after enabled feedback confirms,
                    # using the latest measured pose rather than an old goal.
                    q = self.feedback.snapshot()['q']
                    initial_target = (np.clip(q,self.solver.lower,self.solver.upper)
                                      if self.homing else self.planning_pose(q))
                    self.sdk.set_speed_percent(speed)
                    self.sdk.move_j(initial_target.tolist())
                    self.tx_commands += 1
            except Exception as error:
                self.last_fault = str(error)
                try:
                    self.stop(owner, reason=f'Arm initialization failed: {error}', source='arm')
                finally:
                    self.owner = None
                raise RuntimeError('Failed to initialize a measured-pose hold') from error
            self.tx_commands += 1
            self.last_command, self.last_command_time = initial_target.copy(), time.monotonic()
            self.streaming = False
            self.last_fault = None
            self.diagnostics.emit('armed', source='operator', state=self.diagnostic_state())
            return q

    def request_gripper(self, owner, closure):
        with self.mutex:
            if owner is None or owner != self.owner or not self.allow_motion:
                raise RuntimeError('Start teleop before controlling the physical gripper')
            self.gripper.request(closure)

    def step_gripper(self, owner):
        with self.mutex:
            if owner is None or owner != self.owner:
                return
            state = self.feedback.snapshot()
            if self.blockers(state, allow_recovery=self.homing):
                self.gripper.hold(state)
                return
            try:
                self.gripper.step(state)
            except RuntimeError as error:
                self.diagnostics.emit('gripper_blocked',source='gripper',reason=str(error),
                                      gripper=self.gripper.status(state))

    def command(self, owner, q):
        """Send an IK joint target directly, without a software motion profile."""
        entered = time.monotonic()
        with self.mutex:
            acquired = time.monotonic()
            if self.owner != owner or self.owner is None:
                raise RuntimeError('Real arm is disarmed')
            reasons = self.hardware_blockers()
            if reasons:
                raise RuntimeError('; '.join(reasons))
            q = np.asarray(q, dtype=float)
            if q.shape != (7,) or not np.all(np.isfinite(q)):
                raise RuntimeError('Invalid real-arm target')
            # Keep the joint limits reported by the robot. Timing, following
            # error, clearance, velocity, acceleration and jerk add no gates.
            if np.any(q < self.solver.lower-1e-7) or np.any(q > self.solver.upper+1e-7):
                raise RuntimeError('Target outside firmware joint limits')
            sending = time.monotonic()
            self.sdk.move_j(q.tolist())
            finished = time.monotonic()
            self.last_command_timing = {'lock_wait_s':acquired-entered,
                'validation_s':sending-acquired, 'sdk_send_s':finished-sending,
                'total_s':finished-entered,
                'previous_command_age_s':None if self.last_command_time is None else sending-self.last_command_time}
            self.tx_commands += 1
            self.last_command, self.last_command_time = q.copy(), finished
            self.streaming = True

    def hold(self, owner, *, reason='Hold requested', source='hold', context=None):
        """Pause tracking without an electronic stop or a motor-enable command.

        A fresh measured pose is a hold target even during bounded limit
        recovery. With unavailable/faulted hardware, stop generating commands
        and report that a new hold could not be transmitted.
        """
        with self.mutex:
            if self.owner != owner or self.sdk is None:
                return False
            s = self.feedback.snapshot()
            self.streaming = False
            self.hold_serial += 1
            reasons = self.hardware_blockers(s)
            sent = False
            try:
                self.gripper.hold(s)
            except Exception as error:
                self.diagnostics.emit('gripper_hold_error', source=source, reason=str(error))
            if not reasons:
                try:
                    target = np.asarray(s['q'], dtype=float).copy()
                    self.sdk.move_j(target.tolist())
                    self.tx_commands += 1
                    self.last_command, self.last_command_time = target, time.monotonic()
                    sent = True
                    if self.homing and np.all(target >= self.solver.lower-FEEDBACK_LIMIT_TOLERANCE) and np.all(target <= self.solver.upper+FEEDBACK_LIMIT_TOLERANCE):
                        self.sdk.set_speed_percent(self.config['speed_percent'])
                        self.homing = False
                        self.recovery_excess = np.zeros(7)
                except Exception as error:
                    self.last_fault = str(error)
                    reasons.append('Hold command failed: '+str(error))
            event = self.diagnostics.emit('motion_hold', source=source, reason=reason,
                include_history=True, state=self.diagnostic_state(s),
                context={**(context or {}), 'hold_command_sent':sent, 'blockers':reasons})
            self.last_hold = {**event, 'hold_command_sent':sent, 'blockers':reasons}
            return sent

    def stop(self, owner, emergency=False, *, reason=None, source='stop', context=None):
        """Disarm in a hold; emergency=True is reserved for an explicit request."""
        with self.mutex:
            if self.owner != owner or self.owner is None:
                return
            try:
                if self.sdk:
                    if emergency:
                        s = self.feedback.snapshot()
                        self.last_stop = self.diagnostics.emit('software_estop', include_history=True,
                            reason=reason or 'Explicit emergency stop requested', source=source,
                            state=self.diagnostic_state(s), blockers=self.blockers(s),
                            lower=self.solver.lower, upper=self.solver.upper, context=context or {})
                        self.sdk.electronic_emergency_stop()
                        self.tx_commands += 1
                    else:
                        sent = self.hold(owner, reason=reason or 'Disarm requested', source=source, context=context)
                        self.diagnostics.emit('disarmed', source=source, reason=reason or 'Disarm requested',
                                              hold_command_sent=sent, state=self.diagnostic_state())
            except Exception as error:
                self.diagnostics.emit('stop_command_error', source=source, reason=str(error), last_stop=self.last_stop)
                raise
            finally:
                self.owner = None
                self.streaming = False
                self.homing = False

    def finish_homing(self, owner):
        with self.mutex:
            if self.owner != owner:
                return False
            self.homing = False
            self.streaming = False
            return True

    def release_owner(self, owner, *, reason='Control connection closed'):
        """Detach a lost client without changing the last hardware target."""
        with self.mutex:
            if self.owner != owner:
                return
            self.owner = None
            self.streaming = self.homing = False
            self.diagnostics.emit('control_disconnected', source='websocket_disconnect', reason=reason)

    def close(self):
        self.watchdog_running = False
        if hasattr(self, 'watchdog_thread'):
            self.watchdog_thread.join(timeout=.3)
        if self.owner is not None:
            self.stop(self.owner, reason='Server shutting down while armed', source='server_shutdown')
        if self.sdk is not None:
            self.sdk.disconnect()
        self.feedback.close()
        if self.lease:
            self.lease.close()
        self.diagnostics.close()
