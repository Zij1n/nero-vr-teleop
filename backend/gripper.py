"""Direct width-mode gripper control; no zeroing or calibration writes."""
import math
import time


class GripperControl:
    def __init__(self, config=None):
        self.config = config or {}
        self.enabled = self.config.get('enabled', False) is True
        self.open_width = float(self.config.get('open_width_m', .1))
        self.closed_width = float(self.config.get('closed_width_m', 0))
        self.force = float(self.config.get('force_n', 1))
        self.open_tolerance = float(self.config.get('open_tolerance_m', .0015))
        if not (0 <= self.closed_width < self.open_width <= .1 and
                0 < self.force <= 1 and 0 < self.open_tolerance <= .002):
            raise ValueError('Gripper configuration exceeds verified width, force, or tolerance bounds')
        self.sdk = None
        self.requested = None
        self.last_width = None
        self.last_sent = None
        self.commands = 0
        self.error = None
        self.enable_requested_at = None

    def bind(self, sdk):
        self.sdk = sdk
        self.requested = self.last_width = self.last_sent = None
        self.error = None
        self.enable_requested_at = None

    def blockers(self, snapshot, allow_disabled_arm=False):
        reasons = []
        if not self.enabled:
            reasons.append('Physical gripper control is disabled')
        state = snapshot.get('gripper')
        if state is None or snapshot.get('gripper_age', math.inf) > .2:
            reasons.append('Gripper feedback is missing or stale')
        else:
            if state['mode'] != 'width':
                reasons.append('Gripper is not in width mode')
            if state['flags'] & 0x3f:
                reasons.append('Gripper driver reports a fault')
            if not math.isfinite(state['width_m']) or not -.001 <= state['width_m'] <= self.open_width+.002:
                reasons.append('Gripper width is outside verified range')
        if self.sdk is None:
            reasons.append('Gripper driver is not connected')
        arm = snapshot.get('status')
        permitted_status=(0,3,6) if allow_disabled_arm else (0,3)
        if arm and (arm['arm_status'] not in permitted_status or arm['control_mode'] != 1 or arm['errors']):
            reasons.append('Arm status does not permit gripper control')
        return reasons

    def status(self, snapshot):
        state = snapshot.get('gripper')
        width = state['width_m'] if state and state['mode'] == 'width' else None
        closure = (None if width is None else max(0., min(1.,
                   (self.open_width-width)/(self.open_width-self.closed_width))))
        return {'enabled':self.enabled, 'width_m':width, 'closure':closure,
                'driver_enabled':None if state is None or snapshot.get('gripper_age',math.inf)>.2 else bool(state['flags']&0x40),
                'target_width_m':None if self.requested is None else self.open_width-self.requested*(self.open_width-self.closed_width),
                'force_n':None if state is None else state['force_n'],
                'feedback_age_s':snapshot.get('gripper_age'),
                'requested_closure':self.requested, 'commands':self.commands,
                'blockers':self.blockers(snapshot), 'error':self.error}

    def request(self, closure):
        if not self.enabled:
            raise RuntimeError('Physical gripper control is disabled')
        if isinstance(closure, bool) or not isinstance(closure, (float, int)) or not math.isfinite(closure) or not 0 <= closure <= 1:
            raise ValueError('Gripper closure must be a finite number in [0, 1]')
        if self.error:
            return  # A hold/release or re-arm is required after a gripper fault.
        self.requested = float(closure)

    def step(self, snapshot, now=None, *, allow_disabled_arm=False):
        if self.requested is None:
            return False
        now = time.monotonic() if now is None else now
        reasons = self.blockers(snapshot,allow_disabled_arm)
        driver_enabled=bool((snapshot.get('gripper') or {}).get('flags',0)&0x40)
        if driver_enabled:self.enable_requested_at=None
        elif self.enable_requested_at is not None and now-self.enable_requested_at>.8:
            reasons.append('Gripper drive did not enable after a motion command')
        if reasons:
            self.requested = None
            self.error = '; '.join(reasons)
            raise RuntimeError(self.error)
        measured = max(self.closed_width, min(self.open_width, snapshot['gripper']['width_m']))
        # The trigger's width setpoint goes straight to the firmware. The
        # service loop supplies the command cadence; do not ramp or limit lead.
        target = self.open_width-self.requested*(self.open_width-self.closed_width)
        target = max(self.closed_width, min(self.open_width, target))
        if (self.last_width is not None and abs(target-self.last_width) < .0001 and
                abs(self.last_width-target)<1e-9 and
                abs(measured-target)<.001 and driver_enabled):
            return False
        try:
            self.sdk.move_gripper_m(value=target, force=self.force)
        except Exception as error:
            self.requested = None
            self.error = f'Gripper transmit failed: {error}'
            raise RuntimeError(self.error) from error
        self.last_width, self.last_sent = target, now
        self.commands += 1
        if not driver_enabled and self.enable_requested_at is None:self.enable_requested_at=now
        self.error = None
        return True

    def hold(self, snapshot, *, allow_disabled_arm=False):
        was_commanded = self.last_width is not None
        self.requested = None
        self.enable_requested_at = None
        if not was_commanded or self.blockers(snapshot,allow_disabled_arm):
            if not self.blockers(snapshot,allow_disabled_arm):
                self.error = None
            return
        self.error = None
        measured = max(self.closed_width, min(self.open_width, snapshot['gripper']['width_m']))
        try:
            self.sdk.move_gripper_m(value=measured, force=self.force)
            self.last_width, self.last_sent = measured, time.monotonic()
            self.commands += 1
        except Exception as error:
            self.error = f'Gripper hold failed: {error}'


class GripperOpening:
    """Explicit full-open operation; never enables or moves arm joints."""
    def __init__(self, hardware):
        self.h=hardware
        self.requested=False
        self.started=False
        self.owner=None

    def request(self, owner):
        if self.h.owner not in (None,owner):raise RuntimeError('Another client owns this arm')
        if not self.h.allow_motion:raise RuntimeError('Gripper motion permission is off')
        self.owner=owner;self.requested=True;self.started=False

    def cancel(self):
        with self.h.mutex:
            if self.started:
                self.h.gripper.hold(self.h.feedback.snapshot(),allow_disabled_arm=True)
            self.requested=self.started=False

    def _check(self):
        s=self.h.feedback.snapshot()
        reasons=self.h.gripper.blockers(s,allow_disabled_arm=True)
        issue=self.h.identity_issue()
        if issue:reasons.append(issue)
        if max(s['joint_age'])>.15 or s['status_age']>.15 or max(s['driver_age'])>.3:
            reasons.append('Arm feedback stale during gripper opening')
        if self.h.owner not in (None,self.owner):reasons.append('Arm ownership changed')
        if reasons:raise RuntimeError('; '.join(reasons))
        return s

    def step(self):
        with self.h.mutex:
            if not self.requested:return False
            if not self.started:
                self.h._connect_sdk()
                s=self._check()
                self.h.gripper.hold(s,allow_disabled_arm=True)
                self.h.gripper.request(0.)
                self.last_width=s['gripper']['width_m']
                self.begin=self.last_progress=time.monotonic()
                self.started=True
            s=self._check();width=s['gripper']['width_m'];now=time.monotonic()
            if width>=self.h.gripper.open_width-self.h.gripper.open_tolerance and s['gripper']['flags']&0x40:
                # Retain the full-open setpoint instead of holding a measured
                # position slightly short of the configured maximum.
                self.h.gripper.step(s,allow_disabled_arm=True)
                if self.h.gripper.last_width is not None and self.h.gripper.last_width>=self.h.gripper.open_width-1e-9:
                    self.h.gripper.requested=None
                    self.requested=self.started=False
                    return True
                return False
            if width>self.last_width+.0002:
                self.last_width=width;self.last_progress=now
            if now-self.begin>.8 and not s['gripper']['flags']&0x40:
                raise RuntimeError('Gripper drive did not enable; opening is not confirmed')
            if now-self.last_progress>2 or now-self.begin>8:
                raise RuntimeError(f'Gripper opening stalled at {width*1000:.1f} mm; check drive enable and mechanism')
            self.h.gripper.step(s,allow_disabled_arm=True)
            return False
