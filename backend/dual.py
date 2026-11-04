"""Two independent NERO services with shared reset scheduling."""
import json
from pathlib import Path
import threading
from dataclasses import asdict

import numpy as np
from aiohttp import web

from .hardware import HardwareBridge
from .real_service import RealMotionService
from .solver import NeroSolver, SOLVER_VERSION
from .motion_limits import motion_profile

ROOT = Path(__file__).resolve().parents[1]
SIDES = ('left', 'right')


def load_station(path=None):
    path = Path(path or ROOT/'config/nero_dual.json').resolve()
    station = json.loads(path.read_text())
    if set(station.get('arms', {})) != set(SIDES):
        raise ValueError('Dual setup must specify exactly left and right arms')
    base = json.loads((path.parent/station['base_config']).read_text())
    configs = {}
    common={key:station[key] for key in ('speed_percent','teleop_motion','reset_motion') if key in station}
    for side in SIDES:
        configs[side] = {**base, **common, **station['arms'][side], 'home_on_start': False,
                         'control_hz': station.get('control_hz', 90),
                         'ik_hz': station.get('ik_hz', 30),
                         'event_log_path': str(ROOT/f'logs/real-{side}-events.jsonl')}
    if configs['left']['can_interface'] == configs['right']['can_interface']:
        raise ValueError('Each controller requires a different CAN interface')
    if configs['left']['usb_adapter_serial'] == configs['right']['usb_adapter_serial']:
        raise ValueError('Each arm requires a distinct pinned USB adapter')
    return station, configs


class PairGuard:
    """Shared reset scheduling; clearance is handled by the external guard."""
    def __init__(self, station):
        self.station = station
        self.bridges = {}
        self.lock = threading.RLock()
        self.reset_side = None
        self.margin = None

    @property
    def ready(self):
        return True

    def reasons(self, side, candidate=None):
        if candidate is not None:
            candidate = np.asarray(candidate, dtype=float)
            if candidate.shape != (7,) or not np.all(np.isfinite(candidate)):
                return ['Invalid dual-arm target']
        return []


class DualHardwareBridge(HardwareBridge):
    def __init__(self, *args, side, pair_guard, **kwargs):
        super().__init__(*args, **kwargs)
        self.side, self.pair_guard = side, pair_guard
        pair_guard.bridges[side] = self

    def blockers(self, snapshot=None, allow_disabled=False, allow_recovery=False):
        reasons = super().blockers(snapshot, allow_disabled, allow_recovery)
        return reasons+self.pair_guard.reasons(self.side)

    def arm(self, owner, *, recover_limits=False, speed_percent=None, still_authorized=None):
        with self.pair_guard.lock:
            q = self.feedback.snapshot()['q']
            initial = (np.clip(q,self.solver.lower,self.solver.upper)
                       if recover_limits or self.config.get('home_on_start',False) else self.planning_pose(q))
            reasons = self.pair_guard.reasons(self.side, initial)
            if reasons:
                raise RuntimeError('; '.join(reasons))
            return super().arm(owner,recover_limits=recover_limits,speed_percent=speed_percent,
                               still_authorized=still_authorized)

    def reserve_reset(self, owner):
        with self.pair_guard.lock:
            token=(self.side,owner)
            if self.pair_guard.reset_side not in (None,token):
                return False
            self.pair_guard.reset_side = token
            return True

    def release_reset(self, owner):
        with self.pair_guard.lock:
            if self.pair_guard.reset_side == (self.side,owner):
                self.pair_guard.reset_side = None

    def command(self, owner, q):
        with self.pair_guard.lock:
            checked = np.clip(q,self.solver.lower,self.solver.upper) if self.homing else q
            reasons = self.pair_guard.reasons(self.side, checked)
            if reasons:
                raise RuntimeError('; '.join(reasons))
            return super().command(owner, q)

    def snapshot(self):
        state = super().snapshot()
        state['controller_hand'] = self.side
        state['dual_geometry_verified'] = self.pair_guard.station.get('geometry_verified') is True
        state['dual_geometry_ready'] = self.pair_guard.ready
        return state


def create_dual_app(config_path=None, allow_motion=False, middleware=None):
    station, configs = load_station(config_path)
    guard = PairGuard(station)
    bridges, services = {}, {}
    try:
        for side in SIDES:
            solver = NeroSolver()
            for i, bounds in enumerate(configs[side]['queried_joint_limits']):
                solver.lower[i] = max(solver.lower[i], bounds['lower'])
                solver.upper[i] = min(solver.upper[i], bounds['upper'])
            bridge = DualHardwareBridge(configs[side], solver, allow_motion=allow_motion,
                                        side=side, pair_guard=guard)
            bridges[side] = bridge
            services[side] = RealMotionService(solver, bridge)
        for bridge in bridges.values():
            bridge.start()
    except BaseException:
        for bridge in bridges.values():
            bridge.close()
        raise
    app = web.Application(middlewares=[] if middleware is None else [middleware])

    async def health(request):
        states = {side: bridge.snapshot() for side, bridge in bridges.items()}
        return web.json_response({'mode':'real', 'dual':True, 'solver':SOLVER_VERSION,
                                  'hardware_connected':all(s['feedback_fresh'] for s in states.values()),
                                  'arms':states, 'geometry_verified':station.get('geometry_verified') is True,
                                  'geometry_ready':guard.ready, 'clearance_checks_enabled':False})

    async def public_config(request):
        positions = [np.asarray(configs[side].get('base_xyz_m'), dtype=float) for side in SIDES]
        spacing = (float(np.linalg.norm(positions[0]-positions[1]))
                   if all(p.shape == (3,) and np.all(np.isfinite(p)) for p in positions) else None)
        return web.json_response({'geometry_verified':station.get('geometry_verified') is True,
            'geometry_ready':guard.ready, 'effective_arm_clearance_m':guard.margin,
            'geometry_source':station.get('geometry_source'), 'base_spacing_m':spacing,
            'clearance_checks_enabled':False,
            'target_smoothing_ms':station.get('target_smoothing_ms',18),
            'feedback_smoothing_ms':station.get('feedback_smoothing_ms',25),
            'motion_profiles':{side:{name:asdict(motion_profile(configs[side],name))
                                    for name in ('teleop_motion','reset_motion')} for side in SIDES},
            'arms':{side:{'can_interface':configs[side]['can_interface'],
                          'base_xyz_m':configs[side].get('base_xyz_m'),
                          'base_yaw_rad':configs[side].get('base_yaw_rad',0)} for side in SIDES}})

    async def websocket(request):
        side = request.match_info['side']
        if side not in services:
            raise web.HTTPNotFound(text='Unknown controller hand')
        return await services[side].websocket(request)

    async def index(request):
        return web.FileResponse(ROOT/'web/dual.html')

    async def guide(request):
        return web.Response(text=(ROOT/'README.md').read_text(), content_type='text/plain')

    async def cleanup(application):
        for bridge in bridges.values():
            bridge.close()

    app.on_cleanup.append(cleanup)
    app.router.add_get('/health', health)
    app.router.add_get('/real-status', health)
    app.router.add_get('/dual-config', public_config)
    app.router.add_get('/ws/{side}', websocket)
    app.router.add_get('/guide', guide)
    app.router.add_get('/', index)
    from .recording import attach_recording
    attach_recording(app, bridges)
    app.router.add_static('/', ROOT/'web', show_index=False, follow_symlinks=False)
    return app
