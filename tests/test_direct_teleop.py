"""Direct following and explicit grip holds, using fake motors and no sockets."""
import asyncio
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from aiohttp import web

from backend.dual import PairGuard, load_station
from backend.homing import validate_zero_path
from backend.real_service import RealMotionService
from backend.solver import JointTrajectory, NeroSolver
from test_hardware import make_bridge


class DirectHardwareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.solver = NeroSolver()

    def bridge(self):
        bridge, feedback, sdk = make_bridge(self.solver)
        bridge.config['speed_percent'] = 100
        bridge.arm('operator')
        return bridge, feedback, sdk

    def test_large_joint_command_has_no_speed_step_or_tracking_lead_gate(self):
        bridge, feedback, sdk = self.bridge()
        target = feedback.q.copy(); target[0] += 1.
        bridge.last_command_time -= 1.
        bridge.command('operator', target)
        np.testing.assert_array_equal(sdk.calls[-1][1], target)
        self.assertEqual(bridge.owner, 'operator')
        self.assertNotIn(('stop',), sdk.calls)

    def test_invalid_target_does_not_stop_or_replace_the_previous_command(self):
        bridge, feedback, sdk = self.bridge()
        previous = list(sdk.calls)
        for target in ([float('nan')]*7, [0.]*6, [10.]*7):
            with self.assertRaises(RuntimeError):
                bridge.command('operator', target)
        self.assertEqual(sdk.calls, previous)
        self.assertEqual(bridge.owner, 'operator')

    def test_stale_feedback_rejects_new_command_without_estop(self):
        bridge, feedback, sdk = self.bridge()
        previous = list(sdk.calls)
        feedback.age = 1.
        with self.assertRaises(RuntimeError):
            bridge.command('operator', feedback.q)
        self.assertEqual(sdk.calls, previous)
        self.assertEqual(bridge.owner, 'operator')

    def test_release_holds_the_measured_pose_during_outside_limit_recovery(self):
        bridge, feedback, sdk = self.bridge()
        feedback.q[1] = self.solver.lower[1] - .05
        bridge.homing = True
        bridge.streaming = True
        self.assertTrue(bridge.hold('operator', reason='Grip released'))
        np.testing.assert_array_equal(sdk.calls[-1][1], feedback.q)
        self.assertFalse(bridge.streaming)
        self.assertEqual(bridge.owner, 'operator')
        self.assertNotIn(('stop',), sdk.calls)

    def test_clearance_never_enters_arm_command_hold_or_zero_planning(self):
        with patch.object(self.solver, 'clearance', side_effect=AssertionError('clearance used')):
            bridge, feedback, sdk = self.bridge()
            target = feedback.q.copy(); target[0] += .1
            bridge.command('operator', target)
            bridge.hold('operator', reason='Grip released')
            self.assertGreater(validate_zero_path(self.solver, feedback.q), 0)

    def test_pair_geometry_does_not_block_overlapping_arms_or_stale_peer(self):
        guard = PairGuard({'geometry_verified':False, 'minimum_arm_clearance_m':100})
        self.assertTrue(guard.ready)
        self.assertEqual(guard.reasons('left', np.zeros(7)), [])

    def test_disconnect_does_not_send_a_stop_or_hold(self):
        bridge, feedback, sdk = self.bridge()
        previous = list(sdk.calls)
        bridge.release_owner('operator')
        self.assertEqual(sdk.calls, previous)
        self.assertIsNone(bridge.owner)

    def test_explicit_emergency_stop_is_still_available(self):
        bridge, feedback, sdk = self.bridge()
        bridge.stop('operator', emergency=True, reason='Operator emergency stop')
        self.assertIn(('stop',), sdk.calls)


class PipeWebSocket:
    """Drive the actual gateway receive/control tasks without a TCP server."""
    def __init__(self):
        self.closed = False
        self.incoming = asyncio.Queue()
        self.outgoing = asyncio.Queue()

    async def prepare(self, request): pass
    def __aiter__(self): return self

    async def __anext__(self):
        message = await self.incoming.get()
        if message is None: raise StopAsyncIteration
        return SimpleNamespace(type=web.WSMsgType.TEXT, data=json.dumps(message))

    async def send_json(self, message):
        await self.outgoing.put(message)

    async def close(self):
        self.closed = True
        await self.incoming.put(None)

    async def send(self, kind, epoch=1, seq=1, **extra):
        await self.incoming.put(dict(type=kind, epoch=epoch, seq=seq, **extra))

    async def state(self, condition=lambda s: True):
        async def read():
            while True:
                state = await self.outgoing.get()
                if state.get('type') == 'error':
                    raise AssertionError(state)
                if state.get('type') == 'state' and condition(state): return state
        return await asyncio.wait_for(read(), 3.)


class DirectProtocolTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.solver = NeroSolver()
        self.bridge, self.feedback, self.sdk = make_bridge(self.solver)
        self.bridge.config.update(speed_percent=100, control_hz=60, ik_hz=30)
        self.bridge.config['reset_pose']=(self.feedback.q+np.array([.005,0,0,0,0,0,0])).tolist()
        self.ws = PipeWebSocket()
        self.service = RealMotionService(self.solver, self.bridge)
        self.candidate = self.feedback.q.copy(); self.candidate[0] += .5
        def solve(target, current, previous, closure):
            return dict(q=self.candidate.tolist(), position_error=0., angle_error=0.,
                        solve_ms=1., status='tracking')
        self.service.solve = solve
        self.solve_entered = self.solve_release = None
        async def fake_to_thread(function, *args, **kwargs):
            if function == self.service.solve and self.solve_entered is not None:
                self.solve_entered.set()
                await self.solve_release.wait()
            return function(*args, **kwargs)
        self.thread_patch = patch('backend.real_service.asyncio.to_thread', new=fake_to_thread)
        self.thread_patch.start()
        self.socket_patch = patch('backend.real_service.web.WebSocketResponse', return_value=self.ws)
        self.socket_patch.start()
        self.tick_patch = patch.object(JointTrajectory, 'tick', side_effect=AssertionError('Ruckig used for live tracking'))
        self.tick_patch.start()
        request = SimpleNamespace(headers={}, scheme='http', host='localhost',
                                  transport=SimpleNamespace(is_closing=lambda:False))
        self.task = asyncio.create_task(self.service.websocket(request))
        await self.ws.state()
        await self.ws.send('arm')
        await self.ws.state(lambda s:s['hardware']['armed'])

    async def asyncTearDown(self):
        try:
            await self.ws.close()
            await asyncio.wait_for(self.task, 3.)
        finally:
            self.tick_patch.stop()
            self.socket_patch.stop()
            self.thread_patch.stop()

    async def target(self, seq=2):
        await self.ws.send('target', seq=seq, position=[.3,.1,.5], quaternion=[0,0,0,1])
        return await self.ws.state(lambda s:s['active'] and any(
            call[0]=='move' and np.allclose(call[1], self.candidate) for call in self.sdk.calls))

    async def test_direct_target_and_input_gap_do_not_apply_trajectory_limits_or_stop(self):
        state = await self.target()
        self.assertEqual(state['tracking_mode'], 'direct')
        self.assertIsNone(state['velocity'])
        await asyncio.sleep(.3)
        state = await self.ws.state(lambda s:s['active'])
        self.assertTrue(state['hardware']['armed'])
        self.assertEqual(self.bridge.hold_serial, 0)
        self.assertNotIn(('stop',), self.sdk.calls)

    async def test_grip_release_holds_measured_pose_and_a_new_target_resumes(self):
        await self.target()
        await self.ws.send('hold', epoch=2, seq=3, reason='Grip released')
        await self.ws.state(lambda s:s['seq']==3 and not s['active'])
        np.testing.assert_array_equal(self.sdk.calls[-1][1], self.feedback.q)
        count=len(self.sdk.calls)
        await asyncio.sleep(.1)
        self.assertEqual(len(self.sdk.calls), count)
        await self.ws.send('target', epoch=2, seq=4, position=[.3,.1,.5], quaternion=[0,0,0,1])
        await self.ws.state(lambda s:s['active'] and s['seq']==4)
        self.assertTrue(self.bridge.owner)
        self.assertNotIn(('stop',), self.sdk.calls)

    async def test_pose_residual_does_not_interrupt_following(self):
        await self.target()
        def approximate(*args):
            return dict(q=self.candidate.tolist(), position_error=.04, angle_error=.4,
                        solve_ms=1., status='reach / joint limit')
        self.service.solve = approximate
        await self.ws.send('target', seq=3, position=[.4,.1,.5], quaternion=[0,0,0,1])
        state=await self.ws.state(lambda s:s['status']=='Following closest reachable pose')
        self.assertTrue(state['active'])
        self.assertEqual(self.bridge.hold_serial, 0)

    async def test_display_recenter_does_not_hold_the_arm(self):
        await self.target()
        await self.ws.send('display_recenter', seq=3, reason='Origin changed')
        state=await self.ws.state(lambda s:s['seq']==3)
        self.assertTrue(state['active'])
        self.assertEqual(self.bridge.hold_serial, 0)

    async def test_reset_from_teleop_returns_to_saved_pose_and_keeps_powered_hold(self):
        await self.target()
        # Saved-pose maintenance intentionally uses Ruckig; live following does not.
        self.tick_patch.stop()
        original=self.sdk.move_j
        def move(q):
            original(q)
            self.feedback.q=np.array(q)
        self.sdk.move_j=move
        await self.ws.send('reset_pose',epoch=2,seq=3)
        await self.ws.state(lambda s:s['returning_to_reset'])
        # A controller pose arriving during the reset must not replace it.
        await self.ws.send('target',epoch=2,seq=4,position=[.8,.2,.5],quaternion=[0,0,0,1])
        state=await self.ws.state(lambda s:not s['returning_to_reset'] and
                                 s['hardware']['reset_phase']=='holding')
        np.testing.assert_allclose(state['q'],self.bridge.config['reset_pose'],atol=1e-5)
        self.assertTrue(state['hardware']['owned_by_this_client'])
        self.assertTrue(state['hardware']['drives_enabled'])
        self.assertFalse(state['active'])
        self.assertFalse(self.bridge.streaming)
        self.assertNotIn(('stop',),self.sdk.calls)

    async def test_late_ik_result_cannot_restart_after_grip_release(self):
        self.solve_entered, self.solve_release = asyncio.Event(), asyncio.Event()
        def delayed(*args):
            return dict(q=self.candidate.tolist(), position_error=0., angle_error=0.,
                        solve_ms=1., status='tracking')
        self.service.solve = delayed
        try:
            await self.ws.send('target', seq=2, position=[.3,.1,.5], quaternion=[0,0,0,1])
            await asyncio.wait_for(self.solve_entered.wait(), 1.)
            await self.ws.send('hold', epoch=2, seq=3, reason='Grip released')
            await self.ws.state(lambda s:s['seq']==3 and not s['active'])
            count=len(self.sdk.calls)
            self.solve_release.set();await asyncio.sleep(.15)
            self.assertEqual(len(self.sdk.calls), count)
            self.assertNotIn(('stop',), self.sdk.calls)
        finally: self.solve_release.set()
