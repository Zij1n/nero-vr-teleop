"""Reproduce control races without CAN or motor access."""
import asyncio
import threading
import tempfile
from pathlib import Path
import unittest
import numpy as np

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
from backend.real_service import RealMotionService
from backend.solver import NeroSolver
from test_hardware import make_bridge
from backend.hardware import HardwareBridge
from unittest.mock import patch


class IdentityAndRateTests(unittest.TestCase):
    def test_identity_cache_is_invalidated_by_can_replug(self):
        bridge,_,_=make_bridge(NeroSolver())
        bridge.identity_issue=HardwareBridge.identity_issue.__get__(bridge)
        with tempfile.TemporaryDirectory() as folder:
            device=Path(folder)/'adapter';device.mkdir()
            (device/'serial').write_text('fake')
            with patch('backend.hardware.socket.if_nametoindex',return_value=10), \
                    patch('backend.hardware.Path.resolve',return_value=device) as resolve:
                self.assertIsNone(bridge.identity_issue())
                self.assertIsNone(bridge.identity_issue())
                self.assertEqual(resolve.call_count,1)
            (device/'serial').write_text('different-adapter')
            with patch('backend.hardware.socket.if_nametoindex',return_value=11), \
                    patch('backend.hardware.Path.resolve',return_value=device):
                self.assertIn('identity',bridge.identity_issue())

    def test_control_rates_preserve_velocity_acceleration_and_jerk_bounds(self):
        from backend.solver import JointTrajectory
        solver=NeroSolver()
        for rate in (100,150,200):
            with self.subTest(rate_hz=rate):
                t=JointTrajectory(solver,rate_hz=rate)
                t.input.max_velocity=[.25]*7;t.input.max_acceleration=[.5]*7;t.input.max_jerk=[2]*7
                for i in range(300):
                    old_a=t.acceleration.copy();old_v=t.velocity.copy()
                    self.assertEqual(t.tick(np.array([.1,-.2,.1,.15,.1,.1,.1])*(1 if i<150 else -.5)),'tracking')
                    self.assertLessEqual(max(abs(t.velocity)),.25+1e-9)
                    self.assertLessEqual(max(abs(t.acceleration-old_a))/t.DT,2+1e-7)
                    self.assertLessEqual(max(abs(t.velocity-old_v))/t.DT,.5+1e-7)


class ControlRaceTests(unittest.IsolatedAsyncioTestCase):
    async def test_pose_rejection_records_orientation_error_and_exact_solve_target(self):
        solver=NeroSolver();bridge,feedback,sdk=make_bridge(solver)
        service=RealMotionService(solver,bridge)
        service.solve=lambda *args:{'q':feedback.q.tolist(),'status':'reach / joint limit',
            'position_error':.002,'angle_error':.3,'solve_ms':1.}
        app=web.Application();app.router.add_get('/ws',service.websocket)
        client=TestClient(TestServer(app));await client.start_server()
        try:
            ws=await client.ws_connect('/ws');await ws.receive_json()
            await ws.send_json({'type':'arm','epoch':1,'seq':1})
            while not (await ws.receive_json()).get('hardware',{}).get('owned_by_this_client'):pass
            await ws.send_json({'type':'target','epoch':1,'seq':2,
                'position':[.2,0,.4],'quaternion':[0,0,0,1]})
            for _ in range(30):
                state=await ws.receive_json(timeout=2)
                if state.get('ik_failure'):break
            else:self.fail('No pose failure diagnostics received')
            failure=state['ik_failure']
            self.assertIn('gripper orientation',failure['reason'])
            self.assertNotIn('position and',failure['reason'])
            self.assertAlmostEqual(failure['position_error_mm'],2.)
            self.assertAlmostEqual(failure['angle_error_deg'],np.degrees(.3))
            self.assertIn('current arm posture',state['status'])
            event=next(e for e in bridge.diagnostics.events if e['event']=='ik_rejected')
            np.testing.assert_allclose(np.array(event['context']['requested_target_matrix'])[:3,3],[.2,0,.4])
            np.testing.assert_allclose(event['context']['seed_q'],feedback.q)
            self.assertNotIn(('stop',),sdk.calls)
            await ws.close()
        finally:await client.close()

    async def test_hold_cannot_be_overtaken_by_an_inflight_joint_command(self):
        solver = NeroSolver()
        bridge, feedback, sdk = make_bridge(solver)
        service = RealMotionService(solver, bridge)
        service.solve = lambda *args: {'q':feedback.q.tolist(),'status':'tracking','solve_ms':0}
        entered, release = threading.Event(), threading.Event()
        order = []
        command, hold = bridge.command, bridge.hold
        def delayed_command(*args):
            if not entered.is_set():
                entered.set()
                if not release.wait(1): raise RuntimeError('Test command never released')
            command(*args)
            order.append('command')
        def recorded_hold(*args, **kwargs):
            hold(*args, **kwargs)
            order.append('hold')
        bridge.command, bridge.hold = delayed_command, recorded_hold
        app=web.Application();app.router.add_get('/ws',service.websocket)
        client=TestClient(TestServer(app));await client.start_server()
        try:
            ws=await client.ws_connect('/ws');await ws.receive_json()
            await ws.send_json({'type':'arm','epoch':1,'seq':1})
            while not (await ws.receive_json()).get('hardware',{}).get('owned_by_this_client'): pass
            await ws.send_json({'type':'target','epoch':1,'seq':2,
                               'position':[.2,0,.4],'quaternion':[0,0,0,1]})
            self.assertTrue(await asyncio.to_thread(entered.wait,1))
            await ws.send_json({'type':'hold','epoch':2,'seq':3,'reason':'Headset menu'})
            asyncio.get_running_loop().call_later(.06,release.set)
            await asyncio.sleep(.16)
            self.assertEqual(order[-1],'hold',order)
            self.assertFalse(bridge.streaming)
            self.assertIsNone(bridge.last_stop)
            await ws.close()
        finally:
            release.set()
            await client.close()


if __name__=='__main__': unittest.main()
