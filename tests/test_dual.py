"""Dual routing and inter-arm checks, using in-memory hardware only."""
import asyncio
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from aiohttp.test_utils import TestClient, TestServer

from backend.dual import PairGuard, DualHardwareBridge, create_dual_app, load_station
from backend.solver import NeroSolver

ROOT = Path(__file__).resolve().parents[1]


class Feedback:
    def __init__(self):
        self.q = np.array([0,-.3,.2,.4,0,.1,.2])
        self.age = 0
    def snapshot(self):
        return {'q':self.q.copy(),'joint_age':np.full(7,self.age),'driver_age':np.full(7,self.age),
                'driver_flags':np.full(7,0x40),'status_age':self.age,
                'status':{'control_mode':1,'arm_status':0,'motion_mode':1,'errors':0},
                'gripper':{'width_m':.08,'force_n':0,'flags':0x40,'mode':'width'},'gripper_age':self.age}
    def close(self): pass


class SDK:
    def __init__(self, config): self.config=config;self.calls=[];self.connected=False
    def connect(self): self.connected=True
    def disconnect(self): self.connected=False
    def is_connected(self): return self.connected
    def init_effector(self, name): return self
    def get_firmware(self, **kwargs): return {'software_version':'1.22'}
    def get_joint_angle_vel_limits(self, joint, **kwargs):
        bounds=self.config['queried_joint_limits'][joint-1]
        return SimpleNamespace(msg=SimpleNamespace(min_angle_limit=bounds['lower'],max_angle_limit=bounds['upper']))
    def set_speed_percent(self, value): self.calls.append(('speed',value))
    def move_j(self, q): self.calls.append(('move',q))
    def move_gripper_m(self, **kwargs): self.calls.append(('gripper',kwargs))
    def electronic_emergency_stop(self): self.calls.append(('stop',))
    def enable(self, **kwargs): raise AssertionError('Unexpected motor enable in fake test')


def station(verified=True, separation=3):
    return {'base_config':str(ROOT/'config/nero_real.json'),'geometry_verified':verified,
            'minimum_arm_clearance_m':.04,'arms':{
                'left':{'can_interface':'can1','usb_adapter_serial':'left',
                        'base_xyz_m':[0,separation/2,0],'base_yaw_rad':0},
                'right':{'can_interface':'can0','usb_adapter_serial':'right',
                         'base_xyz_m':[0,-separation/2,0],'base_yaw_rad':0}}}


class PairTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cls.solver=NeroSolver()
    def pair(self, settings):
        guard=PairGuard(settings)
        for side in ('left','right'):
            guard.bridges[side]=SimpleNamespace(feedback=Feedback(),solver=self.solver,
                                                owner=None,last_command=None)
        return guard
    def test_unknown_layout_does_not_gate_external_clearance(self):
        guard=self.pair(station(False))
        self.assertTrue(guard.ready)
        for side in ('left','right'):self.assertEqual(guard.reasons(side),[])

    def test_arm_separation_is_not_enforced_by_teleop(self):
        for spacing in (3,.21,0):
            self.assertEqual(self.pair(station(separation=spacing)).reasons('left'),[])

    def test_stale_peer_does_not_gate_the_other_arm(self):
        guard=self.pair(station());guard.bridges['right'].feedback.age=1
        self.assertEqual(guard.reasons('left'),[])

    def test_unconfirmed_physical_assignment_is_display_metadata(self):
        settings=station(separation=1);settings['base_assignment_confirmed']=False
        self.assertEqual(self.pair(settings).reasons('left'),[])

    def test_peer_motion_does_not_add_a_teleop_clearance_gate(self):
        guard=self.pair(station());peer=guard.bridges['right'];peer.owner='peer'
        peer.last_command=peer.feedback.q+np.ones(7)
        self.assertEqual(guard.reasons('left'),[])

    def test_invalid_target_is_rejected(self):
        guard=self.pair(station())
        self.assertIn('Invalid',guard.reasons('left',[float('nan')]*7)[0])
    def test_link_bounds_cover_motion_and_do_not_move_earlier_links(self):
        solver=self.solver
        # The fixed base has no joint dependency; wrist rotation cannot move
        # upper-arm spheres. Check bounds against independently sampled FK.
        self.assertTrue(np.any(np.all(solver.sphere_joint_reach_m==0,axis=1)))
        self.assertTrue(np.any(solver.sphere_joint_reach_m[:,6]==0))
        rng=np.random.default_rng(73)
        for _ in range(100):
            q=rng.uniform(solver.lower,solver.upper)
            delta=rng.uniform(-.15,.15,7)
            other=np.clip(q+delta,solver.lower,solver.upper)
            a=np.asarray(solver.sphere_centers_fn(q)).T
            b=np.asarray(solver.sphere_centers_fn(other)).T
            bound=solver.sphere_joint_reach_m @ abs(other-q)
            self.assertTrue(np.all(np.linalg.norm(b-a,axis=1)<=bound+1e-9))
    def test_base_uncertainty_does_not_add_teleop_clearance(self):
        settings=station(False,separation=1)
        for uncertainty in (0,.049,.05,.5):
            settings['base_position_uncertainty_m']=uncertainty
            guard=self.pair(settings)
            self.assertTrue(guard.ready);self.assertIsNone(guard.margin)
            self.assertEqual(guard.reasons('left'),[])

    def test_former_clearance_margin_does_not_gate_commands(self):
        settings=station(False,separation=.72)
        settings.update(geometry_confirmed=True,base_assignment_confirmed=True,base_position_uncertainty_m=.05)
        guard=self.pair(settings)
        self.assertEqual(guard.reasons('left',np.zeros(7)),[])

    def test_duplicate_adapter_configuration_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg=station();cfg['arms']['left']['can_interface']='can0'
            path=Path(tmp)/'dual.json';path.write_text(json.dumps(cfg))
            with self.assertRaisesRegex(ValueError,'different CAN'):load_station(path)


class DualProtocolTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp=tempfile.TemporaryDirectory();path=Path(self.tmp.name)/'dual.json'
        path.write_text(json.dumps(station()))
        self.bridges={};self.sdks={}
        original=DualHardwareBridge
        def factory(config,solver,**kwargs):
            sdk=SDK(config);feedback=Feedback()
            bridge=original(config,solver,feedback=feedback,sdk_factory=lambda:sdk,**kwargs)
            bridge.identity_issue=lambda:None
            bridge.start=lambda:None
            self.bridges[bridge.side]=bridge;self.sdks[bridge.side]=sdk
            return bridge
        with patch('backend.dual.DualHardwareBridge',side_effect=factory):
            self.client=TestClient(TestServer(create_dual_app(path,allow_motion=True)))
        await self.client.start_server()
    async def asyncTearDown(self):
        await self.client.close();self.tmp.cleanup()
    async def until(self, ws, predicate):
        for _ in range(50):
            msg=await ws.receive_json(timeout=3)
            if predicate(msg):return msg
        self.fail('State did not arrive')
    async def test_no_startup_commands_and_separate_health_states(self):
        response=await self.client.get('/health');health=await response.json()
        self.assertTrue(health['dual']);self.assertNotIn('hardware',health)
        self.assertEqual(set(health['arms']),{'left','right'})
        self.assertFalse(health['arms']['left']['armed']);self.assertFalse(health['arms']['right']['armed'])
        self.assertEqual(self.sdks['left'].calls,[]);self.assertEqual(self.sdks['right'].calls,[])
    async def test_gripper_arm_and_disconnect_are_isolated(self):
        left=await self.client.ws_connect('/ws/left');await left.receive_json()
        right=await self.client.ws_connect('/ws/right');await right.receive_json()
        await left.send_json({'type':'arm','epoch':1,'seq':1})
        await self.until(left,lambda m:m.get('hardware',{}).get('owned_by_this_client'))
        await left.send_json({'type':'gripper','epoch':1,'seq':2,'closure':.6})
        await self.until(left,lambda m:m.get('hardware',{}).get('gripper',{}).get('commands',0)>0)
        self.assertTrue(any(c[0]=='gripper' for c in self.sdks['left'].calls))
        self.assertEqual(self.sdks['right'].calls,[])
        await right.send_json({'type':'arm','epoch':1,'seq':1})
        await self.until(right,lambda m:m.get('hardware',{}).get('owned_by_this_client'))
        self.assertNotEqual(self.bridges['left'].owner,self.bridges['right'].owner)
        await left.close();await asyncio.sleep(.05)
        self.assertIsNone(self.bridges['left'].owner)
        self.assertIsNotNone(self.bridges['right'].owner)
        await right.close()
    async def test_unknown_side_has_no_control_route(self):
        response=await self.client.get('/ws/other')
        self.assertEqual(response.status,404)
        self.assertEqual(self.sdks['left'].calls,[]);self.assertEqual(self.sdks['right'].calls,[])
    async def test_unconfigured_geometry_rejects_arming_without_sdk_commands(self):
        self.bridges['left'].pair_guard.transforms.clear()
        ws=await self.client.ws_connect('/ws/left');await ws.receive_json()
        await ws.send_json({'type':'arm','epoch':1,'seq':1})
        msg=await self.until(ws,lambda m:m.get('type')=='error')
        self.assertIn('base positions',msg['message'])
        self.assertEqual(self.sdks['left'].calls,[])
        await ws.close()


if __name__=='__main__':unittest.main()
