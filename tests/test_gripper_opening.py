"""Exercise actual SDK wire encoding and opening without arm-motor commands."""
import struct
import asyncio
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from backend.gripper import GripperControl,GripperOpening
from backend.solver import NeroSolver
from test_hardware import make_bridge
from backend.real_service import RealMotionService
from aiohttp import web
from aiohttp.test_utils import TestClient,TestServer


class OpeningTests(unittest.TestCase):
    def make(self, follows=True, driver_enabled=False):
        h,f,s=make_bridge(NeroSolver());h.config['gripper']={'enabled':True}
        h.gripper=GripperControl(h.config['gripper'])
        f.status=6;f.flags=[0]*7
        grip={'width_m':0.,'force_n':0.,'flags':0x40 if driver_enabled else 0,'mode':'width'}
        original=f.snapshot
        f.snapshot=lambda:{**original(),'gripper':dict(grip),'gripper_age':0.}
        calls=[]
        def move(**kw):
            calls.append(kw)
            if follows:grip.update(width_m=kw['value'],flags=0x40)
        s.init_effector=lambda name:SimpleNamespace(move_gripper_m=move)
        return h,f,s,grip,calls,GripperOpening(h)

    def test_full_open_enables_only_gripper_and_confirms_100mm_feedback(self):
        h,f,s,g,calls,opening=self.make();opening.request('client')
        clock=[0.]
        with patch('backend.gripper.time',SimpleNamespace(monotonic=lambda:clock[0])):
            for _ in range(100):
                done=opening.step();clock[0]+=.06
                if done:break
        self.assertTrue(done);self.assertAlmostEqual(g['width_m'],.1)
        self.assertTrue(h.gripper.status(f.snapshot())['driver_enabled'])
        self.assertIsNone(h.owner);self.assertEqual(f.flags,[0]*7)
        self.assertFalse(any(c[0] in ('move','enable','speed','reset') for c in s.calls))
        self.assertTrue(all(c['force']==1 for c in calls))
        self.assertIsNone(h.gripper.requested)

    def test_nonresponsive_driver_is_an_error_not_success(self):
        h,f,s,g,calls,opening=self.make(follows=False);opening.request('client')
        clock=[0.]
        with patch('backend.gripper.time',SimpleNamespace(monotonic=lambda:clock[0])):
            opening.step();clock[0]=.9
            with self.assertRaisesRegex(RuntimeError,'did not enable'):opening.step()
        self.assertEqual([c['value'] for c in calls],[.1])

    def test_near_open_finishes_with_exact_maximum_target_not_measured_hold(self):
        h,f,s,g,calls,opening=self.make(driver_enabled=True)
        g['width_m']=.0998;opening.request('client');clock=[0.]
        with patch('backend.gripper.time',SimpleNamespace(monotonic=lambda:clock[0])):
            for _ in range(10):
                done=opening.step();clock[0]+=.06
                if done:break
        self.assertTrue(done)
        self.assertEqual(calls[-1]['value'],.1)

    def test_enabled_gripper_near_physical_open_limit_keeps_max_target_without_false_stall(self):
        h,f,s,g,calls,opening=self.make(follows=False,driver_enabled=True)
        g['width_m']=.099;opening.request('client');clock=[0.]
        with patch('backend.gripper.time',SimpleNamespace(monotonic=lambda:clock[0])):
            for _ in range(10):
                done=opening.step();clock[0]+=.06
                if done:break
        self.assertTrue(done)
        self.assertEqual(calls[-1]['value'],.1)
        self.assertEqual(g['width_m'],.099)

    def test_estop_never_sends_a_gripper_motion(self):
        h,f,s,g,calls,opening=self.make();f.status=1;opening.request('client')
        with self.assertRaises(RuntimeError):opening.step()
        self.assertEqual(calls,[])

    def test_installed_sdk_encodes_full_width_force_enable_and_no_calibration(self):
        from pyAgxArm import AgxArmFactory,ArmModel,NeroFW,create_agx_arm_config
        arm=AgxArmFactory.create_arm(create_agx_arm_config(robot=ArmModel.NERO,
            firmeware_version=NeroFW.V121,interface='virtual',channel='gripper-wire-test'))
        gripper=arm.init_effector('agx_gripper');packets=[]
        gripper._send_msg=lambda msg:packets.append(gripper._parser.pack(msg))
        gripper.move_gripper_m(value=.1,force=1.)
        self.assertEqual(packets[0].arbitration_id,0x159)
        self.assertEqual(struct.unpack('>ihBB',bytes(packets[0].data)),(100000,1000,1,0))


class OpeningProtocolTests(unittest.IsolatedAsyncioTestCase):
    async def test_websocket_full_open_with_all_arm_motors_disabled(self):
        helper=OpeningTests();h,f,s,g,calls,_=helper.make()
        app=web.Application();app.router.add_get('/ws',RealMotionService(h.solver,h).websocket)
        client=TestClient(TestServer(app));await client.start_server();sender=None
        try:
            ws=await client.ws_connect('/ws');await ws.receive_json()
            await ws.send_json({'type':'open_gripper','epoch':1,'seq':1})
            async def beats():
                seq=1
                while True:
                    seq+=1;await ws.send_json({'type':'heartbeat','epoch':1,'seq':seq});await asyncio.sleep(.07)
            sender=asyncio.create_task(beats());saw_open=False
            for _ in range(160):
                state=await asyncio.wait_for(ws.receive_json(),1)
                self.assertNotEqual(state.get('type'),'error',state)
                saw_open=saw_open or state['opening_gripper']
                if saw_open and not state['opening_gripper']:break
            self.assertTrue(saw_open);self.assertFalse(state['opening_gripper'])
            self.assertGreaterEqual(state['hardware']['gripper']['width_m'],.099)
            self.assertTrue(state['hardware']['gripper']['driver_enabled'])
            self.assertFalse(state['hardware']['armed']);self.assertFalse(state['hardware']['drives_enabled'])
            self.assertFalse(any(c[0] in ('move','enable','speed','reset') for c in s.calls))
            await ws.close()
        finally:
            if sender:
                sender.cancel();await asyncio.gather(sender,return_exceptions=True)
            await client.close()


if __name__=='__main__':unittest.main()
