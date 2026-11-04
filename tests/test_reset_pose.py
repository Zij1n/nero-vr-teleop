"""Saved-pose returns and powered holds with simulated motor feedback."""
import asyncio
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
from backend.real_service import RealMotionService
from backend.reset_pose import ResetPose
from backend.solver import NeroSolver
from test_hardware import make_bridge
import test_dual_recovery


class ResetPoseTests(unittest.TestCase):
    def single(self):
        bridge,feedback,sdk=make_bridge(NeroSolver())
        bridge.config['reset_pose']=(feedback.q+np.array([.005,0,0,0,0,0,0])).tolist()
        original=sdk.move_j
        def move(q):original(q);feedback.q=np.array(q)
        sdk.move_j=move
        return bridge,feedback,sdk,ResetPose(bridge)

    def finish(self,reset,owner='operator'):
        self.assertTrue(reset.start(owner))
        clock=[0.]
        with patch('backend.reset_pose.time',SimpleNamespace(monotonic=lambda:clock[0])):
            reset.deadline=120
            for _ in range(2000):
                clock[0]+=.02
                if reset.tick(owner):return
        self.fail('Reset failed to finish')

    def test_off_to_on_returns_to_saved_pose_and_keeps_holding(self):
        b,f,s,r=self.single();r.request('operator')
        self.assertEqual(s.calls,[])
        self.finish(r)
        np.testing.assert_allclose(f.q,b.config['reset_pose'],atol=1e-5)
        self.assertEqual(b.owner,'operator');self.assertFalse(b.streaming)
        self.assertEqual([c for c in s.calls if c[0]=='speed'],[('speed',1),('speed',10)])
        self.assertNotIn(('stop',),s.calls)

    def test_already_armed_reset_keeps_ownership_and_holding_torque(self):
        b,f,s,r=self.single();b.arm('operator');r.request('operator')
        self.finish(r)
        np.testing.assert_allclose(f.q,b.config['reset_pose'],atol=1e-5)
        self.assertEqual(b.owner,'operator');self.assertTrue(b.snapshot()['drives_enabled'])
        self.assertFalse(b.streaming);self.assertFalse(b.homing)
        self.assertEqual([c for c in s.calls if c[0]=='speed'],[('speed',10),('speed',1),('speed',10)])
        self.assertNotIn(('stop',),s.calls)

    def test_custom_reset_profile_uses_matching_firmware_speed_then_restores_tracking(self):
        b,f,s,_=self.single()
        b.config.update(speed_percent=20,reset_motion={'speed_percent':5,'max_velocity_rad_s':.12,
            'max_acceleration_rad_s2':.3,'max_jerk_rad_s3':1.5})
        r=ResetPose(b);r.request('operator');self.finish(r)
        self.assertEqual([c for c in s.calls if c[0]=='speed'],[('speed',5),('speed',20)])
        self.assertFalse(b.homing);self.assertEqual(b.owner,'operator')

    def test_stop_and_stale_feedback_never_reset_or_enable(self):
        for fault in ('estop','stale','other_owner'):
            b,f,s,r=self.single()
            if fault=='estop':f.status=1
            if fault=='stale':f.age=1
            if fault=='other_owner':b.owner='someone-else'
            with self.assertRaises(RuntimeError):r.request('operator')
            self.assertEqual(s.calls,[])

    def test_invalid_saved_goal_is_rejected_before_hardware_commands(self):
        b,f,s,r=self.single();b.config['reset_pose']=[10]*7
        with self.assertRaises(ValueError):ResetPose(b)
        self.assertEqual(s.calls,[])

    def test_cancellation_during_preflight_cannot_enable_later(self):
        b,f,s,r=self.single();r.request('operator')
        entered,release=threading.Event(),threading.Event();errors=[]
        def validate(path):entered.set();release.wait(2)
        b.validate_reset_path=validate
        def start():
            try:r.start('operator')
            except RuntimeError as error:errors.append(str(error))
        worker=threading.Thread(target=start);worker.start()
        self.assertTrue(entered.wait(1));r.cancel();release.set();worker.join(2)
        self.assertFalse(worker.is_alive());self.assertEqual(s.calls,[])
        self.assertEqual(errors,['Reset cancelled before arming'])

    def test_recovery_uses_in_bounds_targets_and_resets_are_serialized(self):
        case=test_dual_recovery.DualRecoveryTests();station,bridges,motors,plans=case.make_pair()
        resets={}
        for side,b in bridges.items():
            b.config['home_on_start']=False
            b.config['reset_pose']=plans[side]['q_goal']
            resets[side]=ResetPose(b);resets[side].request(side)
        self.assertTrue(resets['left'].start('left'))
        self.assertFalse(resets['right'].start('right'))
        observer=ResetPose(bridges['left']);observer.cancel()
        self.assertFalse(resets['right'].start('right'))
        resets['left'].cancel()
        self.assertTrue(resets['right'].start('right'))
        for side,b in bridges.items():
            if b.owner:b.stop(b.owner)
            resets[side].cancel();b.close()


class ResetProtocolTests(unittest.IsolatedAsyncioTestCase):
    async def test_display_recenter_before_reset_ack_preserves_planning_until_explicit_stop(self):
        helper=ResetPoseTests();b,f,s,_=helper.single()
        entered,release=threading.Event(),threading.Event()
        original=ResetPose.prepare
        def slow_prepare(reset,owner,expected_serial=None):
            entered.set()
            if not release.wait(2):raise RuntimeError('Planner never released')
            return original(reset,owner,expected_serial)
        app=web.Application();app.router.add_get('/ws',RealMotionService(b.solver,b).websocket)
        client=TestClient(TestServer(app));await client.start_server()
        try:
            with patch('backend.real_service.ResetPose.prepare',slow_prepare):
                ws=await client.ws_connect('/ws');await ws.receive_json()
                await ws.send_json(dict(type='reset_pose',epoch=1,seq=1))
                self.assertTrue(await asyncio.to_thread(entered.wait,1))
                await ws.send_json(dict(type='display_recenter',epoch=2,seq=2,reason='Origin changed'))
                for _ in range(30):
                    state=await ws.receive_json(timeout=2)
                    if state.get('seq')==2:break
                self.assertTrue(state['returning_to_reset'])
                self.assertEqual(s.calls,[])
                await ws.send_json(dict(type='hold',epoch=3,seq=3,reason='Operator stop'))
                for _ in range(30):
                    state=await ws.receive_json(timeout=2)
                    if state.get('seq')==3:break
                self.assertFalse(state['returning_to_reset'])
                release.set();await asyncio.sleep(.1)
                self.assertEqual(s.calls,[])
                await ws.close()
        finally:release.set();await client.close()

    async def check_display_recenter_queued_during_arming(self,fault):
        case=test_dual_recovery.DualRecoveryTests()
        _,bridges,motors,plans=case.make_pair();b=bridges['right'];sdk=motors['right']
        b.config['home_on_start']=False;b.config['reset_pose']=plans['right']['q_goal']
        sdk.move_j=lambda q:sdk.calls.append(('move',list(q)))
        entered,release=threading.Event(),threading.Event();original=b.arm
        def slow_arm(*args,**kwargs):
            entered.set()
            if not release.wait(2):raise RuntimeError('Arm handshake never released')
            return original(*args,**kwargs)
        b.arm=slow_arm
        app=web.Application();app.router.add_get('/ws',RealMotionService(b.solver,b).websocket)
        client=TestClient(TestServer(app));await client.start_server();sender=None
        sequence=[0];epoch=[1];send_lock=asyncio.Lock()
        try:
            ws=await client.ws_connect('/ws');await ws.receive_json()
            async def send(kind,new_epoch=None,**extra):
                async with send_lock:
                    if new_epoch is not None:epoch[0]=new_epoch
                    sequence[0]+=1
                    await ws.send_json(dict(type=kind,epoch=epoch[0],seq=sequence[0],**extra))
            async def beats():
                while True:
                    await send('heartbeat')
                    await asyncio.sleep(.05)
            await send('reset_pose')
            sender=asyncio.create_task(beats())
            self.assertTrue(await asyncio.to_thread(entered.wait,2))
            await send('display_recenter',new_epoch=2,reason='Origin changed during arming')
            # Browser freshness expires at 300 ms while the handshake owns
            # the service lock; the display message must remain harmless.
            await asyncio.sleep(.35);release.set()
            for _ in range(50):
                state=await ws.receive_json(timeout=2)
                if state.get('epoch')==2 and state.get('hardware',{}).get('owned_by_this_client'):break
            self.assertTrue(state['returning_to_reset'])
            self.assertTrue(b.homing)
            self.assertIsNone(b.last_stop)
            self.assertNotIn(('stop',),sdk.calls)
            event=next(e for e in b.diagnostics.events if e['event']=='display_recentered')
            self.assertTrue(event['reset_continues'])
            if fault=='stop':
                sender.cancel();await asyncio.gather(sender,return_exceptions=True);sender=None
                await send('hold',new_epoch=3,reason='Operator stop')
            else:b.feedback.age=.5
            for _ in range(50):
                state=await ws.receive_json(timeout=2)
                if not state.get('returning_to_reset') and b.last_hold:break
            self.assertIsNotNone(b.owner)
            self.assertNotIn(('stop',),sdk.calls)
            if fault=='stale':self.assertIn('stale','; '.join(b.last_hold['blockers']))
            else:self.assertIn('Operator stop',b.last_hold['reason'])
            await ws.close()
        finally:
            release.set()
            if sender:sender.cancel();await asyncio.gather(sender,return_exceptions=True)
            await client.close()
            for bridge in bridges.values():bridge.close()

    async def test_origin_change_during_arming_preserves_reset_but_explicit_stop_still_stops(self):
        await self.check_display_recenter_queued_during_arming('stop')

    async def test_origin_change_during_arming_does_not_disable_stale_feedback_stop(self):
        await self.check_display_recenter_queued_during_arming('stale')

    async def check_cancel_while_planning(self,disconnect):
        helper=ResetPoseTests();b,f,s,_=helper.single()
        entered,release=threading.Event(),threading.Event()
        original=ResetPose.prepare
        def slow_prepare(reset,owner,expected_serial=None):
            entered.set()
            if not release.wait(2):raise RuntimeError('Test planner not released')
            return original(reset,owner,expected_serial)
        app=web.Application();app.router.add_get('/ws',RealMotionService(b.solver,b).websocket)
        client=TestClient(TestServer(app));await client.start_server()
        try:
            with patch('backend.real_service.ResetPose.prepare',slow_prepare):
                ws=await client.ws_connect('/ws');await ws.receive_json()
                await ws.send_json(dict(type='reset_pose',epoch=1,seq=1))
                self.assertTrue(await asyncio.to_thread(entered.wait,1))
                if disconnect:
                    await asyncio.wait_for(ws.close(),.5)
                else:
                    await ws.send_json(dict(type='hold',epoch=2,seq=2,reason='Operator cancelled'))
                    async def cancelled_state():
                        while True:
                            msg=await ws.receive_json()
                            if msg.get('seq')==2 and not msg.get('returning_to_reset'):return msg
                    await asyncio.wait_for(cancelled_state(),.5)
                self.assertEqual(s.calls,[])
                release.set();await asyncio.sleep(.12)
                self.assertEqual(s.calls,[])
                self.assertIsNone(b.owner)
                if not disconnect:await ws.close()
        finally:
            release.set();await client.close()

    async def test_stop_remains_responsive_during_planning_and_prevents_late_enable(self):
        await self.check_cancel_while_planning(False)

    async def test_disconnect_during_planning_cannot_enable_later(self):
        await self.check_cancel_while_planning(True)

    async def test_second_arm_reset_and_open_do_not_interrupt_first_recovery(self):
        case=test_dual_recovery.DualRecoveryTests()
        station,bridges,motors,plans=case.make_pair()
        for side,b in bridges.items():
            b.config['home_on_start']=False;b.config['reset_pose']=plans[side]['q_goal']
        # Keep right feedback outside its limits so a global hold would be
        # observable as an emergency stop, exactly as in the reported run.
        motors['right'].move_j=lambda q:motors['right'].calls.append(('move',list(q)))
        app=web.Application()
        for side,b in bridges.items():app.router.add_get('/ws/'+side,RealMotionService(b.solver,b).websocket)
        client=TestClient(TestServer(app));await client.start_server();sockets={};senders=[]
        right_sequence=[1];right_epoch=[1]
        try:
            for side in bridges:
                sockets[side]=await client.ws_connect('/ws/'+side);await sockets[side].receive_json()
            await sockets['right'].send_json(dict(type='reset_pose',epoch=1,seq=1))
            async def right_beats():
                while True:
                    right_sequence[0]+=1
                    await sockets['right'].send_json(dict(type='heartbeat',epoch=right_epoch[0],seq=right_sequence[0]))
                    await asyncio.sleep(.05)
            senders.append(asyncio.create_task(right_beats()))
            deadline=asyncio.get_running_loop().time()+3
            while not bridges['right'].homing:
                state=await asyncio.wait_for(sockets['right'].receive_json(),2)
                self.assertLess(asyncio.get_running_loop().time(),deadline,state)
            await sockets['left'].send_json(dict(type='reset_pose',epoch=1,seq=1))
            right_epoch[0]=2;right_sequence[0]+=1
            await sockets['right'].send_json(dict(type='open_gripper',epoch=2,seq=right_sequence[0]))
            # Both actions are valid while right's recovery is still outside.
            for _ in range(3):await asyncio.wait_for(sockets['right'].receive_json(),1)
            self.assertIsNone(bridges['right'].last_stop)
            self.assertTrue(bridges['right'].homing)
            self.assertNotIn(('stop',),motors['right'].calls)
        finally:
            for sender in senders:sender.cancel()
            await asyncio.gather(*senders,return_exceptions=True)
            for ws in sockets.values():await ws.close()
            await client.close()

    async def test_reset_ignores_hand_targets_and_restores_grip_ready_state(self):
        helper=ResetPoseTests();b,f,s,_=helper.single()
        service=RealMotionService(b.solver,b)
        app=web.Application();app.router.add_get('/ws',service.websocket)
        client=TestClient(TestServer(app));await client.start_server()
        sender=None
        try:
            ws=await client.ws_connect('/ws');await ws.receive_json()
            await ws.send_json(dict(type='reset_pose',epoch=1,seq=1))
            async def beats():
                seq=1
                while True:
                    seq+=1
                    await ws.send_json(dict(type='heartbeat',epoch=1,seq=seq))
                    await asyncio.sleep(.07)
            sender=asyncio.create_task(beats())
            saw_reset=False
            for _ in range(100):
                msg=await asyncio.wait_for(ws.receive_json(),1)
                self.assertNotEqual(msg.get('type'),'error',msg)
                if msg.get('returning_to_reset'):saw_reset=True
                if saw_reset and not msg.get('returning_to_reset'):break
            self.assertTrue(saw_reset)
            self.assertTrue(msg['hardware']['owned_by_this_client'])
            self.assertFalse(msg['active'])
            self.assertFalse(b.streaming)
            np.testing.assert_allclose(msg['q'],b.config['reset_pose'],atol=1e-5)
            self.assertNotIn(('stop',),s.calls)
            await ws.close()
        finally:
            if sender:
                sender.cancel();await asyncio.gather(sender,return_exceptions=True)
            await client.close()


if __name__=='__main__':unittest.main()
