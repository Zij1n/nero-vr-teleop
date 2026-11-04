"""Hardware gates are tested against fakes; these tests never open CAN."""
import asyncio
import json
from pathlib import Path
import struct
import socket
import threading
import time
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from backend.hardware import HardwareBridge, PassiveNero
from backend.real_service import RealMotionService
from backend.solver import NeroSolver
from backend.homing import validate_zero_path
from backend.diagnostics import StopDiagnostics
from backend.gripper import GripperControl


class Feedback:
    def __init__(self):
        self.q = np.array([0, -.3, .2, .4, 0, .1, .2])
        self.age = 0.0
        self.status = 0
        self.motion_mode = 1
        self.errors = 0
        self.flags = [0x40]*7
    def snapshot(self):
        return {'q':self.q.copy(),'joint_age':np.full(7,self.age),
                'driver_flags':np.array(self.flags),'driver_age':np.full(7,self.age),
                'status':{'control_mode':1,'arm_status':self.status,'motion_mode':self.motion_mode,'errors':self.errors},
                'status_age':self.age}
    def start(self): pass
    def close(self): pass


class SDK:
    def __init__(self): self.calls=[]; self.firmware='1.22'; self.connected=False
    def connect(self): self.calls.append(('connect',)); self.connected=True
    def disconnect(self): self.calls.append(('disconnect',)); self.connected=False
    def is_connected(self): return self.connected
    def get_firmware(self, **kwargs): return {'software_version':self.firmware}
    def set_speed_percent(self,v): self.calls.append(('speed',v))
    def move_j(self,q): self.calls.append(('move',list(q)))
    def electronic_emergency_stop(self): self.calls.append(('stop',))
    def enable(self): raise AssertionError('automatic enabling is forbidden')
    def reset(self): raise AssertionError('automatic reset/zeroing is forbidden')


def make_bridge(solver, allowed=True):
    feedback, sdk = Feedback(), SDK()
    cfg={'can_interface':'test_can','usb_adapter_serial':'fake','firmware':'1.22',
         'speed_percent':10}
    bridge=HardwareBridge(cfg,solver,allow_motion=allowed,feedback=feedback,sdk_factory=lambda:sdk)
    bridge.identity_issue=lambda:None
    return bridge,feedback,sdk


class HardwareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cls.solver=NeroSolver()

    def test_passive_decoder_units_and_freshness(self):
        reader=PassiveNero()
        for ident in (0x2A5,0x2A6,0x2A7): reader.feed(ident,struct.pack('>ii',90000,-45000),100)
        reader.feed(0x2A9,struct.pack('>ii',1000,0),100)
        reader.feed(0x2A1,bytes([1,1,1,0,0,0,0,0]),100)
        for ident in range(0x261,0x268):reader.feed(ident,bytes([0,0,0,0,0,0x40,0,0]),100)
        snap=reader.snapshot(100.05)
        self.assertAlmostEqual(snap['q'][0],np.pi/2)
        self.assertAlmostEqual(snap['q'][1],-np.pi/4)
        self.assertEqual(snap['status']['arm_status'],1)
        np.testing.assert_allclose(snap['joint_age'],.05)

    def test_passive_gripper_feedback_uses_meters_newtons_and_age(self):
        reader=PassiveNero()
        reader.feed(0x2A8,struct.pack('>ihBB',75000,-125,0x40,0),100)
        state=reader.snapshot(100.05)
        self.assertAlmostEqual(state['gripper']['width_m'],.075)
        self.assertAlmostEqual(state['gripper']['force_n'],-.125)
        self.assertAlmostEqual(state['gripper_age'],.05)
        self.assertEqual(state['gripper']['mode'],'width')

    def test_gripper_requires_current_arm_owner_and_holds_on_disarm(self):
        b,f,s=make_bridge(self.solver)
        b.gripper=GripperControl({'enabled':True})
        class Effector:
            def __init__(self):self.calls=[]
            def move_gripper_m(self,**kw):self.calls.append(kw)
        effector=Effector();s.init_effector=lambda name:effector
        original=f.snapshot
        def snapshot():
            return {**original(),'gripper':{'width_m':.1,'force_n':0.,'flags':0x40,'mode':'width'},'gripper_age':0.}
        f.snapshot=snapshot
        with self.assertRaises(RuntimeError):b.request_gripper('observer',1.)
        b.arm('owner')
        self.assertEqual(effector.calls,[])
        with self.assertRaises(RuntimeError):b.request_gripper('observer',1.)
        b.request_gripper('owner',1.);b.step_gripper('owner')
        self.assertEqual(effector.calls[-1]['value'],0.)
        b.stop('owner')
        self.assertEqual(effector.calls[-1]['value'],.1)
        self.assertIsNone(b.gripper.requested)
        self.assertIsNone(b.last_stop)

    def test_bad_gripper_feedback_cannot_close_and_does_not_estop_healthy_arm(self):
        b,f,s=make_bridge(self.solver)
        b.gripper=GripperControl({'enabled':True})
        s.init_effector=lambda name:object()
        b.arm('owner');b.request_gripper('owner',1.);b.step_gripper('owner')
        self.assertIsNotNone(b.gripper.error)
        self.assertIsNone(b.gripper.requested)
        self.assertEqual(b.owner,'owner')
        self.assertNotIn(('stop',),s.calls)

    def test_passive_reader_reconnects_after_usb_disconnect(self):
        received = threading.Event()
        class Receiver:
            def __init__(self, disconnected): self.disconnected = disconnected
            def __enter__(self): return self
            def __exit__(self, *args): pass
            def bind(self, address): pass
            def settimeout(self, timeout): pass
            def recv(self, size):
                if self.disconnected:
                    raise OSError('USB adapter disconnected')
                if not received.is_set():
                    return struct.pack('=IB3x8s', 0x2A1, 8, bytes([1,0,1,0,0,0,0,0]))
                time.sleep(.01)
                raise socket.timeout()
        reader = PassiveNero()
        original_feed = reader.feed
        def feed(*args):
            original_feed(*args)
            received.set()
        reader.feed = feed
        with patch('backend.hardware.socket.socket', side_effect=[Receiver(True), Receiver(False)]) as factory, \
                patch('backend.hardware.socket.if_nametoindex', return_value=14):
            reader.start()
            try:
                self.assertTrue(received.wait(1), 'Feedback did not resume after replug')
                self.assertEqual(reader.snapshot()['status']['arm_status'], 0)
                self.assertEqual(factory.call_count, 2)
            finally:
                reader.close()
        self.assertFalse(reader.thread.is_alive())

    def test_readonly_never_instantiates_or_commands_sdk(self):
        b,f,s=make_bridge(self.solver,allowed=False)
        with self.assertRaisesRegex(RuntimeError,'Receive-only'): b.arm('browser')
        self.assertEqual(s.calls,[])
        self.assertEqual(b.tx_commands,0)
        self.assertIsNone(b.sdk)

    def test_missing_feedback_does_not_claim_motors_are_disabled(self):
        b,f,s=make_bridge(self.solver)
        f.age=1
        f.flags=[0]*7
        state=b.snapshot()
        self.assertIsNone(state['drives_enabled'])
        self.assertNotIn('One or more joint drives are not enabled',state['blockers'])
        self.assertIn('Joint / status / driver feedback is missing or stale',state['blockers'])
        with self.assertRaises(RuntimeError):b.arm('browser')
        self.assertEqual(s.calls,[])

    def test_stop_stale_and_drive_fault_block_arming(self):
        for fault in ('estop','stale','drive'):
            b,f,s=make_bridge(self.solver)
            if fault=='estop':f.status=1
            if fault=='stale':f.age=.5
            if fault=='drive':f.flags[0]=0x41
            with self.assertRaises(RuntimeError):b.arm('browser')
            self.assertEqual(s.calls,[])


    def test_disabled_brakes_can_be_released_only_during_start(self):
        b,f,s=make_bridge(self.solver)
        f.status=6
        f.flags=[0]*7
        self.assertIn('Arm fault/status 6',b.blockers())
        self.assertNotIn('Arm fault/status 6',b.blockers(allow_disabled=True))
        f.flags=[0x40]*7
        self.assertIn('Arm fault/status 6',b.blockers(allow_disabled=True))
        f.flags=[0]*7
        f.status=5
        self.assertIn('Arm fault/status 5',b.blockers(allow_disabled=True))

    def test_speed_and_measured_hold_are_reapplied_after_enable(self):
        b,f,s=make_bridge(self.solver);f.flags=[0]*7;f.status=6
        applied={}
        def speed(v):
            s.calls.append(('speed',v))
            if all(f.flags):applied['speed']=v
        def move(q):
            s.calls.append(('move',q))
            if all(f.flags):applied['q']=q
        def enable(**kwargs):
            s.calls.append(('enable',));f.flags=[0x40]*7;f.status=0;return True
        s.set_speed_percent=speed;s.move_j=move;s.enable=enable
        b.arm('owner',speed_percent=1)
        self.assertEqual(applied['speed'],1)
        np.testing.assert_allclose(applied['q'],f.q)
        self.assertEqual([c[0] for c in s.calls][-2:],['speed','move'])

    def test_reset_authorization_is_rechecked_after_identification(self):
        b,f,s=make_bridge(self.solver);allowed=[True]
        def firmware(**kw):
            allowed[0]=False
            return {'software_version':'1.22'}
        s.get_firmware=firmware
        with self.assertRaisesRegex(RuntimeError,'disconnected before arming'):
            b.arm('owner',still_authorized=lambda:allowed[0])
        self.assertEqual([c[0] for c in s.calls],['connect'])
        self.assertIsNone(b.owner)

    def test_interrupted_recovery_holds_measured_pose_before_restoring_tracking_speed(self):
        b,f,s=make_bridge(self.solver)
        b.arm('owner',recover_limits=True,speed_percent=1)
        b.streaming=True
        s.calls=[]
        b.hold('owner',reason='Display recentered',source='client_hold')
        self.assertEqual([c[0] for c in s.calls],['move','speed'])
        np.testing.assert_allclose(s.calls[0][1],f.q)
        self.assertEqual(s.calls[1],('speed',10))
        self.assertFalse(b.homing)
        self.assertFalse(b.streaming)
        self.assertEqual(b.owner,'owner')
        self.assertIsNone(b.last_stop)
        np.testing.assert_array_equal(b.recovery_excess,np.zeros(7))
        s.calls=[]
        b.command('owner',f.q.copy())
        self.assertEqual([c[0] for c in s.calls],['move'])

    def test_interrupted_recovery_holds_measured_pose_outside_model(self):
        b,f,s=make_bridge(self.solver);f.q[1]=self.solver.lower[1]-.02
        b.arm('owner',recover_limits=True,speed_percent=1);s.calls=[]
        self.assertTrue(b.hold('owner',reason='Operator hold'))
        np.testing.assert_array_equal(s.calls[-1][1],f.q)
        self.assertEqual(b.owner,'owner');self.assertNotIn(('stop',),s.calls)


    def test_interrupted_recovery_speed_restore_failure_is_reported_without_estop(self):
        b,f,s=make_bridge(self.solver);b.arm('owner',recover_limits=True,speed_percent=1)
        def fail_speed(value):raise RuntimeError('Speed transport failed')
        s.set_speed_percent=fail_speed;s.calls=[]
        b.hold('owner',reason='Operator hold')
        self.assertNotIn(('stop',),s.calls)
        self.assertIn('Speed transport failed','; '.join(b.last_hold['blockers']))
        self.assertEqual(b.owner,'owner')


    def test_straight_pose_singularity_only_allows_bounded_joint_control(self):
        b,f,s=make_bridge(self.solver)
        f.q=np.zeros(7);f.status=3
        self.assertEqual(b.blockers(),[])
        self.assertTrue(b.snapshot()['warnings'])
        b.arm('headset')
        # Holding zero and taking a small joint-angle step need no Cartesian
        # inverse in firmware, and remain subject to the normal target guards.
        b.command('headset',np.zeros(7))
        q=np.zeros(7);q[3]=.001
        b.command('headset',q)
        self.assertFalse(any(c[0]=='stop' for c in s.calls))
        q[3]=.5
        b.command('headset',q)
        self.assertNotIn(('stop',),s.calls)
        for mode in (0,2,3,4,6,255):
            f.motion_mode=mode
            self.assertIn('Arm fault/status 3',b.blockers())
        f.motion_mode=1;f.errors=1
        self.assertIn('Arm reports joint limit or communication errors',b.blockers())
        f.errors=0;f.age=1
        self.assertIn('Joint / status / driver feedback is missing or stale',b.blockers())
        f.age=0;f.flags[0]=0x41
        self.assertIn('One or more joint drives report a fault',b.blockers())

    def test_joint_mode_never_ignores_other_arm_faults(self):
        b,f,s=make_bridge(self.solver)
        for status in (1,2,4,5,6,7,8,9,10,14,15,255):
            f.status=status
            with self.assertRaises(RuntimeError):b.arm('headset')
        self.assertEqual(s.calls,[])

    def test_first_command_is_measured_pose_and_owner_is_exclusive(self):
        b,f,s=make_bridge(self.solver)
        b.arm('a')
        moves=[x[1] for x in s.calls if x[0]=='move']
        np.testing.assert_array_equal(moves[0],f.q)
        self.assertNotEqual(moves[0],[0]*7)
        with self.assertRaisesRegex(RuntimeError,'Another browser'):b.arm('b')
        b.stop('a')
        self.assertIsNone(b.owner)

    def test_grip_hold_preserves_measured_pose_and_does_not_modify_feedback(self):
        b,f,s=make_bridge(self.solver)
        f.q[1]=self.solver.lower[1]-2e-5;original=f.q.copy()
        b.arm('roundoff');b.hold('roundoff');b.stop('roundoff')
        np.testing.assert_array_equal(f.q,original)
        np.testing.assert_array_equal(s.calls[-1][1],original)
        self.assertNotIn(('stop',),s.calls)


    def test_invalid_commands_do_not_trigger_estop_and_large_valid_commands_pass(self):
        for kind in ('stale','jump','nan'):
            b,f,s=make_bridge(self.solver);b.arm('a');q=f.q.copy()
            if kind=='stale':f.age=.5
            if kind=='jump':q[0]+=.5
            if kind=='nan':q[0]=float('nan')
            if kind=='jump':b.command('a',q)
            else:
                with self.assertRaises(RuntimeError):b.command('a',q)
            self.assertNotIn(('stop',),s.calls);self.assertEqual(b.owner,'a')


    def test_firmware_mismatch_is_not_cached_as_valid(self):
        b,f,s=make_bridge(self.solver);s.firmware='1.20'
        for _ in range(2):
            with self.assertRaisesRegex(RuntimeError,'Firmware differs'):b.arm('a')
            self.assertIsNone(b.sdk)
        self.assertFalse(any(c[0]=='move' for c in s.calls))

    def test_disconnected_sdk_is_reopened_before_start(self):
        b,f,s=make_bridge(self.solver)
        b.arm('first'); b.stop('first')
        s.connected=False
        s.calls.clear()
        b.arm('second')
        names=[c[0] for c in s.calls]
        self.assertIn('disconnect',names)
        self.assertIn('connect',names)
        self.assertLess(names.index('connect'),names.index('move'))
        self.assertTrue(s.connected)
        b.stop('second')

    def test_usb_interface_replacement_invalidates_even_connected_sdk(self):
        b,f,s=make_bridge(self.solver)
        with patch('backend.hardware.socket.if_nametoindex',return_value=27):
            b.arm('first'); b.stop('first')
        s.calls.clear()
        with patch('backend.hardware.socket.if_nametoindex',return_value=28):
            b.arm('second')
        names=[c[0] for c in s.calls]
        self.assertLess(names.index('disconnect'),names.index('connect'))
        self.assertLess(names.index('connect'),names.index('move'))
        self.assertEqual(b.sdk_ifindex,28)
        b.stop('second')

    def test_reconnect_rechecks_firmware_and_sends_no_motion_on_mismatch(self):
        b,f,s=make_bridge(self.solver)
        b.arm('first'); b.stop('first'); s.connected=False; s.firmware='1.20'
        s.calls.clear()
        with self.assertRaisesRegex(RuntimeError,'Firmware differs'): b.arm('second')
        self.assertIsNone(b.sdk)
        self.assertFalse(any(c[0]=='move' for c in s.calls))

    def test_sdk_never_reconnects_while_control_is_active(self):
        b,f,s=make_bridge(self.solver)
        b.arm('active'); s.connected=False; s.calls.clear()
        with self.assertRaisesRegex(RuntimeError,'disarm'): b._connect_sdk()
        self.assertEqual(s.calls,[])
        b.stop('active',emergency=True)

    def test_watchdog_reports_faults_without_generating_stop_commands(self):
        b,f,s=make_bridge(self.solver);b.start()
        try:
            b.arm('a');b.streaming=True;b.last_command_time=time.monotonic()-1
            f.age=.5;time.sleep(.06)
            self.assertEqual(b.owner,'a');self.assertNotIn(('stop',),s.calls)
            self.assertTrue(any(e['event']=='hardware_blocked' for e in b.diagnostics.events))
        finally:b.close()


    def test_delayed_worker_accepts_a_new_direct_target(self):
        b,f,s=make_bridge(self.solver);b.arm('a');b.streaming=True
        b.last_command_time=time.monotonic()-1
        q=f.q.copy();q[0]+=.1;b.command('a',q)
        np.testing.assert_array_equal(s.calls[-1][1],q)
        self.assertNotIn(('stop',),s.calls)


    def test_slow_send_is_measured_without_triggering_estop(self):
        b,f,s=make_bridge(self.solver);b.arm('a')
        original=s.move_j
        def slow(q):time.sleep(.01);original(q)
        s.move_j=slow;b.streaming=True;b.last_command_time=time.monotonic()-1
        b.command('a',f.q)
        self.assertGreaterEqual(b.last_command_timing['sdk_send_s'],.01)
        self.assertNotIn(('stop',),s.calls)


    def test_explicit_hold_with_stale_feedback_does_not_send_estop(self):
        b,f,s=make_bridge(self.solver);b.arm('a');f.age=1.
        self.assertFalse(b.hold('a',reason='Control timing pause',source='service_timing'))
        self.assertEqual(b.last_hold['source'],'service_timing')
        self.assertNotIn(('stop',),s.calls)


    def test_explicit_stop_log_captures_original_feedback(self):
        b,f,s=make_bridge(self.solver)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'events.jsonl';b.diagnostics=StopDiagnostics(path);b.diagnostics.start()
            b.arm('headset');original=f.q.copy();b.observe_feedback(f.snapshot())
            b.diagnostics.client_input('headset',{'type':'target','epoch':2,'seq':9})
            b.stop('headset',emergency=True,reason='Explicit operator stop',source='operator')
            b.close()
            event=next(json.loads(line) for line in path.read_text().splitlines() if json.loads(line)['event']=='software_estop')
            np.testing.assert_allclose(event['state']['q'],original)
            self.assertEqual(event['source'],'operator');self.assertEqual(event['input_history'][-1]['seq'],9)


    def test_normal_disarm_is_not_reported_as_estop(self):
        b,f,s = make_bridge(self.solver)
        b.arm('headset'); b.stop('headset', reason='Operator selected Stop teleop', source='client_disarm')
        self.assertIsNone(b.last_stop)
        self.assertEqual(b.diagnostics.events[-1]['event'], 'disarmed')
        self.assertNotIn(('stop',), s.calls)

    def test_external_estop_observation_is_logged_once_without_transmitting(self):
        b,f,s = make_bridge(self.solver)
        b.observe_feedback(f.snapshot())
        f.status = 1
        for _ in range(5): b.observe_feedback(f.snapshot())
        self.assertEqual(len(b.diagnostics.events), 1)
        self.assertEqual(b.last_stop['event'], 'arm_estop_observed')
        self.assertEqual(b.diagnostics.events[-1]['previous_arm_status'], 0)
        self.assertEqual(s.calls, [])

    def test_log_queue_failure_does_not_prevent_emergency_stop(self):
        b,f,s = make_bridge(self.solver)
        b.diagnostics = StopDiagnostics('/unused/test-log.jsonl')
        # Never start the disk writer: a saturated log must not block control.
        for _ in range(64): b.diagnostics.emit('test')
        b.arm('headset')
        b.stop('headset', emergency=True, reason='Test fault', source='test')
        self.assertIn(('stop',), s.calls)
        self.assertIn('queue full', b.snapshot()['event_log_error'])
        self.assertEqual(b.last_stop['reason'], 'Test fault')

    def test_nonfinite_rejected_target_does_not_send_motion_or_estop(self):
        b,f,s=make_bridge(self.solver);b.arm('headset');before=list(s.calls)
        target=f.q.copy();target[0]=float('nan')
        with self.assertRaisesRegex(RuntimeError,'Invalid real-arm target'):b.command('headset',target)
        self.assertEqual(s.calls,before)


    def test_zeroing_path_has_no_table_clearance_gate(self):
        with patch.object(self.solver,'clearance',side_effect=AssertionError('clearance used')):
            self.assertGreater(validate_zero_path(self.solver,np.array([0,-.3,.2,.4,0,.1,.2])),0)


    def test_explicit_recovery_sends_firmware_bounded_targets(self):
        q=np.array([0,-.3,.2,.4,0,.1,self.solver.upper[6]+.05])
        self.assertGreater(validate_zero_path(self.solver,q),0)
        b,f,s=make_bridge(self.solver);b.config['home_on_start']=True;f.q=q.copy();b.arm('recovery')
        inside=np.clip(q,self.solver.lower,self.solver.upper);b.command('recovery',inside)
        np.testing.assert_allclose(s.calls[-1][1],inside)
        with self.assertRaises(RuntimeError):b.command('recovery',q)
        self.assertNotIn(('stop',),s.calls)


    def test_explicit_start_seeds_target_before_enabling_drives(self):
        b,f,s = make_bridge(self.solver)
        f.flags = [0]*7
        def enable(**kwargs):
            s.calls.append(('enable',)); f.flags = [0x40]*7; return True
        s.enable = enable
        b.arm('start')
        labels = [call[0] for call in s.calls]
        self.assertLess(labels.index('move'), labels.index('enable'))
        np.testing.assert_allclose(next(call[1] for call in s.calls if call[0]=='move'), f.q)
        b.stop('start')

    def test_start_needs_no_display_alignment(self):
        b,f,s = make_bridge(self.solver)
        self.assertEqual(s.calls, [])
        b.arm('headset')
        self.assertEqual(b.owner,'headset')
        self.assertEqual(b.blockers(),[])
        b.stop('headset')
        self.assertIsNone(b.owner)

    def test_reset_requires_confirmation_live_feedback_and_stopped_teleop(self):
        for problem in ('confirmation','receive-only','stale','active','not-stopped','identity','joint-fault'):
            b,f,s=make_bridge(self.solver);f.status=1
            if problem=='receive-only':b.allow_motion=False
            if problem=='stale':f.age=1
            if problem=='active':b.owner='other'
            if problem=='not-stopped':f.status=0
            if problem=='identity':b.identity_issue=lambda:'Wrong USB adapter'
            if problem=='joint-fault':f.flags[0]=0x41
            with self.assertRaises(RuntimeError,msg=problem):
                b.clear_estop(arm_supported=problem!='confirmation',area_clear=True)
            self.assertEqual(s.calls,[],problem)

    def test_clear_estop_only_sends_one_reset_and_does_not_enable_or_move(self):
        b,f,s=make_bridge(self.solver);f.status=1
        def reset():
            s.calls.append(('reset',));f.status=6;f.flags=[0]*7
        s.reset=reset
        report=b.clear_estop(arm_supported=True,area_clear=True)
        self.assertTrue(report['cleared'])
        self.assertEqual([c[0] for c in s.calls],['connect','reset'])
        self.assertFalse(b.resetting)
        self.assertIsNone(b.owner)
        with self.assertRaises(RuntimeError):b.clear_estop(arm_supported=True,area_clear=True)
        self.assertEqual([c[0] for c in s.calls].count('reset'),1)

    def test_clear_estop_verifies_firmware_before_reset(self):
        b,f,s=make_bridge(self.solver);f.status=1;s.firmware='1.20'
        with self.assertRaisesRegex(RuntimeError,'Firmware differs'):
            b.clear_estop(arm_supported=True,area_clear=True)
        self.assertEqual([c[0] for c in s.calls],['connect','disconnect'])
        self.assertFalse(b.resetting)


class RealProtocolTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_gripper_request_controls_hardware_but_renders_measured_closure(self):
        solver=NeroSolver();b,f,s=make_bridge(solver)
        b.gripper=GripperControl({'enabled':True})
        calls=[]
        class Effector:
            def move_gripper_m(self,**kw):calls.append(kw)
        s.init_effector=lambda name:Effector()
        original=f.snapshot
        f.snapshot=lambda:{**original(),'gripper':{'width_m':.075,'force_n':0.,'flags':0x40,'mode':'width'},'gripper_age':0.}
        app=web.Application();app.router.add_get('/ws',RealMotionService(solver,b).websocket)
        client=TestClient(TestServer(app));await client.start_server()
        try:
            ws=await client.ws_connect('/ws');await ws.receive_json()
            await ws.send_json({'type':'arm','epoch':1,'seq':1})
            while True:
                state=await ws.receive_json()
                if state['hardware']['owned_by_this_client']:break
            self.assertEqual(calls,[])
            await ws.send_json({'type':'gripper','epoch':1,'seq':2,'closure':1.})
            while not calls:state=await asyncio.wait_for(ws.receive_json(),1)
            self.assertLess(calls[0]['value'],.075)
            self.assertGreaterEqual(calls[0]['value'],.073-1e-9)
            self.assertEqual(calls[0]['force'],1.)
            self.assertAlmostEqual(state['closure'],.25)
            self.assertIsNone(b.last_stop)
            await ws.close()
        finally:await client.close()

    async def test_roundoff_pose_can_start_and_follow_without_stopping(self):
        solver=NeroSolver();b,f,s=make_bridge(solver)
        f.q[1]=solver.lower[1]-2e-5;f.q[3]=solver.upper[3]+2e-5
        f.q[6]=solver.upper[6]+3e-8
        original=f.q.copy()
        service=RealMotionService(solver,b)
        service.solve=lambda *args: {'q':np.clip(f.q,solver.lower,solver.upper).tolist(),
                                     'status':'tracking','solve_ms':0}
        app=web.Application();app.router.add_get('/ws',service.websocket)
        client=TestClient(TestServer(app));await client.start_server()
        try:
            ws=await client.ws_connect('/ws');await ws.receive_json()
            await ws.send_json({'type':'arm','epoch':1,'seq':1})
            while True:
                state=await ws.receive_json()
                if state.get('hardware',{}).get('owned_by_this_client'):break
            await ws.send_json({'type':'target','epoch':1,'seq':2,
                               'position':[.2,0,.4],'quaternion':[0,0,0,1]})
            for n in range(6):
                await ws.send_json({'type':'heartbeat','epoch':1,'seq':3+n})
                state=await ws.receive_json()
            self.assertTrue(state['active'])
            self.assertIsNone(b.last_stop)
            for call in s.calls:
                if call[0]=='move':
                    self.assertTrue(np.all(np.array(call[1])>=solver.lower))
                    self.assertTrue(np.all(np.array(call[1])<=solver.upper))
            np.testing.assert_array_equal(state['q'],original)
            await ws.close()
        finally:await client.close()


    async def check_loop_timing(self, command_delay, duration):
        solver=NeroSolver(); b,f,s=make_bridge(solver)
        service=RealMotionService(solver,b)
        service.solve=lambda *args: {'q':f.q.tolist(),'status':'tracking','solve_ms':0}
        original_command=b.command
        def delayed_command(*args):
            time.sleep(command_delay)
            return original_command(*args)
        b.command=delayed_command
        app=web.Application(); app.router.add_get('/ws',service.websocket)
        client=TestClient(TestServer(app)); await client.start_server()
        sender=None
        try:
            ws=await client.ws_connect('/ws'); await ws.receive_json()
            await ws.send_json({'type':'arm','epoch':1,'seq':1})
            while True:
                message=await ws.receive_json()
                if message.get('hardware',{}).get('owned_by_this_client'): break
            async def keep_sending():
                sequence=1
                while True:
                    sequence+=1
                    await ws.send_json({'type':'target','epoch':1,'seq':sequence,
                                       'position':[.2,0,.4],'quaternion':[0,0,0,1]})
                    await asyncio.sleep(.03)
            sender=asyncio.create_task(keep_sending())
            deadline=time.monotonic()+duration
            while time.monotonic()<deadline and b.last_stop is None:
                await asyncio.wait_for(ws.receive_json(),1)
            return b
        finally:
            if sender is not None:
                sender.cancel()
                await asyncio.gather(sender,return_exceptions=True)
            await client.close()

    async def test_short_overruns_do_not_accumulate_into_a_false_stall(self):
        # Each ~20 ms cycle exceeds the 11 ms schedule, but none is stalled.
        bridge=await self.check_loop_timing(.018,.8)
        self.assertIsNone(bridge.last_stop)
        self.assertGreater(bridge.tx_commands,20)



    async def test_reset_then_explicit_start_uses_current_pose_without_homing(self):
        solver=NeroSolver();b,f,s=make_bridge(solver)
        b.config['home_on_start']=False;f.status=1
        initial=f.q.copy()
        def reset():s.calls.append(('reset',));f.status=6;f.flags=[0]*7
        def enable(**kwargs):s.calls.append(('enable',));f.status=0;f.flags=[0x40]*7;return True
        s.reset=reset;s.enable=enable
        app=web.Application();app.router.add_get('/ws',RealMotionService(solver,b).websocket)
        client=TestClient(TestServer(app));await client.start_server()
        try:
            ws=await client.ws_connect('/ws');await ws.receive_json()
            await ws.send_json({'type':'clear_estop','epoch':1,'seq':1,'arm_supported':False,'area_clear':True})
            while (await ws.receive_json())['type']!='error':pass
            self.assertEqual(s.calls,[])
            await ws.send_json({'type':'clear_estop','epoch':2,'seq':2,'arm_supported':True,'area_clear':True})
            while True:
                state=await ws.receive_json()
                if state.get('hardware',{}).get('last_reset'):break
            self.assertIsNone(b.owner)
            self.assertEqual([c[0] for c in s.calls],['connect','reset'])
            await ws.send_json({'type':'arm','epoch':3,'seq':3})
            while True:
                state=await ws.receive_json()
                if state.get('hardware',{}).get('owned_by_this_client'):break
            self.assertFalse(state['homing'])
            self.assertFalse(state['active'])
            np.testing.assert_allclose(state['q'],initial)
            moves=[c[1] for c in s.calls if c[0]=='move']
            # Preload before enable, then reapply after enabled feedback because
            # firmware may ignore the preload while the drives are disabled.
            self.assertEqual(len(moves),2)
            for measured_hold in moves:np.testing.assert_allclose(measured_hold,initial)
            self.assertEqual([c[0] for c in s.calls].count('enable'),1)
            await ws.close()
        finally:await client.close()

    async def test_real_server_has_no_practice_endpoint(self):
        from serve import create_app
        solver=NeroSolver(); b,f,s=make_bridge(solver)
        with patch('backend.hardware.HardwareBridge',return_value=b):
            app=create_app(mode='real',allow_motion=True)
        client=TestClient(TestServer(app));await client.start_server()
        try:
            response=await client.get('/ws/preview')
            self.assertEqual(response.status,404)
            self.assertEqual(s.calls,[])
            self.assertEqual(b.tx_commands,0)
            self.assertIsNone(b.owner)
        finally:await client.close()

    async def test_start_homes_real_feedback_and_ignores_teleop_until_done(self):
        solver = NeroSolver(); b,f,s = make_bridge(solver)
        b.config['home_on_start'] = True
        f.q = np.array([0, -.03, .02, .04, 0, .01, .02])
        initial = f.q.copy()
        original_move = s.move_j
        def move(q):
            original_move(q); f.q = np.array(q)
        s.move_j = move
        service = RealMotionService(solver,b)
        app=web.Application(); app.router.add_get('/ws',service.websocket)
        client=TestClient(TestServer(app)); await client.start_server()
        try:
            ws=await client.ws_connect('/ws'); await ws.receive_json()
            await ws.send_json({'type':'arm','epoch':0,'seq':1})
            sequence = 1
            async def heartbeat():
                nonlocal sequence
                while True:
                    sequence += 1
                    await ws.send_json({'type':'heartbeat','epoch':0,'seq':sequence})
                    await asyncio.sleep(.07)
            beat=asyncio.create_task(heartbeat())
            saw_homing=False
            deadline=time.monotonic()+5
            state=None
            while time.monotonic()<deadline:
                state=await asyncio.wait_for(ws.receive_json(),1)
                if state['type']!='state':continue
                if state.get('homing') and not saw_homing:
                    saw_homing=True
                    sequence+=1
                    await ws.send_json({'type':'target','epoch':0,'seq':sequence,
                                       'position':[.4,.2,.3],'quaternion':[0,0,0,1]})
                if saw_homing and not state.get('homing'):break
            beat.cancel()
            self.assertTrue(saw_homing)
            self.assertIn('at zero',state['status'])
            np.testing.assert_allclose(state['q'],np.zeros(7),atol=.01)
            self.assertIsNotNone(b.owner)
            self.assertTrue(state['hardware']['owned_by_this_client'])
            moves=[np.array(c[1]) for c in s.calls if c[0]=='move']
            np.testing.assert_array_equal(moves[0],initial)
            self.assertLess(max(np.max(abs(x-y)) for x,y in zip(moves,moves[1:])),.01)
            await ws.close()
        finally:await client.close()

    async def test_observer_mirrors_feedback_and_cannot_zero_or_move(self):
        solver=NeroSolver();b,f,s=make_bridge(solver,allowed=False)
        service=RealMotionService(solver,b)
        app=web.Application();app.router.add_get('/ws',service.websocket)
        client=TestClient(TestServer(app));await client.start_server()
        try:
            ws=await client.ws_connect('/ws');first=await ws.receive_json()
            np.testing.assert_array_equal(first['q'],f.q)
            self.assertEqual(first['mode'],'real')
            await ws.send_json({'type':'reset','epoch':1,'seq':1})
            await ws.send_json({'type':'target','epoch':1,'seq':2,'position':[.2,0,.4],'quaternion':[0,0,0,1]})
            for _ in range(5):
                state=await ws.receive_json()
                np.testing.assert_array_equal(state['q'],f.q)
                self.assertFalse(state['active'])
            await ws.send_json({'type':'arm','epoch':2,'seq':3})
            while True:
                message=await ws.receive_json()
                if message['type']=='error':break
            self.assertIn('Receive-only',message['message'])
            self.assertEqual(s.calls,[])
            await ws.close()
        finally:await client.close()

    async def test_cross_origin_control_is_rejected(self):
        solver=NeroSolver();b,f,s=make_bridge(solver)
        service=RealMotionService(solver,b)
        app=web.Application();app.router.add_get('/ws',service.websocket)
        client=TestClient(TestServer(app));await client.start_server()
        try:
            with self.assertRaises(Exception):
                await client.ws_connect('/ws',headers={'Origin':'https://untrusted.invalid'})
            self.assertEqual(s.calls,[])
        finally:await client.close()
