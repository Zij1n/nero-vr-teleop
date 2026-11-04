"""Direct gripper commands exercised against an in-memory actuator only."""
import math
import unittest
from backend.gripper import GripperControl


class Actuator:
    def __init__(self): self.calls=[]
    def move_gripper_m(self, **values): self.calls.append(values)


def feedback(width=.1, age=0, flags=0x40, mode='width'):
    return {'gripper':{'width_m':width,'force_n':0.,'flags':flags,'mode':mode},
            'gripper_age':age}


class GripperTests(unittest.TestCase):
    def make(self):
        g=GripperControl({'enabled':True});a=Actuator();g.bind(a)
        return g,a

    def test_no_startup_motion_or_automatic_zeroing(self):
        g,a=self.make()
        self.assertFalse(g.step(feedback(),0))
        g.hold(feedback())
        self.assertEqual(a.calls,[])

    def test_close_sends_full_requested_width_without_ramp_or_lead_limit(self):
        g,a=self.make();g.request(1.)
        self.assertTrue(g.step(feedback(),0))
        self.assertEqual(a.calls[-1],{'value':0.,'force':1.})

    def test_open_after_long_gap_sends_full_requested_width(self):
        g,a=self.make();g.request(1.);g.step(feedback(),0)
        g.request(0.);g.step(feedback(.025),10.)
        self.assertEqual(a.calls[-1],{'value':.1,'force':1.})

    def test_fast_reversal_is_sent_on_next_control_step(self):
        g,a=self.make();g.request(1.);g.step(feedback(),0)
        g.request(0.)
        self.assertTrue(g.step(feedback(.075),1/60))
        self.assertEqual(a.calls[-1]['value'],.1)
        g.request(.75)
        self.assertTrue(g.step(feedback(.075),2/60))
        self.assertAlmostEqual(a.calls[-1]['value'],.025)
        self.assertEqual(len(a.calls),3)

    def test_unchanged_target_at_requested_width_is_not_retransmitted(self):
        g,a=self.make();g.request(1.);g.step(feedback(),0)
        self.assertFalse(g.step(feedback(0.),1/60))
        self.assertEqual(len(a.calls),1)

    def test_faults_and_wrong_mode_send_no_commands(self):
        for state in (feedback(age=.21),feedback(flags=0x41),feedback(mode='angle'),
                      feedback(width=.2),feedback(width=math.nan),{'gripper':None}):
            g,a=self.make();g.request(1.)
            with self.assertRaises(RuntimeError):g.step(state,0)
            self.assertIsNone(g.requested)
            self.assertEqual(a.calls,[])

    def test_hold_cancels_closing_at_measured_position(self):
        g,a=self.make();g.request(1.);g.step(feedback(),0)
        g.hold(feedback(.099))
        self.assertEqual(a.calls[-1],{'value':.099,'force':1.})
        self.assertIsNone(g.requested)
        count=len(a.calls);g.step(feedback(.099),1)
        self.assertEqual(len(a.calls),count)

    def test_stale_hold_never_guesses_an_opening(self):
        g,a=self.make();g.request(1.);g.step(feedback(),0)
        count=len(a.calls);g.hold(feedback(age=1))
        self.assertEqual(len(a.calls),count)
        self.assertIsNone(g.requested)

    def test_arm_estop_prevents_gripper_enable_or_hold_commands(self):
        g,a=self.make();g.request(1.);g.step(feedback(),0)
        stopped={**feedback(),'status':{'arm_status':1,'control_mode':1,'errors':0}}
        count=len(a.calls)
        with self.assertRaises(RuntimeError):g.step(stopped,.1)
        g.hold(stopped)
        self.assertEqual(len(a.calls),count)

    def test_invalid_input_and_configuration_are_rejected(self):
        g,a=self.make()
        for value in (-1,1.1,math.nan,math.inf,'1',True):
            with self.assertRaises(ValueError):g.request(value)
        for config in ({'force_n':2},{'open_width_m':.12},{'open_tolerance_m':.1}):
            with self.assertRaises(ValueError):GripperControl(config)
        self.assertEqual(a.calls,[])

    def test_measured_closure_and_calibration_flag(self):
        g,a=self.make()
        self.assertAlmostEqual(g.status(feedback(.025))['closure'],.75)
        self.assertEqual(g.blockers(feedback(flags=0xc0)),[])

    def test_new_targets_do_not_retry_a_fault_until_hold(self):
        g,a=self.make();g.request(1.)
        with self.assertRaises(RuntimeError):g.step(feedback(age=1),0)
        g.request(1.);self.assertIsNone(g.requested)
        g.hold(feedback());g.request(1.);g.step(feedback(),1)
        self.assertEqual(len(a.calls),1)
