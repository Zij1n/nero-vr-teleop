"""Exercise the two-arm recovery sequence against fake motors only."""
import json
from pathlib import Path
import unittest

import numpy as np

from backend.dual import DualHardwareBridge, PairGuard
from backend.solver import NeroSolver
from scripts.recover_dual_limits import validate_sequence
from scripts.recover_joint_limits import make_plan, run_recovery
from test_hardware import Feedback, SDK

ROOT=Path(__file__).resolve().parents[1]


class DualRecoveryTests(unittest.TestCase):
    def make_pair(self, spacing=.72):
        station={'geometry_confirmed':True,'base_position_uncertainty_m':.1,
            'minimum_arm_clearance_m':.04,'arms':{
                'left':{'base_xyz_m':[0,spacing/2,0],'base_yaw_rad':0},
                'right':{'base_xyz_m':[0,-spacing/2,0],'base_yaw_rad':0}}}
        guard=PairGuard(station);bridges={};motors={};plans={};self.moves=[]
        limits=json.loads((ROOT/'config/nero_real.json').read_text())['queried_joint_limits']
        for side in ('left','right'):
            solver=NeroSolver()
            for i,limit in enumerate(limits):
                solver.lower[i]=max(solver.lower[i],limit['lower']);solver.upper[i]=min(solver.upper[i],limit['upper'])
            feedback=Feedback();feedback.q=np.deg2rad([0,-100.74,0,125.83,0,0,97.0])
            feedback.flags=[0]*7;feedback.status=6;sdk=SDK()
            cfg={'can_interface':'test_'+side,'usb_adapter_serial':'fake_'+side,
                 'firmware':'1.22','home_on_start':True,'speed_percent':1}
            bridge=DualHardwareBridge(cfg,solver,allow_motion=True,feedback=feedback,
                sdk_factory=lambda sdk=sdk:sdk,side=side,pair_guard=guard)
            bridge.identity_issue=lambda:None
            def move(q,side=side,f=feedback,s=solver):
                q=np.array(q)
                self.assertTrue(np.all(q>=s.lower));self.assertTrue(np.all(q<=s.upper))
                self.moves.append((side,q.copy()));f.q=q
            def enable(f=feedback,**kwargs):f.flags=[0x40]*7;f.status=0;return True
            sdk.move_j=move;sdk.enable=enable
            bridges[side]=bridge;motors[side]=sdk
            plans[side]=make_plan(solver,feedback.q)
        return station,bridges,motors,plans

    def test_sequential_recovery_preserves_pair_checks_and_finishes_in_hold(self):
        station,bridges,motors,plans=self.make_pair()
        validate_sequence(station,bridges,plans)
        self.assertEqual(self.moves,[])
        right=run_recovery(bridges['right'],plans['right'])
        self.assertTrue(self.moves)
        self.assertTrue(all(side=='right' for side,_ in self.moves))
        self.assertEqual(motors['left'].calls,[])
        self.assertTrue(right['drives_enabled']);self.assertFalse(right['armed'])
        self.assertEqual(right['start_blockers'],[])
        left=run_recovery(bridges['left'],plans['left'])
        self.assertTrue(left['drives_enabled']);self.assertFalse(left['armed'])
        self.assertEqual(left['start_blockers'],[])
        self.assertNotIn(('stop',),motors['left'].calls)
        self.assertNotIn(('stop',),motors['right'].calls)
        for bridge in bridges.values():bridge.close()

    def test_spacing_is_delegated_to_external_guard(self):
        station,bridges,motors,plans=self.make_pair(spacing=.21)
        validate_sequence(station,bridges,plans)
        for motor in motors.values():self.assertEqual(motor.calls,[])



if __name__=='__main__':unittest.main()
