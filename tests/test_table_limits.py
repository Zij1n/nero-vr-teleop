"""Regression coverage proving former software table gates are absent."""
import unittest
from unittest.mock import patch

import numpy as np

from backend.solver import JointTrajectory, NeroSolver
from test_hardware import make_bridge


class TableLimitsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.solver=NeroSolver()

    def test_exact_target_ignores_table_diagnostic(self):
        current=np.zeros(7)
        with patch.object(self.solver,'clearance',side_effect=AssertionError('clearance policy used')):
            result=self.solver.solve(self.solver.fk(current),current)
        self.assertEqual(result['status'],'tracking')

    def test_nonlinear_ik_has_no_table_constraint(self):
        current=np.array([0,-.3,.2,.4,0,.1,.2]);target=self.solver.fk(current);target[0,3]+=.01
        with patch.object(self.solver,'local_solve',return_value=None), \
                patch.object(self.solver,'clearance',side_effect=AssertionError('clearance policy used')):
            result=self.solver.solve(target,current)
        self.assertEqual(result['status'],'tracking')

    def test_previous_table_penetration_is_not_rejected(self):
        start=np.array([.253240728,.857834523,-.648174631,1.642156409,-.113197959,.641513948,1.504696033])
        goal=np.array([.252720247,.859828929,-.648210230,1.642520154,-.113056844,.643466393,1.504428339])
        self.assertLess(self.solver.clearance(goal),0)
        trajectory=JointTrajectory(self.solver);trajectory.reset(start)
        for _ in range(300):self.assertEqual(trajectory.tick(goal),'tracking')
        np.testing.assert_allclose(trajectory.q,goal,atol=1e-8)

    def test_direct_motor_command_does_not_query_clearance(self):
        bridge,feedback,sdk=make_bridge(self.solver)
        with patch.object(self.solver,'clearance',side_effect=AssertionError('clearance policy used')):
            bridge.arm('owner');target=feedback.q.copy();target[0]+=.3;bridge.command('owner',target)
        np.testing.assert_array_equal(sdk.calls[-1][1],target)
        self.assertNotIn(('stop',),sdk.calls)
