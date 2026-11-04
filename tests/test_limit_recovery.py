"""Recovery preflight and fake-hardware execution; never opens CAN."""
import importlib.util
import json
from pathlib import Path
import unittest

import numpy as np
from test_hardware import make_bridge

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('limit_recovery', ROOT/'scripts/recover_joint_limits.py')
recovery = importlib.util.module_from_spec(spec)
spec.loader.exec_module(recovery)


class RecoveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.solver = recovery.NeroSolver()
        config = json.loads((ROOT/'config/nero_real.json').read_text())
        for i, limits in enumerate(config['queried_joint_limits']):
            cls.solver.lower[i] = max(cls.solver.lower[i], limits['lower'])
            cls.solver.upper[i] = min(cls.solver.upper[i], limits['upper'])

    def starting_pose(self):
        return np.deg2rad([-3.737, -100.815, -.518, 125.852, 2.236, -5.334, 97.094])

    def test_recovery_only_changes_outside_joints_and_keeps_margin(self):
        q = self.starting_pose()
        plan = recovery.make_plan(self.solver, q)
        goal = np.array(plan['q_goal'])
        self.assertEqual(plan['moving_joints'], [2, 4, 7])
        np.testing.assert_array_equal(goal[[0, 2, 4, 5]], q[[0, 2, 4, 5]])
        self.assertTrue(np.all(goal >= self.solver.lower))
        self.assertTrue(np.all(goal <= self.solver.upper))
        self.assertFalse(plan['clearance_checks_enabled'])
        self.assertLess(max(abs(goal-q)), .2)

    def test_excessive_offset_and_invalid_feedback_are_rejected(self):
        q = self.starting_pose(); q[6] = self.solver.upper[6]+.21
        with self.assertRaisesRegex(RuntimeError, 'recovery envelope'):
            recovery.make_plan(self.solver, q)
        q[6] = float('nan')
        with self.assertRaisesRegex(RuntimeError, 'Invalid measured'):
            recovery.make_plan(self.solver, q)

    def test_fake_recovery_sends_only_valid_targets_and_leaves_a_hold(self):
        b, f, sdk = make_bridge(self.solver)
        b.config.update(home_on_start=True, speed_percent=1)
        f.q = self.starting_pose(); f.flags = [0]*7; f.status = 6
        initial = f.q.copy(); moves = []
        def move(q):
            q = np.array(q)
            self.assertTrue(np.all(q >= self.solver.lower))
            self.assertTrue(np.all(q <= self.solver.upper))
            np.testing.assert_array_equal(q[[0, 2, 4, 5]], initial[[0, 2, 4, 5]])
            moves.append(q); f.q = q
        def enable(**kwargs):
            f.flags = [0x40]*7; f.status = 0; return True
        sdk.move_j = move; sdk.enable = enable
        plan = recovery.make_plan(self.solver, initial)
        state = recovery.run_recovery(b, plan)
        self.assertTrue(moves)
        self.assertFalse(state['armed'])
        self.assertEqual(state['start_blockers'], [])
        self.assertIsNone(state['last_stop'])
        self.assertNotIn(('stop',), sdk.calls)
        self.assertIn(('speed', 1), sdk.calls)
        self.assertEqual(b.diagnostics.events[-1]['source'], 'limit_recovery')

    def test_changed_pose_is_rejected_before_any_motion(self):
        b, f, sdk = make_bridge(self.solver)
        f.q = self.starting_pose()
        plan = recovery.make_plan(self.solver, f.q)
        f.q[4] += .02
        with self.assertRaisesRegex(RuntimeError, 'Arm moved since planning'):
            recovery.run_recovery(b, plan)
        self.assertFalse(any(call[0] == 'move' for call in sdk.calls))
