import asyncio
import unittest
import numpy as np
from aiohttp.test_utils import TestClient, TestServer
from backend.solver import NeroSolver, JointTrajectory
from serve import create_app


class MotionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.solver = NeroSolver()

    def test_fk_matches_browser_model(self):
        q = [0, -.65, 0, -.8, 0, .1, 0]
        expected = [0.669992740012175, 0.021664530846224158, 0.4433407565799381]
        np.testing.assert_allclose(self.solver.fk(q)[:3, 3], expected, atol=1e-10)

    def test_fast_jacobian_matches_finite_difference_position_and_rotation(self):
        s=self.solver;q=np.array([.2,-.6,.3,1.2,.1,.2,.4]);eps=1e-6
        jac=np.asarray(s.twist_jacobian_fn(q))
        for i in range(7):
            a=q.copy();b=q.copy();a[i]+=eps;b[i]-=eps
            plus=s.fk(a);minus=s.fk(b)
            numerical=np.r_[(plus[:3,3]-minus[:3,3])/(2*eps),
                s.rotation_vector(plus[:3,:3]@minus[:3,:3].T)/(2*eps)]
            np.testing.assert_allclose(jac[:,i],numerical,atol=1e-7)

    def test_small_reachable_targets_use_checked_fast_corrections(self):
        s=self.solver;rng=np.random.default_rng(120)
        current=np.array([.2,-.6,.3,1.2,.1,.2,.4])
        for _ in range(20):
            target=s.fk(current+rng.uniform(-.015,.015,7))
            result=s.solve(target,current)
            self.assertEqual(result.get('method'),'local_jacobian')
            self.assertLess(result['position_error'],.001)
            self.assertLess(result['angle_error'],.008)
            q=np.array(result['q'])
            self.assertTrue(np.all(q>=s.lower));self.assertTrue(np.all(q<=s.upper))
            self.assertLessEqual(max(abs(q-current)),.3+1e-9)

    def test_zero_hold_and_singular_escape(self):
        s = self.solver
        zero = np.zeros(7)
        target = s.fk(zero)
        exact = s.solve(target, zero)
        np.testing.assert_array_equal(exact['q'], zero)
        target[2, 3] -= .08
        result = s.solve(target, zero)
        self.assertLess(result['position_error'], .001)
        self.assertLess(result['angle_error'], .005)
        tr = JointTrajectory(s)
        for _ in range(400):
            tr.tick(result['q'])
        self.assertLess(s.errors(tr.q, target)[0], .001)
        self.assertGreater(np.linalg.norm(tr.q), .1)

    def test_trajectory_reversal_limits(self):
        s = self.solver
        tr = JointTrajectory(s)
        previous_v = tr.velocity.copy()
        previous_a = tr.acceleration.copy()
        for i in range(900):
            goal = np.array([.4, -.5, .2, .7, -.2, .1, -.2]) * (1 if i < 400 else -.6)
            status = tr.tick(goal)
            self.assertEqual(status, 'tracking')
            self.assertLessEqual(np.max(abs(tr.velocity)), .9+1e-9)
            self.assertLessEqual(np.max(abs(tr.acceleration)), 3+1e-9)
            self.assertLessEqual(np.max(abs(tr.acceleration-previous_a))/tr.DT, 20+1e-7)
            self.assertLessEqual(np.max(abs(tr.velocity-previous_v))/tr.DT, 3+1e-7)
            self.assertTrue(np.all(tr.q >= s.lower-1e-7))
            self.assertTrue(np.all(tr.q <= s.upper+1e-7))
            previous_v, previous_a = tr.velocity.copy(), tr.acceleration.copy()
        tr.reset()
        np.testing.assert_array_equal(tr.velocity, np.zeros(7))

    def test_unreachable_target_stays_feasible(self):
        s = self.solver
        target = s.fk(np.zeros(7)); target[:3, 3] = [2, -1, -.3]
        result = s.solve(target, np.zeros(7))
        q = np.asarray(result['q'])
        self.assertTrue(np.all(q >= s.lower-1e-7))
        self.assertTrue(np.all(q <= s.upper+1e-7))
        self.assertNotEqual(result['status'], 'tracking')


class ProtocolTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.client = TestClient(TestServer(create_app()))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()

    async def test_stale_target_cannot_restart_after_hold(self):
        ws = await self.client.ws_connect('/ws')
        initial = await ws.receive_json()
        self.assertEqual(initial['q'], [0]*7)
        await ws.send_json({'type':'target','epoch':0,'seq':1,'position':[.1,0,.85], 'quaternion':[0,0,0,1]})
        await asyncio.sleep(.12)
        await ws.send_json({'type':'hold','epoch':1,'seq':2})
        await ws.send_json({'type':'target','epoch':0,'seq':999,'position':[.5,0,.6], 'quaternion':[0,0,0,1]})
        states=[]
        for _ in range(18):
            m=await ws.receive_json()
            if m['epoch']==1: states.append(m)
        self.assertGreater(len(states), 2)
        self.assertTrue(all(not m['active'] for m in states))
        np.testing.assert_allclose(states[0]['q'], states[-1]['q'], atol=0)
        await ws.close()

    async def test_missing_controller_packets_stop_motion(self):
        ws=await self.client.ws_connect('/ws')
        await ws.receive_json()
        await ws.send_json({'type':'target','epoch':0,'seq':1,'position':[.1,0,.85], 'quaternion':[0,0,0,1]})
        state=None
        for _ in range(60):
            state=await ws.receive_json()
            if state['epoch']>0: break
        self.assertGreater(state['epoch'], 0)
        self.assertFalse(state['active'])
        self.assertEqual(state['velocity'], [0]*7)
        await ws.close()
