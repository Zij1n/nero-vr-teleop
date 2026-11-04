"""Test the diagnostic query loop without opening CAN or USB devices."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

spec=importlib.util.spec_from_file_location('can_soak',
    Path(__file__).resolve().parents[1]/'scripts/soak_can_transport.py')
soak=importlib.util.module_from_spec(spec);spec.loader.exec_module(soak)


class SoakTests(unittest.TestCase):
    def test_only_limit_queries_are_used_and_rate_is_bounded(self):
        now=[0.0]; joints=[]
        def query(joint,timeout):
            joints.append(joint);now[0]+=.001;return object()
        sdk=SimpleNamespace(get_joint_angle_vel_limits=query)
        feedback=SimpleNamespace(snapshot=lambda:{'joint_age':[0]*7,'status_age':0,'driver_age':[0]*7})
        with patch.object(soak.time,'monotonic',side_effect=lambda:now[0]), \
                patch.object(soak.time,'sleep',side_effect=lambda delay:now.__setitem__(0,now[0]+delay)):
            result=soak.query_loop(sdk,feedback,1,50)
        self.assertEqual(len(joints),50)
        self.assertEqual(joints[:8],[1,2,3,4,5,6,7,1])
        self.assertLessEqual(result['actual_queries_per_s'],50)

    def test_missing_reply_terminates_immediately(self):
        sdk=SimpleNamespace(get_joint_angle_vel_limits=lambda *args,**kwargs:None)
        feedback=SimpleNamespace(snapshot=lambda:None)
        with self.assertRaisesRegex(RuntimeError,'No CAN query reply'):
            soak.query_loop(sdk,feedback,10,50)

    def test_stale_feedback_terminates_without_more_queries(self):
        calls=[]
        sdk=SimpleNamespace(get_joint_angle_vel_limits=lambda *args,**kwargs:calls.append(args) or object())
        feedback=SimpleNamespace(snapshot=lambda:{'joint_age':[1]*7,'status_age':1,'driver_age':[1]*7})
        with self.assertRaisesRegex(RuntimeError,'Feedback became stale'):
            soak.query_loop(sdk,feedback,10,50)
        self.assertEqual(len(calls),1)

    def test_bursts_only_use_nonblocking_limit_queries_at_requested_rate(self):
        now=[0.0]; calls=[]
        def query(joint,timeout,min_interval):
            calls.append((joint,timeout,min_interval));return object()
        sdk=SimpleNamespace(get_joint_angle_vel_limits=query)
        feedback=SimpleNamespace(snapshot=lambda:{'joint_age':[0]*7,'status_age':0,'driver_age':[0]*7})
        with patch.object(soak.time,'monotonic',side_effect=lambda:now[0]), \
                patch.object(soak.time,'sleep',side_effect=lambda delay:now.__setitem__(0,now[0]+delay)):
            result=soak.burst_query_loop(sdk,feedback,1,50,4)
        self.assertEqual(len(calls),200)
        self.assertTrue(all(timeout==0 and interval==0 for _,timeout,interval in calls))
        self.assertEqual([joint for joint,_,_ in calls[:8]],[1,2,3,4,5,6,7,1])
        self.assertTrue(all(result['query_results_per_joint']))
        self.assertLessEqual(result['actual_requests_per_s'],200)

    def test_burst_rejects_missing_reply_from_one_joint_even_with_fresh_status(self):
        now=[0.0]
        sdk=SimpleNamespace(get_joint_angle_vel_limits=lambda joint,**kwargs:None if joint==4 else object())
        feedback=SimpleNamespace(snapshot=lambda:{'joint_age':[0]*7,'status_age':0,'driver_age':[0]*7})
        with patch.object(soak.time,'monotonic',side_effect=lambda:now[0]), \
                patch.object(soak.time,'sleep',side_effect=lambda delay:now.__setitem__(0,now[0]+delay)):
            with self.assertRaisesRegex(RuntimeError,'Joint-limit replies stopped'):
                soak.burst_query_loop(sdk,feedback,1,50,4)

    def test_burst_rejects_stale_arm_feedback_even_if_queries_succeed(self):
        sdk=SimpleNamespace(get_joint_angle_vel_limits=lambda *args,**kwargs:object())
        feedback=SimpleNamespace(snapshot=lambda:{'joint_age':[0]*7,'status_age':1,'driver_age':[0]*7})
        with self.assertRaisesRegex(RuntimeError,'Feedback became stale'):
            soak.burst_query_loop(sdk,feedback,1,50,4)
