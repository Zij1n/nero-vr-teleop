"""Direct-following configuration and explicitly requested reset profiles."""
import json
import math
import unittest
from dataclasses import asdict

import numpy as np

from backend.dual import load_station
from backend.motion_limits import motion_profile
from backend.solver import JointTrajectory, NeroSolver


class MotionProfileTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cls.solver=NeroSolver()

    def test_direct_station_has_no_software_tracking_profile(self):
        _,configs=load_station()
        for cfg in configs.values():
            profile=motion_profile(cfg,'teleop_motion')
            self.assertEqual(profile.speed_percent,100)
            self.assertIsNone(profile.acceleration)
            self.assertIsNone(profile.jerk)
            np.testing.assert_allclose(profile.velocity_limits,[b['velocity'] for b in cfg['queried_joint_limits']])
            self.assertEqual(cfg['control_hz'],60)
            self.assertEqual(cfg['ik_hz'],30)

    def test_unbounded_profile_serializes_as_valid_json(self):
        _,configs=load_station();profile=motion_profile(configs['left'],'teleop_motion')
        result=json.loads(json.dumps(asdict(profile),allow_nan=False))
        self.assertIsNone(result['acceleration']);self.assertIsNone(result['jerk'])

    def test_firmware_velocity_mode_requires_all_seven_valid_limits(self):
        _,configs=load_station();cfg=configs['left'];limits=cfg['queried_joint_limits']
        for invalid in ([],limits[:-1],limits+[limits[-1]],[{**b,'velocity':math.nan} for b in limits]):
            with self.subTest(limits=invalid),self.assertRaises(ValueError):
                motion_profile({**cfg,'queried_joint_limits':invalid},'teleop_motion')

    def test_unbounded_settings_are_not_used_for_reset(self):
        _,configs=load_station();cfg=configs['left']
        for key in ('max_acceleration_rad_s2','max_jerk_rad_s3'):
            with self.subTest(key=key),self.assertRaises(ValueError):
                motion_profile({**cfg,'reset_motion':{**cfg['reset_motion'],key:None}},'reset_motion')

    def test_explicit_reset_uses_its_own_velocity_acceleration_and_jerk(self):
        _,configs=load_station();cfg=configs['left'];profile=motion_profile(cfg,'reset_motion')
        self.assertEqual((profile.velocity,profile.acceleration,profile.jerk,profile.speed_percent),(.12,.3,1.5,5))
        trajectory=JointTrajectory(self.solver,rate_hz=60);profile.configure(trajectory)
        start=np.array([0,-.3,.2,.4,0,.1,.2]);goal=start.copy();goal[0]+=.2
        trajectory.reset(start)
        for _ in range(3000):
            previous=trajectory.acceleration.copy()
            self.assertEqual(trajectory.tick(goal),'tracking')
            self.assertLessEqual(max(abs(trajectory.velocity)),profile.velocity+1e-9)
            self.assertLessEqual(max(abs(trajectory.acceleration)),profile.acceleration+1e-9)
            self.assertLessEqual(max(abs(trajectory.acceleration-previous))/trajectory.DT,profile.jerk+1e-7)
            if max(abs(trajectory.q-goal))<1e-7 and max(abs(trajectory.velocity))<1e-6:break
        else:self.fail('Reset did not finish')
