import unittest
from backend.diagnostics import ControlTiming
from backend.timing import PeriodicDeadline


class ControlTimingTests(unittest.TestCase):
    def test_measures_delivered_frequency_and_stalls_not_configured_rate(self):
        timing=ControlTiming()
        timing.commands.extend([0,.01,.02,.05])
        timing.targets.extend([0,.02,.04])
        timing.solves.extend([2,3,9,4])
        s=timing.snapshot(.055)
        self.assertAlmostEqual(s['command_hz'],60)
        self.assertAlmostEqual(s['target_hz'],50)
        self.assertAlmostEqual(s['command_gap_max_ms'],30)
        self.assertAlmostEqual(s['command_age_ms'],5)
        self.assertEqual(s['ik_p95_ms'],9)
        timing.reset()
        self.assertEqual(timing.snapshot(1)['command_hz'],0)


class PeriodicDeadlineTests(unittest.TestCase):
    def test_30hz_does_not_lose_ticks_to_jitter_in_a_60hz_loop(self):
        schedule=PeriodicDeadline(30)
        starts=[]
        for frame in range(600):
            now=frame/60 + (.001 if frame%2 else 0)
            if schedule.ready(now):
                starts.append(now)
                schedule.advance(now)
        self.assertGreaterEqual(len(starts),299)
        self.assertLessEqual(len(starts),301)

    def test_late_start_preserves_phase_without_catchup_bursts(self):
        schedule=PeriodicDeadline(30)
        self.assertTrue(schedule.ready(0))
        schedule.advance(0)
        schedule.advance(.04)
        self.assertAlmostEqual(schedule.deadline,2/30)
        self.assertFalse(schedule.ready(.04))
        schedule.advance(.20)
        self.assertGreater(schedule.deadline,.20)
        self.assertLessEqual(schedule.deadline,.20+1/30+1e-9)
        self.assertFalse(schedule.ready(.20))

    def test_new_engagement_can_start_immediately(self):
        schedule=PeriodicDeadline(30)
        schedule.advance(1.)
        self.assertFalse(schedule.ready(1.001))
        schedule.reset()
        self.assertTrue(schedule.ready(1.001))

    def test_deadline_stays_in_the_future_at_large_clock_values(self):
        schedule=PeriodicDeadline(30)
        for tick in range(600):
            now=1900000+tick/60
            if schedule.ready(now):
                schedule.advance(now)
                self.assertGreater(schedule.deadline,now)

    def test_invalid_rate_is_rejected(self):
        for rate in (0,-1,float('nan'),float('inf')):
            with self.assertRaises(ValueError):PeriodicDeadline(rate)


if __name__=='__main__':unittest.main()
