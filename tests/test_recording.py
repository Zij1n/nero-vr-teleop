"""Recorder lifecycle, real video alignment, and stale feedback, without CAN."""
import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

import cv2
import numpy as np

from backend.recording import Recorder, STATE_NAMES, robot_sample


class Feedback:
    age = 0
    def snapshot(self):
        return {'q': np.arange(7)*.1, 'joint_age': np.full(7, self.age)}


def bridges():
    def arm():
        gripper = SimpleNamespace(last_width=.025, open_width=.1, closed_width=0.,
            status=lambda s: {'closure': .5, 'feedback_age_s': 0.})
        return SimpleNamespace(mutex=threading.RLock(), feedback=Feedback(), gripper=gripper,
            last_command=np.arange(7)*.2, last_command_time=12., owner='operator')
    return {side: arm() for side in ('left', 'right')}


class Camera:
    def __init__(self, spec):
        self.spec, self.closed = spec, False
    def latest(self):
        image = np.zeros((48, 64, 3), dtype=np.uint8)
        image[:, :, 2] = 230  # BGR red, to check export preserves channel order.
        return image, {'host_monotonic_s': time.monotonic(), 'frame_number': 1}
    def close(self):
        self.closed = True


class RecordingTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.config = {'fps': 30, 'root': self.temp.name, 'cameras': [
            {'name': 'top', 'serial': 'fake', 'width': 64, 'height': 48}]}
        self.recorder = Recorder(bridges(), self.config, Camera)
        self.addCleanup(self.recorder.finish)

    def wait_frames(self, n):
        deadline = time.monotonic()+4
        while self.recorder.status()['frames'] < n:
            if self.recorder.status()['state'] == 'error':
                self.fail(str(self.recorder.status()))
            if time.monotonic() > deadline:
                self.fail('Recording timed out')
            time.sleep(.005)

    def test_measured_state_and_last_sent_action_are_distinct(self):
        row = robot_sample(bridges())
        self.assertEqual(len(row['action']), 16)
        self.assertEqual(len(STATE_NAMES), 16)
        self.assertAlmostEqual(row['observation.state'][6], .6)
        self.assertAlmostEqual(row['action'][6], 1.2)
        self.assertEqual(row['observation.state'][7], .5)
        self.assertAlmostEqual(row['action'][7], .75)

    def test_video_rows_and_timing_align(self):
        started = self.recorder.start('pick and place')
        self.wait_frames(31)
        status = self.recorder.finish()
        self.assertEqual(status['state'], 'saved')
        path = Path(started['path'])
        rows = [json.loads(line) for line in (path/'frames.jsonl').read_text().splitlines()]
        self.assertEqual(len(rows), status['frames'])
        self.assertAlmostEqual(rows[30]['timestamp'], 1.)
        self.assertAlmostEqual(rows[30]['elapsed_s']-rows[0]['elapsed_s'], 1., delta=.12)
        video = cv2.VideoCapture(str(path/'top.mp4'))
        decoded = 0
        while video.read()[0]:
            decoded += 1
        video.release()
        self.assertEqual(decoded, len(rows))
        self.assertTrue(json.loads((path/'manifest.json').read_text())['complete'])

    def test_discard_does_not_leak_into_next_episode(self):
        old = Path(self.recorder.start('discarded task')['path'])
        self.wait_frames(2)
        self.recorder.finish(discard=True)
        self.assertFalse(old.exists())
        new = Path(self.recorder.start('saved task')['path'])
        self.wait_frames(2)
        self.recorder.finish()
        self.assertNotEqual(old, new)
        rows = [json.loads(line) for line in (new/'frames.jsonl').read_text().splitlines()]
        self.assertEqual(rows[0]['frame_index'], 0)

    def test_stale_state_marks_episode_incomplete_without_commanding_hardware(self):
        self.recorder.bridges['left'].feedback.age = 1.
        path = Path(self.recorder.start('bad feedback')['path'])
        deadline = time.monotonic()+3
        while self.recorder.status()['state'] != 'error' and time.monotonic()<deadline:
            time.sleep(.01)
        self.recorder.finish()
        manifest = json.loads((path/'manifest.json').read_text())
        self.assertFalse(manifest['complete'])
        self.assertIn('stale joint', manifest['error'])

    def test_concurrent_start_is_rejected(self):
        self.recorder.start('first')
        with self.assertRaisesRegex(ValueError, 'already recording'):
            self.recorder.start('second')


if __name__ == '__main__':
    unittest.main()
