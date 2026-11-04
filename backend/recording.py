"""30 Hz capture independent of the control loop; export after collection.

Raw episodes are durable JSONL plus aligned RGB videos. Actual monotonic times,
camera frame numbers and missed deadlines are retained alongside the 30 Hz grid.
No robot commands are issued by this module.
"""
import asyncio
import json
import math
from pathlib import Path
import shutil
import threading
import time
import uuid

import numpy as np
from aiohttp import web

from .timing import PeriodicDeadline

ROOT = Path(__file__).resolve().parents[1]
STATE_NAMES = [name for side in ('left', 'right')
               for name in (*[f'{side}_joint_{i}' for i in range(1, 8)], f'{side}_gripper')]


def robot_sample(bridges):
    """Copy measured joints and last successfully sent setpoints, in radians/closure."""
    state, action, timing = [], [], {}
    for side in ('left', 'right'):
        h = bridges[side]
        # Never delay control waiting for the recorder: only the sampler waits.
        with h.mutex:
            s = h.feedback.snapshot()
            grip = h.gripper.status(s)
            q = np.asarray(s['q'], dtype=float)
            if q.shape != (7,) or not np.isfinite(q).all() or max(s['joint_age']) > .15:
                raise RuntimeError(f'{side}: missing or stale joint feedback')
            if grip['closure'] is None or grip['feedback_age_s'] > .2:
                raise RuntimeError(f'{side}: missing or stale gripper feedback')
            target = q if h.last_command is None else h.last_command.copy()
            # last_width is the successful SDK command, not an unsent trigger request.
            width = h.gripper.last_width
            closure = grip['closure'] if width is None else (
                (h.gripper.open_width-width)/(h.gripper.open_width-h.gripper.closed_width))
            state.extend([*q, grip['closure']])
            action.extend([*target, closure])
            timing[side] = {'joint_age_s': s['joint_age'].tolist(),
                            'gripper_age_s': grip['feedback_age_s'],
                            'command_monotonic_s': h.last_command_time,
                            'armed': h.owner is not None}
    if not np.isfinite(state).all() or not np.isfinite(action).all():
        raise RuntimeError('Non-finite recording sample')
    return {'observation.state': state, 'action': action, 'robot_timing': timing}


class RealSenseCamera:
    def __init__(self, spec):
        import pyrealsense2 as rs
        self.rs, self.spec = rs, spec
        self.pipeline = rs.pipeline()
        config = rs.config()
        config.enable_device(spec['serial'])
        config.enable_stream(rs.stream.color, spec['width'], spec['height'], rs.format.bgr8, 30)
        # Color-only + fixed exposure fits three D405s on this station's USB 2 hub.
        # Depth is optional for stations with enough USB bandwidth.
        if spec.get('depth', False):
            config.enable_stream(rs.stream.depth, spec['width'], spec['height'], rs.format.z16, 30)
        profile = self.pipeline.start(config)
        try:
            if 'exposure_us' in spec:
                sensor = profile.get_device().first_depth_sensor()
                sensor.set_option(rs.option.enable_auto_exposure, 0)
                sensor.set_option(rs.option.exposure, spec['exposure_us'])
                sensor.set_option(rs.option.gain, spec.get('gain', 64))
        except Exception:
            self.pipeline.stop()
            raise
        self.lock, self.stop_event = threading.Lock(), threading.Event()
        self.frame = None
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        while not self.stop_event.is_set():
            try:
                frames = self.pipeline.wait_for_frames(1000)
                color = frames.get_color_frame()
                if not color:
                    continue
                value = (np.asanyarray(color.get_data()).copy(), {
                    'frame_number': color.get_frame_number(),
                    'device_timestamp_ms': color.get_timestamp(),
                    'timestamp_domain': str(color.get_frame_timestamp_domain()),
                    'host_monotonic_s': time.monotonic()})
                with self.lock:
                    self.frame = value
            except RuntimeError:
                continue

    def latest(self):
        with self.lock:
            value = self.frame
        if value is None or time.monotonic()-value[1]['host_monotonic_s'] > .25:
            raise RuntimeError(f"Camera {self.spec['name']} has no fresh frame")
        return value

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=2)
        self.pipeline.stop()


class Recorder:
    def __init__(self, bridges, config=None, camera_factory=RealSenseCamera):
        self.bridges = bridges
        self.config = config if config is not None else json.loads((ROOT/'config/recording.json').read_text())
        if self.config.get('fps') != 30:
            raise ValueError('Teleop recording requires 30 fps')
        names = [s['name'] for s in self.config.get('cameras', [])]
        if len(set(names)) != len(names) or any(not n.replace('_', '').isalnum() for n in names):
            raise ValueError('Camera names must be unique alphanumeric/underscore identifiers')
        self.camera_factory = camera_factory
        self.lock = threading.RLock()
        self.lifecycle = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = None
        self.current = {'state': 'idle', 'fps': 30, 'frames': 0, 'missed_deadlines': 0}

    def status(self):
        with self.lock:
            return dict(self.current)

    def start(self, task):
        with self.lifecycle:
            return self._start(task)

    def _start(self, task):
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                raise ValueError('An episode is already recording')
            if not isinstance(task, str) or not task.strip() or len(task) > 1000:
                raise ValueError('Supply a nonempty task of at most 1000 characters')
            root = Path(self.config.get('root', 'recordings'))
            if not root.is_absolute():
                root = ROOT/root
            path = root/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8])
            path.mkdir(parents=True)
            self.stop_event.clear()
            self.current = {'state': 'starting', 'fps': 30, 'frames': 0,
                            'missed_deadlines': 0, 'path': str(path), 'task': task.strip()}
            self.thread = threading.Thread(target=self._record, args=(path, task.strip()), daemon=True)
            self.thread.start()
            return dict(self.current)

    def finish(self, discard=False):
        with self.lifecycle:
            return self._finish(discard)

    def _finish(self, discard=False):
        with self.lock:
            thread = self.thread
            self.stop_event.set()
        if thread is not None:
            thread.join(timeout=15)
            if thread.is_alive():
                raise RuntimeError('Recorder is still finishing; retry shortly')
        with self.lock:
            if discard and self.current.get('path'):
                shutil.rmtree(self.current['path'], ignore_errors=True)
                self.current['state'] = 'discarded'
            return dict(self.current)

    def _record(self, path, task):
        import cv2
        cameras, writers = {}, {}
        manifest = {'format': 'nero-teleop-v1', 'fps': 30, 'task': task,
                    'state_names': STATE_NAMES, 'cameras': self.config.get('cameras', []),
                    'gripper_convention': '0=open, 1=closed', 'joint_units': 'radians',
                    'created_unix_s': time.time(), 'complete': False}
        error = None
        try:
            for spec in manifest['cameras']:
                cameras[spec['name']] = self.camera_factory(spec)
            deadline = time.monotonic()+5
            for camera in cameras.values():
                while True:
                    try:
                        camera.latest()
                        break
                    except RuntimeError:
                        if time.monotonic() >= deadline or self.stop_event.wait(.05):
                            raise
            for name, camera in cameras.items():
                frame, _ = camera.latest()
                writer = cv2.VideoWriter(str(path/f'{name}.mp4'), cv2.VideoWriter_fourcc(*'mp4v'),
                                         30, (frame.shape[1], frame.shape[0]))
                writers[name] = writer
                if not writer.isOpened():
                    raise RuntimeError(f'Could not open video writer for {name}')
            started = time.monotonic()
            schedule = PeriodicDeadline(30)
            with (path/'frames.jsonl').open('w', buffering=1) as stream:
                while not self.stop_event.is_set():
                    now = time.monotonic()
                    if not schedule.ready(now):
                        self.stop_event.wait(schedule.deadline-now)
                        continue
                    missed = (0 if schedule.deadline is None else
                              max(0, math.floor((now-schedule.deadline)*30)))
                    schedule.advance(now)
                    row = robot_sample(self.bridges)
                    images = {name: camera.latest() for name, camera in cameras.items()}
                    with self.lock:
                        index = self.current['frames']
                    row.update(frame_index=index, timestamp=index/30, elapsed_s=now-started,
                               host_monotonic_s=now, host_unix_s=time.time(),
                               cameras={name: meta for name, (_, meta) in images.items()})
                    for name, (frame, _) in images.items():
                        writers[name].write(frame)
                    stream.write(json.dumps(row, allow_nan=False)+'\n')
                    with self.lock:
                        self.current.update(state='recording', frames=index+1,
                            missed_deadlines=self.current['missed_deadlines']+missed)
        except Exception as exc:
            error = f'{type(exc).__name__}: {exc}'
        finally:
            for writer in writers.values():
                writer.release()
            for camera in cameras.values():
                try:
                    camera.close()
                except Exception as exc:
                    error = error or f'Camera close failed: {exc}'
            with self.lock:
                self.current.update(state='error' if error else 'saved', error=error)
                manifest.update(self.current, complete=error is None)
                (path/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')


def attach_recording(app, bridges):
    recorder = Recorder(bridges)
    async def status(request):
        return web.json_response(recorder.status())
    async def control(request):
        origin = request.headers.get('Origin')
        if origin and origin != f'{request.scheme}://{request.host}':
            raise web.HTTPForbidden(text='Recording requires the same origin')
        try:
            data = await request.json()
            if data.get('action') == 'start':
                result = await asyncio.to_thread(recorder.start, data.get('task'))
            elif data.get('action') in ('save', 'discard'):
                result = await asyncio.to_thread(recorder.finish, data['action'] == 'discard')
            else:
                raise ValueError('Expected start, save or discard')
            return web.json_response(result)
        except (ValueError, RuntimeError) as exc:
            return web.json_response({'error': str(exc)}, status=409)
    async def cleanup(application):
        await asyncio.to_thread(recorder.finish)
    app.router.add_get('/recording', status)
    app.router.add_post('/recording', control)
    # Stop capturing before the hardware shuts down.
    app.on_cleanup.insert(0, cleanup)
    return recorder
