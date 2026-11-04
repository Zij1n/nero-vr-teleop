"""Bounded pre-stop history and asynchronous, rotating JSONL event logging."""
from collections import deque
from datetime import datetime, timezone
import json
import logging
from logging.handlers import RotatingFileHandler
import math
from pathlib import Path
import queue
import threading
import time
import uuid


class ControlTiming:
    """Rolling command/target cadence and IK timing, independent of hardware."""
    def __init__(self): self.reset()

    def reset(self):
        self.commands=deque(maxlen=512)
        self.targets=deque(maxlen=512)
        self.solves=deque(maxlen=128)
        self.solve_stamps=deque(maxlen=128)

    @staticmethod
    def _rate(samples):
        return (len(samples)-1)/(samples[-1]-samples[0]) if len(samples)>1 and samples[-1]>samples[0] else 0.

    @staticmethod
    def _p95(values):
        values=sorted(values)
        return values[max(0,math.ceil(len(values)*.95)-1)] if values else 0.

    def snapshot(self, now):
        commands=list(self.commands)
        gaps=[1000*(b-a) for a,b in zip(commands,commands[1:])]
        return {'command_hz':self._rate(commands),'target_hz':self._rate(self.targets),
            'ik_result_hz':self._rate(self.solve_stamps),
            'command_gap_p95_ms':self._p95(gaps),'command_gap_max_ms':max(gaps,default=0.),
            'ik_p95_ms':self._p95(self.solves),'command_age_ms':None if not commands else 1000*(now-commands[-1])}


def json_value(value):
    """Strict JSON, including invalid target values recorded during rejection."""
    if hasattr(value, 'tolist'):
        return json_value(value.tolist())
    if isinstance(value, dict):
        return {str(k): json_value(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_value(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    return value


class StopDiagnostics:
    def __init__(self, path=None):
        self.path = None if path is None else Path(path)
        self.run_id = uuid.uuid4().hex
        self.feedback = deque(maxlen=250)  # five seconds at watchdog frequency
        self.inputs = deque(maxlen=300)
        self.events = deque(maxlen=16)
        self.lock = threading.Lock()
        self.pending = queue.Queue(maxsize=64)
        self.thread = None
        self.error = None

    def start(self):
        if self.path is None or self.thread is not None:
            return
        self.thread = threading.Thread(target=self._write, daemon=True, name='nero-stop-log')
        self.thread.start()

    def sample(self, state):
        with self.lock:
            self.feedback.append({'monotonic_s': time.monotonic(), **json_value(state)})

    def client_input(self, owner, data):
        # Heartbeat timing is recorded explicitly by the service on timeout.
        if data.get('type') == 'heartbeat':
            return
        entry = {k: data[k] for k in ('type', 'epoch', 'seq', 'reason', 'position', 'quaternion', 'closure') if k in data}
        entry.update(owner=owner, monotonic_s=time.monotonic())
        with self.lock:
            self.inputs.append(json_value(entry))

    def emit(self, event, *, include_history=False, **details):
        record = {'id': uuid.uuid4().hex, 'run_id': self.run_id,
                  'timestamp': datetime.now(timezone.utc).isoformat(),
                  'monotonic_s': time.monotonic(), 'event': event,
                  **json_value(details)}
        with self.lock:
            self.events.append(record)
            if include_history:
                record = {**record, 'feedback_history': list(self.feedback),
                          'input_history': list(self.inputs)}
        if self.path is not None:
            try:
                self.pending.put_nowait(record)
            except queue.Full:
                self.error = 'Stop log queue full: an event could not be persisted'
        return {k: record[k] for k in ('id', 'timestamp', 'monotonic_s', 'event', 'reason', 'source') if k in record}

    def _write(self):
        handler = None
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            handler = RotatingFileHandler(self.path, maxBytes=10*1024*1024, backupCount=3, encoding='utf-8')
            handler.setFormatter(logging.Formatter('%(message)s'))
            # logging.Handler normally swallows emit errors; expose them in health.
            def handle_error(record):
                self.error = 'Could not write stop log; check disk space and permissions'
            handler.handleError = handle_error
            while True:
                record = self.pending.get()
                try:
                    if record is None:
                        break
                    message = json.dumps(record, allow_nan=False, separators=(',', ':'))
                    handler.emit(logging.LogRecord('nero.stops', logging.INFO, '', 0, message, (), None))
                except Exception as error:
                    self.error = f'Stop logging failed: {error}'
                finally:
                    self.pending.task_done()
        except Exception as error:
            self.error = f'Stop log unavailable: {error}'
        finally:
            if handler is not None:
                handler.close()

    def close(self):
        if self.thread is not None and self.thread.is_alive():
            try:
                self.pending.put(None, timeout=.1)
            except queue.Full:
                self.error = 'Stop log could not drain during shutdown'
            self.thread.join(timeout=2)
