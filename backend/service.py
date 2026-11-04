"""Per-browser simulation sessions with epoch-checked, latest-target control."""
import asyncio
import json
import threading
import time
from aiohttp import web
import numpy as np
from .solver import JointTrajectory, SOLVER_VERSION, pose_matrix


class MotionService:
    def __init__(self, solver):
        self.solver = solver
        self.solve_lock = threading.Lock()

    def solve(self, target, q, previous, closure):
        with self.solve_lock:
            return self.solver.solve(target, q, previous, closure)

    async def websocket(self, request):
        ws = web.WebSocketResponse(max_msg_size=8192, heartbeat=15)
        await ws.prepare(request)
        trajectory = JointTrajectory(self.solver)
        epoch, sequence, closure = 0, -1, 0.0
        active = False
        target = self.solver.fk(trajectory.q)
        goal = trajectory.q.copy()
        latest = time.monotonic()
        status, solve_ms = 'holding', 0.0
        solving = None

        async def receive():
            nonlocal epoch, sequence, closure, active, target, goal, latest, status
            async for msg in ws:
                if msg.type != web.WSMsgType.TEXT:
                    continue
                try:
                    data = json.loads(msg.data)
                    incoming_epoch, seq = int(data['epoch']), int(data['seq'])
                    if incoming_epoch < epoch or (incoming_epoch == epoch and seq <= sequence):
                        continue
                    kind = data['type']
                    if kind not in ('target', 'hold', 'reset', 'gripper'):
                        raise ValueError('Unknown motion message')
                    new_target = pose_matrix(data['position'], data['quaternion']) if kind == 'target' else None
                    new_closure = float(data.get('closure', closure))
                    if not np.isfinite(new_closure):
                        raise ValueError('Invalid gripper value')
                    epoch, sequence, latest = incoming_epoch, seq, time.monotonic()
                    closure = max(0.0, min(1.0, new_closure))
                    if kind in ('hold', 'reset'):
                        trajectory.reset(np.zeros(7) if kind == 'reset' else None)
                        goal = trajectory.q.copy()
                        target = self.solver.fk(trajectory.q)
                        active = False
                        status = 'zero pose' if kind == 'reset' else 'holding'
                    elif kind == 'target':
                        target = new_target
                        active = True
                except (KeyError, ValueError, TypeError, json.JSONDecodeError) as error:
                    await ws.send_json({'type': 'error', 'message': str(error)})

        receiver = asyncio.create_task(receive())
        next_tick, last_solve = time.monotonic(), 0.0
        try:
            while not ws.closed and not receiver.done():
                now = time.monotonic()
                if active and (now-latest > .25 or now-next_tick > .15):
                    active = False
                    trajectory.reset()
                    goal = trajectory.q.copy()
                    epoch += 1
                    status = 'input interrupted — release grip'
                if solving is not None and solving.done():
                    result_epoch, result = solving.result()
                    solving = None
                    if active and result_epoch == epoch:
                        goal = np.asarray(result['q'])
                        status, solve_ms = result['status'], result['solve_ms']
                if active:
                    if solving is None and now-last_solve >= 1/30:
                        async def compute(e, t, q, g, c):
                            return e, await asyncio.to_thread(self.solve, t, q, g, c)
                        solving = asyncio.create_task(compute(epoch, target.copy(), trajectory.q.copy(), goal.copy(), closure))
                        last_solve = now
                    trajectory_status = trajectory.tick(goal, closure)
                    if trajectory_status != 'tracking':
                        active, status = False, trajectory_status
                pe, re = self.solver.errors(trajectory.q, target)
                await ws.send_json({'type': 'state', 'epoch': epoch, 'seq': sequence,
                    'solver': SOLVER_VERSION, 'q': trajectory.q.tolist(),
                    'velocity': trajectory.velocity.tolist(), 'acceleration': trajectory.acceleration.tolist(),
                    'closure': closure, 'active': active, 'status': status,
                    'solve_ms': solve_ms, 'position_error': pe, 'angle_error': re})
                next_tick += trajectory.DT
                if now-next_tick > .15:
                    next_tick = now
                await asyncio.sleep(max(.001, next_tick-time.monotonic()))
        finally:
            receiver.cancel()
            if solving is not None:
                solving.add_done_callback(lambda task: task.exception() if not task.cancelled() else None)
            await ws.close()
        return ws
