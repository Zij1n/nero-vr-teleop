"""Real-arm gateway: receive-only startup, exclusive arming, feedback-seeded IK."""
import asyncio
import json
import time
import uuid

import numpy as np
from aiohttp import web

from .service import MotionService
from .solver import JointTrajectory, SOLVER_VERSION, pose_matrix
from .homing import validate_zero_path
from .reset_pose import ResetPose
from .gripper import GripperOpening
from .diagnostics import ControlTiming
from .timing import PeriodicDeadline


class RealMotionService(MotionService):
    def __init__(self, solver, hardware):
        super().__init__(solver)
        self.hardware = hardware

    async def websocket(self, request):
        origin = request.headers.get('Origin')
        if origin and origin != f'{request.scheme}://{request.host}':
            raise web.HTTPForbidden(text='Real control requires the same origin')
        ws = web.WebSocketResponse(max_msg_size=8192, heartbeat=10)
        await ws.prepare(request)
        owner = uuid.uuid4().hex
        h = self.hardware
        control_hz = self.hardware.config.get('control_hz', 90)
        ik_hz = self.hardware.config.get('ik_hz', 30)
        if not np.isfinite(ik_hz) or not 1 <= ik_hz <= min(control_hz,120):
            raise ValueError('IK rate must be finite, positive, and no greater than control rate or 120 Hz')
        solve_schedule = PeriodicDeadline(ik_hz)
        trajectory = JointTrajectory(self.solver, rate_hz=control_hz)
        trajectory.reset(h.planning_pose(h.feedback.snapshot()['q']))
        goal = trajectory.q.copy()
        goal_ready = False
        target_sequence = -1
        last_solve_sequence = -1
        last_command_error = None
        target = self.solver.fk(goal)
        epoch, sequence = 0, -1
        latest = time.monotonic()
        active = False
        homing = False
        home_deadline = 0.0
        armed_before = False
        status = 'Real arm receive-only'
        solve_ms = 0.0
        ik_failure = None
        solving = None
        last_state_sent = 0.0
        previous_iteration = {}
        # Serialize ownership, hold/reset and command work. A command queued
        # in a worker must finish before a newer hold is acknowledged.
        control_lock = asyncio.Lock()
        reset_move = ResetPose(h)
        grip_open = GripperOpening(h)
        measurements = ControlTiming()
        last_timing_log = 0.
        reset_planning = None
        reset_planning_serial = None
        next_reset_plan_time = 0.

        async def receive():
            nonlocal epoch, sequence, latest, active, goal, target, status, armed_before, homing, home_deadline, goal_ready, target_sequence
            async for msg in ws:
                if msg.type != web.WSMsgType.TEXT:
                    continue
                async with control_lock:
                    kind = None
                    try:
                        data = json.loads(msg.data)
                        e, seq = int(data['epoch']), int(data['seq'])
                        if e < epoch or (e == epoch and seq <= sequence):
                            continue
                        kind = data['type']
                        if kind not in ('target', 'hold', 'reset', 'gripper', 'arm', 'disarm', 'heartbeat', 'clear_estop', 'reset_pose', 'open_gripper', 'display_recenter'):
                            raise ValueError('Unknown real-arm message')
                        desired = pose_matrix(data['position'], data['quaternion']) if kind == 'target' else None
                        h.diagnostics.client_input(owner, data)
                        epoch, sequence, latest = e, seq, time.monotonic()
                        if kind in ('arm','reset_pose','reset','hold','disarm','display_recenter'):measurements.reset()
                        if kind == 'open_gripper':
                            if not reset_move.active and not homing:
                                await asyncio.to_thread(h.hold,owner,reason='Opening gripper',source='gripper_open')
                            grip_open.request(owner)
                            active = False
                            status = 'Opening gripper after reset' if reset_move.active else 'Opening gripper fully'
                        elif kind == 'reset_pose':
                            await asyncio.to_thread(reset_move.request, owner)
                            active, homing = False, False
                            status = 'Waiting to return to saved reset pose'
                        elif kind == 'display_recenter':
                            continuing=reset_move.active or homing or grip_open.requested
                            reason=str(data.get('reason','Display recentered'))[:240]
                            h.diagnostics.emit('display_recentered',source='client_display',reason=reason,
                                reset_continues=reset_move.active or homing,
                                gripper_open_continues=grip_open.requested,reset_phase=reset_move.phase)
                            if continuing:
                                status=('Display recentered; reset continues' if reset_move.active or homing
                                        else 'Display recentered; gripper opening continues')
                            else:
                                status='Display recentered; controller following unchanged'
                        elif kind == 'clear_estop':
                            grip_open.cancel()
                            reset_move.cancel()
                            await asyncio.to_thread(h.clear_estop,
                                arm_supported=data.get('arm_supported'), area_clear=data.get('area_clear'))
                            active, homing, armed_before = False, False, False
                            q = h.feedback.snapshot()['q']
                            trajectory.reset(h.planning_pose(q))
                            goal, target = trajectory.q.copy(), self.solver.fk(trajectory.q)
                            status = 'E-stop cleared — press Start to use the current pose'
                        elif kind == 'arm':
                            goal_ready = False
                            grip_open.cancel()
                            if reset_move.active: raise RuntimeError('Wait for the saved-pose reset to finish')
                            if h.config.get('home_on_start', False):
                                await asyncio.to_thread(validate_zero_path, self.solver, h.feedback.snapshot()['q'])
                            q = await asyncio.to_thread(h.arm, owner)
                            trajectory.reset(h.planning_pose(q))
                            goal, target = trajectory.q.copy(), self.solver.fk(trajectory.q)
                            armed_before, active = True, False
                            latest = time.monotonic()
                            if h.config.get('home_on_start', False):
                                duration = await asyncio.to_thread(validate_zero_path, self.solver, q)
                                homing = True
                                home_deadline = time.monotonic()+duration+5
                                goal = np.zeros(7)
                                target = self.solver.fk(goal)
                                status = 'Moving real arm to zero — controller motion paused'
                            else:
                                status = 'Real arm armed — release grip before moving'
                        elif kind == 'disarm':
                            grip_open.cancel()
                            reset_move.cancel()
                            await asyncio.to_thread(h.stop, owner, reason=str(data.get('reason', 'Operator disarmed'))[:240],
                                                    source='client_disarm')
                            active, armed_before, homing = False, False, False
                            status = 'Real arm disarmed'
                        elif kind in ('reset', 'hold'):
                            goal_ready = False
                            grip_open.cancel()
                            reset_move.cancel()
                            await asyncio.to_thread(h.hold, owner, reason=str(data.get('reason', kind))[:240],
                                                    source='client_hold')
                            q = h.feedback.snapshot()['q']
                            trajectory.reset(h.planning_pose(q))
                            goal, target, active = trajectory.q.copy(), self.solver.fk(trajectory.q), False
                            homing = False
                            status = 'Holding real measured pose'
                        elif kind == 'gripper':
                            if reset_move.active or grip_open.requested: continue
                            await asyncio.to_thread(h.request_gripper, owner, data['closure'])
                            status = 'Controlling physical gripper'
                        elif kind == 'target':
                            if homing or reset_move.active or grip_open.requested:
                                continue
                            if h.owner != owner:
                                status = 'Real arm disarmed — '+('; '.join(h.blockers()) or 'arm control first')
                                continue
                            if h.gripper.enabled and 'closure' in data:
                                await asyncio.to_thread(h.request_gripper, owner, data['closure'])
                            if not active:
                                measurements.reset()
                                goal_ready = False
                                solve_schedule.reset()
                            measurements.targets.append(time.monotonic())
                            target, active = desired, True
                            target_sequence = seq
                    except (KeyError, ValueError, TypeError, RuntimeError, json.JSONDecodeError) as error:
                        if kind == 'arm' and h.owner == owner:
                            await asyncio.to_thread(h.stop, owner, reason=str(error), source='client_message_error')
                            active, goal_ready = False, False
                        status = str(error)
                        await ws.send_json({'type': 'error', 'message': str(error)})

        receiver = asyncio.create_task(receive())
        def reset_client_valid():
            transport=request.transport
            return (reset_move.active and not ws.closed and not receiver.done() and
                    transport is not None and not transport.is_closing() and
                    time.monotonic()-latest<=.5)
        next_tick = time.monotonic()
        last_tick = next_tick
        try:
            while not ws.closed and not receiver.done():
                async with control_lock:
                    now = time.monotonic()
                    loop_gap = now-last_tick
                    last_tick = now
                    if armed_before and h.owner != owner:
                        epoch += 1
                        active, armed_before, homing = False, False, False
                        cause = h.last_stop['reason'] if h.last_stop else '; '.join(h.blockers()) or 're-arm required'
                        status = 'Real arm stopped — '+cause
                    if loop_gap > .15:
                        h.diagnostics.emit('control_timing_overrun', source='service_timing',
                            reason='Control loop delayed; retaining the last commanded target',
                            context={'loop_gap_s':loop_gap})
                    if solving is not None and solving.done():
                        try:
                            result_epoch, result = solving.result()
                        except Exception as error:
                            result_epoch, result = None, {}
                            status = 'IK unavailable: '+str(error)
                            h.diagnostics.emit('ik_failed',source='IK',reason=status)
                        solving = None
                        if active and result_epoch == epoch:
                            candidate = np.asarray(result.get('q', []), dtype=float)
                            valid = (candidate.shape == (7,) and np.all(np.isfinite(candidate)) and
                                     np.all(candidate >= self.solver.lower-1e-7) and
                                     np.all(candidate <= self.solver.upper+1e-7))
                            if valid and result.get('status') != 'no feasible pose':
                                goal, goal_ready = candidate, True
                                ik_failure = None
                                status = ('Following real arm' if result['status']=='tracking'
                                          else 'Following closest reachable pose')
                                solve_ms = result['solve_ms']
                                measurements.solves.append(solve_ms)
                                measurements.solve_stamps.append(time.monotonic())
                            else:
                                ik_failure = {'reason':'No valid joint target for this controller pose',
                                              'solver_status':result.get('status')}
                                status = 'Waiting for a reachable controller pose'
                                h.diagnostics.emit('ik_rejected', source='IK', reason=status,
                                    context={**ik_failure,'requested_target_matrix':result.get('requested_target_matrix')})
                    if reset_planning is not None and reset_planning.done() and not reset_move.active:
                        if not reset_planning.cancelled():reset_planning.exception()
                        reset_planning=None
                    if reset_move.active:
                        try:
                            if not reset_move.started:
                                if reset_planning is not None and reset_planning.done():
                                    finished=reset_planning
                                    reset_planning=None
                                    if reset_planning_serial!=reset_move.serial:
                                        if not finished.cancelled():finished.exception()
                                    elif finished.result():
                                        if not reset_client_valid():
                                            raise RuntimeError('Reset control connection lost before arming')
                                        await asyncio.to_thread(reset_move.activate,owner,reset_client_valid)
                                        armed_before = True
                                        latest = last_tick = time.monotonic()
                                        status = 'Returning slowly to saved reset pose'
                                    else:
                                        next_reset_plan_time=time.monotonic()+.1
                                        status="Waiting for the other arm's reset"
                                elif reset_planning is None and now>=next_reset_plan_time:
                                    reset_planning_serial=reset_move.serial
                                    reset_planning=asyncio.create_task(asyncio.to_thread(
                                        reset_move.prepare,owner,reset_planning_serial))
                                    status='Checking reset path'
                            elif await asyncio.to_thread(reset_move.tick,owner):
                                armed_before = h.owner == owner
                                trajectory.reset(h.planning_pose(h.feedback.snapshot()['q']))
                                goal, target = trajectory.q.copy(), self.solver.fk(trajectory.q)
                                status = ('At reset pose; teleop on — release then squeeze grip'
                                          if armed_before else 'At reset pose; teleop off')
                        except (RuntimeError,ValueError) as error:
                            reset_move.cancel()
                            await asyncio.to_thread(h.hold,owner,reason=str(error),source='reset_pose')
                            active, armed_before = False, False
                            epoch += 1
                            status = str(error)
                    elif homing:
                        try:
                            if now > home_deadline:
                                raise RuntimeError('Zeroing timed out before all joints reached zero')
                            if trajectory.tick(goal, recover_limits=True) != 'tracking':
                                raise RuntimeError('Zeroing stopped at a joint limit')
                            await asyncio.to_thread(h.command, owner, trajectory.q)
                            actual = h.feedback.snapshot()['q']
                            if np.max(abs(actual)) < .01 and np.max(abs(trajectory.q)) < 1e-4 and np.max(abs(trajectory.velocity)) < .005:
                                homing = False
                                ready = await asyncio.to_thread(h.finish_homing, owner)
                                armed_before = ready
                                status = 'Real and VR arm at zero — release then hold right grip' if ready else 'Real arm disarmed'
                        except RuntimeError as error:
                            await asyncio.to_thread(h.hold, owner, reason=str(error), source='homing',
                                                    context={'trajectory_q': trajectory.q, 'goal': goal})
                            active, armed_before, homing = False, False, False
                            epoch += 1
                            status = str(error)
                    elif active:
                        if solving is None and target_sequence > last_solve_sequence and solve_schedule.ready(now):
                            async def compute(e, t, q, g):
                                result=await asyncio.to_thread(self.solve, t, q, g, 0)
                                return e,{**result,'requested_target_matrix':t.tolist(),
                                          'seed_q':q.tolist(),'previous_goal_q':g.tolist()}
                            feedback_q = np.asarray(h.feedback.snapshot()['q'])
                            if feedback_q.shape == (7,) and np.all(np.isfinite(feedback_q)):
                                solving = asyncio.create_task(compute(epoch, target.copy(), feedback_q.copy(), goal.copy()))
                                solve_schedule.advance(now)
                                last_solve_sequence = target_sequence
                        if goal_ready:
                            try:
                                await asyncio.to_thread(h.command, owner, goal)
                                measurements.commands.append(time.monotonic())
                                last_command_error = None
                            except RuntimeError as error:
                                # Reject an unavailable/invalid command, never turn
                                # tracking errors into an E-stop or grip release.
                                status = str(error)
                                if status != last_command_error:
                                    h.diagnostics.emit('command_rejected', source='direct_tracking', reason=status)
                                last_command_error = status
                    else:
                        trajectory.reset(h.planning_pose(h.feedback.snapshot()['q']))
                    if grip_open.requested and not reset_move.active and not homing:
                        try:
                            was_started=grip_open.started
                            completed=await asyncio.to_thread(grip_open.step)
                            if not was_started:latest=last_tick=time.monotonic()
                            if completed:status='Gripper fully open — release grip before following'
                        except RuntimeError as error:
                            grip_open.cancel()
                            h.gripper.error=str(error)
                            h.diagnostics.emit('gripper_open_failed',source='gripper',reason=str(error))
                            status=str(error)
                    if h.owner == owner and h.gripper.requested is not None and not grip_open.requested:
                        await asyncio.to_thread(h.step_gripper, owner)
                    # UI telemetry need not run at the 90 Hz actuator rate. Keep
                    # repeated USB identity reads and WebSocket writes off most ticks.
                    state_started = time.monotonic()
                    if state_started-last_state_sent >= 1/30:
                        hardware = await asyncio.to_thread(h.snapshot)
                        hardware['control_hz'] = control_hz
                        hardware['ik_hz'] = ik_hz
                        hardware['reset_pose_blockers'] = reset_move.blockers()
                        hardware['returning_to_reset'] = reset_move.active
                        hardware['reset_phase'] = reset_move.phase
                        hardware['reset_plan_duration_s'] = reset_move.planned_duration_s
                        hardware['opening_gripper'] = grip_open.requested
                        hardware['owned_by_this_client'] = h.owner == owner
                        actual_q = np.array(hardware['q'])
                        pe, re = self.solver.errors(actual_q, target)
                        metrics=measurements.snapshot(time.monotonic())
                        metrics.update(tcp_lag_mm=pe*1000,orientation_lag_deg=float(np.degrees(re)))
                        if active and h.owner==owner and len(measurements.commands)>1 and time.monotonic()-last_timing_log>=2:
                            h.diagnostics.emit('control_summary',source='timing',metrics=metrics)
                            last_timing_log=time.monotonic()
                        measured_closure = hardware['gripper']['closure']
                        await ws.send_json({'type': 'state', 'epoch': epoch, 'seq': sequence,
                            'solver': SOLVER_VERSION, 'mode': 'real', 'hardware': hardware,
                            'homing': homing, 'returning_to_reset':reset_move.active,'opening_gripper':grip_open.requested,
                            'q': actual_q.tolist(), 'velocity':None if active else trajectory.velocity.tolist(),
                            'acceleration':None if active else trajectory.acceleration.tolist(),
                            'tracking_mode':'direct',
                            'closure':0 if measured_closure is None else measured_closure,
                            'active': active, 'status': status, 'solve_ms': solve_ms,'control_metrics':metrics,
                            'ik_failure':ik_failure,
                            'position_error': pe, 'angle_error': re})
                        last_state_sent = time.monotonic()
                    previous_iteration = {'work_s':time.monotonic()-now,
                        'state_publish_s':time.monotonic()-state_started, 'solve_ms':solve_ms}
                # Skip missed deadlines instead of accumulating schedule debt.
                # Only an actual gap between iterations is a control-loop stall.
                interval = trajectory.DT if active or homing or reset_move.active or grip_open.requested else 1/30
                next_tick = max(next_tick+interval, time.monotonic())
                await asyncio.sleep(max(.001, next_tick-time.monotonic()))
        finally:
            receiver.cancel()
            reset_move.cancel()
            grip_open.cancel()
            if reset_planning is not None:
                reset_planning.add_done_callback(lambda task:task.exception() if not task.cancelled() else None)
            await asyncio.to_thread(h.release_owner, owner, reason='Client WebSocket disconnected')
            if solving is not None:
                solving.add_done_callback(lambda task: task.exception() if not task.cancelled() else None)
            await ws.close()
        return ws
