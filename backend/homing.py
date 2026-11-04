"""Validate the complete zeroing trajectory before physical execution."""
import numpy as np
from .solver import JointTrajectory


def validate_zero_path(solver, current, timeout_s=30, allow_limit_recovery=True, max_excess=.2):
    current = np.asarray(current, dtype=float)
    if current.shape != (7,) or not np.all(np.isfinite(current)):
        raise ValueError('Invalid measured starting pose')
    excess = np.maximum(solver.lower-current, 0) + np.maximum(current-solver.upper, 0)
    if np.any(excess > (max_excess if allow_limit_recovery else 0)):
        raise ValueError('Measured joint offset exceeds the permitted recovery envelope')
    trajectory = JointTrajectory(solver)
    trajectory.input.max_velocity = [.25]*7
    trajectory.input.max_acceleration = [.5]*7
    trajectory.input.max_jerk = [2.0]*7
    trajectory.reset(current)
    goal = np.zeros(7)
    if np.any(goal < solver.lower) or np.any(goal > solver.upper):
        raise ValueError('Zero pose is outside configured joint limits')
    for step in range(int(timeout_s/trajectory.DT)):
        status = trajectory.tick(goal, recover_limits=allow_limit_recovery)
        if status != 'tracking':
            raise ValueError('Zeroing path fails joint limits')
        if np.max(abs(trajectory.q)) < 1e-6 and np.max(abs(trajectory.velocity)) < 1e-6:
            return (step+1)*trajectory.DT
    raise ValueError('Zeroing path exceeds the allowed duration')
