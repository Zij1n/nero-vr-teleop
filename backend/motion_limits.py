"""Validated motion profiles shared by planning and command validation."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class MotionProfile:
    velocity: float
    acceleration: float | None
    jerk: float | None
    speed_percent: int
    joint_velocities: tuple[float, ...] | None = None

    @property
    def velocity_limits(self):
        return self.joint_velocities or (self.velocity,)*7

    def configure(self, trajectory):
        trajectory.input.max_velocity=list(self.velocity_limits)
        trajectory.input.max_acceleration=[math.inf if self.acceleration is None else self.acceleration]*7
        trajectory.input.max_jerk=[math.inf if self.jerk is None else self.jerk]*7


def motion_profile(config, name):
    defaults={'teleop_motion':(.25,.5,2.),'reset_motion':(.025,.05,.2)}
    if name not in defaults:raise ValueError('Unknown motion profile')
    raw=config.get(name,{})
    if not isinstance(raw,dict):raise ValueError('Motion profile must be an object')
    maximum=float(config.get('speed_percent',10))
    speed=float(raw.get('speed_percent',maximum if name=='teleop_motion' else 1))
    if not math.isfinite(maximum) or not 0<maximum<=100 or not math.isfinite(speed) or not 0<speed<=maximum:
        raise ValueError('Motion profile firmware speed exceeds the configured bound')
    if not maximum.is_integer() or not speed.is_integer():
        raise ValueError('Firmware speed percentages must be integers')
    velocities=[float(b['velocity']) for b in config.get('queried_joint_limits',[]) if 'velocity' in b]
    if velocities:
        if any(not math.isfinite(v) or v<=0 for v in velocities):
            raise ValueError('Invalid queried firmware velocity limit')
    joint_velocities=None
    if raw.get('max_velocity_rad_s',defaults[name][0]) is None:
        if name!='teleop_motion' or len(velocities)!=7:
            raise ValueError('Firmware velocity mode requires all seven queried joint limits and teleop_motion')
        # No extra teleop speed cap: use each joint's firmware speed budget.
        joint_velocities=tuple(v*speed/100 for v in velocities)
    values=[]
    for index,(key,default,ceiling) in enumerate(zip(
            ('max_velocity_rad_s','max_acceleration_rad_s2','max_jerk_rad_s3'),
            defaults[name],(.9,3.,20.))):
        if index in (1,2) and raw.get(key,default) is None:
            if name!='teleop_motion':
                raise ValueError('Only teleop_motion can disable software acceleration or jerk caps')
            values.append(None)
            continue
        value=max(joint_velocities) if index==0 and joint_velocities else float(raw.get(key,default))
        if not math.isfinite(value) or value<=0 or (value>ceiling and not (index==0 and joint_velocities)):
            raise ValueError(f'{name}.{key} must be finite, positive and at most {ceiling}')
        values.append(value)
    if velocities and joint_velocities is None:
        # Leave headroom between the planned rate and the firmware speed cap.
        if values[0]>min(velocities)*speed/100*.85+1e-9:
            raise ValueError('Planned velocity exceeds the firmware speed budget')
    return MotionProfile(*values,int(speed),joint_velocities)
