# NERO-specific control implementations

Inspected 2026-10-28 following the request to use an existing NERO implementation
instead of extending the browser's handwritten differential IK. The active Quest
viewer and its all-zero startup pose were not changed during this survey.

## 1. AgileX QuestArmTeleop — closest application match

- Source: https://github.com/agilexrobotics/QuestArmTeleop
- Inspected branch/revision: `ros2`, `145b80360cf2c5f2e63179086d0aab2cb563826c`.
- NERO entry point:
  `src/oculus_reader/launch/teleop_single_nero.launch.py`.
- NERO configuration:
  `src/oculus_reader/config/arm_ik_pose_node.nero.yaml`.
- Solver:
  `src/oculus_reader/scripts/arm_ik_pose_node.py`, class `ArmIK`.

The actual implementation uses Pinocchio for the URDF kinematics, CasADi for
symbolic pose residuals, and IPOPT for constrained nonlinear optimization.
Its objective includes position/orientation error, a neutral-posture penalty,
and a penalty on deviation from the previous joint solution. The previous result
warm-starts the next solve. URDF joint-position bounds are explicit constraints.
Initial joint state is zero. The NERO YAML supplies all seven output joint names.

This is the best starting point for replacing the current browser IK while
retaining the existing WebXR passthrough UI. The solver can run on the host, with
the browser sending controller targets and rendering returned joint states.
That adaptation is a proposed integration, not an upstream browser feature.

Important limits found in the code:

- The NERO YAML has `enable_collision_check: false`.
- A previous-solution penalty is not an explicit velocity, acceleration, or jerk
  bound; a trajectory stage is still needed for controlled motion.
- The upstream launch includes a real CAN arm driver with `auto_enable: true`.
  It must not be used unchanged for this virtual-only project.
- Its joint7-to-tool translation is `[0.1755, 0, -0.0235]` metres. Our preview's
  configured gripper-based TCP differs; coordinate and tool frames must be
  reconciled before comparing IK accuracy or wiring it into the viewer.

## 2. AgileX robotic_arm_kinematics — NERO analytical IK

- Source: https://github.com/agilexrobotics/robotic_arm_kinematics
- Inspected revision: `9452e0bce25ef709b49c69306907687007175936`.
- Code: `nero_ik/ik_solver.py`.
- Newer upstream implementation:
  https://github.com/vanstrong12138/robotic_arm_kinematics
- Inspected upstream revision: `a3c654d6484a599899d28d3b5bb50eff4ce9ab06`.

The AgileX Python implementation generates analytical candidates using an elbow
arm angle, searches that redundant angle, and scores candidates for continuity
and joint-limit behavior. Its continuous API carries previous solutions and
arm angle between calls. The newer upstream code implements a C++ solver with
Python bindings and explicit branch/feasible-angle handling. Published benchmark
figures were not independently reproduced here.

Local checks of the AgileX Python implementation:

1. FK at zero and two bent configurations agrees with the current URDF link7
   frame to about 10 micrometres translation and 1.5e-7 rotation-matrix norm.
   The translation difference corresponds to 0.27000 versus 0.27001 m geometry.
2. Default joint limits differ, including J6's upper bound. For IK checks, the
   link length and all joint limits were overridden with the current URDF values.
3. Exact-zero FK target from a zero seed: no IK solution returned in the tested
   call, despite the known valid zero configuration.
4. A near-zero bent target and a general bent target both returned solutions,
   with transform residuals below 3e-15.
5. Those two calls took about 0.31 seconds each using a 61-point arm-angle search
   on this machine's existing Python environment. This is not a performance
   estimate for the newer C++ implementation.
6. C++ configuration could not complete because Eigen3 is not installed locally.
   No C++ performance or correctness claim is made from that attempt.

This is a useful second candidate, particularly for explicit elbow control,
but zero-pose behavior and continuous-path branch changes need testing before
using it as the interactive controller.

## 3. AgileX MoveIt2 configuration — full planning baseline

- Source:
  https://github.com/agilexrobotics/agx_arm_ros/tree/ros2/src/agx_arm_moveit
- Guide:
  https://github.com/agilexrobotics/agx_arm_ros/blob/ros2/src/agx_arm_moveit/README_EN.md
- Virtual NERO demo documented by upstream:

```bash
ros2 launch agx_arm_moveit demo.launch.py arm_type:=nero effector_type:=agx_gripper
```

The package includes NERO and names zero as the arm's home state. This is the
appropriate upstream starting point if collision-aware, obstacle-avoiding path
planning is required. A stream of VR targets still needs a suitable servo or
replanning integration; launching a MoveIt demo alone does not implement VR
teleoperation. ROS2 is not installed in the current host environment.

## 4. Firmware Cartesian control — later hardware integration

- https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/nero_api.md
- https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/firmware_reference.md

The NERO SDK exposes Cartesian commands and firmware-dependent IK-result
feedback. These depend on the physical controller and are not a standalone
offline solver for the virtual arm. They should be evaluated when the NERO
hardware and firmware version are known.

## Recommendation

Use AgileX's NERO-specific QuestArmTeleop solver/configuration as the integration
baseline, with a host-side solver and the current passthrough renderer. Benchmark
it on zero-start motion, reversals, sustained orientation changes, joint-limit
approaches, and target loss before replacing the active solver. Compare the newer
analytical implementation on the same targets. Use the official MoveIt2 model
and planning scene if full obstacle-aware planning becomes part of the task.

## Implemented follow-up

The subsequent fix replaces the JavaScript DLS loop with a host-side NERO
CasADi 3.7.2 / IPOPT backend and Ruckig 0.12.2 online trajectory generation.
It uses the nonlinear objective structure reviewed in QuestArmTeleop; this is
an integration using the shared URDF metadata, not a claim that the full upstream
ROS application or its Pinocchio dependency is running. The current Quest
passthrough interface is preserved. See README.md and `backend/solver.py`.

The new solver explicitly handles idle zero without moving and tries bent
NERO seeds to escape zero when a new target requires it. Joint position bounds
and CAD-box table exclusion enter the optimization; velocity, acceleration, and
jerk are limited by Ruckig. This remains local IK and trajectory generation,
not MoveIt global obstacle planning or complete self-collision checking.
