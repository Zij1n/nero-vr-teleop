# NERO / Quest survey and implementation decisions

Surveyed 2026-10-28. The remote reference was read via SSH; it was not modified.

Follow-up research into actual NERO-specific control stacks, including AgileX's
QuestArmTeleop and analytical IK implementations, is recorded in
[NERO_CONTROL_SURVEY.md](NERO_CONTROL_SURVEY.md).

## Existing reference

`zijin@nuc1:/home/zijin/vr_teleop/VR_TELEOP_SETUP.md`, `station_vr.py`,
`karma/src/openpi_control/quest.py`, and the Quest client and teleoperator under
`karma/src/vr_teleop_kit/` describe a working YAM bimanual station. Its Karma
revision was `b4f06f6d645755e605b6c0aec7c10af3d2c911d6`.

Useful patterns: WebXR in Quest Browser, local-floor tracking, side-grip clutch,
analog trigger closure, relative controller-to-tool pose mapping, precision
mode, and USB ADB reverse for localhost access. That implementation is configured
for six-joint YAM arms and workstation-specific hardware. Its geometry, joint
solver, CAN configuration, camera serials, and physical calibration do not apply
to NERO. This implementation follows the interaction pattern with a separate
seven-joint model and browser-local solver. No external station process is started.

## Primary sources

- [AgileX NERO product](https://global.agilex.ai/products/nero): seven-DoF arm.
- [Official AgileX models](https://github.com/agilexrobotics/agx_arm_urdf): NERO
  URDF, flange and gripper Xacro, CAD meshes; MIT license. The pinned sources
  are included in web/assets/nero; browser metadata is generated from them.
- [Official Python SDK](https://github.com/agilexrobotics/pyAgxArm), especially
  [NERO API](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/nero_api.md)
  and [initial CAN guide](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/first_time_user_guide_can.md):
  candidate future physical-arm backend. No SDK is imported in this preview.
- [Official ROS driver](https://github.com/agilexrobotics/agx_arm_ros): alternative
  future ROS integration. A hardware bridge should be independent of the renderer.
- [Meta: Mixed Reality Support in Browser](https://developers.meta.com/vr/documentation/web/webxr-mixed-reality/):
  use `immersive-ar` and transparent rendering for passthrough. Plane detection
  and persistent anchors are optional extensions, not required here.
- [W3C WebXR Gamepads](https://www.w3.org/TR/webxr-gamepads-module-1/): tracked
  controller gamepads are accessed through XR input sources with `xr-standard`
  mapping. Grip poses come from `gripSpace` in the session reference space.
- [Three.js](https://threejs.org/docs/): local WebGL rendering, WebXR session
  integration and controls, pinned to 0.186.1.

## Choice and limits

WebXR gives an immediate desktop preview and Quest passthrough without Unity,
Android packaging, or a ROS installation. The initial prototype put IK in the
browser; the implemented follow-up uses a host CasADi/IPOPT solver and Ruckig
trajectories over a simulation-only WebSocket. Rendering and input remain in
the headset. Official model files and the renderer are served locally, with
no CDN required at run time. See NERO_CONTROL_SURVEY.md for the replacement.

Manual table-height/ray placement avoids depending on room scans and optional
plane-detection permissions before a headset is available. Initial forward
heading follows the viewer; the operator can adjust it before confirming.
Persistent anchoring, environment occlusion, CAD collisions, graspable objects,
and dynamic simulation remain future work. This preview does not validate
physical arm reach calibration, tool calibration, measured encoder zeros, CAN
commands, hardware stopping behavior, or any physical safety property.

When hardware arrives, add a separate SDK/ROS adapter with measured mounting and
tool transforms, feedback initialization, command validation, physical limits,
and independent stop handling. Treat the current exported poses as simulated
data only. The Quest acceptance test is documented in README.md.
