import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { TransformControls } from './vendor/TransformControls.js';
import { NeroKinematics, NeroVisual, clamp } from './robot.js';
import { PoseClutch, copyPose, button, trackedPose } from './control.js';
import { MotionClient } from './motion-client.js';

const $ = id => document.getElementById(id);
// User mounting convention: turn the base 180° about robot +Z (WebXR +Y).
const BASE_YAW_OFFSET = Math.PI;
const wrapYaw = angle => Math.atan2(Math.sin(angle), Math.cos(angle));
const scene = new THREE.Scene();
const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 1.7));
renderer.setClearColor(0x000000, 0);
renderer.xr.enabled = true;
renderer.xr.setReferenceSpaceType('local-floor');
renderer.outputColorSpace = THREE.SRGBColorSpace;
$('canvas-host').appendChild(renderer.domElement);
const camera = new THREE.PerspectiveCamera(45, 1, 0.015, 30);
camera.position.set(1.35, 1.55, 1.3);
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.target.set(0, 1.0, -0.75);
orbit.enableDamping = true;
orbit.minDistance = 0.4; orbit.maxDistance = 5;
orbit.update();
scene.add(new THREE.HemisphereLight(0xe5f5ff, 0x576672, 2.8));
const keyLight = new THREE.DirectionalLight(0xffffff, 3.2);
keyLight.position.set(1.5, 4, 1); scene.add(keyLight);
const fill = new THREE.DirectionalLight(0x91bbff, 1.2);
fill.position.set(-2, 1, -2); scene.add(fill);

const placement = new THREE.Group();
placement.position.set(0, 0.75, -0.75);
placement.rotation.y = BASE_YAW_OFFSET;
scene.add(placement);
// URDF +X forward, +Y left, +Z up -> WebXR -Z forward, -X left, +Y up.
const robotRoot = new THREE.Group();
robotRoot.quaternion.setFromRotationMatrix(new THREE.Matrix4().set(
  0, -1, 0, 0, 0, 0, 1, 0, -1, 0, 0, 0, 0, 0, 0, 1));
placement.add(robotRoot);

const table = new THREE.Mesh(new THREE.BoxGeometry(1.65, 0.045, 1.8),
  new THREE.MeshStandardMaterial({ color: 0x364958, roughness: 0.85, metalness: 0.1 }));
table.position.set(0, -0.024, -0.28); placement.add(table);
const tabletopGrid = new THREE.GridHelper(1.6, 16, 0x6e979a, 0x4a6571);
tabletopGrid.position.set(0, 0.002, -0.28); placement.add(tabletopGrid);
tabletopGrid.material.transparent = true; tabletopGrid.material.opacity = 0.22;
const mountRing = new THREE.Mesh(new THREE.RingGeometry(0.087, 0.091, 64),
  new THREE.MeshBasicMaterial({ color: 0x83e5c3, side: THREE.DoubleSide }));
mountRing.rotation.x = -Math.PI / 2; mountRing.position.y = 0.003; placement.add(mountRing);
placement.add(new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0.006, 0), 0.25, 0x80ddc4, 0.035, 0.025));
const ground = new THREE.GridHelper(8, 40, 0x273b48, 0x22323f); scene.add(ground);

const targetObject = new THREE.Group(); robotRoot.add(targetObject);
targetObject.add(new THREE.AxesHelper(0.10));
const targetDot = new THREE.Mesh(new THREE.SphereGeometry(0.012, 16, 12),
  new THREE.MeshBasicMaterial({ color: 0x94ffe0, transparent: true, opacity: 0.7 }));
targetObject.add(targetDot);
const targetLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
  new THREE.LineBasicMaterial({ color: 0x82d9c0, transparent: true, opacity: 0.5 }));
robotRoot.add(targetLine);
const gizmo = new TransformControls(camera, renderer.domElement);
gizmo.setSize(0.7); gizmo.attach(targetObject); scene.add(gizmo.getHelper());
gizmo.addEventListener('dragging-changed', e => { orbit.enabled = !e.value; if (e.value) desktopFollowing = true; });
gizmo.addEventListener('objectChange', () => { if (kinematics) {
  target = copyPose(targetObject); desktopFollowing = true;
} });

const hudCanvas = document.createElement('canvas'); hudCanvas.width = 1000; hudCanvas.height = 570;
const hudTexture = new THREE.CanvasTexture(hudCanvas);
hudTexture.colorSpace = THREE.SRGBColorSpace;
const hud = new THREE.Mesh(new THREE.PlaneGeometry(0.66, 0.3762), new THREE.MeshBasicMaterial({ map: hudTexture, transparent: true, side: THREE.DoubleSide, depthTest: false }));
hud.renderOrder = 10;
scene.add(hud); hud.visible = false;
const controllerMarkers = [0, 1].map(i => {
  const grip = renderer.xr.getControllerGrip(i);
  const marker = new THREE.Mesh(new THREE.SphereGeometry(0.016, 12, 10), new THREE.MeshBasicMaterial({ color: i ? 0x81efd3 : 0x94b8ff }));
  grip.add(marker); scene.add(grip); return grip;
});
const placementRay = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]), new THREE.LineBasicMaterial({ color: 0x88eac8 }));
scene.add(placementRay); placementRay.visible = false;
const menuRay = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]), new THREE.LineBasicMaterial({color: 0x95ffe4, depthTest: false}));
menuRay.renderOrder = 11; menuRay.visible = false; scene.add(menuRay);
const menuCaster = new THREE.Raycaster();

let kinematics, visual, target, session = null, desktopFollowing = false, placing = false, placed = false;
let tableHeight = 0.75, mountYaw = BASE_YAW_OFFSET, placementCandidate = null, xrError = '', status = 'Loading model';
let previousButtons = {}, previousTime = null, fpsFrames = 0, fpsTime = 0, lastUI = 0, lastHaptic = 0;
let savedDesktopCamera = null, savedDesktopTarget = null;
let xrFirstFrame = false;
const clutch = new PoseClutch(), keys = new Set();
let motionState = null, ignoreRemote = false;
let controllerState = {};
let hoveredAction = null;
let resetDialog = false;
let resetPendingSeq = null, resetPreviousStamp = null, resetDeadline = 0;
const motion = new MotionClient(onMotionState, reason => {
  cancelResetDialog(); status=reason;
}, error => { resetPendingSeq = null; cancelResetDialog(); status=error; });
function onMotionState(message) {
  motionState = message;
  if (resetPendingSeq !== null && message.hardware?.last_reset?.timestamp !== resetPreviousStamp &&
      message.hardware?.last_reset?.cleared && !message.hardware.resetting) {
    resetPendingSeq = null; status = 'E-stop cleared · press Start for current pose';
  }
  if (!kinematics || ignoreRemote) return;
  kinematics.q = [...message.q];
  kinematics.gripper = message.closure;
  if (message.mode === 'real') {
    const hardware = message.hardware;
    const owned = hardware.owned_by_this_client;
    $('mode-badge').textContent = owned ? 'REAL ARM · ARMED' : 'REAL ARM · DISARMED';
    $('mode-footer').textContent = owned ? 'REAL HARDWARE CONTROL' : 'REAL HARDWARE FEEDBACK · MOTION DISARMED';
    $('home').disabled = true; $('home').hidden = true;
    $('gripper').disabled = !owned || !hardware.gripper?.enabled || Boolean(hardware.gripper?.blockers?.length);
    $('desktop-help').hidden = true; $('desktop-keys').hidden = true;
    $('translate').hidden = true; $('rotate').hidden = true;
    $('export').textContent = 'Export measured pose';
    gizmo.enabled = false; gizmo.getHelper().visible = false;
    $('arm-real').hidden = false;
    $('arm-real').disabled = !owned && ((hardware.start_blockers || hardware.blockers).length > 0 || hardware.armed || hardware.resetting || resetPendingSeq !== null);
    $('arm-real').textContent = owned ? 'Stop teleop' : hardware.allow_motion ? 'Start teleop' : 'Real arm: receive-only';
    $('hardware-status').hidden = false;
    const stopReason = hardware.status?.arm_status === 1 ? hardware.last_stop?.reason : null;
    const readiness = (owned ? hardware.blockers : hardware.start_blockers).join(' · ') ||
      (owned ? 'Release, then hold the right side grip to move' : 'Start holds the current measured pose, then enables the right grip');
    const gripperError = hardware.gripper?.error ? ` · Gripper: ${hardware.gripper.error}` : '';
    $('hardware-status').textContent = (stopReason ? `Stop reason: ${stopReason} · ${readiness}` : readiness) + gripperError;
    $('clear-estop').hidden = false;
    $('clear-estop').disabled = !resetAllowed();
    $('clear-estop').textContent = resetPendingSeq !== null || hardware.resetting ? 'Clearing E-stop…' : 'Clear E-stop';
    if (!clutch.engaged) { target = copyPose(kinematics.forward()); syncTarget(); }
  } else {
    $('mode-badge').textContent = 'SIMULATION';
    $('mode-footer').textContent = 'SIMULATION · NO PHYSICAL ARM';
    $('home').disabled = false; $('gripper').disabled = false;
    $('arm-real').hidden = true; $('hardware-status').hidden = true;
    $('clear-estop').hidden = true;
  }
}
window.neroStatus = () => ({solver: motion.solver, connected: motion.ready, placing, placed,
  following: clutch.engaged, status, joints: kinematics?.q, motion: motionState, controllers: controllerState,
  baseYawRad: mountYaw, basePosition: placement.position.toArray()});

function resetAllowed() {
  return motion.ready && motion.modeName === 'real' && resetPendingSeq === null &&
    !motion.hardware?.armed && Array.isArray(motion.hardware?.reset_blockers) && motion.hardware.reset_blockers.length === 0;
}
function cancelResetDialog() {
  resetDialog = false;
  if ($('reset-warning')) $('reset-warning').hidden = true;
}
function openResetDialog() {
  if (!resetAllowed()) return;
  hold('Support arm · clear movement area before resetting');
  resetDialog = true;
  $('reset-warning').hidden = false;
}
function confirmReset() {
  if (!resetDialog || !resetAllowed()) return;
  resetPreviousStamp = motion.hardware?.last_reset?.timestamp;
  resetPendingSeq = motion.clearEstop(); resetDeadline = performance.now() + 8000;
  cancelResetDialog(); status = 'Clearing E-stop · keep arm supported';
}
function recenterArm() {
  hold('Display recentered · release right grip');
  placing = false; placed = true; xrFirstFrame = true;
}
function hudButtons() {
  const real = motion.modeName === 'real', hardware = motion.hardware;
  const owned = hardware?.owned_by_this_client;
  if (resetDialog) return [
    {id:'reset-confirm',label:'Arm supported + area clear · clear E-stop',x:38,y:350,width:660,height:62,disabled:!resetAllowed()},
    {id:'reset-cancel',label:'Cancel',x:720,y:350,width:242,height:62},
  ];
  const buttons = [{id:'recenter', label:'Recenter display', x:520, y:350, width:442, height:62}];
  if (real) {
    buttons.unshift({id:'start', label:owned ? 'Stop teleop' : 'Start teleop', x:38, y:350, width:442, height:62,
      disabled:!owned && (!motion.ready || (hardware?.start_blockers || []).length > 0 || hardware?.armed || hardware?.resetting || resetPendingSeq !== null)});
    buttons.push({id:'clear-estop',label:resetPendingSeq !== null || hardware?.resetting ? 'Clearing E-stop…' : 'Clear E-stop',
      x:38,y:428,width:442,height:62,disabled:!resetAllowed()});
  } else buttons.unshift({id:'zero', label:'Reset to zero', x:38, y:350, width:442, height:62});
  return buttons;
}
function runHUDAction(id) {
  const action = hudButtons().find(item => item.id === id);
  if (!action || action.disabled) return;
  if (id === 'recenter') recenterArm();
  if (id === 'zero') home();
  if (id === 'clear-estop') openResetDialog();
  if (id === 'reset-confirm') confirmReset();
  if (id === 'reset-cancel') cancelResetDialog();
  if (id === 'start') {
    hold('Changing real-arm control state');
    if (motion.hardware?.owned_by_this_client) motion.disarm(); else motion.arm();
  }
}
function processMenu(frame, right, ref, triggerPressed) {
  menuRay.visible = false; hoveredAction = null;
  if (!hud.visible || !right?.targetRaySpace) return false;
  const pose = frame.getPose(right.targetRaySpace, ref);
  if (!pose || pose.emulatedPosition) return false;
  const matrix = new THREE.Matrix4().fromArray(pose.transform.matrix);
  const origin = new THREE.Vector3().setFromMatrixPosition(matrix);
  const direction = new THREE.Vector3(0,0,-1).transformDirection(matrix);
  hud.updateMatrixWorld(true); menuCaster.set(origin, direction);
  const hit = menuCaster.intersectObject(hud)[0];
  if (!hit) return false;
  menuRay.geometry.setFromPoints([origin, hit.point]); menuRay.visible = true;
  const x = hit.uv.x * hudCanvas.width, y = (1-hit.uv.y) * hudCanvas.height;
  const action = hudButtons().find(b => x >= b.x && x <= b.x+b.width && y >= b.y && y <= b.y+b.height);
  hoveredAction = action?.id || null;
  if (triggerPressed && action) runHUDAction(action.id);
  // Pointing at the menu cannot also move the arm or close its gripper.
  return true;
}

function syncTarget() {
  targetObject.position.copy(target.position); targetObject.quaternion.copy(target.quaternion);
}
function hold(reason = 'Holding position') {
  if (!kinematics) return;
  motion.hold(Boolean(motionState?.homing), reason);
  clutch.interrupt(reason); desktopFollowing = false;
  target = copyPose(kinematics.forward()); syncTarget(); status = reason;
}
function home() {
  if (!kinematics) return;
  if (motion.modeName === 'real') { hold('Start uses the current measured pose'); return; }
  motion.reset();
  kinematics.q = [...kinematics.model.home]; kinematics.gripper = 0;
  hold('Zero pose · release right grip'); $('gripper').value = '0';
}
function handleReferenceReset() {
  // Quest can emit this immediately after session start. Keep the simulation
  // usable; re-anchor the visible base on the next tracked viewer frame.
  placing = false; placed = true; xrFirstFrame = true;
  placementRay.visible = false;
  clutch.reanchor(); motion.recenterDisplay('Tracking reference changed');
}
function setPlacementUI() {
  $('height-value').textContent = `${tableHeight.toFixed(2)} m`;
  $('table-height').value = tableHeight;
  $('yaw-value').textContent = `${Math.round(THREE.MathUtils.radToDeg(mountYaw))}°`;
  $('mount-yaw').value = THREE.MathUtils.radToDeg(mountYaw);
}
function updatePlacement() {
  mountYaw = wrapYaw(mountYaw);
  placement.position.y = tableHeight; placement.rotation.y = mountYaw;
  placement.updateMatrixWorld(true); setPlacementUI();
}
function rising(source, index, name) {
  const down = button(source, index) > 0.5, wasDown = previousButtons[name];
  previousButtons[name] = down; return down && !wasDown;
}

function processXR(frame, activeSession, time) {
  const ref = renderer.xr.getReferenceSpace();
  const viewer = ref && frame.getViewerPose(ref);
  if (!ref || activeSession.visibilityState !== 'visible' || !viewer) {
    const right=[...activeSession.inputSources].find(s=>s.handedness==='right');
    if (right?.gamepad && button(right,1)<=.5) hold('Grip released');
    return;
  }
  if (xrFirstFrame) {
    const m = new THREE.Matrix4().fromArray(viewer.transform.matrix);
    const forward = new THREE.Vector3(0, 0, -1).transformDirection(m); forward.y = 0;
    if (forward.lengthSq() < 1e-8) forward.set(0, 0, -1);
    forward.normalize();
    mountYaw = wrapYaw(Math.atan2(-forward.x, -forward.z) + BASE_YAW_OFFSET);
    placement.position.setFromMatrixPosition(m).addScaledVector(forward, 0.75);
    updatePlacement(); xrFirstFrame = false;
  }
  const left = [...activeSession.inputSources].find(s => s.handedness === 'left' && s.gamepad?.mapping === 'xr-standard');
  const right = [...activeSession.inputSources].find(s => s.handedness === 'right' && s.gamepad?.mapping === 'xr-standard');
  controllerState = Object.fromEntries([['left', left], ['right', right]].map(([hand, source]) => [hand, {
    connected: Boolean(source), grip: button(source, 1), trigger: button(source, 0),
    tracked: Boolean(source?.gripSpace && frame.getPose(source.gripSpace, ref)),
  }]));
  const placePressed = rising(left, 4, 'place');
  const homePressed = rising(left, 5, 'home');
  const freezePressed = rising(right, 5, 'freeze');
  const commitPressed = rising(left, 0, 'commit');
  const acceptVisibleBase = rising(right, 4, 'acceptBase');
  const menuTrigger = rising(right, 0, 'menuTrigger');
  const recenterPressed = rising(left, 3, 'recenter');
  if (recenterPressed) recenterArm();
  if (processMenu(frame, right, ref, menuTrigger)) return;
  if (resetDialog) { hold('Support arm · clear movement area before resetting'); return; }
  if (placePressed) { placing = !placing; placed = !placing; hold(placing ? 'Adjust display position (optional)' : 'Display placed · release right grip'); }
  if (homePressed) home();
  if (freezePressed) hold('Frozen · release right grip');
  if (placing) {
    const axes = left?.gamepad?.axes || [];
    const step = previousTime === null ? 0 : Math.min(0.04, Math.max(0, (time - previousTime) / 1000));
    if (Math.abs(axes[3] || 0) > 0.2) tableHeight = clamp(tableHeight - axes[3] * step * 0.25, 0.40, 1.20);
    if (Math.abs(axes[2] || 0) > 0.2) mountYaw -= axes[2] * step;
    updatePlacement();
    const rayPose = left?.targetRaySpace && frame.getPose(left.targetRaySpace, ref);
    placementCandidate = null;
    if (rayPose && !rayPose.emulatedPosition) {
      const matrix = new THREE.Matrix4().fromArray(rayPose.transform.matrix);
      const start = new THREE.Vector3().setFromMatrixPosition(matrix);
      const direction = new THREE.Vector3(0, 0, -1).transformDirection(matrix);
      const distance = (tableHeight - start.y) / direction.y;
      if (direction.y < -0.08 && distance > 0 && distance < 3) {
        placementCandidate = start.clone().addScaledVector(direction, distance);
        placement.position.copy(placementCandidate);
        placement.updateMatrixWorld(true);
        placementRay.geometry.setFromPoints([start, placementCandidate]);
      }
    }
    placementRay.visible = Boolean(placementCandidate);
    status = placementCandidate ? 'L trigger: place · R A: use visible base' : 'R A: use visible base · or aim L at table';
    if ((commitPressed && placementCandidate) || acceptVisibleBase) {
      placing = false; placed = true; placementRay.visible = false;
      hold('Base placed · release right grip');
    }
    return;
  }
  placementRay.visible = false;
  if (!placed) { status = 'Press L X to place base on your table'; return; }
  if (motion.modeName === 'real' && motionState?.homing) {
    status = 'Moving to zero · controller motion paused';
    clutch.interrupt(status);
    return;
  }
  if (motion.modeName === 'real' && !motion.hardware?.owned_by_this_client) {
    const stopReason = motion.hardware?.status?.arm_status === 1 ? motion.hardware.last_stop?.reason : null;
    status = stopReason ? `E-stop: ${stopReason}` : motion.hardware?.start_blockers?.[0] || 'Press Start teleop below';
    motion.hold(false, status); clutch.interrupt(status); return;
  }
  if (!motion.ready) { status = 'Connecting motion service…'; return; }
  if (!right) return;
  const pose = trackedPose(frame, right, ref, robotRoot.matrixWorld.clone().invert());
  const result = clutch.update({ pose, grip: button(right, 1) > 0.5, trigger: button(right, 0),
    precision: button(right, 4) > 0.5, time }, kinematics.forward());
  if (result) {
    target = result;
    if (motion.modeName !== 'real') kinematics.gripper = result.closure;
    motion.follow(target, result.closure);
    const error = kinematics.error(target);
    if (error.position > 0.055 && time - lastHaptic > 250) {
      right?.gamepad?.hapticActuators?.[0]?.pulse(0.15, 45)?.catch(() => {}); lastHaptic = time;
    }
  } else if (button(right,1)<=.5) { motion.hold(false, clutch.reason); target = copyPose(kinematics.forward()); }
  status = clutch.engaged && motionState?.status === 'reach / joint limit' ? 'Following · reach / joint limit' : clutch.reason;
  syncTarget();
}

function drawHUD() {
  const c = hudCanvas.getContext('2d');
  const real = motion.modeName === 'real';
  c.clearRect(0, 0, 1000, 570); c.fillStyle = '#0c2028ee'; c.fillRect(0, 0, 1000, 570);
  c.fillStyle = '#92e8cb'; c.font = 'bold 34px sans-serif'; c.fillText(real ? 'NERO  /  REAL ARM' : 'NERO  /  SIMULATION', 38, 50);
  c.font = '28px sans-serif'; c.fillStyle = '#ffffff'; c.fillText(status, 38, 99, 924);
  c.font = '27px sans-serif'; c.fillStyle = '#c1d6df';
  const lines = resetDialog ? [
    'RESET REMOVES HOLDING TORQUE · arm can drop',
    'Physically support the arm and clear its movement area',
    'Point at the confirmation button and click the trigger',
    'Clearing E-stop does not start teleop or move to zero',
  ] : placing ? [
    `Table ${tableHeight.toFixed(2)} m · heading ${Math.round(THREE.MathUtils.radToDeg(mountYaw))}°`,
    'Aim LEFT ray at base mounting point',
    'L stick up/down: height · left/right: heading',
    'L trigger: confirm · R A: use visible base',
  ] : [
    'RIGHT side grip: HOLD and move your hand',
    'RIGHT trigger: gripper · B: hold',
    real ? 'LEFT X: adjust display · L stick click: recenter' : 'LEFT X: place · Y: zero · stick click: recenter',
    real ? 'Start from CURRENT POSE → hold RIGHT side grip' : 'SIMULATION · no physical arm connected',
  ];
  lines.forEach((line, i) => c.fillText(line, 38, 152 + i * 43, 924));
  c.font = '22px sans-serif'; c.fillStyle = '#7aacae';
  c.fillText(real ? (motion.hardware?.owned_by_this_client ? 'REAL ARM CONTROL' : 'REAL ARM FEEDBACK · DISARMED') : 'SIMULATION ONLY · no commands to physical arm', 38, 322);
  for (const b of hudButtons()) {
    c.fillStyle = b.disabled ? '#263940' : hoveredAction === b.id ? '#357269' : '#244f53';
    c.fillRect(b.x, b.y, b.width, b.height);
    c.fillStyle = b.disabled ? '#88999d' : '#ffffff'; c.font = 'bold 25px sans-serif';
    c.fillText(b.label, b.x+18, b.y+39, b.width-36);
  }
  c.fillStyle = '#c1d6df'; c.font = '23px sans-serif';
  c.fillText('Point RIGHT controller at a button · click trigger', 38, 538);
  hudTexture.needsUpdate = true;
}

async function enterXR() {
  if (!kinematics || session) return;
  let newSession;
  try {
    newSession = await navigator.xr.requestSession('immersive-ar', { requiredFeatures: ['local-floor'] });
    savedDesktopCamera = camera.position.clone(); savedDesktopTarget = orbit.target.clone();
    session = newSession; placing = false; placed = true; xrFirstFrame = true; previousButtons = {}; previousTime = null;
    hold('Ready · hold right grip to move'); orbit.enabled = false; gizmo.enabled = false; gizmo.getHelper().visible = false;
    table.visible = false; ground.visible = false; tabletopGrid.visible = false; hud.visible = true;
    document.body.classList.add('xr-active');
    newSession.addEventListener('end', leaveXR, { once: true });
    newSession.addEventListener('visibilitychange', () => {status='Session focus changed';});
    await renderer.xr.setSession(newSession);
    renderer.xr.getReferenceSpace().addEventListener('reset', handleReferenceReset);
  } catch (error) {
    if (newSession) await newSession.end().catch(() => {});
    if (session) leaveXR();
    xrError = error.message; $('xr-status').textContent = `Cannot start passthrough: ${xrError}`;
  }
}
function leaveXR() {
  cancelResetDialog();
  session = null; placing = false; placed = false; placementRay.visible = false; hud.visible = false;
  menuRay.visible = false;
  table.visible = true; ground.visible = true; tabletopGrid.visible = true;
  placement.position.set(0, tableHeight, -0.75); updatePlacement();
  camera.position.copy(savedDesktopCamera || new THREE.Vector3(1.35, 1.55, 1.3));
  camera.quaternion.identity(); orbit.target.copy(savedDesktopTarget || new THREE.Vector3(0, 1, -0.75));
  orbit.enabled = true; gizmo.enabled = motion.modeName !== 'real'; gizmo.getHelper().visible = motion.modeName !== 'real'; orbit.update();
  document.body.classList.remove('xr-active'); status='Desktop preview · session ended';
}

function desktopStep(dt) {
  if (gizmo.dragging) { target = copyPose(targetObject); desktopFollowing = true; }
  const delta = new THREE.Vector3((keys.has('w') ? 1 : 0) - (keys.has('s') ? 1 : 0),
    (keys.has('a') ? 1 : 0) - (keys.has('d') ? 1 : 0), (keys.has('r') ? 1 : 0) - (keys.has('f') ? 1 : 0));
  if (delta.lengthSq()) {
    target.position.addScaledVector(delta.normalize(), dt * (keys.has('shift') ? 0.04 : 0.20));
    desktopFollowing = true; syncTarget();
  }
  if (desktopFollowing && motion.modeName !== 'real') motion.follow(target, kinematics.gripper);
  status = desktopFollowing ? 'Desktop target control' : status;
}

function updateUI(time) {
  const fk = kinematics.forward(), error = kinematics.error(target);
  for (const [id, value] of [['tool-x', fk.position.x], ['tool-y', fk.position.y], ['tool-z', fk.position.z]]) $(id).textContent = `${value.toFixed(3)} m`;
  $('control-status').textContent = status;
  $('ik-error').textContent = `${(error.position * 1000).toFixed(1)} mm · ${THREE.MathUtils.radToDeg(error.orientation).toFixed(1)}°`;
  $('ik-error').style.color = error.position > 0.04 ? '#f5bf8f' : '#94ddc5';
  $('grip-value').textContent = `${Math.round(kinematics.gripper * 100)}%`;
  $('gripper').value = kinematics.gripper;
  kinematics.q.forEach((q, i) => $(`q${i}`).textContent = `${THREE.MathUtils.radToDeg(q).toFixed(1)}°`);
  if (session) drawHUD();
}

function resize() {
  const { width, height } = $('canvas-host').getBoundingClientRect();
  if (renderer.xr.isPresenting) return;
  renderer.setSize(width, height); camera.aspect = width / height; camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe($('canvas-host')); window.addEventListener('resize', resize); resize();
$('enter-xr').addEventListener('click', enterXR);
$('home').addEventListener('click', home); $('freeze').addEventListener('click', () => hold('Frozen · move target to resume'));
$('arm-real').addEventListener('click', () => {
  hold('Changing real-arm control state');
  if (motion.hardware?.owned_by_this_client) motion.disarm(); else motion.arm();
});
$('clear-estop').addEventListener('click', openResetDialog);
$('reset-cancel').addEventListener('click', cancelResetDialog);
$('reset-confirm').addEventListener('click', confirmReset);
$('table-height').addEventListener('input', e => { hold(); tableHeight = Number(e.target.value); updatePlacement(); });
$('mount-yaw').addEventListener('input', e => { hold(); mountYaw = THREE.MathUtils.degToRad(Number(e.target.value)); updatePlacement(); });
$('gripper').addEventListener('input', e => { if (kinematics && !session) {
  const closure = Number(e.target.value);
  if (motion.modeName !== 'real') kinematics.gripper = closure;
  motion.gripper(closure);
} });
for (const mode of ['translate', 'rotate']) $(mode).addEventListener('click', () => {
  gizmo.setMode(mode); for (const id of ['translate', 'rotate']) $(id).classList.toggle('selected', id === mode);
});
$('view-reset').addEventListener('click', () => { camera.position.set(1.35, 1.55, 1.3); orbit.target.set(0, tableHeight + 0.25, -0.75); orbit.update(); });
window.addEventListener('keydown', e => {
  if (e.code === 'Space') { e.preventDefault(); keys.clear(); hold('Frozen · move target to resume'); return; }
  if (['INPUT', 'TEXTAREA'].includes(e.target.tagName)) return;
  keys.add(e.key.toLowerCase());
});
window.addEventListener('keyup', e => keys.delete(e.key.toLowerCase()));
window.addEventListener('blur', () => { cancelResetDialog(); keys.clear(); status='Window focus lost'; });
document.addEventListener('visibilitychange', () => { if (document.hidden) { cancelResetDialog(); keys.clear(); status='Tab hidden'; } });
$('export').addEventListener('click', () => {
  if (!kinematics) return;
  const fk = kinematics.forward();
  const data = { schema: motion.modeName === 'real' ? 'nero-real-pose/v1' : 'nero-virtual-pose/v1', simulation_only: motion.modeName !== 'real', timestamp: new Date().toISOString(),
    model_revision: kinematics.model.revision, joint_names: kinematics.model.armJoints,
    joint_positions_rad: [...kinematics.q], gripper_closure: kinematics.gripper,
    tcp_position_base_m: fk.position.toArray(), tcp_orientation_xyzw: fk.quaternion.toArray(),
    base_position_xr_m: placement.position.toArray(), base_yaw_rad: mountYaw };
  const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 2)], { type: 'application/json' }));
  const a = document.createElement('a'); a.href = url; a.download = 'nero-simulated-pose.json'; a.click(); setTimeout(() => URL.revokeObjectURL(url), 1000);
});

async function init() {
  try {
    const response = await fetch('assets/nero/model.json');
    if (!response.ok) throw new Error(`Model HTTP ${response.status}`);
    const model = await response.json(); kinematics = new NeroKinematics(model);
    $('joints').innerHTML = model.armJoints.map((name, i) => `<div><b>J${i + 1}</b><span id="q${i}">—</span></div>`).join('');
    target = copyPose(kinematics.forward()); syncTarget();
    visual = new NeroVisual(model, robotRoot);
    await visual.load((n, total) => { $('loading').textContent = `Loading NERO geometry · ${n}/${total}`; });
    visual.update(kinematics.forward());
    $('loading').textContent = 'Connecting NERO motion backend…';
    await motion.connect();
    for (const {mesh} of visual.links.values()) {
      mesh.material.emissive.setHex(motion.modeName === 'real' ? 0x173943 : 0x075b66);
      mesh.material.emissiveIntensity = motion.modeName === 'real' ? 0.35 : 0.7;
    }
    $('loading').hidden = true; status = motion.modeName === 'real' ? 'Press Start teleop' : 'Desktop preview · smooth motion ready';
    let supported = false;
    if (isSecureContext && navigator.xr) supported = await navigator.xr.isSessionSupported('immersive-ar');
    $('enter-xr').disabled = !supported;
    $('enter-xr').textContent = supported ? 'Enter passthrough ↗' : 'Quest passthrough unavailable';
    $('xr-status').textContent = supported ? 'Enter passthrough, then press Start teleop to use the current arm pose.' :
      'Desktop mode ready. For passthrough, open this page in Quest Browser via USB localhost or trusted HTTPS.';
    // Small, explicit diagnostics API used by the hardware-free regression tests.
    if (new URLSearchParams(location.search).has('test')) window.neroTest = {
      kinematics, clutch, processXR, renderer, get motion() { return motion; }, get target() { return target; },
      detachRemote() { ignoreRemote = true; },
      setTarget(p) { target = copyPose(p); syncTarget(); desktopFollowing = true; },
      hold, home, handleReferenceReset, getState: () => ({ status, placing, placed, following: clutch.engaged, q: [...kinematics.q],
        basePosition: placement.position.toArray(), mountYaw, tableHeight }),
      recenterArm, hud, hudButtons, runHUDAction, processMenu,
      openResetDialog, cancelResetDialog,
      setXRState(state) { placed = state.placed; placing = state.placing; previousTime = state.time; xrFirstFrame = Boolean(state.firstFrame); },
    };
    renderer.setAnimationLoop((time, frame) => {
      const rawDt = previousTime === null ? 1 / 72 : (time - previousTime) / 1000;
      if (session && (rawDt > 0.15 || rawDt < 0)) {
        status='Waiting for controller frame';
      }
      const dt = clamp(rawDt, 0, 0.04);
      if (resetPendingSeq !== null && time > resetDeadline) { resetPendingSeq = null; status = 'Reset not confirmed · check connection'; }
      if (session && frame) processXR(frame, session, time);
      else { orbit.update(); desktopStep(dt); }
      previousTime = time;
      const fk = kinematics.forward(); visual.update(fk);
      targetLine.geometry.setFromPoints([fk.position, target.position]);
      if (time - lastUI > 100) { updateUI(time); lastUI = time; }
      if (session) {
        const head = renderer.xr.getCamera();
        const offset = new THREE.Vector3(-0.5, -0.03, -1.1).applyQuaternion(head.quaternion);
        hud.position.copy(head.position).add(offset); hud.quaternion.copy(head.quaternion);
      }
      fpsFrames++;
      if (time - fpsTime > 1000) { $('fps').textContent = `${Math.round(fpsFrames * 1000 / (time - fpsTime))} fps`; fpsFrames = 0; fpsTime = time; }
      renderer.render(scene, camera);
    });
  } catch (error) { $('loading').textContent = `Could not load virtual arm: ${error.message}. See the setup guide.`; console.error(error); }
}
init();
