import * as THREE from 'three';
import {OrbitControls} from './vendor/OrbitControls.js';
import {NeroKinematics, NeroVisual} from './robot.js';
import {PoseClutch, button, trackedPose} from './control.js';
import {MotionClient} from './motion-client.js';

const $ = id => document.getElementById(id);
const sides = ['left', 'right'];
const scene = new THREE.Scene();
const renderer = new THREE.WebGLRenderer({antialias:true, alpha:true});
renderer.setPixelRatio(Math.min(devicePixelRatio, 1.7));
renderer.setClearColor(0, 0); renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.xr.enabled = true; renderer.xr.setReferenceSpaceType('local-floor');
$('canvas-host').appendChild(renderer.domElement);
const camera = new THREE.PerspectiveCamera(45, 1, .015, 30);
camera.position.set(1.6, 1.8, 1.7);
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.target.set(0, 1, -.7); orbit.enableDamping = true;
scene.add(new THREE.HemisphereLight(0xe5f5ff, 0x576672, 2.8));
const light = new THREE.DirectionalLight(0xffffff, 3.2); light.position.set(1,4,1); scene.add(light);
const rig = new THREE.Group(); rig.position.set(0,.75,-.75); scene.add(rig);
const grid = new THREE.GridHelper(2,20,0x547883,0x314954); rig.add(grid);
const conversion = new THREE.Matrix4().set(0,-1,0,0, 0,0,1,0, -1,0,0,0, 0,0,0,1);
const arms = {};
let session = null, firstFrame = false, lastFrame = null, lastUI = 0;
let frameCount = 0, fpsTime = 0, hovered = null, previousMenuTrigger = false;
let previousRecenter = false, geometryVerified = false;
let feedbackSmoothingMs=25;
const controllers = {};

let recording = {state:'idle',frames:0}, recordingBusy = false;
function recordingActive() { return ['starting','recording'].includes(recording.state); }
function showRecording() {
  $('record-start').disabled=recordingBusy||recordingActive();
  $('record-save').disabled=recordingBusy||!recordingActive();
  $('record-discard').disabled=recordingBusy||!recordingActive();
  $('record-status').textContent=`${recording.state} · ${recording.frames||0} frames · ${recording.missed_deadlines||0} missed ticks`+
    (recording.error?` · ${recording.error}`:'')+(recording.path?` · ${recording.path}`:'');
}
async function recordingAction(action) {
  if (recordingBusy) return;
  recordingBusy=true;showRecording();
  try {
    const response=await fetch('/recording',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({action,task:$('record-task').value})});
    const result=await response.json();
    if (!response.ok) throw new Error(result.error||'Recording request failed');
    recording=result;
  } catch(error) {recording={...recording,error:error.message};}
  finally {recordingBusy=false;showRecording();}
}
async function pollRecording() {
  try {const response=await fetch('/recording');if(response.ok&&!recordingBusy){recording=await response.json();showRecording();}}
  catch(error) { /* Keep the last status while disconnected. */ }
}
$('record-start').onclick=()=>recordingAction('start');
$('record-save').onclick=()=>recordingAction('save');
$('record-discard').onclick=()=>recordingAction('discard');
setInterval(pollRecording,1000);pollRecording();


const hudCanvas = document.createElement('canvas'); hudCanvas.width = 1100; hudCanvas.height = 750;
const hudTexture = new THREE.CanvasTexture(hudCanvas); hudTexture.colorSpace = THREE.SRGBColorSpace;
const hud = new THREE.Mesh(new THREE.PlaneGeometry(.82,.56),
  new THREE.MeshBasicMaterial({map:hudTexture, transparent:true, side:THREE.DoubleSide, depthTest:false}));
hud.renderOrder = 10; hud.visible = false; scene.add(hud);
const ray = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({color:0x96f5de,depthTest:false}));
ray.renderOrder = 11; ray.visible = false; scene.add(ray);
const raycaster = new THREE.Raycaster();
for (let i=0;i<2;i++) {
  const grip = renderer.xr.getControllerGrip(i);
  grip.add(new THREE.Mesh(new THREE.SphereGeometry(.015,12,10),
    new THREE.MeshBasicMaterial({color:i ? 0x80e4c3 : 0x92baff})));
  scene.add(grip);
}

function holdSide(side, reason, force=false) {
  const arm = arms[side]; if (!arm) return;
  arm.resetPendingEpoch=null;
  arm.client.hold(force, reason); arm.clutch.interrupt(reason); arm.status = reason;
}
function holdAll(reason, force=false) { for (const side of sides) holdSide(side, reason, force); }
function trackingInterrupted(reason) {
  for (const side of sides) if (arms[side]) arms[side].status=reason;
}
function reanchorDisplay(reason) {
  for (const side of sides) {
    const a=arms[side]; if (!a) continue;
    a.toggleReady=false;a.triggerMustRelease=true;
    // The backend knows whether a validated joint reset is running, including
    // while the browser is waiting for its first post-enable state update.
    a.client.recenterDisplay(reason);a.clutch.reanchor();
    if (!a.state?.returning_to_reset && !a.state?.opening_gripper) a.status=reason;
  }
  firstFrame=true;
}
function referenceSpaceReset() { reanchorDisplay('Tracking origin changed; release grips'); }
function stopAll(reason='Operator stopped both arms') {
  for (const side of sides) { holdSide(side,reason); arms[side]?.client.disarm(reason); }
}
function owned(side) { return Boolean(arms[side]?.client.hardware?.owned_by_this_client); }
function hasLiveFeedback(side) {
  const a=arms[side];
  return Boolean(a?.client.ready && a.feedbackAvailable && a.client.hardware?.feedback_fresh===true &&
    performance.now()-a.feedbackAt<300);
}
function resetBusy(arm) {
  return Boolean(arm?.resetPendingEpoch!=null || arm?.state?.returning_to_reset || arm?.state?.opening_gripper);
}
function canReset(side) {
  const arm=arms[side],h=arm?.client.hardware;
  return Boolean(hasLiveFeedback(side) && h && !resetBusy(arm) && !h.resetting &&
    (!h.armed || owned(side)) && Array.isArray(h.reset_pose_blockers) && !h.reset_pose_blockers.length);
}
function returnToReset(side) {
  if (!canReset(side)) return;
  const arm=arms[side];
  arm.resetPendingEpoch=arm.client.epoch+1;
  arm.resetNeedsRelease=true;arm.triggerMustRelease=true;
  arm.clutch.interrupt('Returning to reset pose');
  arm.status='Returning to reset pose';
  arm.client.resetPose();
}
function updateResetRequest(arm,message) {
  if (arm.resetPendingEpoch!=null && message.epoch>=arm.resetPendingEpoch) arm.resetPendingEpoch=null;
}
function canStart(side) {
  const a=arms[side], h=a?.client.hardware;
  if (owned(side)) return true;
  return Boolean(hasLiveFeedback(side) && h && !h.armed && !h.resetting &&
    !resetBusy(a) && !(h.start_blockers??h.blockers)?.length);
}
function toggleArm(side) {
  if (!canStart(side)) return;
  const arm=arms[side];
  arm.resetPendingEpoch=null;
  arm.clutch.interrupt('Start/stop selected');
  if (owned(side)) arm.client.disarm('Operator selected Stop');
  else arm.client.arm();
}

function recenter() { reanchorDisplay('Display recentered; release grips'); }


function menuButtons() {
  return [
    ...sides.map((side,i)=>({id:side,label:owned(side)?`Stop ${side}`:`Start ${side}`,
      x:35+i*535,y:330,w:495,h:55,disabled:!canStart(side)})),
    ...sides.map((side,i)=>({id:`reset-${side}`,label:resetBusy(arms[side])?'Returning to reset…':`Return ${side} to reset pose`,
      x:35+i*535,y:395,w:495,h:55,disabled:!canReset(side)})),
    {id:'hold',label:'Hold both',x:35,y:460,w:495,h:55},
    {id:'stop',label:'Stop both · hold position',x:570,y:460,w:495,h:55},
    {id:'recenter',label:'Recenter display',x:35,y:525,w:1030,h:55},
    {id:'record',label:recordingActive()?'Save episode':'Start recording',x:35,y:590,w:495,h:55,disabled:recordingBusy},
    {id:'discard',label:'Discard episode',x:570,y:590,w:495,h:55,disabled:recordingBusy||!recordingActive()},
  ];
}
function menuAction(id) {
  if (sides.includes(id)) toggleArm(id);
  if (id==='reset-left' || id==='reset-right') returnToReset(id.slice(6));
  if (id==='hold') holdAll('Both arms holding; release grips',true);
  if (id==='stop') stopAll();
  if (id==='recenter') recenter();
  if (id==='record') recordingAction(recordingActive()?'save':'start');
  if (id==='discard') recordingAction('discard');
}
function processMenu(frame, source, ref, allowAction=true) {
  hovered=null; ray.visible=false;
  const down=button(source,0)>.5, pressed=down&&!previousMenuTrigger;
  previousMenuTrigger=down;
  if (!hud.visible || !source?.targetRaySpace || button(source,1)>.5) return false;
  const p=frame.getPose(source.targetRaySpace,ref);
  if (!p || p.emulatedPosition) return false;
  const m=new THREE.Matrix4().fromArray(p.transform.matrix);
  const origin=new THREE.Vector3().setFromMatrixPosition(m);
  const direction=new THREE.Vector3(0,0,-1).transformDirection(m);
  hud.updateMatrixWorld(true); raycaster.set(origin,direction);
  const hit=raycaster.intersectObject(hud)[0]; if (!hit) return false;
  ray.geometry.setFromPoints([origin,hit.point]); ray.visible=true;
  const x=hit.uv.x*hudCanvas.width,y=(1-hit.uv.y)*hudCanvas.height;
  const action=menuButtons().find(b=>x>=b.x&&x<=b.x+b.w&&y>=b.y&&y<=b.y+b.h);
  hovered=action?.id;
  if (allowAction && pressed && action && !action.disabled) {
    menuAction(action.id);
    return true;
  }
  return false;
}

function processXR(frame, activeSession, time) {
  const ref=renderer.xr.getReferenceSpace(), viewer=ref&&frame.getViewerPose(ref);
  if (!ref || !viewer || activeSession.visibilityState!=='visible') {
    // A known grip release is honored even when no pose is available. Missing
    // tracking alone never fabricates a release or sends a stop command.
    for (const source of activeSession.inputSources) {
      const arm=arms[source.handedness];
      if (arm && !resetBusy(arm) && owned(source.handedness) && source.gamepad && button(source,1)<=.5) {
        arm.clutch.interrupt('Grip released');
        arm.client.hold(false,'Grip released');
      }
    }
    trackingInterrupted('Waiting for tracked controller input'); return;
  }
  if (firstFrame) {
    const m=new THREE.Matrix4().fromArray(viewer.transform.matrix);
    const forward=new THREE.Vector3(0,0,-1).transformDirection(m); forward.y=0;
    if (forward.lengthSq()<1e-8) forward.set(0,0,-1);
    forward.normalize();
    rig.rotation.y=Math.atan2(-forward.x,-forward.z);
    rig.position.setFromMatrixPosition(m).addScaledVector(forward,.85); rig.position.y=.75;
    rig.updateMatrixWorld(true); firstFrame=false;
  }
  const sources=Object.fromEntries(sides.map(side=>[side,[...activeSession.inputSources].find(
    source=>source.handedness===side&&source.gamepad?.mapping==='xr-standard')]));
  for (const side of sides) {
    const source=sources[side], pose=source?.gripSpace&&frame.getPose(source.gripSpace,ref);
    controllers[side]={connected:Boolean(source),tracked:Boolean(pose&&!pose.emulatedPosition),
                       grip:button(source,1),trigger:button(source,0)};
  }
  const recenterDown=button(sources.left,3)>.5;
  if (recenterDown&&!previousRecenter) recenter(); previousRecenter=recenterDown;
  // Observe a release before accepting Y/B, including after reconnecting a
  // controller. Holding a button must never repeatedly request a reset.
  const toggled=new Set();
  for (const side of sides) {
    const arm=arms[side],source=sources[side];if(!arm)continue;
    if(source!==arm.lastSource){arm.toggleReady=false;arm.lastSource=source;}
    if(!source){arm.toggleReady=false;continue;}
    const down=button(source,5)>.5;
    if(!down){arm.toggleReady=true;continue;}
    if(arm.toggleReady){
      arm.toggleReady=false;
      if(controllers[side].tracked&&canReset(side)){returnToReset(side);toggled.add(side);}
    }
  }
  if (processMenu(frame,sources.right,ref,toggled.size===0)) return;
  for (const side of sides) {
    const arm=arms[side], source=sources[side]; if (!arm) continue;
    if(toggled.has(side))continue;
    if (resetBusy(arm)) {
      arm.triggerMustRelease=true;
      arm.clutch.interrupt('Reset/opening gripper; release side grip'); continue;
    }
    if (!owned(side)) { arm.clutch.interrupt('Start this arm, then release its side grip'); continue; }
    const pose=trackedPose(frame,source,ref,arm.root.matrixWorld.clone().invert());
    if (!source) continue;
    const grip=button(source,1)>.5;
    if (arm.resetNeedsRelease) {
      if (grip) {arm.status='Release side grip before following';continue;}
      arm.resetNeedsRelease=false;
    }
    if (!pose) {
      if (!grip) {
        arm.clutch.update({pose:null,grip:false,time},arm.kinematics.forward());
        arm.client.hold(false,arm.clutch.reason);
      }
      continue;
    }
    const result=arm.clutch.update({pose,grip:button(source,1)>.5,trigger:button(source,0),
                                  precision:button(source,4)>.5,time},arm.kinematics.forward());
    if (result) arm.client.follow(result);
    else if (!grip) arm.client.hold(false,arm.clutch.reason);
    const trigger=button(source,0);
    if (trigger<.05) arm.triggerMustRelease=false;
    if (!arm.triggerMustRelease) arm.client.gripper(trigger);
    arm.status=arm.clutch.reason;
  }
}

function updateUI() {
  let connected=0;
  for (const side of sides) {
    const a=arms[side]; if (!a) continue;
    const h=a.client.hardware, isOwned=owned(side), live=hasLiveFeedback(side);
    if (live) connected++;
    const blockers=isOwned?h?.blockers:h?.start_blockers;
    const busy=resetBusy(a);
    const text=!live?'No live arm feedback · model hidden':busy?a.status:h?.gripper?.error|| (blockers?.length?blockers.join(' · '):isOwned?a.status:'Ready · start this arm separately');
    $(side+'-status').textContent=text;
    $(side+'-motors').textContent=`Arm motors: ${h?.drives_enabled===true?'enabled':h?.drives_enabled===false?'disabled':'unknown'} · Gripper: ${h?.gripper?.width_m==null?'unknown':(h.gripper.width_m*1000).toFixed(1)+' mm'} (${h?.gripper?.driver_enabled?'drive on':'drive off'})`;
    $(side+'-joints').textContent=live?a.kinematics.q.map((q,i)=>`J${i+1} ${(q*180/Math.PI).toFixed(1)}°`).join('  '):'Joint positions unavailable';
    $('start-'+side).disabled=!canStart(side);
    $('start-'+side).textContent=isOwned?`Stop ${side}`:`Start ${side}`;
    $('reset-'+side).disabled=!canReset(side);
    $('reset-'+side).textContent=busy?'Returning to reset…':`Return ${side} to reset pose`;
  }
  $('mode-badge').textContent=`${connected}/2 ARMS WITH LIVE FEEDBACK`;
  $('connection-status').textContent=sides.map(s=>`${s}: ${hasLiveFeedback(s)?'live feedback':arms[s]?.client.ready?'no arm feedback':'app offline'}`).join(' · ');
  $('controller-status').textContent=sides.map(s=>`${s}: ${controllers[s]?.tracked?'tracked':controllers[s]?.connected?'tracking unavailable':'not tracked'}`).join(' · ');
  $('control-status').textContent=sides.map(s=>`${s}: ${arms[s]?.state?.returning_to_reset?'resetting':arms[s]?.state?.opening_gripper?'opening gripper':owned(s)?arms[s].clutch.engaged?'following':'holding':'disarmed'}`).join(' · ');
  if (!session) return;
  const c=hudCanvas.getContext('2d'); c.clearRect(0,0,1100,750); c.fillStyle='#0b2029ee'; c.fillRect(0,0,1100,750);
  c.fillStyle='#c8f6eb';c.font='bold 34px sans-serif';c.fillText('NERO  /  TWO ARMS',35,50);
  sides.forEach((side,i)=>{
    const a=arms[side],h=a?.client.hardware;
    c.fillStyle=side==='left'?'#92baff':'#80e4c3';c.font='bold 27px sans-serif';
    c.fillText(`${side.toUpperCase()} → ${a?.channel||'…'}`,35+i*535,108);
    c.fillStyle='#ffffff';c.font='23px sans-serif';
    c.fillText(!hasLiveFeedback(side)?'No live feedback · model hidden':owned(side)||a?.state?.returning_to_reset||a?.state?.opening_gripper?a.status:'Disarmed',35+i*535,153,490);
    const blocker=(owned(side)?h?.blockers:h?.start_blockers)?.[0];
    c.fillText(blocker||'Ready',35+i*535,194,490);
  });
  c.font='23px sans-serif';c.fillStyle='#bacfd8';
  c.fillText('Side grip: arm motion · index trigger: gripper, independently',35,258,1030);
  c.fillText('Y: reset left · B: reset right · then release side grip',35,300,1030);
  for (const b of menuButtons()) {
    c.fillStyle=b.disabled?'#233942':hovered===b.id?'#357365':'#254e55';c.fillRect(b.x,b.y,b.w,b.h);
    c.fillStyle=b.disabled?'#7f929b':'#ffffff';c.font='bold 25px sans-serif';c.fillText(b.label,b.x+16,b.y+40,b.w-30);
  }
  c.fillStyle=recording.error?'#ffb4a6':'#c8f6eb';c.font='23px sans-serif';
  c.fillText(`Recording: ${recording.state} · ${recording.frames||0} frames${recording.error?' · '+recording.error:''}`,35,700,1030);
  hudTexture.needsUpdate=true;
}

async function enterXR() {
  if (session) return;
  let next;
  try {
    next=await navigator.xr.requestSession('immersive-ar',{requiredFeatures:['local-floor']});
    session=next;firstFrame=true;lastFrame=null;trackingInterrupted('Release both side grips');
    orbit.enabled=false;grid.visible=false;hud.visible=true;document.body.classList.add('xr-active');
    next.addEventListener('visibilitychange',()=>trackingInterrupted('Session focus changed; release grips'));
    next.addEventListener('end',()=>{
      trackingInterrupted('XR session ended; last target retained');session=null;hud.visible=false;ray.visible=false;grid.visible=true;
      orbit.enabled=true;document.body.classList.remove('xr-active');
    },{once:true});
    await renderer.xr.setSession(next);
    renderer.xr.getReferenceSpace().addEventListener('reset',referenceSpaceReset);
  } catch(error) {
    if (next) await next.end().catch(()=>{});
    session=null;hud.visible=false;ray.visible=false;grid.visible=true;orbit.enabled=true;
    document.body.classList.remove('xr-active');
    $('control-status').textContent=`Passthrough unavailable: ${error.message}`;
  }
}

function resize() {
  if (renderer.xr.isPresenting) return;
  const {width,height}=$('canvas-host').getBoundingClientRect();
  renderer.setSize(width,height);camera.aspect=width/height;camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe($('canvas-host'));window.addEventListener('resize',resize);resize();
$('enter-xr').onclick=enterXR;$('recenter').onclick=recenter;
$('hold-both').onclick=()=>holdAll('Both arms holding; release grips',true);$('stop-both').onclick=()=>stopAll();
for (const side of sides) {
  $('start-'+side).onclick=()=>toggleArm(side);
  $('reset-'+side).onclick=()=>returnToReset(side);
}
window.addEventListener('blur',()=>trackingInterrupted('Window focus lost; release grips'));
document.addEventListener('visibilitychange',()=>{if(document.hidden)trackingInterrupted('Tab hidden; release grips');});
window.neroStatus=()=>({dual:true,geometryVerified,controllers,
  arms:Object.fromEntries(sides.map(s=>[s,{connected:arms[s]?.client.ready,following:arms[s]?.clutch.engaged,
    feedbackFresh:hasLiveFeedback(s),modelVisible:arms[s]?.root.visible,
    channel:arms[s]?.channel,status:arms[s]?.status,motion:arms[s]?.state}]))});

function updateVisuals(renderDt) {
  for (const side of sides) {
    const a=arms[side]; if (!a) continue;
    a.root.visible=hasLiveFeedback(side);
    if (!a.root.visible) continue;
    const alpha=feedbackSmoothingMs>0?1-Math.exp(-renderDt/(feedbackSmoothingMs/1000)):1;
    a.display.q=a.display.q.map((q,i)=>q+alpha*(a.kinematics.q[i]-q));
    a.display.gripper+=alpha*(a.kinematics.gripper-a.display.gripper);
    a.visual.update(a.display.forward());
  }
}

async function init() {
  const [config,model]=await Promise.all([fetch('/dual-config').then(r=>r.json()),fetch('assets/nero/model.json').then(r=>r.json())]);
  geometryVerified=config.geometry_verified;
  feedbackSmoothingMs=config.feedback_smoothing_ms??25;
  const geometryReady=config.geometry_ready??geometryVerified;
  $('setup-status').textContent='Direct 1:1 following · release side grip to hold';
  for (const side of sides) {
    const cfg=config.arms[side],root=new THREE.Group();root.visible=false;rig.add(root);
    const xyz=cfg.base_xyz_m||[0,side==='left'?.35:-.35,0];
    root.matrixAutoUpdate=false;
    root.matrix.copy(conversion).multiply(new THREE.Matrix4().makeTranslation(...xyz))
      .multiply(new THREE.Matrix4().makeRotationZ(cfg.base_yaw_rad||0));
    const kinematics=new NeroKinematics(model),display=new NeroKinematics(model),visual=new NeroVisual(model,root);
    const arm={root,kinematics,display,visual,channel:cfg.can_interface,
      clutch:new PoseClutch(side,{smoothingMs:config.target_smoothing_ms??18}),status:'Disarmed',state:null,
      feedbackAvailable:false,feedbackAt:0,resetPendingEpoch:null,resetNeedsRelease:false};
    arm.client=new MotionClient(message=>{
      const fresh=message.hardware?.feedback_fresh===true &&
        Array.isArray(message.q) && message.q.length===7 && message.q.every(Number.isFinite);
      if (fresh) {
        // First feedback, including after an outage, must not animate from a default pose.
        if (!hasLiveFeedback(side)) {arm.display.q=[...message.q];arm.display.gripper=message.closure;}
        arm.kinematics.q=[...message.q];arm.kinematics.gripper=message.closure;
        arm.feedbackAt=performance.now();
      }
      arm.feedbackAvailable=fresh;arm.state=message;
      updateResetRequest(arm,message);
      arm.status=message.status;
      const now=performance.now();
      if (now-lastUI>100) {updateUI();lastUI=now;}
    },reason=>{arm.resetPendingEpoch=null;arm.status=reason;},error=>{arm.resetPendingEpoch=null;arm.status=error;},`/ws/${side}`);
    arms[side]=arm;
    $(side+'-title').textContent=`${side[0].toUpperCase()+side.slice(1)} controller → ${cfg.can_interface}`;
    await visual.load();
    for (const {mesh} of visual.links.values()) {mesh.material.emissive.setHex(side==='left'?0x1a294a:0x173e36);mesh.material.emissiveIntensity=.6;}
  }
  $('mapping-label').textContent=sides.map(s=>`${s} → ${arms[s].channel}`).join(' · ');
  rig.updateMatrixWorld(true);
  await Promise.all(sides.map(s=>arms[s].client.connect()));
  $('loading').hidden=true;
  const supported=Boolean(isSecureContext&&navigator.xr&&await navigator.xr.isSessionSupported('immersive-ar'));
  $('enter-xr').disabled=!supported;$('enter-xr').textContent=supported?'Enter passthrough':'Passthrough unavailable';
  if (new URLSearchParams(location.search).has('test')) window.neroDualTest={arms,processXR,processMenu,hud,renderer,menuAction,returnToReset,canReset,holdAll,stopAll,rig,updateUI,updateVisuals,referenceSpaceReset,
    setFirstFrame:value=>{firstFrame=value;},get controllers(){return controllers;}};
  renderer.setAnimationLoop((time,frame)=>{
    // Quest can keep multiple browser panels "visible". An unfocused flat
    // panel must not spend a full XR frame budget rendering another scene.
    if (!session&&!document.hasFocus()&&lastFrame!==null&&time-lastFrame<200) return;
    if (session&&lastFrame!==null&&(time-lastFrame>150||time<=lastFrame)) trackingInterrupted('Frame interrupted; release grips');
    if (session&&frame) processXR(frame,session,time);else orbit.update();
    const renderDt=lastFrame===null?0:Math.max(0,(time-lastFrame)/1000);
    lastFrame=time;
    updateVisuals(renderDt);
    if (time-lastUI>100) {updateUI();lastUI=time;}
    if (session) {const head=renderer.xr.getCamera();hud.position.copy(head.position).add(new THREE.Vector3(0,-.03,-1.25).applyQuaternion(head.quaternion));hud.quaternion.copy(head.quaternion);}
    frameCount++;if(time-fpsTime>1000){$('fps').textContent=`${Math.round(frameCount*1000/(time-fpsTime))} fps`;frameCount=0;fpsTime=time;}
    renderer.render(scene,camera);
  });
}
init().catch(error=>{$('loading').textContent=`Could not initialize dual control: ${error.message}`;console.error(error);});
