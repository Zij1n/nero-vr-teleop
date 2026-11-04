import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import * as THREE from '../web/vendor/three.module.js';

const control=readFileSync(new URL('../web/control.js',import.meta.url),'utf8')
  .replace(/^import .*;\n/gm,'').replaceAll('export ','');
const {PoseClutch}=new Function('THREE','clamp',control+'\nreturn {PoseClutch};')(
  THREE,(v,a,b)=>Math.max(a,Math.min(b,v)));
const source=readFileSync(new URL('../web/dual-app.js',import.meta.url),'utf8');
const actions=source.slice(source.indexOf('function holdSide('),source.indexOf('function processMenu('));
const xr=source.slice(source.indexOf('function processXR('),source.indexOf('\nfunction updateUI()'));
const actual={position:new THREE.Vector3(.2,.1,.3),quaternion:new THREE.Quaternion()};

function fixture() {
  const arms={},sent={left:[],right:[]},clock={now:100};
  for (const side of ['left','right']) {
    const client={ready:true,epoch:1,mode:'target',hardware:{feedback_fresh:true,
      owned_by_this_client:true,armed:true,resetting:false,reset_pose_blockers:[],start_blockers:[]},
      resetPose(){this.epoch++;this.mode='hold';sent[side].push('reset_pose');},
      arm(){this.epoch++;this.hardware.owned_by_this_client=true;sent[side].push('arm');},
      disarm(){this.epoch++;this.mode='hold';this.hardware.owned_by_this_client=false;sent[side].push('disarm');},
      hold(force){if(this.mode==='hold'&&!force)return;this.epoch++;this.mode='hold';sent[side].push('hold');},
      follow(){this.mode='target';sent[side].push('target');},
      gripper(value){sent[side].push(['gripper',value]);}};
    arms[side]={client,clutch:new PoseClutch(side),root:{matrixWorld:new THREE.Matrix4()},
      kinematics:{forward:()=>actual},feedbackAvailable:true,feedbackAt:100,
      state:{returning_to_reset:false},resetPendingEpoch:null,resetNeedsRelease:false};
  }
  const api=new Function('THREE','arms','actual','clock',`
    const sides=['left','right'],controllers={};let firstFrame=false,previousRecenter=false;
    const performance={now:()=>clock.now};
    const renderer={xr:{getReferenceSpace:()=>({})}};
    const button=(source,index)=>source?.gamepad?.buttons?.[index]?.value||0;
    const trackedPose=(frame,source)=>frame.tracked[source.handedness]?actual:null;
    const processMenu=()=>false;
    ${actions}
    ${xr}
    return {returnToReset,canReset,resetBusy,updateResetRequest,processXR,menuAction,menuButtons};
  `)(THREE,arms,actual,clock);
  const controllers=['left','right'].map(side=>({handedness:side,gripSpace:side,
    gamepad:{mapping:'xr-standard',buttons:Array.from({length:6},()=>({value:0}))}}));
  const frame={tracked:{left:true,right:true},getViewerPose:()=>({}),
    getPose:side=>frame.tracked[side]?{}:null};
  const session={visibilityState:'visible',inputSources:controllers};
  const tick=()=>api.processXR(frame,session,clock.now++);
  return {arms,sent,api,controllers,frame,session,tick};
}

{
  const {arms,sent,api,controllers,session,tick}=fixture();
  controllers[0].gamepad.buttons[1].value=1;
  controllers[0].gamepad.buttons[0].value=.8;
  api.returnToReset('left');
  assert.deepEqual(sent.left,['reset_pose']);assert.deepEqual(sent.right,[]);
  assert.equal(api.canReset('left'),false);
  api.returnToReset('left');tick();
  assert.deepEqual(sent.left,['reset_pose']); // No duplicate request, target, or gripper write before acknowledgement.
  api.updateResetRequest(arms.left,{epoch:1});
  assert.notEqual(arms.left.resetPendingEpoch,null);
  arms.left.state.returning_to_reset=true;
  api.updateResetRequest(arms.left,{epoch:2});
  assert.equal(arms.left.resetPendingEpoch,null);
  session.visibilityState='hidden';controllers[0].gamepad.buttons[1].value=0;tick();
  assert.deepEqual(sent.left,['reset_pose']); // Releasing a grip during an automatic reset does not cancel it.
  session.visibilityState='visible';controllers[0].gamepad.buttons[1].value=1;
  arms.left.state.returning_to_reset=false;tick();
  assert.deepEqual(sent.left,['reset_pose']); // Still-held grip cannot resume tracking after completion.
  controllers[0].gamepad.buttons[1].value=0;tick();
  assert.deepEqual(sent.left,['reset_pose']); // Held trigger cannot open or close the gripper as a reset side effect.
  controllers[0].gamepad.buttons[0].value=0;tick();
  assert.deepEqual(sent.left.at(-1),['gripper',0]);
  controllers[0].gamepad.buttons[1].value=1;tick();
  assert.ok(sent.left.includes('target'));
}

{
  const {sent,api,controllers,tick}=fixture();
  controllers.forEach(c=>c.gamepad.buttons[5].value=1);tick();
  assert.ok(!sent.left.includes('reset_pose')&&!sent.right.includes('reset_pose'));
  controllers.forEach(c=>c.gamepad.buttons[5].value=0);tick();
  controllers[0].gamepad.buttons[5].value=1;tick();tick();tick();
  assert.equal(sent.left.filter(s=>s==='reset_pose').length,1);
  assert.equal(sent.right.filter(s=>s==='reset_pose').length,0);
  controllers[1].gamepad.buttons[5].value=1;tick();
  assert.equal(sent.right.filter(s=>s==='reset_pose').length,1);
  api.menuAction('left');
  assert.equal(sent.left.at(-1),'disarm'); // Start/Stop is a separate action, including during reset.
}

{
  const {arms,sent,api}=fixture();
  arms.left.client.hardware.reset_pose_blockers=['Hardware E-stop active'];
  api.returnToReset('left');assert.deepEqual(sent.left,[]);
  arms.left.client.hardware.reset_pose_blockers=[];
  arms.left.client.hardware.owned_by_this_client=false;
  api.returnToReset('left');assert.deepEqual(sent.left,[]);
  arms.left.client.hardware.armed=false;
  api.menuAction('reset-left');assert.deepEqual(sent.left,['reset_pose']);
}

console.log('Reset controls passed: Y/B routing, pending acknowledgement, independent arms, post-reset release, unchanged grippers, explicit Stop, hardware blockers.');
