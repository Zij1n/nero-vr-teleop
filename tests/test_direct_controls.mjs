import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import * as THREE from '../web/vendor/three.module.js';

const source=readFileSync(new URL('../web/control.js',import.meta.url),'utf8')
  .replace(/^import .*;\n/gm,'').replaceAll('export ','');
const {PoseClutch}=new Function('THREE','clamp',source+'\nreturn {PoseClutch};')(THREE,(v,a,b)=>Math.max(a,Math.min(b,v)));
const pose=(x=0,y=0,z=0,angle=0)=>({position:new THREE.Vector3(x,y,z),
  quaternion:new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0,0,1),angle)});
const actual=pose(.2,.1,.3);
const clutch=new PoseClutch('left',{smoothingMs:999});
const update=(p,time,grip=true,precision=false)=>clutch.update({pose:p,time,grip,precision,trigger:0},actual);
update(pose(),0);
let target=update(pose(1.2,0,-.8,2.0),1000,true,true);
assert.ok(target.position.distanceTo(new THREE.Vector3(1.4,.1,-.5))<1e-10);
assert.ok(target.quaternion.angleTo(pose(0,0,0,2).quaternion)<1e-10);
assert.equal(clutch.engaged,true);
assert.equal(update(null,1010),null);
assert.equal(clutch.engaged,true);
target=update(pose(1.3,0,-.8,2.1),1020);
assert.ok(Math.abs(target.position.x-1.5)<1e-10);
clutch.reanchor();
const retained=target.position.clone();
target=update(pose(-10,2,5,1),1030);
assert.ok(target.position.distanceTo(retained)<1e-10);
assert.equal(update(null,1040,false),null);
assert.equal(clutch.engaged,false);
target=update(pose(5,5,5),1050);
assert.ok(target.position.distanceTo(actual.position)<1e-10);

const module=readFileSync(new URL('../web/dual-app.js',import.meta.url),'utf8');
const body=module.slice(module.indexOf('function processXR('),module.indexOf('\nfunction updateUI()'));
let holds=0,follows=0;
const arm={clutch:new PoseClutch('left'),client:{hold(){holds++;},follow(){follows++;},gripper(){}},
  root:{matrixWorld:new THREE.Matrix4()},kinematics:{forward:()=>actual},state:null};
const arms={left:arm};
const run=new Function('THREE','arms','actual',`
  const sides=['left','right'],controllers={};let firstFrame=false,previousRecenter=false;
  const renderer={xr:{getReferenceSpace:()=>({})}};
  const owned=side=>Boolean(arms[side]);
  const button=(source,index)=>source?.gamepad?.buttons?.[index]?.value||0;
  const trackedPose=(frame,source)=>frame.validPose?actual:null;
  const processMenu=()=>false,canReset=()=>false,recenter=()=>{},returnToReset=()=>{};
  const resetBusy=arm=>Boolean(arm?.resetPendingEpoch!=null||arm?.state?.returning_to_reset||arm?.state?.opening_gripper);
  const trackingInterrupted=()=>{};
  ${body}
  return processXR;
`)(THREE,arms,actual);
const controller={handedness:'left',gripSpace:{},gamepad:{mapping:'xr-standard',
  buttons:Array.from({length:6},()=>({value:0}))}};
controller.gamepad.buttons[1].value=1;
const session={visibilityState:'visible',inputSources:[controller]};
const frame={validPose:true,getViewerPose:()=>({}),getPose:()=>({})};
run(frame,session,0);
assert.equal(follows,1);assert.equal(holds,0);
frame.validPose=false;
run(frame,session,1000);
assert.equal(holds,0);
session.visibilityState='hidden';
run(frame,session,1100);
assert.equal(holds,0);
controller.gamepad.buttons[1].value=0;
run(frame,session,1200);
assert.equal(holds,1);

const clientSource=readFileSync(new URL('../web/motion-client.js',import.meta.url),'utf8')
  .replaceAll('export ','');
let now=0;
const {MotionClient}=new Function('performance',clientSource+'\nreturn {MotionClient};')({now:()=>now});
const client=new MotionClient(()=>{},()=>{});
client.hardware={control_hz:60};
const commands=[];
client.send=(type,data)=>commands.push({type,...data});
client.gripper(1);
now=10;client.gripper(.75);
assert.equal(commands.length,1);
now=20;client.gripper(.5);
now=40;client.gripper(0);
assert.deepEqual(commands,[{type:'gripper',closure:1},{type:'gripper',closure:.5},{type:'gripper',closure:0}]);
console.log('Direct control checks passed: 1:1 mapping, no travel/rate clamp, no focus-loss stop, grip release holds, gripper uses arm command rate.');
