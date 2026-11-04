import * as THREE from 'three';
import { clamp, rotationError } from './robot.js';

export const copyPose = pose => ({ position: pose.position.clone(), quaternion: pose.quaternion.clone() });

export class PoseSmoother {
  constructor(timeConstantMs=0) { this.timeConstantMs=timeConstantMs;this.reset(); }
  reset() { this.pose=null;this.time=null; }
  update(pose,time) {
    if (!this.pose || this.time===null || time<=this.time || time-this.time>150) {
      this.pose=copyPose(pose);
    } else {
      const alpha=this.timeConstantMs>0?1-Math.exp(-(time-this.time)/this.timeConstantMs):1;
      this.pose.position.lerp(pose.position,alpha);
      this.pose.quaternion.slerp(pose.quaternion,alpha);
    }
    this.time=time;
    return copyPose(this.pose);
  }
}

// Grip defines the clutch. Controller displacement and rotation map 1:1.
export class PoseClutch {
  constructor(hand = 'right', options = {}) { this.hand = hand; this.reset(); }
  reset() {
    this.engaged = false;
    this.mustRelease = false;
    this.reanchorPending = false;
    this.lastTarget = null;
    this.reason = `Holding — squeeze ${this.hand} grip to move`;
  }
  interrupt(reason = 'Holding') { this.reset(); this.reason = reason; }
  reanchor() { this.reanchorPending = true; }
  update({pose, grip, trigger, time}, actual) {
    if (!grip) {
      this.engaged = false;
      this.reason = `Holding — squeeze ${this.hand} grip to move`;
      return null;
    }
    if (!pose || !Number.isFinite(time) ||
        ![...pose.position.toArray(), ...pose.quaternion.toArray()].every(Number.isFinite)) {
      this.reason = 'Waiting for controller pose';
      return null;
    }
    if (!this.engaged || this.reanchorPending) {
      this.handAnchor = copyPose(pose);
      this.toolAnchor = copyPose(this.reanchorPending && this.lastTarget ? this.lastTarget : actual);
      this.engaged = true;
      this.reanchorPending = false;
    }
    const position = this.toolAnchor.position.clone().add(pose.position.clone().sub(this.handAnchor.position));
    const quaternion = pose.quaternion.clone().multiply(this.handAnchor.quaternion.clone().invert())
      .multiply(this.toolAnchor.quaternion).normalize();
    this.lastTarget = {position:position.clone(), quaternion:quaternion.clone()};
    this.reason = 'Following · scale ×1';
    return {position, quaternion, closure:clamp(trigger || 0, 0, 1)};
  }
}

export function button(source, index) {
  return source?.gamepad?.buttons?.[index]?.value || 0;
}

export function trackedPose(frame, source, referenceSpace, worldToBase) {
  if (!source?.gripSpace) return null;
  const p = frame.getPose(source.gripSpace, referenceSpace);
  if (!p || p.emulatedPosition) return null;
  const matrix = new THREE.Matrix4().fromArray(p.transform.matrix).premultiply(worldToBase);
  return { position: new THREE.Vector3().setFromMatrixPosition(matrix), quaternion: new THREE.Quaternion().setFromRotationMatrix(matrix) };
}
