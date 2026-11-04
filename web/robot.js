import * as THREE from 'three';
import { STLLoader } from './vendor/STLLoader.js';

const V = () => new THREE.Vector3();
const Q = () => new THREE.Quaternion();
export const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

// URDF fixed-axis roll/pitch/yaw: Rz(yaw) Ry(pitch) Rx(roll).
export function originMatrix({ xyz, rpy }) {
  return new THREE.Matrix4().compose(new THREE.Vector3(...xyz),
    Q().setFromEuler(new THREE.Euler(...rpy, 'ZYX')), new THREE.Vector3(1, 1, 1));
}

export function rotationError(target, current) {
  const d = target.clone().multiply(current.clone().invert()).normalize();
  if (d.w < 0) d.set(-d.x, -d.y, -d.z, -d.w);
  const s = Math.hypot(d.x, d.y, d.z);
  return s < 1e-9 ? V() : new THREE.Vector3(d.x, d.y, d.z).multiplyScalar(2 * Math.atan2(s, d.w) / s);
}

export class NeroKinematics {
  constructor(model) {
    this.model = model;
    this.arm = model.armJoints.map(name => model.joints.find(j => j.name === name));
    this.origins = new Map(model.joints.map(j => [j.name, originMatrix(j)]));
    this.q = [...model.home];
    this.gripper = 0; // closure: 0=open, 1=closed. URDF gripper is aperture in metres.
  }

  forward(q = this.q, closure = this.gripper) {
    const frames = new Map([['world', new THREE.Matrix4()]]), pivots = [], axes = [];
    const values = new Map(this.model.armJoints.map((n, i) => [n, q[i]]));
    values.set('gripper', 0.1 * (1 - closure));
    for (const joint of this.model.joints) {
      const frame = frames.get(joint.parent).clone().multiply(this.origins.get(joint.name));
      const index = this.model.armJoints.indexOf(joint.name);
      if (index >= 0) {
        pivots[index] = V().setFromMatrixPosition(frame);
        axes[index] = new THREE.Vector3(...joint.axis).transformDirection(frame);
      }
      let value = values.get(joint.name) || 0;
      if (joint.mimic) value = (values.get(joint.mimic.joint) || 0) * joint.mimic.multiplier + joint.mimic.offset;
      if (joint.type === 'revolute') frame.multiply(new THREE.Matrix4().makeRotationAxis(new THREE.Vector3(...joint.axis), value));
      if (joint.type === 'prismatic') frame.multiply(new THREE.Matrix4().makeTranslation(...joint.axis.map(v => v * value)));
      frames.set(joint.child, frame);
    }
    const tcp = frames.get(this.model.tcp.parent).clone().multiply(originMatrix(this.model.tcp));
    return { frames, pivots, axes, position: V().setFromMatrixPosition(tcp), quaternion: Q().setFromRotationMatrix(tcp) };
  }

  error(target) {
    const fk = this.forward();
    return { position: fk.position.distanceTo(target.position), orientation: rotationError(target.quaternion, fk.quaternion).length() };
  }
}

export class NeroVisual {
  constructor(model, root) {
    this.model = model;
    this.root = root;
    this.links = new Map();
  }

  async load(progress = () => {}) {
    const loader = new STLLoader();
    const visuals = this.model.links.flatMap(l => l.visuals.map(v => ({ ...v, link: l.name })));
    let done = 0;
    await Promise.all(visuals.map(async visual => {
      const geometry = await loader.loadAsync(visual.mesh);
      geometry.computeVertexNormals();
      const dark = ['base_link', 'link1', 'link3', 'link5', 'link7', 'gripper_base'].includes(visual.link);
      const mesh = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({
        color: dark ? 0x333d48 : 0xc4ccd2, metalness: 0.38, roughness: 0.42,
      }));
      mesh.matrixAutoUpdate = false;
      this.links.set(visual.link, { mesh, origin: originMatrix(visual) });
      this.root.add(mesh);
      progress(++done, visuals.length);
    }));
  }

  update(fk) {
    for (const [link, { mesh, origin }] of this.links) mesh.matrix.copy(fk.frames.get(link)).multiply(origin);
  }
}
