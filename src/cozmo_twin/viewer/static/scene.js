// scene maths, no DOM so it can be tested in node. units: mm.
// W world (X right, Y toward the wall, Z up) -> V viewer (x, z, -y); same as core/frames.py.
import * as THREE from 'three';

export const wToV = ([x, y, z]) => new THREE.Vector3(x, z, -y);
// wxyz quaternion in W -> three.js quaternion in V
export const quatWToV = ([w, x, y, z]) => new THREE.Quaternion(x, z, -y, w);

export const COLORS = { pink: 0xff4fa3, green: 0x2ecc40, yellow: 0xffd400 };

// the glb is exported with Blender's default +Y up: robot front = +Z, left = +X, up = +Y.
// the rig's front is +X (world X at yaw 0), so the model turns +90 degrees about Y.
export const MODEL_YAW = Math.PI / 2;

// a flat sheet from world-space origin / u / v vectors. uv (0,0) is the sheet's lower-left.
export function sheetGeometry(face) {
  const o = face.origin, u = face.u, v = face.v;
  const at = (a, b) => wToV(o.map((c, i) => c + u[i] * a * face.width_mm + v[i] * b * face.height_mm));
  const p = [at(0, 0), at(1, 0), at(1, 1), at(0, 1)];
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(p.flatMap((q) => q.toArray()), 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute([0, 0, 1, 0, 1, 1, 0, 1], 2));
  g.setIndex([0, 1, 2, 0, 2, 3]);
  return g;
}

// the robot is two groups: `group` is placed and rotated by the pose (viewer axes, front +X);
// `frame` inside it is the robot frame (x front, y left, z up) so dots use their config values.
export function makeRig(robot) {
  const group = new THREE.Group();
  const frame = new THREE.Group();
  frame.rotation.x = -Math.PI / 2; // robot frame -> viewer axes, same as wToV
  group.add(frame);
  const holder = new THREE.Group(); // the glb goes here
  holder.rotation.y = MODEL_YAW;
  group.add(holder);

  const stickers = new THREE.Group();
  const mats = [];
  for (const m of robot.markers) {
    const side = Math.abs(m.pos[1]) > 1;
    const normal = side ? new THREE.Vector3(0, Math.sign(m.pos[1]), 0) : new THREE.Vector3(0, 0, 1);
    const mat = new THREE.MeshBasicMaterial({ color: COLORS[m.color] ?? 0xffffff, side: THREE.DoubleSide });
    mats.push(mat);
    const disc = new THREE.Mesh(new THREE.CircleGeometry(6.5, 32), mat);
    disc.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), normal);
    disc.position.set(...m.pos).addScaledVector(normal, 0.3);
    disc.name = m.name;
    stickers.add(disc);
  }
  frame.add(stickers);
  const axes = new THREE.AxesHelper(40); // red = front, green = left, blue = up
  axes.name = 'axes';
  frame.add(axes);
  return { group, frame, holder, stickers, stickerMats: mats, fallback: null };
}

// a box with a nose arrow, used until / unless a glb loads
export function fallbackBox(sizeMm) {
  const [l, w, h] = sizeMm ?? [101.6, 57.15, 69.85];
  const g = new THREE.Group();
  g.add(new THREE.Mesh(new THREE.BoxGeometry(l, h, w), new THREE.MeshStandardMaterial({ color: 0xb8c0cc })));
  const nose = new THREE.Mesh(new THREE.ConeGeometry(8, 22, 16), new THREE.MeshStandardMaterial({ color: 0x2a6df4 }));
  nose.rotation.z = -Math.PI / 2;
  nose.position.x = l / 2 + 11;
  g.add(nose);
  return g;
}

export function applyPose(rig, pose) {
  rig.group.position.copy(wToV(pose.pos_mm));
  if (pose.quat_wxyz) rig.group.quaternion.copy(quatWToV(pose.quat_wxyz));
  else rig.group.quaternion.setFromAxisAngle(new THREE.Vector3(0, 1, 0), (pose.yaw_deg * Math.PI) / 180);
}

// center the model's bounding box on the origin and scale its length to the real robot.
// model = glTF root. returns what it did so the page can show it.
export function fitModel(model, sizeMm, scaleOverride) {
  const wrap = new THREE.Group(); // parentless, so world == local
  wrap.add(model);
  const raw = new THREE.Box3().setFromObject(wrap).getSize(new THREE.Vector3());
  const scale = scaleOverride ?? (sizeMm ? sizeMm[0] / raw.z : 1000); // glb front is +Z; else metres
  model.scale.setScalar(scale);
  wrap.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(wrap);
  model.position.sub(box.getCenter(new THREE.Vector3()));
  wrap.remove(model);
  const s = box.getSize(new THREE.Vector3());
  return { scale, length: s.z, width: s.x, height: s.y };
}
