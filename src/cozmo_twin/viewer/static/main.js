import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { makeRig, fallbackBox, fitModel, sheetGeometry, wToV, quatWToV } from './scene.js';

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
if (params.get('demo')) document.body.classList.add('demo');

const [info, frames] = await Promise.all([
  fetch('/api/scene').then((r) => r.json()),
  fetch('/api/poses').then((r) => r.json()),
]);

// ---- renderer, camera, controls
const host = $('view');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
host.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x20242b);
const camera = new THREE.PerspectiveCamera(45, 1, 1, 5000);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
scene.add(new THREE.HemisphereLight(0xffffff, 0x445066, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
sun.position.set(120, 300, 200);
scene.add(sun);

function resize() {
  const w = host.clientWidth, h = host.clientHeight;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(host);
resize();

// ---- the L: two checkerboard sheets
function checkerTexture(f) {
  const k = 4; // pixels per mm
  const W = Math.round(f.width_mm * k), H = Math.round(f.height_mm * k);
  const c = document.createElement('canvas');
  c.width = W; c.height = H;
  const g = c.getContext('2d');
  g.fillStyle = '#fff'; g.fillRect(0, 0, W, H);
  g.fillStyle = '#111';
  const mx = (f.width_mm - f.squares_x * f.square_x_mm) / 2; // pattern is centred, as in board.py
  const my = (f.height_mm - f.squares_y * f.square_y_mm) / 2;
  for (let i = 0; i < f.squares_x; i++)
    for (let j = 0; j < f.squares_y; j++)
      if ((i + j) % 2 === 0) // lower-left square is black
        g.fillRect((mx + i * f.square_x_mm) * k, H - (my + (j + 1) * f.square_y_mm) * k, f.square_x_mm * k, f.square_y_mm * k);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  return t;
}
const sheets = {};
for (const f of [info.floor, info.wall]) {
  const geo = sheetGeometry(f);
  const mesh = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ map: checkerTexture(f), side: THREE.DoubleSide }));
  mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), new THREE.LineBasicMaterial({ color: 0x7a8394 })));
  scene.add(mesh);
  sheets[f.name] = mesh;
}
const grid = new THREE.GridHelper(600, 30, 0x4a5262, 0x2f3540);
grid.position.set(95, -0.6, -63);
scene.add(grid);

// ---- robot
const rig = makeRig(info.robot);
rig.group.visible = false;
scene.add(rig.group);
const sizeMm = info.robot.size_mm;

// ---- truth ghost: where the robot was really put (records from `twin validate run` carry `truth`)
const ghost = new THREE.Group();
ghost.visible = false;
{
  const [l, w, h] = sizeMm ?? [101.6, 57.15, 69.85];
  const material = new THREE.LineBasicMaterial({ color: 0x00e5ff });
  ghost.add(new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(l, h, w)), material));
  const nose = [new THREE.Vector3(0, 0, 0), new THREE.Vector3(l * 0.8, 0, 0)];
  ghost.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(nose), material));
}
scene.add(ghost);
let ghostOn = true;
function setGhost(p) {
  const t = p.truth;
  ghost.visible = !!t && ghostOn;
  if (!t) return;
  ghost.position.copy(wToV(t.pos_mm));
  ghost.rotation.y = (t.yaw_deg * Math.PI) / 180; // a yaw about world +Z is the same angle about viewer +Y
}
const scaleParam = params.get('scale') ? parseFloat(params.get('scale')) : undefined;
let modelRoot = null;
function useFallback(why) {
  rig.fallback = fallbackBox(sizeMm);
  rig.group.add(rig.fallback);
  $('modelinfo').textContent = `box stand-in (${why}). put the model at viewer/static/robot.glb`;
}
if (info.model) {
  new GLTFLoader().load('/model.glb', (gltf) => {
    modelRoot = gltf.scene;
    const fit = fitModel(modelRoot, sizeMm, scaleParam);
    rig.holder.add(modelRoot);
    const f = (n) => n.toFixed(1);
    const want = sizeMm ? ` / robot.toml ${sizeMm.map(f).join(' x ')}` : '';
    $('modelinfo').textContent = `model ${f(fit.length)} x ${f(fit.width)} x ${f(fit.height)} mm (L x W x H)${want}, scale ${fit.scale.toPrecision(4)}`;
    applyOpacity();
  }, undefined, () => useFallback('glb failed to load'));
} else useFallback('no glb found');

// ---- trail
// a three.js position buffer cannot grow, so allocate it once and move the draw range
const MAX_TRAIL = 5000;
const trailPos = new THREE.BufferAttribute(new Float32Array(MAX_TRAIL * 3), 3);
trailPos.setUsage(THREE.DynamicDrawUsage);
const trail = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0xffa94d }));
trail.geometry.setAttribute('position', trailPos);
trail.geometry.setDrawRange(0, 0);
trail.frustumCulled = false;
scene.add(trail);
function setTrail(poses) {
  const pts = poses.filter((p) => p.ok && p.pos_mm).slice(-MAX_TRAIL).map((p) => wToV([p.pos_mm[0], p.pos_mm[1], 1.2]));
  pts.forEach((v, i) => trailPos.setXYZ(i, v.x, v.y, v.z));
  trail.geometry.setDrawRange(0, pts.length);
  trailPos.needsUpdate = true;
}

// ---- views
const floorCenter = wToV([info.floor.width_mm / 2, info.floor.height_mm / 2, 0]);
const views = { front: [0, 110, 190], top: [0, 280, 0.01], side: [260, 70, 0], iso: [150, 140, 150] };
function setView(name) {
  const target = $('follow').checked && rig.group.visible ? rig.group.position : floorCenter;
  controls.target.copy(target);
  camera.position.copy(target).add(new THREE.Vector3(...views[name]));
}
setView('front');
document.querySelectorAll('[data-view]').forEach((b) => (b.onclick = () => setView(b.dataset.view)));

// ---- toggles
const showing = {
  floor: (v) => (sheets.floor.visible = v), wall: (v) => (sheets.wall.visible = v),
  stickers: (v) => (rig.stickers.visible = v), grid: (v) => (grid.visible = v), trail: (v) => (trail.visible = v),
  model: (v) => { rig.holder.visible = v; if (rig.fallback) rig.fallback.visible = v; },
  axes: (v) => (rig.frame.getObjectByName('axes').visible = v),
  truth: (v) => { ghostOn = v; if (last) setGhost(last); },
};
document.querySelectorAll('[data-show]').forEach((box) => (box.onchange = () => showing[box.dataset.show](box.checked)));
$('xray').onchange = () => {
  const on = $('xray').checked;
  rig.stickers.children.forEach((d) => { d.material.depthTest = !on; d.renderOrder = on ? 10 : 0; });
};
function applyOpacity() {
  const a = parseFloat($('opacity').value);
  modelRoot?.traverse((o) => {
    for (const m of [].concat(o.material ?? [])) { m.transparent = a < 1; m.opacity = a; m.depthWrite = a >= 1; }
  });
}
$('opacity').oninput = applyOpacity;

// ---- poses
let mode = frames.length ? 'folder' : 'live';
let index = 0;
const f1 = (v, d = 1) => (v == null ? '-' : v.toFixed(d));
function readout(p, extra = '') {
  const d = p.diag ?? {};
  $('readout').innerHTML =
    `<dt>frame</dt><dd>${p.frame ?? '-'} ${extra}</dd>` +
    `<dt>status</dt><dd><span class="badge ${p.ok ? 'ok' : 'bad'}">${p.ok ? 'ok' : 'no pose'}</span> ${p.reason ?? ''}</dd>` +
    (p.ok
      ? `<dt>x, y</dt><dd>${f1(p.pos_mm[0])}, ${f1(p.pos_mm[1])} mm</dd><dt>yaw</dt><dd>${f1(p.yaw_deg)}&deg;</dd>`
      : '') +
    (p.truth
      ? `<dt>truth</dt><dd>${f1(p.truth.pos_mm[0])}, ${f1(p.truth.pos_mm[1])} mm, yaw ${f1(p.truth.yaw_deg)}&deg; <small>${p.truth.group}</small></dd>`
      : '') +
    (p.err
      ? `<dt>error</dt><dd>${f1(p.err.pos_mm, 2)} mm (dx ${f1(p.err.dx, 2)}, dy ${f1(p.err.dy, 2)}) &middot; yaw ${p.err.yaw_deg >= 0 ? '+' : ''}${f1(p.err.yaw_deg, 2)}&deg;</dd>`
      : '') +
    (d.tilt_deg != null ? `<dt>6-DOF</dt><dd>tilt ${f1(d.tilt_deg)}&deg; &middot; dz ${f1(d.z_offset_mm)} mm</dd>` : '') +
    `<dt>reproj</dt><dd>${f1(d.reproj_px, 2)} px</dd><dt>dots</dt><dd>${d.n_markers ?? '-'}</dd>` +
    (d.fps != null ? `<dt>rate</dt><dd>${f1(d.fps)} fps &middot; ${f1(d.ms, 0)} ms &middot; ${d.mode}</dd>` : '');
}
let last = null;
const target = { pos: new THREE.Vector3(), quat: new THREE.Quaternion() };
const SMOOTH_RATE = 16; // 1/s, about a 60 ms time constant
const HOLD_MS = 500; // live: keep showing the last pose through short dropouts
const STALL_MS = 1500; // live: no records at all for this long = the tracker is stuck
const smoothing = () => mode === 'live' && $('smooth').checked;
function poseTarget(p) {
  target.pos.copy(wToV(p.pos_mm));
  if (p.quat_wxyz) target.quat.copy(quatWToV(p.quat_wxyz));
  else target.quat.setFromAxisAngle(new THREE.Vector3(0, 1, 0), (p.yaw_deg * Math.PI) / 180);
}
function show(p, history, hold = false) {
  const wasVisible = rig.group.visible;
  if (!hold) rig.group.visible = !!p.ok;
  if (p.ok) {
    poseTarget(p);
    if (!smoothing() || !wasVisible) { // folder stepping, or the robot just (re)appeared: no glide
      rig.group.position.copy(target.pos);
      rig.group.quaternion.copy(target.quat);
    }
  }
  setTrail(history);
  setGhost(p);
  last = p;
}

function showFrame(i) {
  index = Math.max(0, Math.min(frames.length - 1, i));
  const p = frames[index];
  show(p, frames.slice(0, index + 1));
  readout(p, `(${index + 1} / ${frames.length})`);
  $('slider').value = index;
  [...$('list').children].forEach((el, k) => el.classList.toggle('on', k === index));
  $('list').children[index]?.scrollIntoView({ block: 'nearest' });
  const img = $('shot');
  img.hidden = false;
  $('shotnote').hidden = true;
  img.onerror = () => { img.hidden = true; $('shotnote').hidden = false; };
  img.src = `/frames/${encodeURIComponent(p.frame)}.png`;
}

if (frames.length) {
  $('slider').max = frames.length - 1;
  frames.forEach((p, k) => {
    const row = document.createElement('div');
    row.innerHTML = `<span>${p.frame}</span><span class="${p.ok ? '' : 'x'}">${p.ok ? (p.err ? p.err.pos_mm.toFixed(1) + ' mm' : (p.diag?.reproj_px ?? '') + ' px') : 'no pose'}</span>`;
    row.onclick = () => showFrame(k);
    $('list').appendChild(row);
  });
  $('prev').onclick = () => showFrame(index - 1);
  $('next').onclick = () => showFrame(index + 1);
  $('slider').oninput = () => showFrame(+$('slider').value);
  addEventListener('keydown', (e) => {
    if (mode !== 'folder') return;
    if (e.key === 'ArrowLeft') showFrame(index - 1);
    else if (e.key === 'ArrowRight') showFrame(index + 1);
    else if (e.key === 'Home') showFrame(0);
    else if (e.key === 'End') showFrame(frames.length - 1);
  });
  showFrame(0);
} else {
  $('pagerbox').hidden = true;
  readout({ ok: false, frame: '-', reason: 'waiting for poses (live / synth)' });
}

// ---- live poses (twin track --live, twin synth)
const live = [];
let lastOk = 0, lastMsg = performance.now(), stalled = false, sawLive = false;
if (info.live) { // the annotated camera view, streamed as MJPEG
  const img = $('shot');
  img.hidden = false;
  $('shotnote').hidden = true;
  img.onerror = () => setTimeout(() => (img.src = `/live.mjpg?t=${Date.now()}`), 1000);
  img.src = '/live.mjpg';
}
function connect() {
  const ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onmessage = (e) => {
    const p = JSON.parse(e.data);
    const now = performance.now();
    lastMsg = now; stalled = false; sawLive = true;
    if (mode === 'folder') { mode = 'live'; $('pagerbox').hidden = true; }
    live.push(p);
    if (live.length > 400) live.shift();
    if (p.ok) lastOk = now;
    const hold = !p.ok && rig.group.visible && now - lastOk < HOLD_MS;
    show(p, live, hold);
    readout(p, hold ? '(live, holding last pose)' : '(live)');
    if (!info.live) { $('shotnote').hidden = false; $('shot').hidden = true; }
  };
  ws.onclose = () => setTimeout(connect, 2000);
}
connect();

const clock = new THREE.Clock();
renderer.setAnimationLoop(() => {
  const dt = Math.min(clock.getDelta(), 0.1);
  if (rig.group.visible) {
    if (smoothing()) {
      const k = 1 - Math.exp(-SMOOTH_RATE * dt);
      rig.group.position.lerp(target.pos, k);
      rig.group.quaternion.slerp(target.quat, k);
    }
    if ($('follow').checked) { // keep the orbit centred on the robot without jumping the camera
      const delta = rig.group.position.clone().sub(controls.target);
      controls.target.add(delta);
      camera.position.add(delta);
    }
  }
  if (mode === 'live' && sawLive && !stalled && performance.now() - lastMsg > STALL_MS) {
    stalled = true;
    rig.group.visible = false;
    readout({ ok: false, frame: '-', reason: 'no data from the tracker (stopped, or the camera stalled)' });
  }
  controls.update();
  renderer.render(scene, camera);
});
