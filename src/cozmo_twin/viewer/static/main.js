import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { makeRig, applyPose, fallbackBox, fitModel, sheetGeometry, wToV } from './scene.js';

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
const trail = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0xffa94d }));
trail.frustumCulled = false;
scene.add(trail);
function setTrail(poses) {
  const pts = poses.filter((p) => p.ok && p.pos_mm).map((p) => wToV([p.pos_mm[0], p.pos_mm[1], 1.2]));
  trail.geometry.setFromPoints(pts);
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
    `<dt>reproj</dt><dd>${f1(d.reproj_px, 2)} px</dd><dt>dots</dt><dd>${d.n_markers ?? '-'}</dd>`;
}
let last = null;
function show(p, history) {
  rig.group.visible = !!p.ok;
  if (p.ok) {
    applyPose(rig, p);
    if ($('follow').checked) { // keep the orbit centred on the robot without jumping the camera
      const delta = rig.group.position.clone().sub(controls.target);
      controls.target.add(delta);
      camera.position.add(delta);
    }
  }
  setTrail(history);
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
    row.innerHTML = `<span>${p.frame}</span><span class="${p.ok ? '' : 'x'}">${p.ok ? (p.diag?.reproj_px ?? '') + ' px' : 'no pose'}</span>`;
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

// ---- live poses (twin synth, later twin track --live)
const live = [];
function connect() {
  const ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onmessage = (e) => {
    const p = JSON.parse(e.data);
    if (mode === 'folder') { mode = 'live'; $('pagerbox').hidden = true; }
    live.push(p);
    if (live.length > 400) live.shift();
    show(p, live);
    readout(p, '(live)');
    $('shotnote').hidden = false;
    $('shot').hidden = true;
  };
  ws.onclose = () => setTimeout(connect, 2000);
}
connect();

renderer.setAnimationLoop(() => {
  controls.update();
  renderer.render(scene, camera);
});
