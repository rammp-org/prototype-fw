// STEM console 3D view: the v3.1 CAD (from the motion-study viewer, see
// tools/viewer_to_assets.py) posed by the rig's measured angles, with a
// see-through ghost of the target pose and a draggable swivel ring.
//
// The page's console script (shell.html) owns the device link and all the
// numbers. It talks to this module through window.STEM3D:
//   STEM3D.measured = {theta1, theta2, tilt, swivel} | null   (absolute crank
//       angles in the firmware's analysis frame, deg; tilt from level, + = seat
//       front up; swivel seat deg, + = left / CCW from above, NaN = unknown)
//   STEM3D.measuredLive = false: draw the measured pose grey (offline / stale)
//   STEM3D.target   = same | null, STEM3D.targetBad = bool (draw it red)
//   STEM3D.swivelLimits = [min, max]
//   STEM3D.onSwivelDrag(deg, done)   set by the console: the ring was dragged
//   STEM3D.version++ after any change (this module redraws on change)
// Frames: the viewer's CAD frame is x = rear, y = up, z = left of the seat;
// the firmware's analysis frame is x = forward, y = up, origin at motor M1, so
// x_cad = -x_fw and y_cad = y_fw + 64 (M1 sits 64 mm above the CAD origin).

import * as THREE from 'three';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';

const $ = (id) => document.getElementById(id);
const S = JSON.parse($('sceneData').textContent);
const DEG = Math.PI / 180;
const STATE = (window.STEM3D = window.STEM3D || {});
STATE.version = STATE.version || 0;

async function loadMesh() {
  const b64 = $('meshData').textContent.trim();
  const bin = Uint8Array.from(atob(b64), (c) => c.charCodeAt(0));
  const stream = new Blob([bin]).stream().pipeThrough(new DecompressionStream('gzip'));
  return await new Response(stream).arrayBuffer();
}

// ---------------------------------------------------------------- materials
function partStyle(name) { // [color, roughness, metalness], as the motion-study viewer
  const t = name.toLowerCase();
  if (t.endsWith('.step')) {
    if (t.includes('insert')) return [0x2f5d9e, 0.7, 0];
    if (t.includes('foam') || t.includes('headrest.') || t.includes('armrest_pad') || t.includes('cushion_lower')) return [0x33363b, 0.85, 0];
    if (/grip|knob|handle|button|cover|belt|switch/.test(t)) return [0x4a4e55, 0.6, 0.2];
    return [0x8c9299, 0.5, 0.6];
  }
  if (t.includes('phu-25h-110')) return [0x2f5d9e, 0.45, 0.3];
  if (t.includes('phu-25h stator')) return [0x27497a, 0.5, 0.3];
  if (t.includes('phu-25h rotor')) return [0x8fb3ea, 0.45, 0.4];
  if (t.includes('rmd')) return [0x33363b, 0.6, 0.3];
  if (t.includes('linkage')) return [0xd8792a, 0.55, 0.4];
  if (t.includes('lazy suzan inner race') || t.includes('lazy suzan plastic')) return [0xa8adb6, 0.5, 0.5];
  if (/lazy suzan|ring gear|middle bracket|motor mount|gas spring mount/.test(t)) return [0x8c9299, 0.5, 0.6];
  if (/gas spring|piston|rod |clevis/.test(t)) return [0x4a4e55, 0.5, 0.5];
  if (t.includes('spur gear')) return [0x9a9fa6, 0.45, 0.6];
  if (/spacer|bearing|shoulder/.test(t)) return [0xa8adb6, 0.4, 0.7];
  if (/screw|nut/.test(t)) return [0x5f6368, 0.5, 0.6];
  return [0x6f7580, 0.5, 0.6];
}
const ghostMat = {
  ok: new THREE.MeshStandardMaterial({color: 0x4aa8ff, emissive: 0x0b2a4a, transparent: true, opacity: 0.22, depthWrite: false, roughness: 0.8, metalness: 0}),
  bad: new THREE.MeshStandardMaterial({color: 0xf85149, emissive: 0x4a0b0b, transparent: true, opacity: 0.25, depthWrite: false, roughness: 0.8, metalness: 0}),
};
const unknownMat = new THREE.MeshStandardMaterial({color: 0x8a9099, transparent: true, opacity: 0.35, depthWrite: false, roughness: 0.9, metalness: 0});

// ---------------------------------------------------------------- kinematics
// Port of the motion-study viewer's pose solver: crank rotations thA (L1 about
// A = M1) and thB (L2 about B = M2) close the 4-bar at the coupler pin; the top
// (T) translates with the seat point E and tilts about it; the seat swivels
// about its ring axis; the pinion turns ratio x the seat.
const V = (a, z = 0) => new THREE.Vector3(a[0], a[1], a.length > 2 ? a[2] : z);
const Z = new THREE.Vector3(0, 0, 1), Y = new THREE.Vector3(0, 1, 0);
function rotAbout(axis, deg, p) {
  const m = new THREE.Matrix4().makeRotationAxis(axis, deg * DEG);
  const q = p.clone().applyMatrix4(m);
  return m.setPosition(p.clone().sub(q));
}
const J = S.joints, A = V(J.A), B = V(J.B), J1 = V(J.J1), J2 = V(J.J2), J3 = V(J.J3), E = V(J.E);
const seatAxis = new THREE.Vector3(S.axes.seat[0], 0, S.axes.seat[1]);
const springs = S.springs.map((s) => ({...s, pA: V(s.pA), pB: V(s.pB)}));
const angDeg = (from, to) => Math.atan2(to.y - from.y, to.x - from.x) / DEG;
// crank angles at the CAD pose (thA = thB = 0), as firmware angles: theta = 180 - viewer angle
const THETA1_CAD = 180 - angDeg(A, J1), THETA2_CAD = 180 - angDeg(B, J3);

function linkFit(p0, q0, p1, q1) { // the rigid motion taking segment p0-q0 to p1-q1 (in-plane)
  const d = angDeg(p0, q0) - angDeg(p1, q1);
  return new THREE.Matrix4().makeTranslation(p1.x - p0.x, p1.y - p0.y, 0).multiply(rotAbout(Z, -d, p0));
}
function solve(pose) { // pose: {thA, thB, tilt, swS} -> group matrices, or null (does not close)
  const M = {G: new THREE.Matrix4(), L1: rotAbout(Z, pose.thA, A), L2: rotAbout(Z, pose.thB, B)};
  const p1 = J1.clone().applyMatrix4(M.L1), p3 = J3.clone().applyMatrix4(M.L2);
  const d = p3.distanceTo(p1), l14 = S.lens.l14, l3 = S.lens.l3;
  const a = (l14 * l14 - l3 * l3 + d * d) / (2 * d), h2 = l14 * l14 - a * a;
  if (h2 < 0 || d < 1e-6) return null;
  const u = p3.clone().sub(p1).divideScalar(d), n = new THREE.Vector3(-u.y, u.x, 0).multiplyScalar(S.branch);
  const pin = p1.clone().add(u.multiplyScalar(a)).add(n.multiplyScalar(Math.sqrt(h2)));
  M.L4 = linkFit(J1, J2, p1, pin);
  M.L3 = linkFit(J3, J2, p3, pin);
  const e = E.clone().applyMatrix4(M.L4);
  M.T = rotAbout(Z, -(pose.tilt || 0), e).multiply(new THREE.Matrix4().makeTranslation(e.x - E.x, e.y - E.y, 0));
  const axis = seatAxis.clone().applyMatrix4(M.T); axis.y = 0;
  M.SEAT = rotAbout(Y, pose.swS || 0, axis).multiply(M.T);
  const pc = V(S.pinions.seat.centre).applyMatrix4(M.T); pc.y = 0;
  M.PIN_seatB = rotAbout(Y, (pose.swS || 0) * S.pinions.seat.ratio, pc).multiply(M.T);
  M.__ring = V(S.frame.seatRing).applyMatrix4(M.T); // swivel ring centre (for the handle)
  return M;
}
// firmware angles -> viewer pose
function toPose(m) {
  return m ? {thA: (180 - m.theta1) - (180 - THETA1_CAD), thB: (180 - m.theta2) - (180 - THETA2_CAD),
              tilt: m.tilt || 0, swS: Number.isFinite(m.swivel) ? m.swivel : 0} : null;
}

// ---------------------------------------------------------------- scene
const stage = $('stage3d');
const renderer = new THREE.WebGLRenderer({antialias: true});
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.shadowMap.enabled = true;
stage.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.add(new THREE.HemisphereLight(0xffffff, 0x3a4048, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 2.2);
sun.position.set(-900, 1600, -1100); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, {left: -900, right: 900, top: 900, bottom: -900, near: 100, far: 5000});
scene.add(sun, sun.target);
const fill = new THREE.DirectionalLight(0xffffff, 0.5); fill.position.set(1200, 600, 1200); scene.add(fill);
const floorY = S.frame.floorY;
const grid = new THREE.GridHelper(2400, 24, 0x9aa1ad, 0xc4c9d1); grid.position.set(-85, floorY - 0.5, 76); scene.add(grid);
const floor = new THREE.Mesh(new THREE.PlaneGeometry(4000, 4000), new THREE.ShadowMaterial({opacity: 0.25}));
floor.rotation.x = -Math.PI / 2; floor.position.y = floorY - 1; floor.receiveShadow = true; scene.add(floor);

const camera = new THREE.PerspectiveCamera(30, 1, 10, 20000);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true; controls.dampingFactor = 0.12; controls.maxPolarAngle = Math.PI / 2 - 0.02;
controls.minDistance = 300; controls.maxDistance = 8000;
const focus = new THREE.Vector3(-85, 330, 76);
const VIEWS = {iso: [-1, 0.6, -1.1], side: [0, 0.08, -1], front: [-1, 0.12, 0], top: [-0.001, 1, 0]};
function setView(name) {
  const d = new THREE.Vector3(...VIEWS[name]).normalize().multiplyScalar(name === 'top' ? 2300 : 2600);
  camera.position.copy(focus).add(d); controls.target.copy(focus); controls.update();
  document.querySelectorAll('[data-view3d]').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.view3d === name)));
}
function resize() {
  const w = stage.clientWidth, h = stage.clientHeight;
  renderer.setSize(w, h, false); camera.aspect = w / Math.max(h, 1); camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(stage);

const MOVING = new Set(['L1', 'L2', 'L3', 'L4', 'T', 'SEAT', 'PIN_seatB', 'SPRING']);
let solid = [], ghost = [], geoms = [];
function build(buf) {
  geoms = S.protos.map((p) => {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(buf, p.vOff, p.nV * 3), 3));
    g.setIndex(new THREE.BufferAttribute(new Uint32Array(buf, p.iOff, p.nI), 1));
    g.computeVertexNormals();
    return g;
  });
  const mats = new Map();
  const matFor = (name) => {
    const [c, r, m] = partStyle(name), k = `${c}/${r}/${m}`;
    if (!mats.has(k)) mats.set(k, new THREE.MeshStandardMaterial({color: c, roughness: r, metalness: m, side: THREE.DoubleSide}));
    return mats.get(k);
  };
  solid = S.parts.map((p) => {
    const mesh = new THREE.Mesh(geoms[p.proto], matFor(p.name));
    mesh.castShadow = mesh.receiveShadow = true; mesh.matrixAutoUpdate = false;
    mesh.userData = {part: p, M0: new THREE.Matrix4().fromArray(p.M).transpose(), mat: mesh.material};
    scene.add(mesh); return mesh;
  });
  ghost = S.parts.map((p) => {
    if (!MOVING.has(p.group) || p.group === 'SPRING') return null;
    const mesh = new THREE.Mesh(geoms[p.proto], ghostMat.ok);
    mesh.matrixAutoUpdate = false; mesh.visible = false; mesh.renderOrder = 2;
    mesh.userData = {part: p, M0: solid[S.parts.indexOf(p)].userData.M0};
    scene.add(mesh); return mesh;
  });
}
const tmp = new THREE.Matrix4();
function place(list, M, withSprings) {
  list.forEach((mesh) => {
    if (!mesh) return;
    const g = mesh.userData.part.group;
    if (g !== 'SPRING') mesh.matrix.multiplyMatrices(M[g], mesh.userData.M0);
  });
  if (!withSprings) return;
  for (const s of springs) { // each half of a gas spring rides its pin and points at the other pin
    const pa = s.pA.clone().applyMatrix4(M[s.groupA]), pb = s.pB.clone().applyMatrix4(M[s.groupB]);
    const d = (Math.atan2(pb.y - pa.y, pb.x - pa.x) - Math.atan2(s.pB.y - s.pA.y, s.pB.x - s.pA.x)) / DEG;
    const put = (i, p0, p1) => { tmp.makeTranslation(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z).multiply(rotAbout(Z, d, p0)); list[i].matrix.copy(tmp).multiply(list[i].userData.M0); };
    s.endA.forEach((i) => put(i, s.pA, pa)); s.endB.forEach((i) => put(i, s.pB, pb));
  }
}

// ---------------------------------------------------------------- swivel ring handle
const RING_R = 300;
const handle = new THREE.Group(); scene.add(handle);
const ringMat = new THREE.MeshBasicMaterial({color: 0x4aa8ff, transparent: true, opacity: 0.55, depthTest: false});
const ring = new THREE.Mesh(new THREE.TorusGeometry(RING_R, 7, 10, 96), ringMat);
ring.rotation.x = Math.PI / 2; ring.renderOrder = 5; handle.add(ring);
const limitMat = new THREE.MeshBasicMaterial({color: 0x3fb950, transparent: true, opacity: 0.14, side: THREE.DoubleSide, depthWrite: false});
let limitArc = null;
const arrow = (color, len) => { const a = new THREE.ArrowHelper(new THREE.Vector3(-1, 0, 0), new THREE.Vector3(), len, color, 46, 26); a.renderOrder = 6; a.traverse((o) => { if (o.material) { o.material.depthTest = false; o.material.transparent = true; } }); return a; };
const frontArrow = arrow(0x7d8790, RING_R - 30); handle.add(frontArrow);   // chair front (fixed)
const seatArrow = arrow(0x1d222b, RING_R + 60); handle.add(seatArrow);     // measured seat heading (ink colour)
const targetArrow = arrow(0x4aa8ff, RING_R + 60); handle.add(targetArrow); // target heading
const headingDir = (deg) => new THREE.Vector3(-Math.cos(deg * DEG), 0, Math.sin(deg * DEG)); // + = left (CCW from above)
function setLimitArc(lim) {
  if (limitArc) handle.remove(limitArc);
  const [lo, hi] = lim;
  // RingGeometry angles are CCW in its own xy plane; after rotation.x = -90 deg
  // angle a points along (cos a, 0, -sin a). A heading h (front = -x, + = left)
  // points along (-cos h, 0, sin h), i.e. a = 180 + h.
  limitArc = new THREE.Mesh(new THREE.RingGeometry(RING_R - 40, RING_R - 12, 64, 1, (180 + lo) * DEG, (hi - lo) * DEG), limitMat);
  limitArc.rotation.x = -Math.PI / 2; limitArc.renderOrder = 4; handle.add(limitArc);
}

// drag: pointer on the ring -> heading from the ring centre in its horizontal plane
const ray = new THREE.Raycaster(), ndc = new THREE.Vector2();
let dragging = false, dragDeg = null;
function pointerHeading(ev) {
  const r = renderer.domElement.getBoundingClientRect();
  ndc.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(ndc, camera);
  const plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -handle.position.y), hit = new THREE.Vector3();
  if (!ray.ray.intersectPlane(plane, hit)) return null;
  const v = hit.sub(handle.position);
  return Math.atan2(v.z, -v.x) / DEG;
}
renderer.domElement.addEventListener('pointerdown', (ev) => {
  if (ev.button !== 0 || !STATE.onSwivelDrag) return;
  const r = renderer.domElement.getBoundingClientRect();
  ndc.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(ndc, camera);
  if (!ray.intersectObject(ring, false).length) return;
  dragging = true; controls.enabled = false; renderer.domElement.setPointerCapture(ev.pointerId);
  ringMat.opacity = 0.9; onDrag(ev);
  ev.stopPropagation();
}, true);
function onDrag(ev) {
  const h = pointerHeading(ev); if (h === null) return;
  const lim = STATE.swivelLimits || [-90, 90];
  dragDeg = Math.round(Math.max(lim[0], Math.min(lim[1], h)));
  STATE.onSwivelDrag(dragDeg, false);
}
renderer.domElement.addEventListener('pointermove', (ev) => { if (dragging) onDrag(ev); });
const endDrag = () => { if (!dragging) return; dragging = false; controls.enabled = true; ringMat.opacity = 0.55; if (dragDeg !== null) STATE.onSwivelDrag(dragDeg, true); };
renderer.domElement.addEventListener('pointerup', endDrag);
renderer.domElement.addEventListener('pointercancel', endDrag);

// ---------------------------------------------------------------- redraw on change
let seen = -1, showSeat = true, cadPose = toPose({theta1: THETA1_CAD, theta2: THETA2_CAD, tilt: 0, swivel: 0});
function apply() {
  // measured pose: solid; without a live reading (offline, or a read failed)
  // the last / CAD pose is drawn see-through grey
  const known = !!STATE.measured && STATE.measuredLive !== false;
  const mPose = STATE.measured ? toPose(STATE.measured) : cadPose;
  let M = solve(mPose) || solve(cadPose);
  place(solid, M, true);
  for (const mesh of solid) {
    const moving = MOVING.has(mesh.userData.part.group);
    mesh.material = !known && moving ? unknownMat : mesh.userData.mat;
    mesh.visible = showSeat || !mesh.userData.part.name.toLowerCase().endsWith('.step');
  }
  // ghost: drawn only where the target differs from the measured pose
  const t = STATE.target ? toPose(STATE.target) : null;
  const differs = t && (Math.abs(t.thA - mPose.thA) > 0.3 || Math.abs(t.thB - mPose.thB) > 0.3 ||
                        Math.abs(t.tilt - mPose.tilt) > 0.3 || Math.abs(t.swS - mPose.swS) > 0.5);
  const TM = differs ? solve(t) : null;
  if (TM) place(ghost, TM, false);
  const gm = STATE.targetBad ? ghostMat.bad : ghostMat.ok;
  for (const mesh of ghost) if (mesh) {
    mesh.visible = !!TM && (showSeat || !mesh.userData.part.name.toLowerCase().endsWith('.step'));
    mesh.material = gm;
  }
  // swivel handle at the ring, following the top
  handle.position.copy(M.__ring); handle.position.y += 4;
  const lim = STATE.swivelLimits || [-90, 90];
  if (!limitArc || limitArc.userData.key !== lim.join()) { setLimitArc(lim); limitArc.userData.key = lim.join(); }
  seatArrow.visible = !!STATE.measured && Number.isFinite(STATE.measured.swivel);
  if (seatArrow.visible) seatArrow.setDirection(headingDir(STATE.measured.swivel));
  const ts = STATE.target && Number.isFinite(STATE.target.swivel) ? STATE.target.swivel : null;
  targetArrow.visible = ts !== null && (!seatArrow.visible || Math.abs(ts - STATE.measured.swivel) > 0.5);
  if (targetArrow.visible) targetArrow.setDirection(headingDir(ts));
  ring.visible = !!STATE.onSwivelDrag;
}

// follow the page's light / dark theme (CSS variables, like the base console)
const cssVar = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
function applyTheme() {
  const dark = matchMedia('(prefers-color-scheme: dark)').matches;
  scene.background = new THREE.Color(cssVar('--bg') || (dark ? '#1a1d23' : '#e6e9ee'));
  grid.material.color = new THREE.Color(dark ? 0x3a404a : 0xb9bfc8);
  const ink = new THREE.Color(cssVar('--ink') || (dark ? '#e8ebf0' : '#1d222b'));
  seatArrow.setColor(ink);
  floor.material.opacity = dark ? 0.35 : 0.18;
}
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', applyTheme);
applyTheme();

(async () => {
  try {
    const buf = await loadMesh();
    build(buf);
    resize(); setView('iso');
    document.querySelectorAll('[data-view3d]').forEach((b) => b.addEventListener('click', () => setView(b.dataset.view3d)));
    const seatBox = $('show3dSeat');
    if (seatBox) seatBox.addEventListener('change', () => { showSeat = seatBox.checked; seen = -1; });
    const loading = $('loading3d'); if (loading) loading.remove();
    renderer.setAnimationLoop(() => {
      if (STATE.version !== seen) { seen = STATE.version; apply(); }
      controls.update(); renderer.render(scene, camera);
    });
  } catch (e) {
    const loading = $('loading3d');
    if (loading) loading.textContent = '3D view failed: ' + (e.message || e);
    console.error(e);
  }
})();
