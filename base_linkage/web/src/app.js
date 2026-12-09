// Lift Drive – Holonomic · base linkage console.
// Started from the wheel-linkage motion-study viewer (same 3D model, kinematics and
// overlays) and wired to the base_linkage firmware over WebUSB / Web Serial with the
// espp stream_frame protocol (module 8, ../../main/base_protocol.hpp).
//   solid model  = the robot's measured pose (when connected and calibrated)
//   orange ghost = your target; "Go" sends it; the firmware re-checks and refuses.
// Build: see ../README.md (npm run build -> ../base_console.html).
import * as THREE from 'three';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';
import {C3} from './clear3d_data.js';

const S = JSON.parse(document.getElementById('sceneData').textContent);
const G = S.geo;
const $ = (id) => document.getElementById(id);
const setLoad = (p) => { $('loadPct').textContent = Math.round(p * 100) + '%'; $('loadBar').style.width = (p * 100) + '%'; };

// ============================ mesh decode ============================
async function loadMeshes() {
  const b64 = document.getElementById('meshData').textContent.trim();
  const bin = Uint8Array.from(atob(b64), (c) => c.charCodeAt(0));
  setLoad(0.3);
  const ds = new Blob([bin]).stream().pipeThrough(new DecompressionStream('gzip'));
  const buf = await new Response(ds).arrayBuffer();
  setLoad(0.6);
  return S.protos.map((p) => {
    const q = new Uint16Array(buf, p.vOff, p.nV * 3);
    const pos = new Float32Array(p.nV * 3);
    for (let i = 0; i < p.nV; i++) for (let k = 0; k < 3; k++) pos[i * 3 + k] = p.lo[k] + q[i * 3 + k] * p.sc[k];
    const idx = p.i32 ? new Uint32Array(buf, p.iOff, p.nI) : new Uint16Array(buf, p.iOff, p.nI);
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    g.setIndex(new THREE.BufferAttribute(idx.slice(), 1));
    g.computeVertexNormals();
    return g;
  });
}

// ============ kinematics + limit checks (mirror of ../../main/base_geometry.hpp) ============
const ang = (v) => Math.atan2(v[1], v[0]) * 180 / Math.PI;
const sub = (a, b) => [a[0] - b[0], a[1] - b[1]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1]];
const hyp = (v) => Math.hypot(v[0], v[1]);
const rotP = (p, deg, o) => { const r = deg * Math.PI / 180, c = Math.cos(r), s = Math.sin(r), d = sub(p, o); return [o[0] + c * d[0] - s * d[1], o[1] + s * d[0] + c * d[1]]; };
const wrap180 = (d) => d - 360 * Math.floor((d + 180) / 360);
function circ(c1, r1, c2, r2) {
  const d = hyp(sub(c2, c1)); if (d > r1 + r2 || d < Math.abs(r1 - r2) || d === 0) return null;
  const a = (d * d + r1 * r1 - r2 * r2) / (2 * d), h = Math.sqrt(Math.max(r1 * r1 - a * a, 0));
  const v = [(c2[0] - c1[0]) / d, (c2[1] - c1[1]) / d], m = [c1[0] + a * v[0], c1[1] + a * v[1]];
  return [[m[0] - h * v[1], m[1] + h * v[0]], [m[0] + h * v[1], m[1] - h * v[0]]];
}
function pointSeg(p, a, b) {
  const d = sub(b, a), L = d[0] * d[0] + d[1] * d[1];
  const t = L > 0 ? Math.max(0, Math.min(1, ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / L)) : 0;
  return Math.hypot(a[0] + t * d[0] - p[0], a[1] + t * d[1] - p[1]);
}
const segSeg = (a, b, c, d) => Math.min(pointSeg(a, c, d), pointSeg(b, c, d), pointSeg(c, a, b), pointSeg(d, a, b));
const motion = (deg, o, t) => ({deg, o, t});
const mirrorMotion = (m) => ({deg: -m.deg, o: [-m.o[0], m.o[1]], t: [-m.t[0], m.t[1]]});
function motionMatrix(m) {
  const r = m.deg * Math.PI / 180;
  const T1 = new THREE.Matrix4().makeTranslation(-m.o[0], -m.o[1], 0);
  const R = new THREE.Matrix4().makeRotationZ(r);
  const T2 = new THREE.Matrix4().makeTranslation(m.o[0] + m.t[0], m.o[1] + m.t[1], 0);
  return T2.multiply(R).multiply(T1);
}

// corner 4-bar (canonical = front left); s = crank change from CAD, + = wheel up
const C = G.corner;
// firmware corner::kMinS / kMaxS: bottom = drive link meets the swing arm front plate at s -154.70
// (Jon's CAD, tangent), plus a 3° guard
const CORNER_ABS_MIN_S = -154.70, CORNER_MIN_S = CORNER_ABS_MIN_S + 3, CORNER_MAX_S = 44; // top (Rev M): the corner hits itself near +49.6; Ken: 5 mm less lift clears
const cR = {c: hyp(sub(C.C0, C.O)), l: hyp(sub(C.D0, C.C0)), r: hyp(sub(C.D0, C.A))};
const th0 = ang(sub(C.C0, C.O)), ph0 = ang(sub(C.D0, C.A));
const cBranch = Math.sign((C.D0[0] - C.A[0]) * (C.C0[1] - C.A[1]) - (C.D0[1] - C.A[1]) * (C.C0[0] - C.A[0]));
function cornerSolve(s) {
  const th = th0 - s, Cc = add(C.O, [cR.c * Math.cos(th * Math.PI / 180), cR.c * Math.sin(th * Math.PI / 180)]);
  const sol = circ(C.A, cR.r, Cc, cR.l); if (!sol) return null;
  const D = sol.find((d) => Math.sign((d[0] - C.A[0]) * (Cc[1] - C.A[1]) - (d[1] - C.A[1]) * (Cc[0] - C.A[0])) === cBranch) || sol[0];
  const dph = ang(sub(D, C.A)) - ph0;
  const F1 = rotP(C.F10, dph, C.A), dF = sub(F1, C.F10);
  const dl = ang(sub(D, Cc)) - ang(sub(C.D0, C.C0));
  return {s, C: Cc, D, dph, dF, W: add(C.W0, dF), dl,
    bodies: {crank: motion(-s, C.O, [0, 0]), link: motion(dl, C.C0, sub(Cc, C.C0)), plate: motion(dph, C.A, [0, 0]), lever: motion(dph, C.B, [0, 0]), fork: motion(0, [0, 0], dF)}};
}
const linkOutline = (r) => C.linkPoly.map((p) => add(rotP(p, r.dl, C.C0), sub(r.C, C.C0)));

// middle 5-bar; the viewer state is the change from the CAD crank angles (d1, d2)
const M = G.mid; M.a10 = ((M.a10 % 360) + 360) % 360; // 198.55
function midSolve(d1, d2) {
  const a1 = M.a10 + d1, a2 = M.a20 + d2;
  const J1 = add(M.M1, [M.Rk * Math.cos(a1 * Math.PI / 180), M.Rk * Math.sin(a1 * Math.PI / 180)]);
  const J2 = add(M.M2, [M.Rk * Math.cos(a2 * Math.PI / 180), M.Rk * Math.sin(a2 * Math.PI / 180)]);
  const sol = circ(J1, M.Rb, J2, M.Rb); if (!sol) return {ok: false, a1, a2, why: '5-bar links cannot close'};
  const H = sol[0][1] < sol[1][1] ? sol[0] : sol[1];
  return {ok: true, a1, a2, J1, J2, H,
    bodies: {c1: motion(d1, M.M1, [0, 0]), c2: motion(d2, M.M2, [0, 0]),
      l1: motion(ang(sub(H, J1)) - ang(sub(M.H0, M.J10)), M.J10, sub(J1, M.J10)),
      l2: motion(ang(sub(H, J2)) - ang(sub(M.H0, M.J20)), M.J20, sub(J2, M.J20)),
      hub: motion(0, [0, 0], sub(H, M.H0)), j1: motion(0, [0, 0], sub(J1, M.J10)), j2: motion(0, [0, 0], sub(J2, M.J20))}};
}
function gridAt(a1, a2) {
  const i = Math.round(a1) - 90, j = Math.round(a2) + 90;
  if (i < 0 || i > 180 || j < 0 || j > 180) return '-';
  return M.grid[i * 181 + j];
}
const midBlocked = (a1, a2) => gridAt(a1, a2) === '0' || gridAt(180 - a2, 180 - a1) === '0';
// corner vs same-side 5-bar: firmware clearance::corner_to_mid_gap (Rev I, from Jon's 3D CAD; see
// clear3d_data.js): z-banded part outlines moved by their bodies, 2D distance per pair
const CLEAR_MIN = 2.0, OVER_CENTRE_MM = 5;
const GRACE = 3;     // firmware kCornerGraceDeg
const xfRot = (deg, o, then = [0, 0]) => { const r = deg * Math.PI / 180, c = Math.cos(r), s = Math.sin(r); return [c, s, o[0] - (c * o[0] - s * o[1]) + then[0], o[1] - (s * o[0] + c * o[1]) + then[1]]; };
const xfMirror = (t) => [t[0], -t[1], -t[2], t[3]];
const xfApply = (t, x, y) => [t[0] * x - t[1] * y + t[2], t[1] * x + t[0] * y + t[3]];
const C_P = [-235.0, 155.7]; // lever pivot (firmware corner::kP)
function cornerXf(cr, rear) {
  const t = [xfRot(-cr.s, C.O), xfRot(cr.dl, C.C0, sub(cr.C, C.C0)), xfRot(cr.dph, C.A), xfRot(cr.dph, C_P), xfRot(0, [0, 0], cr.dF), [1, 0, 0, 0]];
  return rear ? t.map(xfMirror) : t;
}
function midXf(mr) {
  const l1 = ang(sub(mr.H, mr.J1)) - ang(sub(M.H0, M.J10)), l2 = ang(sub(mr.H, mr.J2)) - ang(sub(M.H0, M.J20));
  return [xfRot(mr.a1 - M.a10, M.M1), xfRot(mr.a2 - M.a20, M.M2), xfRot(l1, M.J10, sub(mr.J1, M.J10)), xfRot(l2, M.J20, sub(mr.J2, M.J20)), [1, 0, 0, 0]];
}
function inPoly(p, v) { let inside = false; for (let i = 0, j = v.length - 1; i < v.length; j = i++) if ((v[i][1] > p[1]) !== (v[j][1] > p[1]) && p[0] < (v[j][0] - v[i][0]) * (p[1] - v[i][1]) / (v[j][1] - v[i][1]) + v[i][0]) inside = !inside; return inside; }
function crosses(a, b, c, d) { const o = (p, q, r) => (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]); return ((o(c, d, a) > 0) !== (o(c, d, b) > 0)) && ((o(a, b, c) > 0) !== (o(a, b, d) > 0)); }
function polyDist(A, B, cap) {
  const box = (v) => v.reduce((m, p) => [Math.min(m[0], p[0]), Math.min(m[1], p[1]), Math.max(m[2], p[0]), Math.max(m[3], p[1])], [1e9, 1e9, -1e9, -1e9]);
  const ba = box(A), bb = box(B);
  if (ba[0] > bb[2] + cap || bb[0] > ba[2] + cap || ba[1] > bb[3] + cap || bb[1] > ba[3] + cap) return cap;
  if (inPoly(A[0], B) || inPoly(B[0], A)) return 0;
  const near = (p, q, b) => !(Math.min(p[0], q[0]) > b[2] + cap || Math.max(p[0], q[0]) < b[0] - cap || Math.min(p[1], q[1]) > b[3] + cap || Math.max(p[1], q[1]) < b[1] - cap);
  const ea = [], eb = [];
  for (let i = 0; i < A.length; i++) if (near(A[i], A[(i + 1) % A.length], bb)) ea.push(i);
  for (let j = 0; j < B.length; j++) if (near(B[j], B[(j + 1) % B.length], ba)) eb.push(j);
  let best = cap;
  for (const i of ea) { const p = A[i], q = A[(i + 1) % A.length];
    for (const j of eb) { const r = B[j], t = B[(j + 1) % B.length];
      if (crosses(p, q, r, t)) return 0;
      best = Math.min(best, segPt(p, r, t), segPt(q, r, t), segPt(r, p, q), segPt(t, p, q)); } }
  return best;
}
function segPt(p, a, b) { const d = sub(b, a), l2 = d[0] * d[0] + d[1] * d[1]; let t = l2 > 0 ? ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2 : 0; t = Math.max(0, Math.min(1, t)); return Math.hypot(a[0] + t * d[0] - p[0], a[1] + t * d[1] - p[1]); }
function cornerGap(cr, mr, rear, right, cap = 40) {
  if (!cr || !mr.ok) return null;
  const ct = cornerXf(cr, rear), mt = midXf(mr), g = (right ? 2 : 0) + (rear ? 1 : 0);
  let best = {mm: cap, pair: ''};
  for (let k = C3.group[g]; k < C3.group[g + 1]; k++) {
    const [cb, mb, a0, an, b0, bn, name] = C3.pairs[k], ta = ct[cb], tb = mt[mb];
    for (let ia = 0; ia < an; ia++) { const pa = C3.polys[C3.idx[a0 + ia]], ca = xfApply(ta, pa[2], pa[3]);
      for (let ib = 0; ib < bn; ib++) { const pb = C3.polys[C3.idx[b0 + ib]], cbb = xfApply(tb, pb[2], pb[3]);
        if (Math.hypot(ca[0] - cbb[0], ca[1] - cbb[1]) - pa[4] - pb[4] >= best.mm) continue;
        const A = []; for (let i = 0; i < pa[1]; i++) A.push(xfApply(ta, ...C3.pts[pa[0] + i]));
        const B = []; for (let i = 0; i < pb[1]; i++) B.push(xfApply(tb, ...C3.pts[pb[0] + i]));
        const d = polyDist(A, B, best.mm); if (d < best.mm) best = {mm: d, pair: name}; } } }
  return best;
}
// whole side: same rules and order as base::check_side(); null = allowed, else the reason
// slack (deg, mm): the firmware's settle slack, for a live pose parked just past a limit
const SLACK_DEG = 2, SLACK_MM = 1; // firmware kSettleSlackDeg / kSettleSlackMm
// ext: {f: [lo, hi], r: [lo, hi]} recovery travel for a corner found outside its travel (Rev N,
// as the firmware): it may move back in, never further out
function checkSide(fs, d1, d2, rs, slack = false, right = false, ext = null) {
  const sd = slack ? SLACK_DEG : 0, sm = slack ? SLACK_MM : 0;
  for (const [s, b] of [[fs, ext && ext.f], [rs, ext && ext.r]]) {
    const lo = b ? b[0] : CORNER_MIN_S, hi = b ? b[1] : CORNER_MAX_S;
    if (!(s >= lo - sd && s <= hi + sd)) return 'corner outside its travel (−151.7 … +44°)';
    if (!cornerSolve(s)) return 'corner 4-bar cannot assemble';
  }
  const m = midSolve(d1, d2);
  if (!(m.a1 >= 90 - sd && m.a1 <= 270 + sd)) return 'front 5-bar crank outside 90 … 270°';
  if (!(m.a2 >= -90 - sd && m.a2 <= 90 + sd)) return 'rear 5-bar crank outside −90 … 90°';
  if (!m.ok) return m.why;
  if (m.H[1] > Math.min(m.J1[1], m.J2[1]) + OVER_CENTRE_MM) return '5-bar over centre (axle more than 5 mm above an elbow)';
  if (m.H[1] - M.wheelR > M.baseBottom) return 'middle wheel bottom above the base underside';
  // corners are hand-calibrated to about +-3 deg: the gap must hold anywhere in s +- grace
  const need = CLEAR_MIN - sm;
  const worst = (s, rear) => { let w = null; for (const k of [0, -1, 1, -0.5, 0.5]) { const g = cornerGap(cornerSolve(s + k * GRACE), m, rear, right, w ? w.mm : need + 0.5); if (g === null) return null; if (!w || g.mm < w.mm) w = g; } return w; };
  const gf = worst(fs, false), gr = worst(rs, true);
  if (gf === null || gr === null) return 'clearance check failed';
  if (gf.mm < need) return `front corner within 2 mm of the 5-bar (${gf.pair}; 3D CAD, ±3° corner grace)`;
  if (gr.mm < need) return `rear corner within 2 mm of the 5-bar (${gr.pair}; 3D CAD, ±3° corner grace)`;
  return null;
}

// ============================ linkages ============================
const CORNERS = [
  {key: 'FL', name: 'Front left', id: 108, idx: 0, mirror: false, side: 'L'},
  {key: 'FR', name: 'Front right', id: 107, idx: 1, mirror: false, side: 'R'},
  {key: 'RL', name: 'Rear left', id: 114, idx: 2, mirror: true, side: 'L'},
  {key: 'RR', name: 'Rear right', id: 113, idx: 3, mirror: true, side: 'R'},
];
const MIDS = [
  {key: 'L', name: 'Middle left', ids: [110, 112], sideIdx: 0},
  {key: 'R', name: 'Middle right', ids: [109, 111], sideIdx: 1},
];
const cornersOf = (side) => ({front: CORNERS.find((c) => c.side === side && !c.mirror), rear: CORNERS.find((c) => c.side === side && c.mirror)});
const d1Range = [90 - M.a10, 270 - M.a10], d2Range = [-90 - M.a20, 90 - M.a20];
// as-calibrated rest pose (Jon's STEP): corners s 30.53, middles at ±75° (a1 195°, a2 −15°)
const REST_MID = () => [195 - M.a10, -15 - M.a20];
const REST = () => ({corner: {FL: 30.53, FR: 30.53, RL: 30.53, RR: 30.53}, mid: {L: REST_MID(), R: REST_MID()}});
const target = REST();   // starts on the solid model, so nothing shows a ghost until a slider moves

// ---- UI home: every wheel bottom on a ground plane HOME_DROP_MM below the chassis plate ----
// (a console pose only; it has nothing to do with the motor zeros or the corner calibration)
// Chassis plate underside = y 76 (M.baseBottom). CAD ground = y -1.95 (middle tire 120.75 under the
// axle at y 118.8), so the corner tire radius is taken as W0.y + 1.95 = 108.05 mm.
const HOME_DROP_MM = 127.0;                         // 5 in
const HOME_GROUND_Y = M.baseBottom - HOME_DROP_MM;  // y -51
const CAD_GROUND_Y = M.H0[1] - M.wheelR;
const CORNER_WHEEL_R = C.W0[1] - CAD_GROUND_Y;
// corner s that puts the wheel bottom on y = groundY (wheel y falls as s falls over the travel)
function cornerSForGround(groundY) {
  const bottom = (s) => { const r = cornerSolve(s); return r ? r.W[1] - CORNER_WHEEL_R : NaN; };
  let lo = CORNER_MIN_S, hi = CORNER_MAX_S;
  if (!(bottom(lo) <= groundY && bottom(hi) >= groundY)) return null;
  for (let i = 0; i < 60; i++) { const m = (lo + hi) / 2; if (bottom(m) < groundY) lo = m; else hi = m; }
  return (lo + hi) / 2;
}
// all six wheel bottoms on one plane `dropMm` below the chassis plate (middle axles straight below
// their CAD x); null if any wheel cannot reach it
function levelPose(dropMm) {
  const gy = M.baseBottom - dropMm, sH = cornerSForGround(gy), d = midIK(0, gy + M.wheelR - M.H0[1]);
  if (sH === null || typeof d === 'string') return null;
  return {corner: {FL: sH, FR: sH, RL: sH, RR: sH}, mid: {L: [...d], R: [...d]}};
}
const HOME = levelPose(HOME_DROP_MM);
// the joystick's HOME and the wave's start: plate 3 in off the floor (firmware kHomeHeightIn)
const LOW_DROP_MM = 76.2;
const LOW = levelPose(LOW_DROP_MM);
// live pose from telemetry: null entries = unknown (not connected / not calibrated)
const live = {corner: {FL: null, FR: null, RL: null, RR: null}, mid: {L: null, R: null}, approx: {}};
// The solid model never follows a slider: it shows the robot. With no reading for a linkage it stays
// where it was last measured (before any reading: the as-calibrated rest pose, corners s 30.53 and
// middles at ±75°) and is drawn see-through grey, so a guess never looks like a measurement.
const lastLive = REST();
const hasReading = (k) => k[0] === 'M' ? !!live.mid[k[1]] : live.corner[k] !== null && live.corner[k] !== undefined;
const motorLive = {}; // node -> telemetry record
let info = null;      // the device's INFO

// ============================ three.js scene ============================
const stage = $('stage');
const renderer = new THREE.WebGLRenderer({antialias: true});
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
stage.appendChild(renderer.domElement);
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(35, 1, 5, 20000);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true; controls.dampingFactor = 0.12;
scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f99, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.6); sun.position.set(-600, 1400, 900); scene.add(sun);
const fill = new THREE.DirectionalLight(0xffffff, 0.6); fill.position.set(800, 300, -900); scene.add(fill);
const grid = new THREE.GridHelper(2000, 20, 0x9aa1ad, 0xc4c9d1); grid.position.y = -2; scene.add(grid);
const cssVar = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const applyTheme = () => { scene.background = new THREE.Color(cssVar('--bg')); };
applyTheme();
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', applyTheme);

const COLORS = {fixed: 0x9aa0aa, PHU: 0x2a2d33, corner: 0xd8792a, mid: 0x2f6fb5, tire: 0x2b2d31};
const mats = {};
const mat = (hex) => mats[hex] || (mats[hex] = new THREE.MeshStandardMaterial({color: hex, metalness: 0.15, roughness: 0.6}));
const redMat = new THREE.MeshStandardMaterial({color: 0xd63a2f, metalness: 0.1, roughness: 0.5});
// target ghost: faint fill + crisp outline, drawn over the solids (like the dashed target in the STEM console)
// soft: a light see-through fill with faint outlines; corners orange, middles blue, red if refused
const ghostFill = (color, emissive) => new THREE.MeshStandardMaterial({color, emissive, transparent: true, opacity: 0.2, depthWrite: false, roughness: 0.8, metalness: 0});
const ghostEdge = (color) => new THREE.LineBasicMaterial({color, transparent: true, opacity: 0.22, depthWrite: false});
const GHOST = {
  corner: {fill: ghostFill(0xf29a4a, 0x3a1a00), line: ghostEdge(0xd8792a)},
  mid: {fill: ghostFill(0x5d93d6, 0x0a1f3a), line: ghostEdge(0x2f6fb5)},
  bad: {fill: ghostFill(0xff5a4f, 0x3a0805), line: ghostEdge(0xd63a2f)},
};
// solid with no reading: see-through grey at its last measured pose
const unknownMat = new THREE.MeshStandardMaterial({color: 0x8a9099, transparent: true, opacity: 0.35, depthWrite: false, metalness: 0, roughness: 0.9});
const edgeCache = new Map();
const edgesOf = (geom) => { if (!edgeCache.has(geom)) edgeCache.set(geom, new THREE.EdgesGeometry(geom, 40)); return edgeCache.get(geom); };

const instances = [], ghosts = [];
function buildScene(geoms) {
  for (const it of S.inst) {
    const nm = S.protos[it.proto].name;
    let color = COLORS.fixed;
    if (/PHU-25H/.test(nm)) color = COLORS.PHU;
    else if (/Omni-wheel servo|10X2.5|10寸/.test(nm)) color = COLORS.tire;
    else if (it.tag.startsWith('corner')) color = COLORS.corner;
    else if (it.tag.startsWith('mid')) color = COLORS.mid;
    const m = it.M;
    const base = new THREE.Matrix4().set(m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11], 0, 0, 0, 1);
    const mesh = new THREE.Mesh(geoms[it.proto], mat(color));
    mesh.matrixAutoUpdate = false; mesh.userData = {base, tag: it.tag, baseMat: mesh.material}; mesh.matrix.copy(base);
    scene.add(mesh); instances.push(mesh);
    if (it.tag !== 'fixed') { // the moving parts get a target ghost
      const kind = it.tag.startsWith('mid') ? 'mid' : 'corner';
      const g = new THREE.Mesh(geoms[it.proto], GHOST[kind].fill);
      g.matrixAutoUpdate = false; g.userData = {base, tag: it.tag}; g.renderOrder = 2; g.visible = false;
      const outline = new THREE.LineSegments(edgesOf(geoms[it.proto]), GHOST[kind].line); outline.renderOrder = 3;
      g.add(outline); g.userData.outline = outline; g.userData.kind = kind;
      scene.add(g); ghosts.push(g);
    }
  }
}

const overlay = new THREE.Group(); scene.add(overlay);
function buildOverlays() {
  overlay.clear();
  const zC = 254, zM = 278;
  for (const c of CORNERS) {
    const pts = [];
    for (let s = CORNER_MIN_S; s <= CORNER_MAX_S; s += 1) {
      const r = cornerSolve(s); if (!r) continue;
      let W = r.W; if (c.mirror) W = [-W[0], W[1]];
      pts.push(new THREE.Vector3(W[0], W[1], c.side === 'L' ? zC : -zC));
    }
    overlay.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({color: 0xd8792a})));
  }
  for (const m of MIDS) {
    const ok = [], bad = [];
    for (let a1 = 90; a1 <= 270; a1 += 3) for (let a2 = -90; a2 <= 90; a2 += 3) {
      const r = midSolve(a1 - M.a10, a2 - M.a20);
      if (!r.ok || r.H[1] - M.wheelR > M.baseBottom) continue;
      const p = new THREE.Vector3(r.H[0], r.H[1], m.key === 'L' ? zM : -zM);
      (midBlocked(a1, a2) ? bad : ok).push(p);
    }
    overlay.add(new THREE.Points(new THREE.BufferGeometry().setFromPoints(ok), new THREE.PointsMaterial({color: 0x2f9e5b, size: 3, sizeAttenuation: false})));
    overlay.add(new THREE.Points(new THREE.BufferGeometry().setFromPoints(bad), new THREE.PointsMaterial({color: 0xd63a2f, size: 3, sizeAttenuation: false})));
  }
}

// pose a mesh set from a pose {corner:{key:s}, mid:{key:[d1,d2]}}; returns per-linkage solutions
function solvePose(pose) {
  const cornerRes = {}, midRes = {};
  for (const c of CORNERS) cornerRes[c.key] = cornerSolve(pose.corner[c.key]);
  for (const m of MIDS) midRes[m.key] = midSolve(...pose.mid[m.key]);
  return {cornerRes, midRes};
}
function placeMeshes(list, res) {
  for (const mesh of list) {
    const tag = mesh.userData.tag; let mm = null;
    if (tag.startsWith('corner:')) {
      const [, key, body] = tag.split(':'); const r = res.cornerRes[key]; const c = CORNERS.find((x) => x.key === key);
      if (r) { let mo = r.bodies[body]; if (c.mirror) mo = mirrorMotion(mo); mm = mo; }
    } else if (tag.startsWith('mid:')) {
      const [, key, body] = tag.split(':'); const r = res.midRes[key];
      if (r.ok) mm = r.bodies[body];
    }
    mesh.matrix.copy(mm ? motionMatrix(mm).multiply(mesh.userData.base) : mesh.userData.base);
  }
}

// the pose the solid model shows: live where known, else the target
function shownPose() {
  const p = {corner: {}, mid: {}};
  for (const c of CORNERS) p.corner[c.key] = live.corner[c.key] ?? lastLive.corner[c.key];
  for (const m of MIDS) p.mid[m.key] = live.mid[m.key] ?? lastLive.mid[m.key];
  return p;
}
const linkageKey = (tag) => tag.startsWith('corner:') ? tag.split(':')[1] : tag.startsWith('mid:') ? 'M' + tag.split(':')[1] : null;

const targetStatus = {}, liveStatus = {};
function sideStatus(pose, side, slack = false, rec = null) {
  const {front, rear} = cornersOf(side);
  const ext = rec ? {f: rec[front.key], r: rec[rear.key]} : null;
  return checkSide(pose.corner[front.key], ...pose.mid[side], pose.corner[rear.key], slack, side === 'R', ext);
}
// Recovery travel (Rev N, as the firmware's): a corner found outside its travel may sit up to its own
// reading + 0.5°, so a Go may bring it back; the Go must still end inside, and nothing may push it
// further out. Per corner key: [lo, hi].
const RECOVER_MARGIN = 0.5;
function recoveryBounds(pose) {
  const b = {};
  for (const c of CORNERS) { const s = pose.corner[c.key];
    b[c.key] = [s < CORNER_MIN_S ? s - RECOVER_MARGIN : CORNER_MIN_S, s > CORNER_MAX_S ? s + RECOVER_MARGIN : CORNER_MAX_S]; }
  return b;
}
function update() {
  const shown = shownPose(), tRes = solvePose(target), sRes = solvePose(shown);
  placeMeshes(instances, sRes);
  placeMeshes(ghosts, tRes);
  for (const side of ['L', 'R']) {
    targetStatus[side] = sideStatus(target, side);
    liveStatus[side] = sideStatus(shown, side, true);
  }
  // a ghost is shown where the target differs from what the solid model shows
  const differs = {};
  for (const c of CORNERS) differs[c.key] = Math.abs(target.corner[c.key] - shown.corner[c.key]) > 0.25;
  for (const m of MIDS) differs['M' + m.key] = Math.hypot(target.mid[m.key][0] - shown.mid[m.key][0], target.mid[m.key][1] - shown.mid[m.key][1]) > 0.25;
  const sideOf = (k) => k[0] === 'M' ? k[1] : CORNERS.find((c) => c.key === k).side;
  for (const g of ghosts) {
    const k = linkageKey(g.userData.tag);
    g.visible = differs[k];
    const bad = !!targetStatus[sideOf(k)];
    const look = GHOST[bad ? 'bad' : g.userData.kind];
    g.material = look.fill; g.userData.outline.material = look.line;
  }
  const red = $('collide').checked;
  for (const mesh of instances) {
    const k = linkageKey(mesh.userData.tag);
    mesh.material = k && !hasReading(k) ? unknownMat : red && k && liveStatus[sideOf(k)] ? redMat : mesh.userData.baseMat;
  }
  renderPanels(tRes, sRes);
}

// ============================ UI ============================
const fmt = (v, d = 1) => (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(d);
const fnum = (v, d = 2) => (v === null || v === undefined || !isFinite(v)) ? '–' : v.toFixed(d);
function sliderRow(label, id, min, max, step, val) {
  return `<div class="row"><label for="${id}">${label}</label><input type="range" id="${id}" min="${min}" max="${max}" step="${step}" value="${val}"><span class="v mono" id="${id}v"></span></div>`;
}
const jogBtns = (node) => [-2, -1, 1, 2].map((d) => `<button data-jog="${node}" data-deg="${d}" disabled title="Jog motor ${node} by ${d}° raw (direction test; firmware-checked)">${d > 0 ? '+' : '−'}${Math.abs(d)}</button>`).join('');
function buildPanels() {
  // cards laid out like the robot seen from above: left column FL / ML / RL, right column FR / MR / RR.
  // Main row: live, sliders, Go / Home / Off. Jogs, direction test and reference sit in a fold.
  const host = document.body, html = {};
  const homeTip = `Set this wheel's target to the console home (wheel bottom ${HOME_DROP_MM / 25.4} in below the chassis plate); Go moves it`;
  for (const k of ['FL', 'ML', 'RL', 'FR', 'MR', 'RR']) {
    if (k[0] === 'M') {
      const m = MIDS.find((x) => x.key === k[1]);
      html[k] = `<section class="panel card" id="card${k}"><h3>${m.name} <span class="ids mono">${m.ids[0]} + ${m.ids[1]}</span><b class="chip first" id="drive${k}"></b><b class="chip" id="chip${k}"></b></h3>
        <div class="live mono" id="live${k}">live: not connected</div>
        ${sliderRow('Axle height', `s${k}y`, -240, 80, 1, 0)}${sliderRow('Axle fore/aft', `s${k}x`, -170, 170, 1, 0)}
        <div class="ik">${sliderRow(`${m.ids[0]} front crank`, `s${k}a`, d1Range[0].toFixed(1), d1Range[1].toFixed(1), 0.5, 0)}
        ${sliderRow(`${m.ids[1]} rear crank`, `s${k}b`, d2Range[0].toFixed(1), d2Range[1].toFixed(1), 0.5, 0)}</div>
        <div class="read mono" id="read${k}"></div>
        <div class="acts"><button class="primary" id="go${k}" disabled>Go</button><button class="home" id="home${k}" title="${homeTip}">Home</button><span class="sep"></span><button data-on="${m.ids[0]},${m.ids[1]}" disabled title="Release only this linkage's brake: its drive on, holding where it is; every other motor left as it is (to free a stuck pose one motor at a time, then Jog in the fold)">Release</button><button data-off="${m.ids[0]},${m.ids[1]}" disabled title="This linkage's drive off: its brake on">Off</button></div>
        <div class="note" id="note${k}"></div>
        <details class="more"><summary>Jog</summary>
          <div class="acts"><span class="mono lbl">${m.ids[0]}</span>${jogBtns(m.ids[0])}</div>
          <div class="acts"><span class="mono lbl">${m.ids[1]}</span>${jogBtns(m.ids[1])}</div></details></section>`;
    } else {
      const c = CORNERS.find((x) => x.key === k);
      html[k] = `<section class="panel card" id="card${k}"><h3>${c.name} <span class="ids mono">${c.id}</span><b class="chip first" id="drive${k}"></b><b class="chip" id="chip${k}"></b></h3>
        <div class="live mono" id="live${k}">live: not connected</div>
        ${sliderRow(`${c.id} crank (s)`, `s${k}`, CORNER_MIN_S, CORNER_MAX_S, 0.5, 0)}
        <div class="read mono" id="read${k}"></div>
        <div class="acts"><button class="primary" id="go${k}" disabled>Go</button><button class="home" id="home${k}" title="${homeTip}">Home</button><span class="sep"></span><button data-on="${c.id}" disabled title="Release only this linkage's brake: its drive on, holding where it is; every other motor left as it is (to free a stuck pose one motor at a time, then Jog in the fold)">Release</button><button data-off="${c.id}" disabled title="This linkage's drive off: its brake on">Off</button></div>
        <div class="note" id="note${k}"></div>
        <details class="more"><summary>Jog · direction · reference <span class="mono" id="dirNow${k}"></span></summary>
          <div class="acts"><span class="mono lbl">jog</span>${jogBtns(c.id)}</div>
          <div class="acts" id="dir${k}"><span class="lbl">Jog <b>+2</b>, the wheel went</span>
            <button data-sign="${c.id}" data-val="1" disabled>Up</button><button data-sign="${c.id}" data-val="-1" disabled>Down</button></div>
          <div class="acts"><span class="lbl" title="Calibrated (CAD) pose: crank pin center 17.6 mm outboard of the motor shaft center (1.55 mm per degree); wheel center 11.9 mm below the shaft">Pin 17.6 mm outboard = CAD pose</span>
            <button data-ref="${c.id}" disabled title="Save the current reading as the calibrated pose (s = 30.53)">Set reference here</button><span class="mono lbl" id="refNow${k}"></span></div></details></section>`;
    }
  }
  $('colL').innerHTML = html.FL + html.ML + html.RL;
  $('colR').innerHTML = html.FR + html.MR + html.RR;
  const groupOf = (key) => {
    const g = new Set([key]);
    if ($('grpCorners').checked) CORNERS.forEach((c) => g.add(c.key));
    if ($('grpFront').checked && (key === 'FL' || key === 'FR')) { g.add('FL'); g.add('FR'); }
    if ($('grpRear').checked && (key === 'RL' || key === 'RR')) { g.add('RL'); g.add('RR'); }
    return [...g];
  };
  for (const c of CORNERS) $(`s${c.key}`).addEventListener('input', (e) => {
    const cand = clonePose(target);
    for (const k of groupOf(c.key)) cand.corner[k] = +e.target.value;
    applyTarget(cand);
  });
  for (const m of MIDS) {
    const k = 'M' + m.key;
    const setMid = (d) => {
      const cand = clonePose(target);
      for (const mk of ($('grpMid').checked ? ['L', 'R'] : [m.key])) cand.mid[mk] = [...d];
      applyTarget(cand);
    };
    $(`s${k}a`).addEventListener('input', (e) => setMid([+e.target.value, target.mid[m.key][1]]));
    $(`s${k}b`).addEventListener('input', (e) => setMid([target.mid[m.key][0], +e.target.value]));
    // an unreachable axle target leaves the pose alone and puts the axle sliders back
    const ik = () => { const d = solveIK(m.key, -$(`s${k}x`).value, +$(`s${k}y`).value); if (d) setMid(d); else syncSliders(); };
    $(`s${k}x`).addEventListener('input', ik); $(`s${k}y`).addEventListener('input', ik);
  }
  for (const c of CORNERS) $(`go${c.key}`).addEventListener('click', () => goTo(groupOf(c.key)));
  for (const c of CORNERS) $(`home${c.key}`).addEventListener('click', () => homeTargets(groupOf(c.key)));
  for (const m of MIDS) $(`homeM${m.key}`).addEventListener('click', () => homeTargets($('grpMid').checked ? ['L', 'R'] : [m.key]));
  for (const m of MIDS) $(`goM${m.key}`).addEventListener('click', () => goTo($('grpMid').checked ? ['L', 'R'] : [m.key]));
  host.querySelectorAll('[data-jog]').forEach((b) => b.addEventListener('click', () => jog(+b.dataset.jog, +b.dataset.deg)));
  // saving a direction is the one setting that changes what the firmware believes the
  // geometry is: two clicks, and the second one names the consequence
  let armed = null;
  host.querySelectorAll('[data-sign]').forEach((b) => b.addEventListener('click', () => {
    const node = +b.dataset.sign, val = +b.dataset.val, key = node + ':' + val;
    if (armed !== key) {
      armed = key;
      logLine('warn', `Click "${val > 0 ? 'Up' : 'Down'}" again within 8 s to save: jog +2 on ${node} ${val > 0 ? 'RAISED' : 'LOWERED'} the wheel.`);
      setTimeout(() => { if (armed === key) armed = null; }, 8000);
      return;
    }
    armed = null;
    logLine('tx', `save direction of ${node}: ${val > 0 ? '+raw = wheel up' : '+raw = wheel down'}`);
    send(T.SET_CORNER_SIGN, pack(['u8', node], ['u8', val & 0xFF]));
  }));
  let refArmed = null;
  host.querySelectorAll('[data-ref]').forEach((b) => b.addEventListener('click', () => {
    const node = +b.dataset.ref;
    if (refArmed !== node) {
      refArmed = node;
      logLine('warn', `Click "Set reference here" on ${node} again within 8 s: its current reading becomes the calibrated pose (s = 30.53).`);
      setTimeout(() => { if (refArmed === node) refArmed = null; }, 8000);
      return;
    }
    refArmed = null;
    logLine('tx', `set reference of ${node}: this pose = s 30.53`);
    send(T.SET_CORNER_REF, pack(['u8', node], ['f32', info ? info.sRef : 30.53]));
  }));
  host.querySelectorAll('[data-off]').forEach((b) => b.addEventListener('click', () => b.dataset.off.split(',').forEach((n) => { logLine('tx', 'drive ' + n + ' off'); send(T.DISABLE, u8(+n)); })));
  // Release one (2026-12-08): this linkage only, the others as they are (a motor in a fault does not block it)
  host.querySelectorAll('[data-on]').forEach((b) => b.addEventListener('click', () => b.dataset.on.split(',').forEach((n) => { logLine('tx', 'release ' + n + ' only: drive on, holding'); send(T.RELEASE_ONE, u8(+n)); })));
}
// ---- slider limits: a slider can never put the target into a limit ----
// A drag (or a click on the track) asks for a candidate pose. Along the straight line from the current
// target to the candidate, the target stops at the last pose that every check (checkSide, same rules as
// the firmware) still allows, so the slider stops at the limit instead of going red. A side that is
// already outside the limits (e.g. after "target = live") is left free so it can be dragged back out.
const SLIDER_STEP = 0.5;          // deg, the corner and crank slider step
const PATH_STEP = 0.25;           // deg, sample spacing along the drag before the edge is bisected
const clonePose = (p) => ({corner: {...p.corner}, mid: {L: [...p.mid.L], R: [...p.mid.R]}});
function lerpPose(a, b, t) {
  const p = clonePose(a);
  for (const c of CORNERS) p.corner[c.key] = a.corner[c.key] + t * (b.corner[c.key] - a.corner[c.key]);
  for (const m of MIDS) for (const i of [0, 1]) p.mid[m.key][i] = a.mid[m.key][i] + t * (b.mid[m.key][i] - a.mid[m.key][i]);
  return p;
}
// snap each moved value onto the slider grid, rounding back toward where it started
function snapPose(from, p) {
  const q = clonePose(p);
  const snap = (a, x) => { if (Math.abs(x - a) < 1e-9) return a; const g = x > a ? Math.floor(x / SLIDER_STEP) * SLIDER_STEP : Math.ceil(x / SLIDER_STEP) * SLIDER_STEP; return x > a ? Math.max(a, g) : Math.min(a, g); };
  for (const c of CORNERS) q.corner[c.key] = snap(from.corner[c.key], p.corner[c.key]);
  for (const m of MIDS) for (const i of [0, 1]) q.mid[m.key][i] = snap(from.mid[m.key][i], p.mid[m.key][i]);
  return q;
}
// the furthest pose toward cand that is allowed on every side that is allowed now
function clampToLimits(from, cand) {
  const watch = ['L', 'R'].filter((side) => sideStatus(from, side) === null);
  const ok = (p) => watch.every((side) => sideStatus(p, side) === null);
  // the whole line has to be allowed, not only its end: a fast drag must not hop over a limit band
  let span = 0;
  for (const c of CORNERS) span = Math.max(span, Math.abs(cand.corner[c.key] - from.corner[c.key]));
  for (const m of MIDS) for (const i of [0, 1]) span = Math.max(span, Math.abs(cand.mid[m.key][i] - from.mid[m.key][i]));
  const n = Math.max(1, Math.ceil(span / PATH_STEP));
  let lo = 0, hi = 1;
  for (let i = 1; i <= n; i++) { if (!ok(lerpPose(from, cand, i / n))) { hi = i / n; break; } lo = i / n; }
  if (lo === 1) return cand;
  for (let k = 0; k < 24; k++) { const mid = (lo + hi) / 2; if (ok(lerpPose(from, cand, mid))) lo = mid; else hi = mid; }
  // back off along the line until the snapped pose is allowed too
  for (let t = lo; t > 0; t -= 1 / (4 * n)) { const q = snapPose(from, lerpPose(from, cand, t)); if (ok(q)) return q; }
  return clonePose(from);
}
function applyTarget(cand) {
  const p = clampToLimits(target, cand);
  for (const c of CORNERS) target.corner[c.key] = p.corner[c.key];
  for (const m of MIDS) target.mid[m.key] = [...p.mid[m.key]];
  syncSliders(); update();
}
// put every slider back on the target (the browser leaves a clamped slider wherever the mouse is)
function syncSliders() {
  for (const c of CORNERS) $(`s${c.key}`).value = target.corner[c.key];
  for (const m of MIDS) { $(`sM${m.key}a`).value = target.mid[m.key][0]; $(`sM${m.key}b`).value = target.mid[m.key][1]; syncIK(m.key); }
}
// output torque sensor (0x27BD, -F joints): N·m at the output flange, no gearbox friction in it
const sensorTxt = (m) => m && m.sensorOk && isFinite(m.sensor) ? `<b>${fmt(m.sensor, 1)}</b> N·m` : '–';
function syncIK(key) {
  const r = midSolve(...target.mid[key]); if (!r.ok) return;
  $(`sM${key}x`).value = (-(r.H[0] - M.H0[0])).toFixed(0); $(`sM${key}y`).value = (r.H[1] - M.H0[1]).toFixed(0);
}
// crank deltas [d1, d2] that put the axle at H0 + (dx, dy); a string says why not
function midIK(dx, dy) {
  const H = [M.H0[0] + dx, M.H0[1] + dy];
  const s1 = circ(M.M1, M.Rk, H, M.Rb), s2 = circ(M.M2, M.Rk, H, M.Rb);
  if (!s1 || !s2) return 'axle target out of reach';
  const J1 = s1[0][0] < s1[1][0] ? s1[0] : s1[1], J2 = s2[0][0] > s2[1][0] ? s2[0] : s2[1];
  const d1 = wrap180(ang(sub(J1, M.M1)) - M.a10), d2 = wrap180(ang(sub(J2, M.M2)) - M.a20);
  if (d1 < d1Range[0] || d1 > d1Range[1] || d2 < d2Range[0] || d2 > d2Range[1]) return 'needs a crank past 90° — refused';
  return [d1, d2];
}
function solveIK(key, dx, dy) {
  const d = midIK(dx, dy);
  if (typeof d === 'string') { const note = $(`noteM${key}`); note.textContent = d; note.className = 'note bad'; return null; }
  return d;
}
const DS402 = (sw) => ({0x00: 'not ready', 0x40: 'disabled', 0x21: 'ready', 0x23: 'switched on', 0x27: 'ENABLED', 0x07: 'quick stop', 0x0F: 'fault reaction', 0x08: 'FAULT'}[sw & 0x6F] || 'state ?');
function driveChip(el, nodes) {
  const recs = nodes.map((n) => motorLive[n]).filter(Boolean);
  if (!transport || recs.length !== nodes.length) { el.textContent = ''; el.className = 'chip first'; return; }
  if (recs.some((r) => !r.ok)) { el.textContent = 'NO REPLY'; el.className = 'chip first bad'; return; }
  if (recs.some((r) => (r.statusword & 0x6F) === 0x08)) { el.textContent = 'FAULT'; el.className = 'chip first bad'; return; }
  if (recs.some((r) => r.moving)) { el.textContent = 'MOVING'; el.className = 'chip first warn'; return; }
  const en = recs.filter((r) => (r.statusword & 0x6F) === 0x27).length;
  el.textContent = en === recs.length ? 'HOLDING' : en ? 'PARTLY ON' : 'OFF'; el.className = 'chip first ' + (en ? 'ok' : 'off');
}
function infoMotor(node) { return info && info.motors.find((m) => m.node === node); }
function renderPanels(tRes, sRes) {
  const conn = !!transport && !!info;
  for (const c of CORNERS) {
    const r = tRes.cornerRes[c.key], st = targetStatus[c.side];
    $(`s${c.key}v`).textContent = fmt(target.corner[c.key]) + '°';
    $(`read${c.key}`).innerHTML = r ? `target: wheel <b>${fmt(r.W[1] - C.W0[1], 0)}</b> mm up vs CAD` : 'target: 4-bar cannot assemble';
    const chip = $(`chip${c.key}`); chip.textContent = st ? 'LIMIT' : 'OK'; chip.className = 'chip ' + (st ? 'bad' : 'ok');
    const im = infoMotor(c.id), rec = motorLive[c.id];
    const signed = im && im.sign !== 0;
    let liveTxt = 'live: not connected';
    if (conn && rec) {
      const sr = sRes.cornerRes[c.key];
      liveTxt = `live: raw <b>${fnum(rec.raw)}</b>° · ` + (signed ? `s <b>${fnum(rec.model)}</b>° · wheel <b>${sr ? fmt(sr.W[1] - C.W0[1], 0) : '–'}</b> mm` : `<span style="color:var(--warn)">direction not confirmed (drawn at the calibrated pose, ${fnum(Math.abs(wrap180(rec.raw - im.ref)), 1)}° off it)</span>`) + ` · ${fnum(rec.torque, 0)}‰ · out ${sensorTxt(rec)}`;
    }
    $(`live${c.key}`).innerHTML = liveTxt;
    driveChip($(`drive${c.key}`), [c.id]);
    const note = $(`note${c.key}`);
    const busy = rec && rec.moving;
    $(`refNow${c.key}`).textContent = im ? `ref raw ${fnum(im.ref)}` : '';
    $(`dirNow${c.key}`).textContent = !im ? '' : im.sign === 0 ? 'not confirmed' : (im.sign > 0 ? 'saved: +raw = up' : 'saved: +raw = down');
    $(`go${c.key}`).disabled = !conn || !signed || !!st || busy || !!run || brakesEngaged;
    if (conn && brakesEngaged) { note.textContent = 'Brakes engaged: Release brakes (top bar) for Go. To free a stuck linkage alone: Release on its card, then Jog (fold below).'; note.className = 'note warn'; }
    else if (conn && !signed) { note.textContent = 'Direction not confirmed: do the direction test below (Go needs both corners of this side).'; note.className = 'note warn'; }
    else { note.textContent = st || ''; note.className = 'note' + (st ? ' bad' : ''); }
  }
  for (const m of MIDS) {
    const k = 'M' + m.key, st = targetStatus[m.key], r = tRes.midRes[m.key];
    $(`s${k}av`).textContent = fmt(r.a1) + '°'; $(`s${k}bv`).textContent = fmt(r.a2) + '°';
    if (r.ok) { $(`s${k}xv`).textContent = fmt(-(r.H[0] - M.H0[0]), 0); $(`s${k}yv`).textContent = fmt(r.H[1] - M.H0[1], 0); }
    $(`read${k}`).innerHTML = r.ok ? `target: axle <b>${fmt(r.H[1] - M.H0[1], 0)}</b> mm up · <b>${fmt(-(r.H[0] - M.H0[0]), 0)}</b> mm fwd · wheel bottom y ${fmt(r.H[1] - M.wheelR, 0)}` : '';
    const chip = $(`chip${k}`); chip.textContent = st ? 'LIMIT' : 'OK'; chip.className = 'chip ' + (st ? 'bad' : 'ok');
    const r0 = motorLive[m.ids[0]], r1 = motorLive[m.ids[1]];
    let liveTxt = 'live: not connected';
    if (conn && r0 && r1) {
      const sr = sRes.midRes[m.key];
      liveTxt = `live: a1 <b>${fnum(r0.model)}</b>° a2 <b>${fnum(r1.model)}</b>° · axle <b>${sr.ok ? fmt(sr.H[1] - M.H0[1], 0) : '–'}</b> mm up · ${fnum(r0.torque, 0)} / ${fnum(r1.torque, 0)}‰ · out ${sensorTxt(r0)} / ${sensorTxt(r1)}`;
    }
    $(`live${k}`).innerHTML = liveTxt;
    driveChip($(`drive${k}`), m.ids);
    const cs = cornersOf(m.key), sideOk = live.mid[m.key] && [cs.front, cs.rear].every((c) => live.corner[c.key] !== null && !live.approx[c.key]);
    $(`go${k}`).disabled = !conn || !sideOk || !!st || (r0 && r0.moving) || (r1 && r1.moving) || !!run || brakesEngaged;
    const note = $(`note${k}`);
    if (conn && brakesEngaged) { note.textContent = 'Brakes engaged: Release brakes (top bar) for Go. To free a stuck linkage alone: Release on its card, then Jog (fold below).'; note.className = 'note warn'; }
    else if (conn && !sideOk) { note.textContent = 'Go needs both corners on this side confirmed (and the middle zeros in NVS).'; note.className = 'note warn'; }
    else { note.textContent = st || ''; note.className = 'note' + (st ? ' bad' : ''); }
  }
  document.querySelectorAll('[data-off],[data-on],[data-sign]').forEach((b) => { b.disabled = !conn; });
  // a jog needs only its own motor on (Release brakes, or Release on the card); the firmware checks the side
  const motorOn = (n) => { const r = motorLive[n]; return !!r && r.ok && (r.statusword & 0x6F) === 0x27; };
  document.querySelectorAll('[data-jog]').forEach((b) => { b.disabled = !conn || !motorOn(+b.dataset.jog); });
  document.querySelectorAll('[data-ref]').forEach((b) => { const im = infoMotor(+b.dataset.ref); b.disabled = !conn || !im || im.sign === 0; });
  $('targetToLive').disabled = !conn;
  $('goAll').disabled = !conn || !!run || !!targetStatus.L || !!targetStatus.R || brakesEngaged;
}

// views
function setView(v) {
  // plan: aim a little behind the middle and back off, so the whole robot sits above the bottom panel
  const t = v === 'plan' ? new THREE.Vector3(300, 120, 0) : new THREE.Vector3(0, 150, 0), d = v === 'plan' ? 2750 : 2100;
  // plan: above and a little behind / right, front at the top and left on the left, like the panels
  const dirs = {plan: [0.5, 1, -0.16], iso: [-0.6, 0.45, 0.66], side: [0, 0.05, 1], front: [-1, 0.05, 0], top: [0, 1, 0.0001]};
  const a = new THREE.Vector3(...dirs[v]).normalize();
  camera.position.copy(t).addScaledVector(a, d); controls.target.copy(t); controls.update();
  document.querySelectorAll('[data-view]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.view === v));
}
document.querySelectorAll('[data-view]').forEach((b) => b.addEventListener('click', () => setView(b.dataset.view)));
$('grid').addEventListener('change', (e) => { grid.visible = e.target.checked; });
$('limits').addEventListener('change', (e) => { overlay.visible = e.target.checked; });
$('collide').addEventListener('change', update);
// sets the target as given (no clamping): "reset to CAD" and "target = live" use it, so a live pose
// that is already outside the limits is shown as it is
function setTargets(pose) {
  for (const c of CORNERS) target.corner[c.key] = pose.corner[c.key];
  for (const m of MIDS) target.mid[m.key] = [...pose.mid[m.key]];
  syncSliders(); update();
}
// ---- all six wheel heights together ----
// One slider: the ground plane depth below the chassis plate. Its range is the part every wheel can
// reach with both sides inside the limits (the smallest common range), found once at load.
const LEVEL_RANGE = (() => {
  const ok = [];
  for (let d = 0; d <= 400; d++) { const p = levelPose(d); ok[d] = !!p && sideStatus(p, 'L') === null && sideStatus(p, 'R') === null; }
  const seed = ok[Math.round(HOME_DROP_MM)] ? Math.round(HOME_DROP_MM) : ok.indexOf(true);
  if (seed < 0) return null;
  let lo = seed, hi = seed;
  while (lo > 0 && ok[lo - 1]) lo--;
  while (hi < 400 && ok[hi + 1]) hi++;
  return [lo, hi];
})();
let levelLast = null;
function levelInit() {
  const el = $('sAll');
  if (!LEVEL_RANGE) { el.disabled = true; $('sAllv').textContent = 'no common height'; return; }
  el.min = LEVEL_RANGE[0]; el.max = LEVEL_RANGE[1]; el.value = HOME_DROP_MM; levelShow(+el.value, false);
}
function levelShow(d, on) { $('sAllv').textContent = `${d.toFixed(0)} mm (${(d / 25.4).toFixed(2)} in) below the plate` + (on ? '' : ' · not level now'); }
$('sAll').addEventListener('input', (e) => {
  const d = +e.target.value, cand = levelPose(d);
  if (!cand) return;
  const before = clonePose(target);
  applyTarget(cand);
  const reached = CORNERS.every((c) => Math.abs(target.corner[c.key] - cand.corner[c.key]) < 1e-6) && MIDS.every((m) => errOf(target.mid[m.key], cand.mid[m.key]) < 1e-6);
  if (reached) { levelLast = d; levelShow(d, true); return; }
  // the way from the current targets to the level pose crosses a limit: keep the last level pose
  setTargets(levelLast !== null ? levelPose(levelLast) : before);
  e.target.value = levelLast !== null ? levelLast : e.target.value;
  levelShow(+e.target.value, levelLast !== null);
  logLine('warn', 'all heights: the way from the current targets to a level pose crosses a limit; set the wheels nearer level first (e.g. All home)');
});
$('homeAll').addEventListener('click', () => homeTargets(['FL', 'FR', 'RL', 'RR', 'L', 'R']));
// ---- driving-mode poses from Jon's CAD (2026-12-01); targets only, Go moves ----
// HOLONOMIC (Lift_Drive_-_Holonomic_-_HOLONOMIC.STEP): every corner at the CAD pose (s 0, wheel
//   bottoms on the CAD ground, 78 mm below the plate), both middle axles straight up 25.2 mm
//   (axle y 144.0: tires 23 mm off the ground), so only the 4 omni wheels touch.
// FORWARD (…_FWD_MODE.STEP, the side Jon marked correct, both sides the same): front corners at
//   s +44.0 (front wheels 58 mm up; Jon's CAD had +49.58 / 63 mm, where the corner hits itself:
//   Rev M, Ken: 5 mm less lift clears), rear corners at the CAD pose, both middle axles 100 mm
//   forward on the ground (base level). Over-centre up to 5 mm: the rear 5-bar link is nearly flat.
function presetPose(name) {
  if (name === 'holo') { const d = midIK(0, 144.0 - M.H0[1]); if (typeof d === 'string') return null; return {corner: {FL: 0, FR: 0, RL: 0, RR: 0}, mid: {L: [...d], R: [...d]}}; }
  if (name === 'fwd') { const d = midIK(-100, 118.85 - M.H0[1]); if (typeof d === 'string') return null; return {corner: {FL: 44, FR: 44, RL: 0, RR: 0}, mid: {L: [...d], R: [...d]}}; }
  return null;
}
for (const [id, name, label] of [['holoAll', 'holo', 'Holonomic'], ['fwdAll', 'fwd', 'Forward mode']]) {
  const p = presetPose(name), bad = p && ['L', 'R'].map((s) => sideStatus(p, s)).find((x) => x);
  if (!p || bad) { $(id).disabled = true; $(id).title = `${label}: not allowed by the limits (${bad || 'geometry'})`; continue; }
  $(id).addEventListener('click', () => { setTargets(p); levelLast = null; levelShow(+$('sAll').value, false); logLine('sys', `${label} targets set for all six: press Go all to move`); });
}
$('goAll').addEventListener('click', () => goTo(['FL', 'FR', 'RL', 'RR', 'L', 'R']));
$('reset').addEventListener('click', () => setTargets({corner: {FL: 0, FR: 0, RL: 0, RR: 0}, mid: {L: [0, 0], R: [0, 0]}}));
$('targetToLive').addEventListener('click', () => setTargets(shownPose()));

// Risky actions: the first click arms the button for 5 s (amber, "Click again to confirm"),
// the second click does it. The same rule in the seat console and the chair panel.
function armed(btn, what) {
  if (btn._armT) { clearTimeout(btn._armT); btn._armT = null; btn.classList.remove('armed'); btn.textContent = btn._armLabel; return true; }
  btn._armLabel = btn.textContent; btn.textContent = 'Click again to confirm'; btn.classList.add('armed');
  logLine('warn', what + ' Click again within 5 s to confirm.');
  btn._armT = setTimeout(() => { btn._armT = null; btn.classList.remove('armed'); btn.textContent = btn._armLabel; }, 5000);
  return false;
}
function logLine(cls, text) {
  if (window.__chairHosted && (cls === 'warn' || cls === 'err')) { hostLastWarn = text; hostStatus(true); }
  const line = document.createElement('div');
  line.innerHTML = `<span class="t">${new Date().toLocaleTimeString()} </span>`;
  const b = document.createElement('span'); b.className = cls; b.textContent = text; line.appendChild(b);
  if (typeof rec !== 'undefined' && rec.on) rec.events.push(text);
  const log = $('log'); log.appendChild(line);
  while (log.childNodes.length > 300) log.removeChild(log.firstChild);
  log.scrollTop = log.scrollHeight;
}
function setStatus(state, text) { const el = $('status'); el.className = 'pill' + (state ? ' ' + state : ''); el.textContent = text; }

// ============ stream_frame + base protocol (module 8, ../../main/base_protocol.hpp) ============
const DEFAULT_VID = 0x1209, VENDOR_CLASS = 0xFF;
const MAGIC0 = 0x54, MAGIC1 = 0x4F, HEADER_SIZE = 9, CRC_SIZE = 4, CORRELATION_SIZE = 2;
const MAX_PAYLOAD = 4096, MAX_FRAME = HEADER_SIZE + CORRELATION_SIZE + MAX_PAYLOAD + CRC_SIZE;
const FLAGS_REQUEST = (1 << 4), FLAGS_REPLY_BIT = 0x01, FLAG_CORRELATION = 0x02;
const MODULE_DISCOVERY = 0xFF, T_LIST_MODULES = 0x00;
const MODULE = 8, PROTOCOL_VERSION = 6;
const T = {GET_INFO: 0x10, GET_STATE: 0x11, STOP: 0x12, DISABLE_ALL: 0x13, DISABLE: 0x14, JOG: 0x15, MOVE_CORNER: 0x16, MOVE_MID: 0x17,
  SET_STREAMING: 0x18, SET_TORQUE_LIMIT: 0x19, RESET_FAULT: 0x1A, CHECK_SIDE: 0x1B, SET_CORNER_SIGN: 0x1C, SET_CORNER_REF: 0x1D, ENGAGE_BRAKES: 0x1E, RELEASE_BRAKES: 0x1F, SET_SPEED: 0x20, MOVE_LEVEL: 0x21, SCAN: 0x22, WHEEL_SPIN: 0x23, WHEELS_OFF: 0x24, WHEEL_FORWARD: 0x25, DRIVE_MODE: 0x26, DRIVE_CMD: 0x27, RELEASE_ONE: 0x28, WAVE: 0x29, OK: 0x81, ERROR: 0x82, INFO: 0x90, STATE: 0x91, TELEMETRY: 0x94, SCAN_RESULT: 0x95};
const REQ_NAME = {}; for (const [k, v] of Object.entries(T)) REQ_NAME[v] = k;
const STREAM_PERIOD_MS = 200;

const CRC_TABLE = (() => { const t = new Uint32Array(256); for (let i = 0; i < 256; i++) { let c = i; for (let k = 0; k < 8; k++) c = (c & 1) ? ((c >>> 1) ^ 0xEDB88320) : (c >>> 1); t[i] = c >>> 0; } return t; })();
function crc32(bytes) { let c = 0xFFFFFFFF; for (let i = 0; i < bytes.length; i++) c = CRC_TABLE[(c ^ bytes[i]) & 0xFF] ^ (c >>> 8); return (~c) >>> 0; }
if (crc32(new TextEncoder().encode('123456789')) !== 0xCBF43926) throw new Error('CRC-32 self-test failed');
function buildFrame(type, payload, module = MODULE) {
  payload = payload || new Uint8Array(0);
  const frame = new Uint8Array(HEADER_SIZE + payload.length + CRC_SIZE);
  const view = new DataView(frame.buffer);
  view.setUint16(0, 0x4F54, true);
  frame[2] = FLAGS_REQUEST | ((type & 0x80) ? FLAGS_REPLY_BIT : 0);
  frame[3] = module; frame[4] = type;
  view.setUint32(5, payload.length, true);
  frame.set(payload, HEADER_SIZE);
  view.setUint32(HEADER_SIZE + payload.length, crc32(frame.subarray(0, HEADER_SIZE + payload.length)), true);
  return frame;
}
class StreamParser {
  constructor() { this.buf = new Uint8Array(0); }
  reset() { this.buf = new Uint8Array(0); }
  feed(chunk) {
    const merged = new Uint8Array(this.buf.length + chunk.length);
    merged.set(this.buf, 0); merged.set(chunk, this.buf.length);
    const frames = []; let pos = 0;
    for (;;) {
      while (pos < merged.length && !(merged[pos] === MAGIC0 && (pos + 1 >= merged.length || merged[pos + 1] === MAGIC1))) pos++;
      if (merged.length - pos < 3) break;
      const flags = merged[pos + 2];
      const ext = (flags & FLAG_CORRELATION) ? CORRELATION_SIZE : 0;
      const headerSize = HEADER_SIZE + ext;
      if (merged.length - pos < headerSize) break;
      const view = new DataView(merged.buffer, merged.byteOffset + pos);
      const len = view.getUint32(5 + ext, true);
      if (len > MAX_PAYLOAD) { pos++; continue; }
      const total = headerSize + len + CRC_SIZE;
      if (merged.length - pos < total) break;
      const expected = view.getUint32(headerSize + len, true);
      if (crc32(merged.subarray(pos, pos + headerSize + len)) !== expected) { pos++; continue; }
      frames.push({module: merged[pos + 3], type: merged[pos + 4], reply: (flags & FLAGS_REPLY_BIT) !== 0, payload: merged.slice(pos + headerSize, pos + headerSize + len)});
      pos += total;
    }
    this.buf = merged.slice(pos);
    return frames;
  }
}
const parser = new StreamParser();
class Reader {
  constructor(p) { this.p = p; this.dv = new DataView(p.buffer, p.byteOffset, p.byteLength); this.i = 0; }
  need(n) { if (this.i + n > this.p.length) throw new Error('truncated payload'); }
  u8() { this.need(1); return this.p[this.i++]; }
  i8() { this.need(1); return this.dv.getInt8(this.i++); }
  u16() { this.need(2); const v = this.dv.getUint16(this.i, true); this.i += 2; return v; }
  i16() { this.need(2); const v = this.dv.getInt16(this.i, true); this.i += 2; return v; }
  u32() { this.need(4); const v = this.dv.getUint32(this.i, true); this.i += 4; return v; }
  f32() { this.need(4); const v = this.dv.getFloat32(this.i, true); this.i += 4; return v; }
  str() { const n = this.u8(); this.need(n); const s = new TextDecoder().decode(this.p.subarray(this.i, this.i + n)); this.i += n; return s; }
  rest() { return new TextDecoder().decode(this.p.subarray(this.i)); }
}
const u8 = (v) => new Uint8Array([v]);
function pack(...fields) { // [['u8', v], ['f32', v], ['u16', v]]
  const size = fields.reduce((n, [t]) => n + ({u8: 1, u16: 2, f32: 4}[t]), 0);
  const b = new Uint8Array(size), dv = new DataView(b.buffer); let i = 0;
  for (const [t, v] of fields) { if (t === 'u8') b[i++] = v; else if (t === 'u16') { dv.setUint16(i, v, true); i += 2; } else { dv.setFloat32(i, v, true); i += 4; } }
  return b;
}
function decodeInfo(p) {
  const r = new Reader(p), inf = {version: r.u8(), project: r.str(), fw: r.str(), build: r.str(), idf: r.str(), motors: []};
  const n = r.u8();
  for (let i = 0; i < n; i++) inf.motors.push({node: r.u8(), name: r.str(), role: r.u8(), linkage: r.u8(), side: r.u8(), rear: r.u8() !== 0, sign: r.i8(), ref: r.f32()});
  inf.sRef = r.f32(); inf.cornerMin = r.f32(); inf.cornerMax = r.f32(); inf.minGap = r.f32(); inf.maxStep = r.f32(); inf.maxJog = r.f32();
  inf.torqueLimit = r.u16(); inf.torqueCeiling = r.u16(); inf.ratedMnm = r.u32(); inf.period = r.u16(); inf.streaming = r.u8() !== 0;
  inf.speed = null; inf.maxSpeed = null;
  if (r.p.length - r.i >= 8) { inf.speed = r.f32(); inf.maxSpeed = r.f32(); } // v2
  inf.wheelMaxRpm = r.p.length - r.i >= 4 ? r.f32() : null; // v3
  inf.caps = r.p.length - r.i >= 16 ? {holoV: r.f32(), holoW: r.f32(), fwdV: r.f32(), fwdW: r.f32()} : null; // v6
  return inf;
}
function decodeState(p) {
  const r = new Reader(p), s = {uptime: r.u32(), flags: r.u8(), motors: [], sides: []};
  const n = r.u8();
  for (let i = 0; i < n; i++) s.motors.push({node: r.u8(), ok: r.u8() !== 0, statusword: r.u16(), errorCode: r.u16(), raw: r.f32(), model: r.f32(), torque: r.i16(), velocity: r.f32(), sensorOk: r.u8() !== 0, sensor: r.f32(), moving: r.u8() !== 0});
  const k = r.u8();
  for (let i = 0; i < k; i++) s.sides.push({valid: r.u8() !== 0, fs: r.f32(), a1: r.f32(), a2: r.f32(), rs: r.f32(), gapF: r.f32(), gapR: r.f32(), allowed: r.u8() !== 0, reason: r.str()});
  s.can = null; // v2 CAN block
  if (r.p.length - r.i >= 21) s.can = {state: r.u8(), tec: r.u16(), rec: r.u16(), busErrors: r.u32(), busOffCount: r.u32(), signalErrors: r.u32(), ackErrors: r.u32()};
  s.wheels = []; // v3 wheel block
  if (r.p.length - r.i >= 1) { const nw = r.u8(); for (let i = 0; i < nw; i++) s.wheels.push({node: r.u8(), ok: r.u8() !== 0, enabled: r.u8() !== 0, statusword: r.u16(), error: r.u16(), rpm: r.f32(), target: r.f32(), current: r.f32(), temp: r.f32()}); }
  if (r.p.length - r.i >= 1) { const nw = r.u8(); for (let i = 0; i < nw; i++) { const sg = r.u8(), conf = r.u8() !== 0; if (s.wheels[i]) { s.wheels[i].fwd = sg >= 128 ? sg - 256 : sg; s.wheels[i].fwdOk = conf; } } } // v4
  if (r.p.length - r.i >= 1) { const nw = r.u8(); for (let i = 0; i < nw; i++) { const pos = r.f32(); if (s.wheels[i]) s.wheels[i].pos = pos; } } // v5
  s.drive = null; // v6 drive block
  if (r.p.length - r.i >= 1 && r.u8()) s.drive = {mode: r.u8(), state: r.u8(), source: r.u8(), joystick: r.u8(), vx: r.f32(), vy: r.f32(), wz: r.f32(), vCap: r.f32(), wCap: r.f32(), scale: r.f32(), holoWhy: r.str(), fwdWhy: r.str(), lastStop: r.str()};
  return s;
}

// ============================ transports (same as STEM_V3/web) ============================
let transport = null;
async function requestUsbDevice() { return await navigator.usb.requestDevice({filters: [{vendorId: DEFAULT_VID}]}); }
class UsbTransport {
  constructor() { this.device = null; this.iface = null; this.epIn = null; this.epOut = null; this.reading = false; }
  async open() {
    this.device = await requestUsbDevice();
    await this.device.open();
    if (this.device.configuration === null) await this.device.selectConfiguration(1);
    const config = this.device.configuration; if (!config) throw new Error('no active USB configuration');
    let found = null;
    for (const itf of config.interfaces) { for (const alt of itf.alternates) {
      if (alt.interfaceClass !== VENDOR_CLASS) continue;
      let inEp = null, outEp = null;
      for (const ep of alt.endpoints) { if (ep.type !== 'bulk') continue; if (ep.direction === 'in' && !inEp) inEp = ep; else if (ep.direction === 'out' && !outEp) outEp = ep; }
      if (inEp && outEp) { found = {itf: itf.interfaceNumber, alt: alt.alternateSetting, inEp, outEp}; break; }
    } if (found) break; }
    if (!found) throw new Error('no vendor-specific (0xFF) interface with a bulk IN+OUT pair');
    await this.device.claimInterface(found.itf);
    if (found.alt !== 0) await this.device.selectAlternateInterface(found.itf, found.alt);
    this.iface = found.itf; this.epIn = found.inEp.endpointNumber; this.epOut = found.outEp.endpointNumber;
  }
  describe() { const d = this.device; return (d.productName || 'USB device') + ' (' + d.vendorId.toString(16).padStart(4, '0') + ':' + d.productId.toString(16).padStart(4, '0') + ') [WebUSB]'; }
  async send(bytes) {
    let sent = 0;
    while (sent < bytes.length) {
      const out = await this.device.transferOut(this.epOut, sent === 0 ? bytes : bytes.subarray(sent));
      if (out.status !== 'ok') throw new Error('OUT transfer status: ' + out.status);
      const n = out.bytesWritten || 0; if (n === 0) throw new Error('OUT transfer made no progress'); sent += n;
    }
  }
  async readLoop(onData) {
    this.reading = true;
    while (this.reading && this.device) {
      let result;
      try { result = await this.device.transferIn(this.epIn, MAX_FRAME); } catch (e) { if (this.reading) throw e; return; }
      if (!this.reading) return;
      if (result.status === 'stall') { try { await this.device.clearHalt('in', this.epIn); } catch (_) {} continue; }
      if (result.data && result.data.byteLength) onData(new Uint8Array(result.data.buffer, result.data.byteOffset, result.data.byteLength));
    }
  }
  async close() { this.reading = false; if (this.device) { if (this.iface !== null) { try { await this.device.releaseInterface(this.iface); } catch (_) {} } try { await this.device.close(); } catch (_) {} } this.device = null; }
}
class SerialTransport {
  constructor() { this.port = null; this.reader = null; this.writer = null; this.reading = false; }
  async open() { this.port = await navigator.serial.requestPort({filters: [{usbVendorId: DEFAULT_VID}]}); await this.port.open({baudRate: 115200}); this.writer = this.port.writable.getWriter(); }
  describe() { return 'USB serial frames [Web Serial]'; }
  async send(bytes) { await this.writer.write(bytes); }
  async readLoop(onData) {
    this.reading = true; this.reader = this.port.readable.getReader();
    try { while (this.reading) { const {value, done} = await this.reader.read(); if (done) { if (this.reading) throw new Error('serial connection closed'); break; } if (value && value.length) onData(new Uint8Array(value.buffer, value.byteOffset, value.byteLength)); } }
    finally { try { this.reader.releaseLock(); } catch (_) {} this.reader = null; }
  }
  async close() {
    this.reading = false;
    if (this.reader) { try { await this.reader.cancel(); } catch (_) {} try { this.reader.releaseLock(); } catch (_) {} this.reader = null; }
    if (this.writer) { try { await this.writer.close(); } catch (_) {} try { this.writer.releaseLock(); } catch (_) {} this.writer = null; }
    if (this.port) { try { await this.port.close(); } catch (_) {} this.port = null; }
  }
}

// ---- hosted in the chair console (chair_console.html, this folder): the parent page owns the USB link(s) ----
// Opened as base_console.html?hosted, this page has no Connect buttons: the parent forwards the
// device's bytes here and sends this page's frames to the board that hosts module 8.
const HOSTED = new URLSearchParams(location.search).has('hosted') && window.parent !== window;
class HostTransport {
  constructor() { this.onData = null; this.done = null; }
  async open() {}
  describe() { return 'the chair console\'s link'; }
  async send(bytes) { window.parent.postMessage({chair: 1, kind: 'tx', module: MODULE, bytes}, '*'); }
  readLoop(onData) { this.onData = onData; return new Promise((resolve) => { this.done = resolve; }); }
  async close() { this.onData = null; if (this.done) this.done(); this.done = null; }
}

function send(type, payload) {
  if (!transport) return;
  transport.send(buildFrame(type, payload)).catch((e) => logLine('err', 'send failed: ' + (e.message || e)));
}

// ============================ commands ============================
// ---- Go: drive linkages to their targets, only when Go is clicked ----
// Nothing moves on its own: sliders and Home only move the ghost (the target). Go sends it.
// One command per linkage, no step limit, all sent together with speeds scaled so every linkage
// arrives at the same time; the straight path from the live pose is checked first with the same
// rules as the sliders. The firmware checks each command again and its watchdog still stops on
// anything unexpected. STOP, an error reply, a lost link or a move not arriving cancels it.
const ARRIVE_DEG = 0.5;   // no step limit: one command per linkage (Jon, 2026-12-01)
const stepTimeoutMs = (deg) => 10000 + 2000 * deg / ((info && info.speed) || 10);   // half the set speed, plus 10 s
let run = null;   // {goal: pose, keys, t: start, ms: timeout}
const isMidKey = (k) => k === 'L' || k === 'R';
const nodesOf = (k) => isMidKey(k) ? MIDS.find((m) => m.key === k).ids : [CORNERS.find((c) => c.key === k).id];
const valOf = (pose, k) => isMidKey(k) ? pose.mid[k] : pose.corner[k];
const errOf = (a, b) => Array.isArray(a) ? Math.max(Math.abs(a[0] - b[0]), Math.abs(a[1] - b[1])) : Math.abs(a - b);
function setKey(pose, k, from) { if (isMidKey(k)) pose.mid[k] = [...from.mid[k]]; else pose.corner[k] = from.corner[k]; }
function homeTargets(keys) {
  if (!HOME) { logLine('err', 'home pose cannot be reached by these linkages (geometry)'); return; }
  const p = clonePose(target);
  for (const k of keys) setKey(p, k, HOME);
  setTargets(p);
  if (keys.length === 6) { $('sAll').value = HOME_DROP_MM; levelLast = HOME_DROP_MM; levelShow(HOME_DROP_MM, true); }
  logLine('sys', `home target set for ${keys.map((k) => isMidKey(k) ? 'M' + k : k).join(', ')}: press Go to move`);
}
function liveReady(k) {
  if (isMidKey(k)) { const cs = cornersOf(k); return !!live.mid[k] && [cs.front, cs.rear].every((c) => live.corner[c.key] !== null && !live.approx[c.key]); }
  const c = CORNERS.find((x) => x.key === k), im = infoMotor(c.id);
  return live.corner[k] !== null && live.corner[k] !== undefined && !live.approx[k] && !!im && im.sign !== 0;
}
// why the straight path from `from` to goal for these keys is refused, or null
function pathProblem(from, keys, goal) {
  const to = clonePose(from), rec = recoveryBounds(from);
  for (const k of keys) setKey(to, k, goal);
  // a corner the Go moves must END inside its travel (a recovering one may only come back in)
  for (const k of keys) if (!isMidKey(k) && !(to.corner[k] >= CORNER_MIN_S && to.corner[k] <= CORNER_MAX_S)) return `${k} target outside its travel (−151.7 … +44°)`;
  let span = 0;
  for (const c of CORNERS) span = Math.max(span, Math.abs(to.corner[c.key] - from.corner[c.key]));
  for (const m of MIDS) for (const i of [0, 1]) span = Math.max(span, Math.abs(to.mid[m.key][i] - from.mid[m.key][i]));
  const n = Math.max(1, Math.ceil(span / PATH_STEP));
  // like the firmware: along the way within the settle slack (a part parked just past a limit
  // does not block); the targets themselves come from the sliders, which stay strictly inside
  for (let i = 0; i <= n; i++) { const p = lerpPose(from, to, i / n);
    for (const side of ['L', 'R']) { const why = sideStatus(p, side, true, rec); if (why) return `${side === 'L' ? 'left' : 'right'} side at ${(100 * i / n).toFixed(0)}% of the way: ${why}`; } }
  return null;
}

// ---- middle wheels lift and lower straight, not dragged (Jon, 2026-12-02; Geometry.md §8) ----
// A straight crank move between a lifted and a grounded middle wheel at a different fore/aft
// position (Holonomic <-> Forward) drags the wheel along the floor: 24 mm fore/aft while within
// 1 mm of the ground. Instead the wheel leaves / meets the ground vertically, as high as the
// over-centre limit allows at that fore/aft position (only ~3 mm at 100 mm forward), then rises
// along that limit while it moves (0 mm fore/aft within 2 mm of the ground). Ordering keeps four
// wheels down: wheels coming down move first, wheels going up after.
const GROUND_BAND_MM = 3;    // a middle wheel bottom within this of the lowest corner wheel is on the ground
const RAMP_STEP_MM = 10;     // fore/aft spacing of the ramp waypoints
const RAMP_MARGIN_MM = 1;    // kept below the highest allowed axle at each waypoint
const RAMP_MIN_DX_MM = 2;    // less fore/aft change than this: a plain move
const RAMP_CLEAR_MM = 10;    // this far off the ground the wheel may go straight to its goal
const RAMP_DIP_MM = 5;       // ... if that straight crank move keeps it at least this far up
function cornerGround(pose) {   // y of the lowest corner wheel bottom (the floor)
  let g = Infinity;
  for (const c of CORNERS) { const r = cornerSolve(pose.corner[c.key]); if (!r) return null; g = Math.min(g, r.W[1] - CORNER_WHEEL_R); }
  return g;
}
// crank waypoints (each [d1, d2]) taking middle k from `cur` to `goal` (both crank pairs), the
// corners held as in `cur`; null when no ramp is needed; a string when one is needed but no
// allowed ramp exists
function midRamp(cur, goal, k) {
  const a = midSolve(...cur.mid[k]), b = midSolve(...goal.mid[k]), g = cornerGround(cur);
  if (!a.ok || !b.ok || g === null) return null;
  const gy = g + M.wheelR, aDown = a.H[1] - gy <= GROUND_BAND_MM, bDown = b.H[1] - gy <= GROUND_BAND_MM;
  if (aDown === bDown || Math.abs(b.H[0] - a.H[0]) < RAMP_MIN_DX_MM) return null;
  const [G, U] = aDown ? [a.H, b.H] : [b.H, a.H];     // planned from the grounded end up
  const rec = recoveryBounds(cur);                    // a corner still coming back into its travel
  const okAt = (x, y) => { const d = midIK(x - M.H0[0], y - M.H0[1]); if (typeof d === 'string') return null;
    const p = clonePose(cur); p.mid[k] = d; return sideStatus(p, k, false, rec) ? null : d; };
  // highest allowed axle at fore/aft x, between the ground and the lifted height (bisection: the
  // over-centre limit only tightens as the axle rises); pathProblem checks every leg afterwards
  const yMax = (x) => {
    if (okAt(x, U[1])) return U[1];
    let lo = G[1], hi = U[1];
    if (!okAt(x, lo)) return null;
    for (let i = 0; i < 9; i++) { const m = (lo + hi) / 2; if (okAt(x, m)) lo = m; else hi = m; }
    return lo;
  };
  const pts = [];
  let x = G[0], y0 = yMax(x);
  if (y0 === null || y0 - RAMP_MARGIN_MM - G[1] < 1) return `${k === 'L' ? 'left' : 'right'} middle cannot lift straight off the ground here (over-centre limit)`;
  let y = Math.min(U[1], y0 - RAMP_MARGIN_MM); pts.push([x, y]);
  const dir = Math.sign(U[0] - G[0]);
  // a straight crank move from axle (x, y) to U: allowed all the way and the wheel well clear
  const chordOk = (x0, y0) => {
    const d0 = midIK(x0 - M.H0[0], y0 - M.H0[1]), d1 = midIK(U[0] - M.H0[0], U[1] - M.H0[1]);
    if (typeof d0 === 'string' || typeof d1 === 'string') return false;
    for (let i = 0; i <= 20; i++) {
      const t = i / 20, d = [d0[0] + t * (d1[0] - d0[0]), d0[1] + t * (d1[1] - d0[1])], r = midSolve(...d);
      if (!r.ok || r.H[1] - G[1] < RAMP_DIP_MM) return false;
      const p = clonePose(cur); p.mid[k] = d; if (sideStatus(p, k, false, rec)) return false;
    }
    return true;
  };
  while (y < U[1] - 1e-6) {
    if (y - G[1] >= RAMP_CLEAR_MM && chordOk(x, y)) break;   // clear of the floor: straight to the goal
    x = Math.abs(U[0] - x) <= RAMP_STEP_MM ? U[0] : x + dir * RAMP_STEP_MM;
    const ym = yMax(x); if (ym === null) return `${k === 'L' ? 'left' : 'right'} middle: no allowed ramp at ${(x - M.H0[0]).toFixed(0)} mm`;
    y = Math.max(y, Math.min(U[1], ym - RAMP_MARGIN_MM)); pts.push([x, y]);
    if (x === U[0] && y < U[1] - 1e-6) { y = U[1]; pts.push([x, y]); }
  }
  const last = pts[pts.length - 1];
  if (Math.abs(last[0] - U[0]) > 1e-6 || Math.abs(last[1] - U[1]) > 1e-6) pts.push([U[0], U[1]]);   // then across at full height
  // fewer stops (each waypoint is a stop): from the top of the straight lift, skip ramp points the
  // wheel can go past in one crank move that stays allowed and never sinks below where it started
  const legOk = (p0, p1) => {
    const d0 = midIK(p0[0] - M.H0[0], p0[1] - M.H0[1]), d1 = midIK(p1[0] - M.H0[0], p1[1] - M.H0[1]);
    if (typeof d0 === 'string' || typeof d1 === 'string') return false;
    for (let i = 0; i <= 20; i++) {
      const t = i / 20, d = [d0[0] + t * (d1[0] - d0[0]), d0[1] + t * (d1[1] - d0[1])], r = midSolve(...d);
      if (!r.ok || r.H[1] < p0[1] - 0.05) return false;
      const p = clonePose(cur); p.mid[k] = d; if (sideStatus(p, k, false, rec)) return false;
    }
    return true;
  };
  for (let i = 0; i + 2 < pts.length - 1;) { if (legOk(pts[i], pts[i + 2])) pts.splice(i + 1, 1); else i++; }
  const way = [];
  for (const [px, py] of pts.slice(0, -1)) { const d = midIK(px - M.H0[0], py - M.H0[1]); if (typeof d === 'string') return `${k} middle ramp: ${d}`; way.push(d); }
  // lifting: up from the ground, then across, ending exactly on the goal's cranks; lowering: the
  // same path backwards from the current (lifted) cranks, ending on the goal (grounded)
  if (aDown) { way.push([...goal.mid[k]]); return way; }
  way.reverse(); way.push([...goal.mid[k]]); return way;
}
// the stages of a Go that ramps the middles, or null (plain Go); logs and returns 'refused' when
// a ramp is needed but not allowed
function rampPlan(from, keys, goal) {
  const ms = keys.filter(isMidKey), cs = keys.filter((k) => !isMidKey(k));
  if (!ms.length) return null;
  // wheels coming down first: a middle that ends on the ground moves before the corners
  const gGoal = cornerGround(goal), midDown = ms.some((k) => { const r = midSolve(...goal.mid[k]); return r.ok && gGoal !== null && r.H[1] - M.wheelR - gGoal <= GROUND_BAND_MM; });
  const stages = []; let cur = clonePose(from), ramped = false;
  const corners = () => { if (!cs.length) return; const p = clonePose(cur); for (const k of cs) setKey(p, k, goal); stages.push({keys: cs, goal: p}); cur = p; };
  const middles = () => {
    const ways = {}; let n = 1;
    for (const k of ms) { const w = midRamp(cur, goal, k); if (typeof w === 'string') return w; ways[k] = w || [[...goal.mid[k]]]; if (w) ramped = true; n = Math.max(n, ways[k].length); }
    for (let i = 0; i < n; i++) { const p = clonePose(cur); for (const k of ms) p.mid[k] = [...ways[k][Math.min(i, ways[k].length - 1)]]; stages.push({keys: ms, goal: p}); cur = p; }
    return null;
  };
  let why = null;
  if (midDown) { why = middles(); if (!why) corners(); } else { corners(); why = middles(); }
  if (why) { logLine('err', `Go refused: ${why}`); return 'refused'; }
  if (!ramped) return null;
  let p = clonePose(from);
  for (const [i, st] of stages.entries()) {
    const bad = pathProblem(p, st.keys, st.goal);
    if (bad) { logLine('err', `Go refused: middle-wheel ramp step ${i + 1}/${stages.length}: ${bad}`); return 'refused'; }
    p = clonePose(st.goal);
  }
  return stages;
}
// next: the stages still to run after this one ([{keys, goal}]); staged: this is one of them
function goTo(keys, goalIn = null, next = null, staged = false) {
  if (!transport || !info) { logLine('err', 'not connected'); return; }
  if (run) { logLine('warn', 'already moving: wait for it or press STOP'); return; }
  if (brakesEngaged) { logLine('err', 'brakes engaged: Release brakes first'); return; }
  const goal = clonePose(goalIn || target), from = clonePose(shownPose());
  keys = keys.filter((k) => !liveReady(k) || errOf(valOf(goal, k), valOf(from, k)) > ARRIVE_DEG);
  if (!keys.length) {
    if (next && next.length) { const [st, ...rest] = next; goTo(st.keys, st.goal, rest, true); return; }
    logLine('sys', 'already at the target'); return;
  }
  const missing = keys.filter((k) => !liveReady(k));
  if (missing.length) { logLine('err', `no live pose or direction not confirmed for ${missing.map((k) => isMidKey(k) ? 'M' + k : k).join(', ')}; nothing sent`); return; }
  // all six to a level target from a level pose: the firmware moves them on ONE plane
  if (keys.length === 6 && !staged) {
    const lv = levelInfo(goal), lf = levelInfo(from);
    if (lv && lf && lv.spread < 0.5 && lf.spread < 3 && MIDS.every((m) => Math.abs(lv.hx[m.key] - lf.hx[m.key]) < 3)) {
      const mmS = Math.max(1, +$('planeSpeed').value || 20);
      run = {goal, keys, t: performance.now(), ms: 10000 + 2000 * Math.abs(lv.h - lf.h) / mmS, level: true};
      logLine('tx', `Go all: level move, plane ${(M.baseBottom - lf.h).toFixed(0)} → ${(M.baseBottom - lv.h).toFixed(0)} mm below the plate at ${mmS} mm/s`);
      send(T.MOVE_LEVEL, pack(['f32', lv.h], ['f32', mmS], ['f32', lv.hx.L], ['f32', lv.hx.R]));
      update(); return;
    }
    if (lv && lv.spread < 0.5) logLine('warn', `Go all: the wheels are ${lf ? lf.spread.toFixed(1) + ' mm apart' : 'not all read'} now, so this one is a joint move (not on one plane); the next level target will be`);
  }
  // every linkage starts together and runs at a speed scaled to its own travel, so all arrive
  // together and the whole robot moves along one straight line: that line is what is checked
  if (!staged) {
    const t0 = performance.now(), plan = rampPlan(from, keys, goal);
    if (window.__debugTiming) console.log(`rampPlan ${(performance.now() - t0).toFixed(0)} ms`);
    if (plan === 'refused') return;
    if (plan) {
      logLine('sys', `Go in ${plan.length} steps: middle wheels lift / lower straight, not dragged`);
      const [first, ...rest] = plan;
      goTo(first.keys, first.goal, rest, true); return;
    }
  }
  const why = pathProblem(from, keys, goal);
  if (why && staged) { logLine('err', `Go stopped: ${why}`); return; }
  if (why) {
    // the straight way crosses a limit: try the middles first, then the corners (or the other way
    // round), e.g. into Forward mode the 5-bars must go forward before the front corners rise
    const cs = keys.filter((k) => !isMidKey(k)), ms = keys.filter(isMidKey);
    for (const [s1, s2, label] of [[ms, cs, 'middles first, then corners'], [cs, ms, 'corners first, then middles']]) {
      if (!s1.length || !s2.length || pathProblem(from, s1, goal)) continue;
      const mid = clonePose(from); for (const k of s1) setKey(mid, k, goal);
      if (pathProblem(mid, s2, goal)) continue;
      logLine('sys', `Go in two steps (${label}): the direct way ${why}`);
      goTo(s1, goal, [{keys: s2, goal}], true); return;
    }
    logLine('err', `Go refused: ${why}`); return;
  }
  const travel = (k) => errOf(valOf(goal, k), valOf(from, k));   // largest motor angle change
  const longest = Math.max(...keys.map(travel));
  const ms = stepTimeoutMs(longest), t = performance.now();
  run = {goal, keys, t, ms, next};
  logLine('tx', `Go: ${keys.map((k) => isMidKey(k) ? 'M' + k : k).join(' + ')} together (${longest.toFixed(1)}° longest)`);
  for (const k of keys) {
    const scale = Math.max(0.05, travel(k) / longest), g = valOf(goal, k);
    if (isMidKey(k)) {
      const m = MIDS.find((x) => x.key === k);
      send(T.MOVE_MID, pack(['u8', m.sideIdx], ['f32', M.a10 + g[0]], ['f32', M.a20 + g[1]], ['f32', scale]));
    } else {
      const c = CORNERS.find((x) => x.key === k);
      send(T.MOVE_CORNER, pack(['u8', c.idx], ['f32', g], ['f32', scale]));
    }
  }
  update();
}
// the six wheel bottoms of a pose: their mean height, spread, and each middle axle's fore/aft
function levelInfo(p) {
  const b = [], hx = {};
  for (const c of CORNERS) { const r = cornerSolve(p.corner[c.key]); if (!r) return null; b.push(r.W[1] - CORNER_WHEEL_R); }
  for (const m of MIDS) { const r = midSolve(...p.mid[m.key]); if (!r.ok) return null; b.push(r.H[1] - M.wheelR); hx[m.key] = r.H[0]; }
  return {h: b.reduce((a, x) => a + x, 0) / b.length, spread: Math.max(...b) - Math.min(...b), hx};
}
function cancelRun(why) { if (!run) return; run = null; logLine('warn', 'Go cancelled' + (why ? ': ' + why : '')); update(); }
function runTick() {  // watches a Go until every linkage has arrived
  if (!run) return;
  if (!transport || !info) { cancelRun('link lost'); return; }
  for (const k of run.keys) {
    const cur = isMidKey(k) ? live.mid[k] : live.corner[k];
    if (cur === null || cur === undefined) { cancelRun(`${k}: lost its live pose`); return; }
    const moving = nodesOf(k).some((n) => motorLive[n] && motorLive[n].moving);
    if (moving || errOf(valOf(run.goal, k), cur) > ARRIVE_DEG) {
      if (performance.now() - run.t > run.ms) { send(T.STOP); cancelRun(`did not arrive in ${(run.ms / 1000).toFixed(0)} s, STOP sent`); }
      return;
    }
  }
  const nx = run.next;
  run = null;
  if (nx && nx.length) { const [st, ...rest] = nx; logLine('ok', `step reached, ${nx.length} to go`); goTo(st.keys, st.goal, rest, true); return; }
  logLine('ok', 'target reached'); update();
}
function jog(node, deg) { logLine('tx', `jog ${node} by ${deg}° raw`); send(T.JOG, pack(['u8', node], ['f32', deg])); }
function stopAll(fromHost) { if (HOSTED && !fromHost) window.parent.postMessage({chair: 1, kind: 'stopAll', module: MODULE}, '*'); cancelRun('STOP'); if (typeof holdStop === 'function') holdStop(); if (typeof padRelease === 'function') padRelease(); if (!transport) return; logLine('tx', 'STOP'); send(T.STOP); }
$('stopBtn').addEventListener('click', () => stopAll());
addEventListener('keydown', (e) => { if ((e.key === 'Escape' || e.key === ' ') && transport && !(e.target instanceof HTMLInputElement && e.target.type === 'number')) { e.preventDefault(); stopAll(); } });
// move speed (deg/s at the output) for every following move; the firmware caps it
let speedEdited = false;
$('speedIn').addEventListener('input', () => { speedEdited = true; });
$('speedBtn').addEventListener('click', () => {
  const v = +$('speedIn').value;
  if (!(v > 0)) { logLine('err', 'speed must be above 0'); return; }
  speedEdited = false; logLine('tx', `speed ${v.toFixed(1)} °/s`); send(T.SET_SPEED, pack(['f32', v]));
});
// CAN health (as STEM_V3): tells "motors off" apart from a wiring / termination problem
const CAN_STATE = ['not started', 'ok', 'WARNING', 'ERROR PASSIVE', 'BUS OFF'];
const canSeen = {ack: null, sig: null, ackT: 0, sigT: 0}; // the counters run since boot: hint only on new ones
function renderCan(c) {
  const el = $('canInfo');
  if (!c) { el.textContent = ''; canSeen.ack = canSeen.sig = null; return; }
  const now = performance.now(), hints = [];
  if (canSeen.ack !== null && c.ackErrors > canSeen.ack) canSeen.ackT = now;
  if (canSeen.sig !== null && c.signalErrors > canSeen.sig) canSeen.sigT = now;
  canSeen.ack = c.ackErrors; canSeen.sig = c.signalErrors;
  if (now - canSeen.ackT < 5000) hints.push('new ack errors: nobody answered (motors unpowered / bus open)');
  if (now - canSeen.sigT < 5000) hints.push('new stuff/form/bit errors: termination, ground or bitrate');
  el.textContent = `CAN ${CAN_STATE[c.state] || '?'} · TEC ${c.tec} REC ${c.rec} · ack ${c.ackErrors} · signal ${c.signalErrors}` + (c.busOffCount ? ` · bus-off ${c.busOffCount}×` : '') + (hints.length ? ' — ' + hints.join('; ') : '');
  el.style.color = c.state >= 2 || c.busOffCount ? 'var(--bad)' : '';
}
// ---- torque page (scroll down): table + one chart per linkage, laid out like the robot ----
// N·m at the output. Solid = output torque sensor (0x27BD); dashed = from motor current
// (0x6077 ‰ x rated 1.6 Nm x 100:1), which includes the gearbox friction. One shared,
// symmetric y scale across the six charts so they compare at a glance.
const TQ_WINDOW_S = 30, GEAR = 100;
const tq = {hist: [], paused: false, cells: {}, hover: null};
const fromCurrent = (pm) => pmToNm(pm) * GEAR;
const LINKAGES = [['FL', 'Front left', [108]], ['FR', 'Front right', [107]], ['ML', 'Middle left', [110, 112]], ['MR', 'Middle right', [109, 111]], ['RL', 'Rear left', [114]], ['RR', 'Rear right', [113]]];
const MOTOR_NAME = {108: 'FL', 107: 'FR', 110: 'ML front', 112: 'ML rear', 109: 'MR front', 111: 'MR rear', 114: 'RL', 113: 'RR'};
const seriesVar = (k) => (k === 0 ? '--s1' : '--s2');
function buildTorquePage() {
  const grid = $('tqGrid'); grid.innerHTML = '';
  for (const [key, name, nodes] of LINKAGES) {
    const cell = document.createElement('div'); cell.className = 'tqCell';
    const lg = nodes.length === 1
      ? `<span class="lg"><i style="color:var(--s1)"></i>sensor <i class="d" style="color:var(--s1)"></i>from current</span>`
      : nodes.map((n, k) => `<span class="lg"><i style="color:var(${seriesVar(k)})"></i>${n} ${k ? 'rear' : 'front'} <i class="d" style="color:var(${seriesVar(k)})"></i>current</span>`).join('');
    cell.innerHTML = `<h3>${name} <span class="ids mono" style="color:var(--ink-3);font-weight:400">${nodes.join(' + ')}</span>${lg}</h3><canvas></canvas><div class="tqTip"></div>`;
    grid.appendChild(cell);
    const cv = cell.querySelector('canvas');
    tq.cells[key] = {cv, tip: cell.querySelector('.tqTip'), nodes};
    cv.addEventListener('mousemove', (e) => { const r = cv.getBoundingClientRect(); tq.hover = {key, x: e.clientX - r.left}; drawTorque(); });
    cv.addEventListener('mouseleave', () => { tq.hover = null; drawTorque(); });
  }
  // table in the order of the charts
  $('tqBody').innerHTML = LINKAGES.flatMap(([, , nodes]) => nodes).map((n) => `<tr id="tq${n}"><td>${n}</td><td>${MOTOR_NAME[n]}</td><td></td><td></td><td></td><td></td><td></td><td></td></tr>`).join('');
  $('tqPause').addEventListener('click', () => { tq.paused = !tq.paused; $('tqPause').textContent = tq.paused ? 'Resume' : 'Pause'; });
  $('toTorque').addEventListener('click', () => $('page2').scrollIntoView({behavior: 'smooth'}));
  $('toTop').addEventListener('click', () => $('page1').scrollIntoView({behavior: 'smooth'}));
  addEventListener('resize', drawTorque);
}
function torqueFrame(s) {
  const now = performance.now() / 1000, row = {t: now, m: {}};
  for (const m of s.motors) row.m[m.node] = {sensor: m.ok && m.sensorOk && isFinite(m.sensor) ? m.sensor : null, cur: m.ok ? fromCurrent(m.torque) : null};
  if (!tq.paused) { tq.hist.push(row); while (tq.hist.length && now - tq.hist[0].t > TQ_WINDOW_S) tq.hist.shift(); }
  for (const m of s.motors) {
    const tr = $(`tq${m.node}`); if (!tr) continue;
    const td = tr.children, im = infoMotor(m.node), st = !m.ok ? 'NO REPLY' : DS402(m.statusword);
    td[2].textContent = st; td[2].className = !m.ok || (m.statusword & 0x6F) === 0x08 ? 'bad' : '';
    td[3].textContent = isFinite(m.model) ? (im && im.role === 0 ? `s ${m.model.toFixed(2)}°` : `${m.model.toFixed(2)}°`) : `raw ${m.raw.toFixed(2)}°`;
    td[4].textContent = m.ok ? m.torque : '–';
    td[5].textContent = m.ok ? fromCurrent(m.torque).toFixed(1) : '–';
    td[6].textContent = m.ok && m.sensorOk ? m.sensor.toFixed(2) : '–';
    td[7].textContent = m.ok ? m.velocity.toFixed(1) : '–';
  }
  if ($('page2').getBoundingClientRect().top < innerHeight) drawTorque();
}
function drawTorque() {
  if (!tq.hist.length) return;
  const css = getComputedStyle(document.documentElement), ink3 = css.getPropertyValue('--ink-3').trim(), grid = 'rgba(127,127,127,.18)';
  const t1 = tq.hist[tq.hist.length - 1].t, t0 = t1 - TQ_WINDOW_S;
  let ymax = 5;  // shared symmetric scale, nice-rounded
  for (const r of tq.hist) for (const v of Object.values(r.m)) for (const x of [v.sensor, v.cur]) if (x !== null) ymax = Math.max(ymax, Math.abs(x));
  const step = ymax <= 10 ? 5 : ymax <= 25 ? 10 : ymax <= 60 ? 20 : 50; ymax = Math.ceil(ymax / step) * step;
  for (const [key, cell] of Object.entries(tq.cells)) {
    const {cv, tip, nodes} = cell, dpr = devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
    if (!W || !H) continue;
    if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
    const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
    const L = 34, R = 10, T = 8, B = 20, pw = W - L - R, ph = H - T - B;
    const X = (t) => L + (t - t0) / TQ_WINDOW_S * pw, Y = (v) => T + (1 - (v + ymax) / (2 * ymax)) * ph;
    g.font = '10px ui-monospace,Consolas,monospace'; g.fillStyle = ink3; g.textAlign = 'right'; g.textBaseline = 'middle';
    for (let v = -ymax; v <= ymax + 1e-9; v += step) {  // recessive grid; zero a touch stronger
      g.strokeStyle = v === 0 ? 'rgba(127,127,127,.45)' : grid; g.lineWidth = 1;
      g.beginPath(); g.moveTo(L, Y(v) + 0.5); g.lineTo(L + pw, Y(v) + 0.5); g.stroke();
      g.fillText(String(v), L - 4, Y(v));
    }
    g.textAlign = 'center'; g.textBaseline = 'top';
    for (const s of [30, 20, 10, 0]) g.fillText(s ? `−${s} s` : 'now', Math.min(X(t1 - s), L + pw - 12), T + ph + 6);
    nodes.forEach((n, k) => {
      const color = css.getPropertyValue(seriesVar(k)).trim();
      for (const [field, dash, width] of [['cur', [5, 4], 1.5], ['sensor', [], 2]]) {
        g.strokeStyle = color; g.lineWidth = width; g.setLineDash(dash); g.beginPath();
        let pen = false;
        for (const r of tq.hist) { const v = r.m[n] && r.m[n][field]; if (v === null || v === undefined) { pen = false; continue; } const x = X(r.t), y = Y(Math.max(-ymax, Math.min(ymax, v))); pen ? g.lineTo(x, y) : g.moveTo(x, y); pen = true; }
        g.stroke(); g.setLineDash([]);
      }
    });
    // hover: crosshair + values at the nearest frame
    tip.style.display = 'none';
    if (tq.hover && tq.hover.key === key && tq.hover.x >= L) {
      const tt = t0 + (tq.hover.x - L) / pw * TQ_WINDOW_S;
      let best = tq.hist[0]; for (const r of tq.hist) if (Math.abs(r.t - tt) < Math.abs(best.t - tt)) best = r;
      const x = X(best.t);
      g.strokeStyle = ink3; g.lineWidth = 1; g.beginPath(); g.moveTo(x + 0.5, T); g.lineTo(x + 0.5, T + ph); g.stroke();
      tip.innerHTML = `${(best.t - t1).toFixed(1)} s<br>` + nodes.map((n) => { const v = best.m[n] || {}; return `${n}: sensor ${v.sensor === null || v.sensor === undefined ? '–' : v.sensor.toFixed(2)} · current ${v.cur === null || v.cur === undefined ? '–' : v.cur.toFixed(1)} N·m`; }).join('<br>');
      tip.style.display = 'block';
      tip.style.left = Math.min(x + 18, W - tip.offsetWidth) + 'px'; tip.style.top = '28px';
    }
  }
}

// ---- wheels page (scroll down past the torque page): bench spin, hold to run ----
// Each hub-wheel drive (L2DB48xx, speed mode) runs only while its button is held: the page
// repeats the command every 150 ms and the firmware stops the wheel 0.5 s after the last one.
const WHEELS = [['FL', 'Front left', 1], ['FR', 'Front right', 2], ['ML', 'Middle left', 6], ['MR', 'Middle right', 5], ['RL', 'Rear left', 4], ['RR', 'Rear right', 3]];
const hold = {timer: null, idx: -1};
function holdStop() {
  if (hold.timer) { clearInterval(hold.timer); hold.timer = null; if (transport) send(T.WHEEL_SPIN, pack(['u8', hold.idx], ['f32', 0])); }
  hold.idx = -1;
}
function holdStart(idx, dir) {
  holdStop();
  const rpm = dir * Math.abs(+$('wheelRpm').value || 0);
  if (!transport || !rpm) return;
  hold.idx = idx;
  const tick = () => send(T.WHEEL_SPIN, pack(['u8', idx], ['f32', rpm]));
  tick(); hold.timer = setInterval(tick, 150);
  logLine('tx', `wheel ${WHEELS[idx][0]} (node ${WHEELS[idx][2]}) ${rpm > 0 ? 'forward' : 'back'} ${Math.abs(rpm)} rpm while held`);
}
function buildWheelPage() {
  const grid = $('whGrid'); grid.innerHTML = '';
  // laid out like the robot: left column FL / ML / RL, right column FR / MR / RR
  for (const k of [0, 2, 4, 1, 3, 5]) {
    const [key, name, node] = WHEELS[k];
    const cell = document.createElement('div'); cell.className = 'tqCell whCell'; cell.id = `wh${key}`;
    cell.innerHTML = `<h3>${name} wheel <span class="ids mono" style="color:var(--ink-3);font-weight:400">node ${node}</span><b class="chip first" id="whChip${key}"></b></h3>
      <div class="mono whRead" id="whRead${key}">–</div>
      <div class="mono whFwd" id="whFwd${key}">–</div>
      <div class="acts"><button class="whBtn" data-wh="${k}" data-dir="-1" disabled>◀ hold back</button><button class="whBtn" data-wh="${k}" data-dir="1" disabled>hold forward ▶</button></div>
      <div class="acts"><button class="whOk" data-wh="${k}" disabled title="It rolled the robot forward (top of the tire toward the front): save that">✓ that was forward</button><button class="whFlip" data-wh="${k}" disabled title="It rolled backward: save the other sign as forward">⇄ that was backward: flip</button></div>`;
    grid.appendChild(cell);
  }
  grid.querySelectorAll('.whBtn').forEach((b) => {
    b.addEventListener('pointerdown', (e) => { e.preventDefault(); if (b.disabled) return; b.setPointerCapture(e.pointerId); holdStart(+b.dataset.wh, +b.dataset.dir); });
    for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) b.addEventListener(ev, holdStop);
  });
  addEventListener('blur', holdStop);
  const setFwd = (k, sign, what) => { holdStop(); logLine('tx', `${WHEELS[k][0]} wheel: ${what}`); send(T.WHEEL_FORWARD, pack(['u8', k], ['u8', sign & 0xff])); };
  grid.querySelectorAll('.whOk').forEach((b) => b.addEventListener('click', () => { const w = lastWheels[+b.dataset.wh]; if (w) setFwd(+b.dataset.wh, w.fwd, 'forward confirmed'); }));
  grid.querySelectorAll('.whFlip').forEach((b) => b.addEventListener('click', () => { const w = lastWheels[+b.dataset.wh]; if (w) setFwd(+b.dataset.wh, -w.fwd, 'forward flipped'); }));
  $('whScan').addEventListener('click', () => { logLine('tx', 'scan CAN nodes 1..127 (read-only)'); $('whScanOut').textContent = 'scanning… (about 2 s)'; send(T.SCAN, pack(['u8', 1], ['u8', 127])); });
  $('whZero').addEventListener('click', () => { for (const w of lastWheels) if (w && w.pos !== undefined) whZero[WHEELS[lastWheels.indexOf(w)][0]] = w.pos; logLine('sys', 'wheel drive counts zeroed (display only)'); });
  $('whOff').addEventListener('click', () => { holdStop(); logLine('tx', 'every wheel drive off'); send(T.WHEELS_OFF); });
  $('toWheels').addEventListener('click', () => $('page3').scrollIntoView({behavior: 'smooth'}));
  $('toTop2').addEventListener('click', () => $('page1').scrollIntoView({behavior: 'smooth'}));
}
let lastWheels = [];
const whZero = {}; // drive-count zero per wheel (Zero counts button)
function wheelFrame(s) {
  const conn = !!transport;
  lastWheels = s.wheels || [];
  if (info && info.wheelMaxRpm) $('wheelRpm').max = info.wheelMaxRpm;
  const driving = !!(s.drive && s.drive.mode);
  document.querySelectorAll('.whBtn').forEach((b) => { b.disabled = !conn || brakesEngaged || driving; });
  document.querySelectorAll('.whOk, .whFlip').forEach((b) => { const w = lastWheels[+b.dataset.wh]; b.disabled = !conn || !w || w.fwd === undefined || hold.timer !== null; });
  $('whOff').disabled = $('whScan').disabled = !conn;
  for (let k = 0; k < WHEELS.length; k++) {
    const key = WHEELS[k][0], w = s.wheels && s.wheels[k], chip = $(`whChip${key}`);
    if (!w) { chip.textContent = ''; $(`whRead${key}`).textContent = 'no wheel data (older firmware?)'; continue; }
    const alarm = (w.statusword & 0x0008) !== 0;
    chip.textContent = !w.ok ? 'NO REPLY' : alarm ? 'ALARM' : w.enabled ? 'ON' : 'OFF';
    chip.className = 'chip first ' + (!w.ok || alarm ? 'bad' : w.enabled ? 'ok' : 'off');
    $(`whRead${key}`).innerHTML = w.ok
      ? `actual <b>${fmt(w.rpm, 1)}</b> rpm · target ${fmt(w.target, 1)} · ${w.current.toFixed(2)} A · ${w.temp.toFixed(0)} °C` + (w.error ? ` · <span style="color:var(--bad)">error bits 0x${w.error.toString(16)}</span>` : '')
      : 'no reply from this node';
    $(`whFwd${key}`).innerHTML = w.fwd === undefined ? 'forward: (older firmware)'
      : `forward = drive ${w.fwd > 0 ? '+' : '−'} · ` + (w.fwdOk ? '<b style="color:var(--ok)">confirmed</b>' : '<b style="color:var(--warn)">guess, not confirmed</b>');
    if (w.pos !== undefined) {
      if (!(key in whZero)) whZero[key] = w.pos;
      const d = w.pos - whZero[key];
      $(`whFwd${key}`).innerHTML += ` · drive count <b>${d.toFixed(0)}°</b> = ${(d / 360).toFixed(2)} rev (drive's view)`;
    }
  }
  if (brakesEngaged && conn) $('whNote').textContent = 'Brakes engaged: Release brakes (top bar) to spin a wheel.';
  else $('whNote').textContent = '';
}
function onScan(p) {
  const r = new Reader(p), n = r.u8(), rows = [];
  for (let i = 0; i < n; i++) { const node = r.u8(), dt = r.u32(), vok = r.u8() !== 0, ven = r.u32(); rows.push(`node ${String(node).padStart(3)}  device type 0x${dt.toString(16).padStart(8, '0')}  vendor ${vok ? '0x' + ven.toString(16).padStart(8, '0') : '–'}`); }
  $('whScanOut').textContent = rows.length ? rows.join('\n') + '\n(107..114, the linkage motors, are not scanned: their cards show them)' : 'no other node answered (107..114 are not scanned)';
  logLine('ok', `scan: ${n} node(s) answered`);
}

// ---- drive page (scroll past the Wheels page): console drive pad, same path as the joystick ----
// The pad sends joystick-shaped commands (x + right, y + forward, twist + clockwise, -1..1) at
// 10 Hz while a drive mode is on: the stick while held, zeros otherwise (the firmware zeroes after
// 0.5 s and stops after 2 s without one). Speed % scales the stick below the firmware caps.
const MODE_NAME = ['off', 'holonomic', 'forward drive'], DSTATE = ['OFF', 'DRIVING', 'STOPPED'], DSRC = ['', 'console', 'joystick'];
const pad = {x: 0, y: 0, tw: 0, held: false, keys: new Set(), timer: null, lastDrive: null};
function padSet(x, y) {
  const r = Math.hypot(x, y); if (r > 1) { x /= r; y /= r; }
  pad.x = x; pad.y = y;
  const k = $('dvKnob'); k.style.left = `${50 + 50 * x}%`; k.style.top = `${50 - 50 * y}%`;
}
function padRelease() { pad.held = false; pad.keys.clear(); padSet(0, 0); pad.tw = 0; $('dvTwist').value = 0; sendDrive(); }
function keyStick() {
  const k = pad.keys, x = (k.has('right') ? 1 : 0) - (k.has('left') ? 1 : 0), y = (k.has('up') ? 1 : 0) - (k.has('down') ? 1 : 0);
  pad.tw = (k.has('cw') ? 1 : 0) - (k.has('ccw') ? 1 : 0);
  $('dvTwist').value = pad.tw; padSet(x, y);
}
// the console's pad drives only a mode the console switched on: while the joystick drives (source 2)
// the pad is idle and nothing is streamed, so the two never fight over the set-point
function driving() { return !!(pad.lastDrive && pad.lastDrive.mode && pad.lastDrive.state === 1 && pad.lastDrive.source !== 2); }
function sendDrive() {
  if (!transport || !pad.lastDrive || !pad.lastDrive.mode || pad.lastDrive.source === 2) return;
  const sc = +$('dvScale').value || 0.5, active = pad.held || pad.keys.size > 0 || pad.tw !== 0;
  const x = active ? pad.x * sc : 0, y = active ? pad.y * sc : 0, tw = active ? pad.tw * sc : 0;
  send(T.DRIVE_CMD, pack(['f32', x], ['f32', y], ['f32', tw]));
}
function buildDrivePage() {
  const p = $('dvPad');
  const at = (e) => { const r = p.getBoundingClientRect(); padSet((e.clientX - r.left) / r.width * 2 - 1, 1 - (e.clientY - r.top) / r.height * 2); };
  p.addEventListener('pointerdown', (e) => { if (!driving()) return; e.preventDefault(); p.setPointerCapture(e.pointerId); pad.held = true; at(e); sendDrive(); });
  p.addEventListener('pointermove', (e) => { if (pad.held) at(e); });
  for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) p.addEventListener(ev, () => { if (pad.held) padRelease(); });
  const tw = $('dvTwist');
  tw.addEventListener('input', () => { pad.tw = +tw.value; });
  for (const ev of ['pointerup', 'pointercancel', 'change']) tw.addEventListener(ev, () => { pad.tw = 0; tw.value = 0; sendDrive(); });
  addEventListener('blur', () => { if (pad.held || pad.keys.size) padRelease(); });
  const KEYS = {ArrowUp: 'up', w: 'up', W: 'up', ArrowDown: 'down', s: 'down', S: 'down', ArrowLeft: 'left', a: 'left', A: 'left', ArrowRight: 'right', d: 'right', D: 'right', q: 'ccw', Q: 'ccw', e: 'cw', E: 'cw'};
  addEventListener('keydown', (e) => {
    const k = KEYS[e.key]; if (!k || !driving() || e.target instanceof HTMLInputElement || e.target instanceof HTMLSelectElement) return;
    e.preventDefault(); e.stopPropagation(); if (!pad.keys.has(k)) { pad.keys.add(k); keyStick(); sendDrive(); }
  }, true);
  addEventListener('keyup', (e) => { const k = KEYS[e.key]; if (!k || !pad.keys.has(k)) return; pad.keys.delete(k); keyStick(); if (!pad.keys.size) padRelease(); }, true);
  const setMode = (m, label) => { padRelease(); logLine('tx', `drive mode: ${label}`); send(T.DRIVE_MODE, pack(['u8', m])); };
  $('dvHolo').addEventListener('click', () => setMode(1, 'holonomic'));
  $('dvFwd').addEventListener('click', () => setMode(2, 'forward drive'));
  $('dvOff').addEventListener('click', () => setMode(0, 'off'));
  $('dvPoseHolo').addEventListener('click', () => { const pz = presetPose('holo'); if (!pz) return; setTargets(pz); logLine('sys', 'Holonomic pose targets set'); goTo(['FL', 'FR', 'RL', 'RR', 'L', 'R']); });
  $('dvPoseFwd').addEventListener('click', () => { const pz = presetPose('fwd'); if (!pz) return; setTargets(pz); logLine('sys', 'Forward pose targets set'); goTo(['FL', 'FR', 'RL', 'RR', 'L', 'R']); });
  $('toDrive').addEventListener('click', () => $('page4').scrollIntoView({behavior: 'smooth'}));
  $('toTop3').addEventListener('click', () => $('page1').scrollIntoView({behavior: 'smooth'}));
  pad.timer = setInterval(sendDrive, 100);
}
function driveFrame(s) {
  const d = s.drive, conn = !!transport;
  pad.lastDrive = d;
  const on = !!(d && d.mode);
  if (!d) { $('dvState').textContent = 'no drive support in this firmware (older build?)'; for (const id of ['dvHolo', 'dvFwd', 'dvOff']) $(id).disabled = true; return; }
  $('dvHolo').disabled = !conn || brakesEngaged || !!d.holoWhy || d.mode === 1 && d.state === 1;
  $('dvFwd').disabled = !conn || brakesEngaged || !!d.fwdWhy || d.mode === 2 && d.state === 1;
  $('dvOff').disabled = !conn || !on;
  $('dvPoseHolo').disabled = $('dvPoseFwd').disabled = !conn || on || brakesEngaged;
  $('dvHoloWhy').textContent = 'Holonomic: ' + (d.holoWhy || 'ready');
  $('dvFwdWhy').textContent = 'Forward drive: ' + (d.fwdWhy || 'ready');
  $('dvHoloWhy').style.color = d.holoWhy ? '' : 'var(--ok)'; $('dvFwdWhy').style.color = d.fwdWhy ? '' : 'var(--ok)';
  const st = DSTATE[d.state] || '?';
  $('dvState').innerHTML = `<b style="color:${d.state === 1 ? 'var(--ok)' : d.state === 2 ? 'var(--bad)' : 'var(--ink-2)'}">${st}</b> · ${MODE_NAME[d.mode] || '?'}` + (d.source ? ` · from the ${DSRC[d.source]}` : '') + (d.lastStop ? ` · ${d.lastStop}` : '');
  $('dvPad').classList.toggle('off', !(on && d.state === 1 && d.source !== 2));
  $('dvTwist').disabled = !(on && d.state === 1);
  if (!(on && d.state === 1) && (pad.held || pad.keys.size)) padRelease();
  const caps = info && info.caps, sc = +$('dvScale').value || 0.5;
  if (caps) $('dvCaps').textContent = `caps: holonomic ${caps.holoV.toFixed(2)} m/s, ${caps.holoW.toFixed(0)} °/s · forward ${caps.fwdV.toFixed(2)} m/s, ${caps.fwdW.toFixed(0)} °/s`;
  $('dvCmd').textContent = `now ${d.vx.toFixed(3)} m/s fwd · ${d.vy.toFixed(3)} m/s left · ${d.wz.toFixed(1)} °/s ccw` + (d.scale < 0.999 ? ` · slowed ×${d.scale.toFixed(2)} (wheel ceiling)` : '') + ` · stick ${Math.round(sc * 100)} %`;
  $('dvJoy').textContent = 'joystick (Ethernet): ' + ['no link', 'HMI heard, stick idle', 'HMI streaming the stick'][d.joystick] ;
  const rows = [];
  for (let k = 0; k < WHEELS.length; k++) {
    const w = s.wheels && s.wheels[k];
    rows.push(`<tr><td>${WHEELS[k][1]}</td><td>${w ? fmt(w.target, 1) : '–'}</td><td>${w && w.ok ? fmt(w.rpm, 1) : '–'}</td><td>${!w || !w.ok ? 'no reply' : w.enabled ? 'on' : 'off'}</td></tr>`);
  }
  $('dvWheelBody').innerHTML = rows.join('');
  $('dvNote').textContent = brakesEngaged && conn ? 'Brakes engaged: Release brakes (top bar) to drive.' : '';
}

// ---- record every telemetry frame to CSV (as STEM_V3's data tour) ----
var rec = {on: false, rows: [], t0: 0, events: []}; // var: logLine may run before this line
const csvHead = () => {
  const h = ['t_s', 'uptime_ms', 'brakes', 'moving', 'event'];
  for (const m of (info ? info.motors : [])) for (const f of ['raw', 'model', 'torque_pm', 'torque_motor_Nm', 'vel_dps', 'sensor_Nm', 'moving', 'sw']) h.push(`${m.node}_${f}`);
  for (const c of CORNERS) h.push(`target_${c.key}_s`);
  for (const m of MIDS) h.push(`target_M${m.key}_a1`, `target_M${m.key}_a2`);
  h.push('speed_dps', 'torque_limit_pm', 'can_tec', 'can_rec', 'can_ack', 'can_signal');
  return h;
};
function recordFrame(s) {
  if (!rec.on) return;
  const row = [((performance.now() - rec.t0) / 1000).toFixed(3), s.uptime, s.flags & 0x10 ? 1 : 0, s.flags & 0x08 ? 1 : 0, rec.events.splice(0).join(' | ').replace(/[",\n]/g, ' ')];
  for (const im of (info ? info.motors : [])) {
    const m = s.motors.find((x) => x.node === im.node);
    if (!m) { row.push('', '', '', '', '', '', '', ''); continue; }
    row.push(m.raw.toFixed(3), isFinite(m.model) ? m.model.toFixed(3) : '', m.torque, pmToNm(m.torque).toFixed(4), m.velocity.toFixed(2), m.sensorOk ? m.sensor.toFixed(3) : '', m.moving ? 1 : 0, '0x' + m.statusword.toString(16));
  }
  for (const c of CORNERS) row.push(target.corner[c.key].toFixed(3));
  for (const m of MIDS) row.push((M.a10 + target.mid[m.key][0]).toFixed(3), (M.a20 + target.mid[m.key][1]).toFixed(3));
  row.push(info && info.speed !== null ? info.speed : '', info ? info.torqueLimit : '', s.can ? s.can.tec : '', s.can ? s.can.rec : '', s.can ? s.can.ackErrors : '', s.can ? s.can.signalErrors : '');
  rec.rows.push(row);
  $('recInfo').textContent = `recording · ${rec.rows.length} rows`;
}
const csvText = () => [csvHead().join(','), ...rec.rows.map((r) => r.join(','))].join('\n');
$('recBtn').addEventListener('click', () => {
  rec.on = !rec.on;
  if (rec.on) { rec.rows = []; rec.events = []; rec.t0 = performance.now(); logLine('sys', 'recording every telemetry frame'); }
  $('recBtn').textContent = rec.on ? '■ Stop recording' : '● Record';
  $('recBtn').className = rec.on ? 'danger' : '';
  $('recSave').disabled = $('recCopy').disabled = rec.on || !rec.rows.length;
  if (!rec.on) { $('recInfo').textContent = `${rec.rows.length} rows`; logLine('sys', `recording stopped: ${rec.rows.length} rows`); }
});
$('recSave').addEventListener('click', () => {
  const name = 'base_linkage_' + new Date().toISOString().replace(/[-:]/g, '').replace('T', '_').slice(0, 15) + '.csv';
  const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([csvText()], {type: 'text/csv'})); a.download = name;
  document.body.appendChild(a); a.click(); a.remove();
  logLine('ok', `saved ${name} (if the browser blocks downloads, use Copy CSV)`);
});
$('recCopy').addEventListener('click', async () => {
  try { await navigator.clipboard.writeText(csvText()); logLine('ok', `${rec.rows.length} rows copied`); }
  catch (e) { logLine('err', 'copy failed: ' + (e.message || e)); }
});

// torque limit: every motor at once (0x6072), entered in Nm at the motor like the STEM
// console; the drive stores per-thousand of its rated torque (1.6 Nm on the PHU-25H-110)
let torqueEdited = false;
const ratedMnm = () => (info && info.ratedMnm) || 1600;
const nmToPm = (nm) => Math.round(nm * 1e6 / ratedMnm()), pmToNm = (pm) => pm * ratedMnm() / 1e6;
function torqueNote() {
  const pm = nmToPm(+$('torqueIn').value), over = info && pm > info.torqueCeiling;
  $('torqueNm').textContent = over ? `above the ceiling ${pmToNm(info.torqueCeiling).toFixed(2)} Nm` : `= ${pm}‰ of rated ≈ ${(pmToNm(pm) * 100).toFixed(0)} Nm at the output`;
  $('torqueNm').style.color = over ? 'var(--bad)' : '';
}
$('torqueIn').addEventListener('input', () => { torqueEdited = true; torqueNote(); });
$('torqueIn').addEventListener('keydown', (e) => { if (e.key === 'Enter') $('torqueBtn').click(); });
$('torqueBtn').addEventListener('click', () => {
  const nm = +$('torqueIn').value, pm = nmToPm(nm);
  if (!info || !(pm > 0) || pm > info.torqueCeiling) { logLine('err', `torque limit must be above 0 and at most ${info ? pmToNm(info.torqueCeiling).toFixed(2) : '?'} Nm; not sent`); return; }
  torqueEdited = false;
  logLine('tx', `torque limit ${pmToNm(pm).toFixed(2)} Nm (${pm}‰) on every motor`);
  send(T.SET_TORQUE_LIMIT, pack(['u16', pm]));
});
// brakes: one toggle, as on the STEM console. Engaging is the safe direction (one click);
// releasing switches every drive on, so it takes a second click within 5 s.
let brakesEngaged = true;
function renderBrakes(s) {
  brakesEngaged = !s || !!(s.flags & 0x10);
  const b = $('brakesBtn');
  if (!b._armT) {
    b.textContent = brakesEngaged ? 'Release brakes' : 'Engage brakes & stop';
    b.className = brakesEngaged ? 'primary' : 'danger';
  }
  if (brakesEngaged) cancelRun('brakes engaged');
}
$('brakesBtn').addEventListener('click', () => {
  if (!brakesEngaged) { logLine('tx', 'ENGAGE BRAKES: stop, every drive off'); send(T.ENGAGE_BRAKES); return; }
  if (!armed($('brakesBtn'), 'Release brakes: every drive switches on and holds where it is.')) return;
  logLine('tx', 'release brakes: every drive on, holding'); send(T.RELEASE_BRAKES);
});
$('resetFaultBtn').addEventListener('click', () => { logLine('tx', 'reset fault'); send(T.RESET_FAULT); });

// ============================ session ============================
let lastTelemetry = 0, targetsSynced = false;
function onInfo(inf) {
  info = inf;
  const old = inf.version < PROTOCOL_VERSION;
  if (inf.version !== PROTOCOL_VERSION) logLine(old ? 'err' : 'warn', old ? `the board runs older firmware (protocol v${inf.version}) than this page (v${PROTOCOL_VERSION}): Build → Flash before moving anything (Go and speed are refused by it)` : `device protocol v${inf.version}, this page speaks v${PROTOCOL_VERSION}`);
  $('devInfo').textContent = (old ? 'OLD FIRMWARE: flash it · ' : '') + `${inf.project} ${inf.fw} · built ${inf.build} · IDF ${inf.idf}`;
  $('devInfo').style.color = old ? 'var(--bad)' : '';
  if (inf.speed !== null) {
    $('speedIn').max = inf.maxSpeed;
    if (!speedEdited) $('speedIn').value = inf.speed.toFixed(1);
    $('speedNote').textContent = `now ${inf.speed.toFixed(1)} °/s, max ${inf.maxSpeed.toFixed(0)}`;
  } else $('speedNote').textContent = '';
  $('torqueInfo').textContent = inf.torqueLimit ? `torque limit ${pmToNm(inf.torqueLimit).toFixed(2)} Nm motor (${inf.torqueLimit}‰, ceiling ${pmToNm(inf.torqueCeiling).toFixed(2)} Nm)` : 'waiting for motor power: moves are refused until all 8 motors answer, then the 0.30 Nm limit is set by itself';
  $('torqueInfo').style.color = inf.torqueLimit ? '' : 'var(--bad)';
  $('torqueIn').max = pmToNm(inf.torqueCeiling).toFixed(2);
  if (!torqueEdited) $('torqueIn').value = pmToNm(inf.torqueLimit || 187).toFixed(2); // 0.30 Nm default
  torqueNote();
  const unconf = inf.motors.filter((m) => m.role === 0 && m.sign === 0).map((m) => m.node);
  if (unconf.length) logLine('warn', `corner direction not confirmed on ${unconf.join(', ')}: those corners only jog until the direction test is saved`);
  update();
}
function onState(s) {
  lastTelemetry = performance.now();
  for (const m of s.motors) motorLive[m.node] = m;
  renderCan(s.can);
  renderBrakes(s);
  for (const c of CORNERS) {
    const r = motorLive[c.id], im = infoMotor(c.id);
    live.approx[c.key] = false;
    if (r && r.ok && isFinite(r.model)) live.corner[c.key] = r.model;
    else if (r && r.ok && im && info) { // direction unknown: draw it at the calibrated pose (+- its offset, sign unknown)
      live.corner[c.key] = info.sRef; live.approx[c.key] = true;
    } else live.corner[c.key] = null;
  }
  for (const m of MIDS) {
    const r0 = motorLive[m.ids[0]], r1 = motorLive[m.ids[1]];
    live.mid[m.key] = r0 && r1 && r0.ok && r1.ok && isFinite(r0.model) && isFinite(r1.model) ? [wrap180(r0.model - M.a10), wrap180(r1.model - M.a20)] : null;
  }
  for (const c of CORNERS) if (live.corner[c.key] !== null && !live.approx[c.key]) lastLive.corner[c.key] = live.corner[c.key];
  for (const m of MIDS) if (live.mid[m.key]) lastLive.mid[m.key] = [...live.mid[m.key]];
  // first telemetry of a session: targets start at the robot's pose, so nothing moves
  // until a slider is changed on purpose
  wheelFrame(s);
  driveFrame(s);
  if (!targetsSynced) { targetsSynced = true; setTargets(shownPose()); logLine('sys', 'targets set to the live pose'); return; }
  update();
  runTick();
  recordFrame(s);
  torqueFrame(s);
  if (window.__chairHosted) hostStatus();
}
function onFrame(f) {
  if (f.module === MODULE_DISCOVERY && f.reply && f.type === T_LIST_MODULES) return;
  if (f.module !== MODULE || !f.reply) return;
  try {
    if (f.type === T.TELEMETRY || f.type === T.STATE) onState(decodeState(f.payload));
    else if (f.type === T.INFO) onInfo(decodeInfo(f.payload));
    else if (f.type === T.OK && f.payload[0] === T.WAVE) { const r = new Reader(f.payload); r.u8(); onWave(r.u32()); }
    else if (f.type === T.ERROR && f.payload[0] === T.WAVE) { const r = new Reader(f.payload); r.u8(); r.u32(); wave.note = r.rest(); logLine('err', 'wave: ' + wave.note); hostStatus(true); }
    else if (f.type === T.OK) { const r = new Reader(f.payload); const req = r.u8(); logLine('ok', (REQ_NAME[req] || '0x' + req.toString(16)) + ' ok'); if (req === T.SET_TORQUE_LIMIT || req === T.SET_CORNER_SIGN || req === T.SET_CORNER_REF || req === T.RELEASE_BRAKES || req === T.SET_SPEED) send(T.GET_INFO); }
    else if (f.type === T.SCAN_RESULT) onScan(f.payload);
    else if (f.type === T.ERROR) { const r = new Reader(f.payload); const req = r.u8(); r.u32(); logLine('err', (REQ_NAME[req] || '0x' + req.toString(16)) + ': ' + r.rest()); cancelRun('the robot refused a command'); }
  } catch (e) { logLine('err', 'bad frame: ' + (e.message || e)); }
}
async function connect(kind) {
  let t = null;
  try {
    setStatus('busy', 'connecting…');
    t = kind === 'usb' ? new UsbTransport() : kind === 'host' ? new HostTransport() : new SerialTransport();
    await t.open();
    transport = t; parser.reset();
    setStatus('ok', 'connected'); logLine('ok', 'connected: ' + t.describe());
    t.readLoop((chunk) => { for (const f of parser.feed(chunk)) onFrame(f); })
      .catch((e) => { logLine('err', 'read loop: ' + (e.message || e)); t.close().catch(() => {}); if (transport === t) onLinkLost(); });
    setConnected(true);
    send(T.GET_INFO); send(T.GET_STATE);
    send(T.SET_STREAMING, pack(['u8', 1], ['u16', STREAM_PERIOD_MS]));
  } catch (e) {
    logLine('err', 'connect failed: ' + (e && e.message ? e.message : e));
    if (t) { try { await t.close(); } catch (_) {} }
    if (transport === t) transport = null;
    setStatus('err', 'error'); setConnected(false);
  }
}
async function disconnect() {
  if (transport) { try { send(T.SET_STREAMING, pack(['u8', 0], ['u16', STREAM_PERIOD_MS])); await new Promise((r) => setTimeout(r, 60)); await transport.close(); } catch (_) {} }
  onLinkLost();
}
function onLinkLost() {
  cancelRun('link lost');
  renderCan(null);
  transport = null; info = null; targetsSynced = false; setConnected(false); setStatus('', 'offline');
  for (const c of CORNERS) { live.corner[c.key] = null; live.approx[c.key] = false; }
  for (const m of MIDS) live.mid[m.key] = null;
  for (const k of Object.keys(motorLive)) delete motorLive[k];
  $('telemAge').textContent = ''; update();
}
function setConnected(on) {
  $('connectUsbBtn').disabled = on || !navigator.usb || HOSTED;
  $('connectSerialBtn').disabled = on || !navigator.serial || HOSTED;
  $('disconnectBtn').disabled = !on || HOSTED;
  for (const id of ['stopBtn', 'brakesBtn', 'resetFaultBtn', 'torqueBtn', 'torqueIn', 'speedBtn', 'speedIn']) $(id).disabled = !on;
}
$('connectUsbBtn').addEventListener('click', () => connect('usb'));
$('connectSerialBtn').addEventListener('click', () => connect('serial'));
$('disconnectBtn').addEventListener('click', disconnect);
if (navigator.usb && navigator.usb.addEventListener)
  navigator.usb.addEventListener('disconnect', (e) => { if (transport instanceof UsbTransport && e.device === transport.device) { logLine('err', 'device disconnected'); onLinkLost(); } });
setInterval(() => {
  if (!transport) return;
  const age = lastTelemetry ? (performance.now() - lastTelemetry) / 1000 : null;
  $('telemAge').textContent = age === null ? ' · waiting for telemetry' : ` · telemetry ${age.toFixed(1)} s ago`;
  if (info && !info.torqueLimit && Math.round(performance.now() / 500) % 4 === 0) send(T.GET_INFO); // waiting for motor power
  if (age !== null && age > 2) setStatus('err', 'no telemetry');
  else if (age !== null) setStatus('ok', 'connected');
}, 500);
if (!navigator.usb && !navigator.serial) logLine('err', 'This browser has neither WebUSB nor Web Serial: use Chrome or Edge.');

function resize() { document.documentElement.style.setProperty('--top', ($('bar').offsetHeight + 18) + 'px'); const w = stage.clientWidth, h = stage.clientHeight; renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix(); }
addEventListener('resize', resize);
new ResizeObserver(() => resize()).observe(stage); // the stacked (narrow) layout changes the view's size without a window resize
if (window.ResizeObserver) new ResizeObserver(resize).observe($('bar'));

// ============================ go ============================
const geoms = await loadMeshes();
setLoad(0.9);
buildScene(geoms); buildOverlays(); buildPanels(); levelInit(); buildTorquePage(); buildWheelPage(); buildDrivePage(); resize(); setView('plan'); setConnected(false);
for (const m of MIDS) syncIK(m.key);
update();
$('loading').hidden = true;
(function loop() { controls.update(); renderer.render(scene, camera); requestAnimationFrame(loop); })();
window.__ready = true;
// ---- the chair panel (hosted): a status summary up, a few commands down. Every command goes through
// this console's own planning and checks (Go paths, limits, drive refusals), so the panel cannot do
// anything this page would refuse. Confirmations happen on the panel (click again within 5 s).
var hostLastWarn = '', hostLastPost = 0, hostPadAt = 0; // var: logLine may run before this line
const ALL6 = ['FL', 'FR', 'RL', 'RR', 'L', 'R'];
function poseNear(a, b) {
  if (!a || !b) return false;
  for (const c of CORNERS) if (a.corner[c.key] === null || a.corner[c.key] === undefined || Math.abs(a.corner[c.key] - b.corner[c.key]) > 1.5) return false;
  for (const m of MIDS) if (!a.mid[m.key] || Math.abs(a.mid[m.key][0] - b.mid[m.key][0]) > 2 || Math.abs(a.mid[m.key][1] - b.mid[m.key][1]) > 2) return false;
  return true;
}
function poseName() {
  const p = {corner: {...live.corner}, mid: {...live.mid}};
  if (poseNear(p, HOME)) return 'home';
  if (poseNear(p, LOW)) return 'low';
  if (poseNear(p, presetPose('holo'))) return 'holonomic';
  if (poseNear(p, presetPose('fwd'))) return 'forward';
  return CORNERS.every((c) => live.corner[c.key] !== null) && MIDS.every((m) => live.mid[m.key]) ? 'other' : 'unknown';
}
function hostStatus(force) {
  const now = performance.now();
  if (!force && now - hostLastPost < 150) return;
  hostLastPost = now;
  const ms = Object.values(motorLive), d = pad.lastDrive;
  window.parent.postMessage({chair: 1, kind: 'status', module: MODULE, status: {
    conn: !!transport, live: now - lastTelemetry < 2000, brakes: brakesEngaged,
    motorsOk: ms.length > 0 && ms.every((m) => m.ok), fault: ms.some((m) => m.ok && (m.statusword & 0x0008)),
    running: !!run, pose: poseName(),
    torqueNm: info && info.torqueLimit ? pmToNm(info.torqueLimit) : null, torqueMaxNm: info ? pmToNm(info.torqueCeiling) : null,
    drive: d ? {mode: d.mode, state: d.state, source: d.source, holoWhy: d.holoWhy, fwdWhy: d.fwdWhy, lastStop: d.lastStop, vx: d.vx, vy: d.vy, wz: d.wz} : null,
    can: $('canInfo').textContent, warn: hostLastWarn,
    wave: {state: wave.state, stage: wave.stage, done: wave.done, total: wave.total, note: wave.note},
  }}, '*');
}
// ---- the chair wave (firmware wave_runner.hpp): the board runs it; this page starts it, keeps
// pinging while it runs (a silent console stops it after 1.5 s) and shows where it is ----
const WAVE_STATE = ['idle', 'running', 'paused', 'stopped', 'done', 'refused'];
const wave = {state: 'idle', stage: 0, done: 0, total: 0, note: ''};
function onWave(v) {
  const st = WAVE_STATE[v & 0xFF] || 'idle';
  if (st !== wave.state) { logLine(st === 'stopped' || st === 'refused' ? 'err' : 'ok', 'wave: ' + st); if (st === 'running' || st === 'done') wave.note = ''; }
  wave.state = st; wave.stage = (v >> 8) & 0xFF; wave.done = (v >> 16) & 0xFF; wave.total = (v >>> 24) & 0xFF;
  hostStatus(true);
}
function waveSend(action, waves) { send(T.WAVE, new Uint8Array(waves ? [action, waves] : [action])); }
setInterval(() => { if (transport && info) waveSend(2); }, 300);
function hostCommand(c) {
  const a = c.args || {};
  switch (c.action) {
    case 'wave': {
      const act = {stop: 0, start: 1, continue: 3, home: 4, clear: 5}[a.do];
      if (act === undefined) break;
      wave.note = '';
      logLine('tx', 'wave: ' + a.do);
      waveSend(act, a.do === 'start' ? Math.max(1, Math.min(5, a.waves | 0 || 3)) : 0);
      break;
    }
    case 'release': if (brakesEngaged) { logLine('tx', 'release brakes (chair panel): every drive on, holding'); send(T.RELEASE_BRAKES); } break;
    case 'engage': logLine('tx', 'ENGAGE BRAKES (chair panel)'); send(T.ENGAGE_BRAKES); break;
    // the chair panel's "both" buttons: base + seat drives in the same instant (payload 1)
    case 'releaseAll': logLine('tx', 'release brakes, base + seat together (chair panel)'); send(T.RELEASE_BRAKES, new Uint8Array([1])); break;
    case 'engageAll': logLine('tx', 'ENGAGE BRAKES, base + seat together (chair panel)'); send(T.ENGAGE_BRAKES, new Uint8Array([1])); break;
    case 'resetFault': logLine('tx', 'reset fault (chair panel)'); send(T.RESET_FAULT); break;
    case 'torque': $('torqueIn').value = a.nm; $('torqueBtn').click(); break;
    case 'pose':
      if (a.name === 'home') homeTargets(ALL6);
      else if (a.name === 'low') { if (!LOW) { logLine('err', 'low (3 in): not reachable (geometry)'); break; } setTargets(LOW); }
      else { const pz = presetPose(a.name === 'holonomic' ? 'holo' : 'fwd'); if (!pz) { logLine('err', a.name + ': not allowed by the limits'); break; } setTargets(pz); }
      logLine('sys', a.name + ' (chair panel): Go all');
      goTo(ALL6);
      break;
    case 'driveMode': padRelease(); logLine('tx', 'drive mode: ' + (MODE_NAME[a.mode] || a.mode) + ' (chair panel)'); send(T.DRIVE_MODE, pack(['u8', a.mode])); break;
    case 'pad': // hold-to-run from the panel: x / y / twist while held; released on held=false or 0.4 s of silence
      hostPadAt = performance.now();
      if (!a.held) { if (pad.held) padRelease(); break; }
      if (!driving()) break;
      pad.held = true; padSet(a.x, a.y); pad.tw = a.tw; $('dvTwist').value = a.tw;
      if (a.scale) $('dvScale').value = a.scale;
      break;
  }
  hostStatus(true);
}
setInterval(() => { if (pad.held && hostPadAt && performance.now() - hostPadAt > 400) { hostPadAt = 0; padRelease(); } }, 100);
if (HOSTED) {
  window.__chairHosted = true;
  for (const id of ['connectUsbBtn', 'connectSerialBtn', 'disconnectBtn']) $(id).hidden = true;
  addEventListener('message', (e) => {
    const m = e.data;
    if (e.source !== window.parent || !m || m.chair !== 1) return;
    if (m.kind === 'link') {
      if (m.up && !(transport instanceof HostTransport)) connect('host');
      else if (!m.up && transport instanceof HostTransport) { const t = transport; onLinkLost(); t.close(); logLine('err', 'link lost (chair console)'); }
    } else if (m.kind === 'rx') { if (transport instanceof HostTransport && transport.onData) transport.onData(m.bytes); }
    else if (m.kind === 'stop') stopAll(true);
    else if (m.kind === 'cmd') hostCommand(m);
    else if (m.kind === 'statusPlease') hostStatus(true);
  });
  window.parent.postMessage({chair: 1, kind: 'ready', module: MODULE}, '*');
}
// test hook for headless checks: feed raw device bytes / fake a connection
window.__baseConsole = {target: () => clonePose(target), home: () => HOME && clonePose(HOME), homeCheck: () => HOME && ['L','R'].map((s) => sideStatus(HOME, s)), levelRange: () => LEVEL_RANGE, feed: (bytes) => { for (const f of parser.feed(bytes)) onFrame(f); }, fakeConnect: () => { window.__sent = []; transport = {send: async (b) => { window.__sent.push(Array.from(b)); }, close: async () => {}}; setConnected(true); }};
