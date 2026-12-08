// Cases for the C++ port: random allowed start poses, preset starts, and poses part way along
// each preset-to-preset plan (a stopped move); goals HOLO, FWD, HOME. Writes cases.txt and the
// console's answer for each, ref.txt.
import * as R from './ref.mjs';
import fs from 'fs';
const M = R.M;
const abs = (p) => [p.corner.FL, p.corner.FR, p.corner.RL, p.corner.RR, M.a10 + p.mid.L[0], M.a20 + p.mid.L[1], M.a10 + p.mid.R[0], M.a20 + p.mid.R[1]];
const fmt = (a) => a.map((x) => x.toFixed(9)).join(' ');
let seed = 12345; const rnd = () => (seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648;
const goals = {holo: R.presetPose('holo'), fwd: R.presetPose('fwd'), home: R.HOME};
const starts = [R.REST(), goals.holo, goals.fwd, goals.home];
// part way along each preset-to-preset plan (every stage, 3 points each)
for (const a of Object.values(goals)) for (const b of Object.values(goals)) {
  const r = R.planGo(a, b); if (r.refused) continue;
  let p = a;
  for (const st of r.stages) { for (const t of [0.3, 0.5, 0.8]) { const q = R.clonePose(p);
      for (const c of ['FL', 'FR', 'RL', 'RR']) q.corner[c] = p.corner[c] + t * (st.goal.corner[c] - p.corner[c]);
      for (const m of ['L', 'R']) for (const i of [0, 1]) q.mid[m][i] = p.mid[m][i] + t * (st.goal.mid[m][i] - p.mid[m][i]);
      starts.push(q); }
    p = st.goal; }
}
// random allowed poses: corners anywhere in the travel, middle axles anywhere reachable
let tries = 0;
while (starts.length < 160 && tries++ < 20000) {
  const s = () => -150 + rnd() * 193;
  const ax = () => R.midIK(-140 + rnd() * 280, -40 + rnd() * 80);
  const dl = ax(), dr = rnd() < 0.5 ? dl : ax();
  if (typeof dl === 'string' || typeof dr === 'string') continue;
  const p = {corner: {FL: s(), FR: s(), RL: s(), RR: s()}, mid: {L: [...dl], R: [...dr]}};
  if (R.sideStatus(p, 'L') || R.sideStatus(p, 'R')) continue;
  starts.push(p);
}
let cases = '', ref = '';
for (const p of starts) for (const [gn, g] of Object.entries(goals)) {
  cases += `${gn} ${fmt(abs(p))}\n`;
  const r = R.planGo(p, g);
  if (r.refused) { ref += 'R\n'; continue; }
  ref += `${r.stages.length}\n`;
  for (const st of r.stages) ref += `${st.keys.map((k) => k.length === 1 ? 'M' + k : k).join(',')} ${fmt(abs(st.goal))}\n`;
}
fs.writeFileSync('cases.txt', cases); fs.writeFileSync('ref.txt', ref);
console.log(starts.length, 'starts,', starts.length * 3, 'cases');
