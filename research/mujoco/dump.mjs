// Writes random states and trajectories of the RoboGL engine, for compare.py to check against MuJoCo.
import { writeFileSync, mkdirSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { Project, World, toMjcf } from '../../dist/index.js';
const here = dirname(fileURLToPath(import.meta.url)), out = join(here, 'data'); mkdirSync(out, { recursive: true });
let s = 12345; const rnd = () => { s = (Math.imul(s, 1103515245) + 12345) & 0x7fffffff; return s / 0x7fffffff; }, R = (a, b) => a + (b - a) * rnd();

for (const robot of ['Arm1', 'Amr2', 'Rover4', 'Balance2', 'Mate6', 'Quad8']) {
  const p = new Project(`scene S { ${robot} r }`), { sim } = p.simulate(), A = sim.robots.get('r').art;
  writeFileSync(join(out, `${robot}.xml`), toMjcf(p.scene()));
  const names = A.def.links.filter((l) => l.joint).map((l) => `r.${l.joint.name}`), states = [];
  for (let i = 0; i < 100; i++) {
    if (A.base) { const q = [R(-1, 1), R(-1, 1), R(-1, 1), R(-1, 1)], n = Math.hypot(...q); A.root.q = q.map((x) => x / n); A.root.p = [R(-1, 1), R(-1, 1), R(0, 1)]; }
    for (let k = A.base; k < A.n; k++) { const j = A.def.links[A.dofLink[k]].joint; A.q[k] = isFinite(j.lo) ? R(j.lo, j.hi) : R(-3, 3); }
    for (let k = 0; k < A.n; k++) A.v[k] = R(-3, 3);
    A.kinematics(); A.dynamics([0, 0, -9.80665], 1e-3);
    states.push({ p: A.root.p, quat: A.root.q, q: Array.from(A.q.slice(A.base)), v: Array.from(A.v), M: Array.from(A.M), C: Array.from(A.C) });
  }
  writeFileSync(join(out, `${robot}.json`), JSON.stringify({ base: A.base, names, states }));
}
// an unpowered arm falling from its start pose, without gear friction
{
  const p = new Project(`scene S { Arm1 r }`), m = p.scene(); for (const l of m.robots[0].model.def.links) if (l.joint) l.joint.friction = 0;
  m.props.step.v = 0.0005; writeFileSync(join(out, 'swing.xml'), toMjcf(m));
  const w = new World({ gravity: [0, 0, -9.80665], dt: 0.0005, floor: null }), r = m.robots[0], A = w.add({ ...r.model.def, pose: { p: [0, 0, r.model.drop], R: [1, 0, 0, 0, 1, 0, 0, 0, 1] } }), t = [];
  for (const l of A.def.links) if (l.joint) l.joint.damping *= 0.05; A.def.links.forEach((l, i) => { if (l.joint) A.D[A.dof[i]] = l.joint.damping; });
  writeFileSync(join(out, 'swing.xml'), toMjcf(m));
  for (let i = 0; i <= 2000; i++) { if (i % 20 === 0) t.push(Array.from(A.q)); w.step(); }
  writeFileSync(join(out, 'swing.json'), JSON.stringify({ names: A.def.links.filter((l) => l.joint).map((l) => `r.${l.joint.name}`), dt: 0.0005, every: 20, q: t }));
}
// contact: a pushed box slides to rest; a ball rolls down a ramp; a dropped box settles
{
  const src = `scene S { Floor { grip: 0.5 }  Box slider { size: 10cm; mass: 1kg; grip: 0.5; at: (0, 0, 0) }  Box ramp { size: (2m, 1m, 10cm); at: (0, 3m, 60cm); turn: (0, 20deg, 0); grip: 0.5 }  Ball ball { diameter: 10cm; mass: 500g; grip: 0.5; bounce: 0; at: (-60cm, 3m, 1m) }  Box drop { size: (10cm, 14cm, 6cm); mass: 300g; grip: 0.5; at: (0, -2m, 30cm) } }`;
  const p = new Project(src); if (!p.ok) throw new Error(JSON.stringify(p.diagnostics)); writeFileSync(join(out, 'contact.xml'), toMjcf(p.scene()));
  const { sim } = p.simulate(), W = sim.world, o = (n) => sim.objects.get(n).art, t = []; o('slider').v[0] = 2;
  for (let i = 0; i <= 1500; i++) { if (i % 50 === 0) t.push(Object.fromEntries(['slider', 'ball', 'drop'].map((n) => [n, [...o(n).root.p]]))); W.step(); }
  writeFileSync(join(out, 'contact.json'), JSON.stringify({ every: 50, q: t }));
}
