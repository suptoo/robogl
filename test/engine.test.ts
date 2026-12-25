import { describe, expect, it } from 'vitest';
import { atan2, cos, Rng, sin } from '../src/engine/dmath';
import { I3, type M3, type V3 } from '../src/engine/m3';
import { cylinderSide, solidInertia, type Shape } from '../src/engine/shapes';
import { Project } from '../src/project';
import { EXAMPLES } from '../src/stdlib.gen';
import { Check, converge } from '../src/verify/verify';
import { World, type ArticulationDef } from '../src/engine/world';

const g = 9.81;
const free = (shape: Shape, m: number, p: V3, friction = 0.5, bounce = 0): ArticulationDef => ({ name: 'o', fixed: false, pose: { p, R: I3 }, links: [{ name: 'o', parent: -1, mass: m, com: [0, 0, 0], inertia: solidInertia(shape, m), colliders: [{ shape, pose: { p: [0, 0, 0], R: I3 }, friction, bounce, tag: 'o' }] }] });
const world = (friction = 0.5, gravity: V3 = [0, 0, -g], dt = 1e-3) => new World({ gravity, dt, floor: { friction } });
const box: Shape = { t: 'box', h: [0.05, 0.05, 0.05] };

describe('elementary functions', () => {
  it('match the platform to the last digits', () => { for (let i = -5000; i < 5000; i++) { const x = i * 0.0137; expect(Math.abs(sin(x) - Math.sin(x))).toBeLessThan(1e-15); expect(Math.abs(cos(x) - Math.cos(x))).toBeLessThan(1e-15); expect(Math.abs(atan2(sin(x), 2 * cos(x)) - Math.atan2(Math.sin(x), 2 * Math.cos(x)))).toBeLessThan(2e-15); } });
  it('give known bits', () => { const f = new Float64Array([sin(1), cos(1), atan2(1, 2)]), h = [...new BigUint64Array(f.buffer)].map((b) => b.toString(16)); expect(h).toEqual(['3feaed548f090cee', '3fe14a280fb5068c', '3fddac670561bb4f']); });
  it('random numbers are seeded', () => { const a = new Rng(5), b = new Rng(5), c = new Rng(6); const x = [a.next(), a.next()]; expect([b.next(), b.next()]).toEqual(x); expect(c.next()).not.toBe(x[0]); });
});

describe('physics against theory', () => {
  it('small pendulum period', () => {
    const L = 1, m = 1, th = 0.02, w = new World({ gravity: [0, 0, -g], dt: 5e-4, floor: null });
    const a = w.add({ name: 'p', fixed: true, pose: { p: [0, 0, 2], R: I3 }, links: [{ name: 'b', parent: -1, mass: 1, com: [0, 0, 0], inertia: I3, colliders: [] }, { name: 'l', parent: 0, mass: m, com: [0, 0, -L], inertia: solidInertia({ t: 'sphere', r: 0.05 }, m), colliders: [], joint: { name: 'j', type: 'revolute', pose: { p: [0, 0, 0], R: I3 }, axis: [0, 1, 0], lo: -Infinity, hi: Infinity, home: th, armature: 0, damping: 0, friction: 0 } }] });
    const T: number[] = []; let last = a.q[0]; for (let i = 0; i < 20000; i++) { w.step(); if (last > 0 && a.q[0] <= 0) T.push(w.time); last = a.q[0]; }
    const I = m * L * L + 0.4 * m * 0.05 ** 2; expect((T[T.length - 1] - T[0]) / (T.length - 1)).toBeCloseTo(2 * Math.PI * Math.sqrt(I / (m * g * L)), 2);
  });
  it('free fall', () => { const w = world(), a = w.add(free(box, 1, [0, 0, 10])); for (let i = 0; i < 1000; i++) w.step(); expect(a.root.p[2]).toBeCloseTo(10 - 0.5 * g, 1); expect(a.v[2]).toBeCloseTo(-g, 6); });
  it.each([0.2, 0.5, 0.9])('sliding distance with friction %f', (mu) => { const w = world(mu), a = w.add(free({ t: 'box', h: [0.1, 0.1, 0.02] }, 1, [0, 0, 0.02], mu)); a.v[0] = 1.5; for (let i = 0; i < 2000; i++) w.step(); expect(a.root.p[0]).toBeCloseTo(1.5 ** 2 / (2 * mu * g), 2); expect(Math.abs(a.v[0])).toBeLessThan(1e-6); });
  it('a box stays on a slope below the friction angle and slides above it', () => { for (const [deg, slides] of [[24, false], [29, true]] as const) { const t = (deg * Math.PI) / 180, w = world(0.5, [g * Math.sin(t), 0, -g * Math.cos(t)]), a = w.add(free({ t: 'box', h: [0.1, 0.1, 0.02] }, 1, [0, 0, 0.02])); for (let i = 0; i < 1500; i++) w.step(); expect(a.root.p[0] > 0.05).toBe(slides); } });
  it('a rolling ball gains 5/7 of the sliding acceleration', () => { const t = 0.2, w = world(0.9, [g * Math.sin(t), 0, -g * Math.cos(t)]), a = w.add(free({ t: 'sphere', r: 0.05 }, 1, [0, 0, 0.05], 0.9)); for (let i = 0; i < 1000; i++) w.step(); expect(a.v[0]).toBeCloseTo((5 / 7) * g * Math.sin(t), 1); });
  it('a bouncing ball returns to e^2 of its height', () => { const w = world(0.5, [0, 0, -g], 2e-4), a = w.add(free({ t: 'sphere', r: 0.05 }, 1, [0, 0, 1.05], 0.5, 0.8)); let down = false, top = 0; for (let i = 0; i < 6000; i++) { w.step(); if (a.v[2] > 0.1) down = true; if (down) top = Math.max(top, a.root.p[2]); } expect(top - 0.05).toBeCloseTo(0.64, 1); });
  it('a stack of boxes stands still', () => { const w = world(), a = [0, 1, 2, 3].map((i) => w.add(free(box, 1, [0, 0, 0.05 + 0.1 * i]))); for (let i = 0; i < 3000; i++) w.step(); a.forEach((x, i) => { expect(x.root.p[2]).toBeCloseTo(0.05 + 0.1 * i, 2); expect(Math.abs(x.root.p[0])).toBeLessThan(1e-3); }); });
  it('contact forces carry the weight', () => { const w = world(); w.add(free(box, 2, [0, 0, 0.05])); for (let i = 0; i < 300; i++) w.step(); expect(w.contacts.reduce((s, c) => s + c.fn, 0)).toBeCloseTo(2 * g, 2); });
});

describe('gripping round things', () => {
  // Fingers used to sink 3 mm into a can that is taller than their pads.
  it.each([1, 2, 4])('fingers stop at the surface of a can, physics %i times finer', (fine) => {
    const p = new Project(EXAMPLES['07_fetch']), c = new Check(p, p.verifies[0], 1, undefined, false, fine), rt = c.sim.robots.get('mate')!, hand = [...rt.model.order].find((e) => e.kind === 'Gripper')!; let widest = Infinity;
    while (!c.done) { c.step(); if (c.sim.objects.get('soda')!.art!.root.p[2] > 0.2) widest = Math.min(widest, ...hand.fingers!.map((f) => rt.art.q[rt.art.dof[f]])); }
    expect(widest).toBeGreaterThan(0.0197); expect(widest).toBeLessThan(0.0203); expect(c.result().ok).toBe(true);
  });
  const at = (p: [number, number, number], R: M3, h: [number, number, number] = [0.05, 0.05, 0.05]) => cylinderSide({ t: 'cyl', r: 0.02, h: 0.045 }, p, R, h, [0, 0, 0], I3, 0.002)!;
  it('meets a face along a line, a corner post at an angle, and nothing when clear', () => {
    const face = at([0.069, 0, 0], I3); expect(face.length).toBe(2); for (const h of face) { expect(h.gap).toBeCloseTo(-0.001, 9); expect(h.n[0]).toBeCloseTo(1, 9); }
    const s = 0.05 + 0.0195 / Math.SQRT2, edge = at([s, s, 0], I3); expect(edge.length).toBe(2); for (const h of edge) { expect(h.gap).toBeCloseTo(-0.0005, 9); expect(h.n[0]).toBeCloseTo(Math.SQRT1_2, 9); }
    expect(at([0.08, 0, 0], I3)).toEqual([]);
  });
  it('a can lying across a narrow beam touches it at both edges of the beam', () => {
    const lying: M3 = [0, 0, 1, 0, 1, 0, -1, 0, 0], c = at([0, 0, 0.0695], lying, [0.02, 0.3, 0.05]); expect(c.map((h) => h.p[0]).sort((a, b) => a - b)).toEqual([expect.closeTo(-0.02, 9), expect.closeTo(0.02, 9)]); for (const h of c) expect(h.gap).toBeCloseTo(-0.0005, 9);
  });
});
describe('the time step decides nothing', () => {
  it.each(['01_hello_arm', '02_pick_and_place', '05_balance', '08_my_robot', '09_limits'])('%s', (ex) => { const p = new Project(EXAMPLES[ex]), k = converge(p, p.verifies[0]); expect(k.same).toBe(true); expect(k.claims.filter((c) => c.tight)).toEqual([]); });
  it('the load of a moving motor is the same with finer physics', () => { const p = new Project(EXAMPLES['02_pick_and_place']), k = converge(p, p.verifies[0]).claims.find((c) => c.text.includes('load'))!; expect(k.drift!).toBeLessThan(0.01); });
});
