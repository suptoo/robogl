import { describe, expect, it } from 'vitest';
import { atan2, cos, Rng, sin } from '../src/engine/dmath';
import { I3, type V3 } from '../src/engine/m3';
import { solidInertia, type Shape } from '../src/engine/shapes';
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
