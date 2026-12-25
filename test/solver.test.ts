import { expect, it } from 'vitest';
import { I3 } from '../src/engine/m3';
import { solidInertia } from '../src/engine/shapes';
import { World } from '../src/engine/world';
it.each([1, 10, 100, 1000])('a box %i times heavier rests on a light one', (ratio) => {
  const w = new World({ gravity: [0, 0, -9.81], dt: 1e-3, floor: { friction: 0.6 } }), sh = { t: 'box' as const, h: [0.05, 0.05, 0.05] as [number, number, number] };
  const a = [1, ratio].map((m, i) => w.add({ name: 'b', fixed: false, pose: { p: [0, 0, 0.05 + 0.1 * i], R: I3 }, links: [{ name: 'b', parent: -1, mass: m, com: [0, 0, 0], inertia: solidInertia(sh, m), colliders: [{ shape: sh, pose: { p: [0, 0, 0], R: I3 }, friction: 0.6, tag: 'b' }] }] }));
  for (let i = 0; i < 2000; i++) w.step(); expect(Math.abs(a[1].root.p[2] - 0.15)).toBeLessThan(5e-4); expect(w.lastResidual).toBeLessThan(1e-3);
});
