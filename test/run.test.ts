import { existsSync, readFileSync, writeFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { Project, stdRobots } from '../src/project';
import { EXAMPLES } from '../src/stdlib.gen';
import { receipt, stress, verify } from '../src/verify/verify';
import { sha256 } from '../src/verify/sha256';

describe('library robots', () => {
  it.each([...stdRobots().keys()])('%s is sound', (r) => { const p = new Project(`robot X: ${r} {}`); expect(p.diagnostics).toEqual([]); });
});

describe('examples', () => {
  it.each(Object.keys(EXAMPLES))('%s passes and gives the same bits as its receipt', (name) => {
    const p = new Project(EXAMPLES[name]); expect(p.diagnostics.filter((d) => d.severity === 'error')).toEqual([]);
    const rs = p.verifies.map((v) => verify(p, v)); for (const r of rs) expect(r.ok, JSON.stringify(r.error ?? r.claims.filter((c) => !c.ok))).toBe(true);
    const f = `examples/receipts/${name}.json`, now = receipt(p, rs);
    if (!existsSync(f) || process.env.UPDATE_GOLDEN) writeFileSync(f, JSON.stringify(now, null, 2) + '\n');
    expect(now.runs).toEqual(JSON.parse(readFileSync(f, 'utf8')).runs);
  });
  it('no example reads what a robot cannot know', () => { for (const [n, s] of Object.entries(EXAMPLES)) if (!n.startsWith('01')) expect([...new Project(s).simOnly.keys()], n).toEqual([]); });
});

describe('claims', () => {
  const run = (claims: string, body = 'turn w.s to 60deg over 1s') => { const p = new Project(`robot W { Block b { anchored: yes  ST3215 s { Tube t { length: 5cm } } }  Bench12V p }\nscene S { W w }\nbehavior b { ${body} }\nverify "v" { run b  ${claims} }`); expect(p.diagnostics).toEqual([]); return verify(p, p.verifies[0]); };
  it('always, never, eventually, finally', () => { expect(run('always w.s.angle < 70deg').ok).toBe(true); expect(run('always w.s.angle < 30deg').ok).toBe(false); expect(run('never w.s.angle > 30deg').ok).toBe(false); expect(run('eventually w.s.angle > 50deg').ok).toBe(true); expect(run('eventually w.s.angle > 50deg by 0.3s').ok).toBe(false); expect(run('finally w.s.angle > 55deg').ok).toBe(true); });
  it('windows and holding', () => { expect(run('always w.s.angle < 30deg from 0s to 0.3s').ok).toBe(true); expect(run('always w.s.angle > 50deg after 1.2s').ok).toBe(true); expect(run('eventually w.s.angle > 50deg for 0.5s').ok).toBe(true); expect(run('eventually w.s.angle > 50deg for 5s').ok).toBe(false); });
  it('gives the margin with a unit', () => { const c = run('always w.s.angle < 70deg').claims[0]; expect(c.margin).toMatch(/deg$/); expect(parseFloat(c.margin!)).toBeGreaterThan(8); expect(parseFloat(c.margin!)).toBeLessThan(12); });
  it('finishes by', () => { expect(run('finishes by 2s').ok).toBe(true); expect(run('finishes by 0.5s').ok).toBe(false); });
  it('reports a behavior that gives up', () => { const r = run('finishes by 2s', 'fail "no luck"'); expect(r.ok).toBe(false); expect(r.error!.message).toBe('no luck'); });
});

describe('stress', () => {
  it('finds the limit and names the cause', () => { const p = new Project(EXAMPLES['09_limits']), g = stress(p, p.stresses[0]); let x = g.next(); while (!x.done) x = g.next(); expect(x.value.passed).toBeGreaterThan(5); expect(x.value.passed).toBeLessThan(20); expect(x.value.blame!.path).toBe('weight.mass'); });
  it('varies the world but not what the robot believes', () => { const p = new Project(EXAMPLES['02_pick_and_place']), { sim } = p.simulate(undefined, new Map([['arm.upper.length', 0.17]])); const r = sim.robots.get('arm')!; expect(r.model.els.get('upper')!.props.length.v).toBe(0.17); expect(r.nominal.els.get('upper')!.props.length.v).toBeCloseTo(0.15); });
});

it('sha-256 matches the standard', () => { expect(sha256('abc')).toBe('ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad'); expect(sha256('')).toBe('e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855'); });
