import { describe, expect, it } from 'vitest';
import { Project } from '../src/project';
import { EXAMPLES } from '../src/stdlib.gen';
import { bnValue, scaled, suspects, tell, whyNow } from '../src/verify/why';

const broken = (ex: string, a: string, b: string) => { const s = EXAMPLES[ex]; expect(s).toContain(a); const p = new Project(s.replace(a, b), 'x.rgl'); expect(p.ok).toBe(true); return p; };
describe('why did it fail', () => {
  it('finds the heavy cube, and the repair it names really works', () => {
    const p = broken('02_pick_and_place', 'mass: 60g', 'mass: 2.6kg'), x = whyNow(p, p.verifies[0])!; expect(x.causes[0].suspect).toMatchObject({ owner: 'cube', setting: 'mass' });
    const q = new Project(x.causes[0].source, 'x.rgl'); expect(whyNow(q, q.verifies[0])).toBeUndefined();
    const bn = tell(x, 'bn'); expect(bn.cause).toMatch(/^লাইন ৪, cube-এর ভর ২\.৬ কেজি/); expect(bn.fix).toMatch(/^২\.৬ কেজির বদলে/); expect(bn.what).toContain('cube'); expect(tell(x, 'en').cause).toBe('line 4, mass of cube is 2.6kg');
  });
  it('says the same thing twice', () => { const p = broken('01_hello_arm', 'to 50deg', 'to 20deg'), a = whyNow(p, p.verifies[0]), b = whyNow(p, p.verifies[0]); expect(a!.causes.length).toBeGreaterThan(0); expect(JSON.stringify(a)).toBe(JSON.stringify(b)); });
  it('has nothing to say about a passing check', () => { const p = new Project(EXAMPLES['01_hello_arm']); expect(whyNow(p, p.verifies[0])).toBeUndefined(); });
  it('never suspects the claims', () => { const p = new Project(EXAMPLES['01_hello_arm']), v = p.verifies[0].span; expect(suspects(p).every((s) => s.start < v.start || s.start > v.end)).toBe(true); });
});
it('scales numbers in their own unit', () => { expect(scaled('12cm', 2.5)).toBe('30cm'); expect(scaled('9.8m/s^2', 0.5)).toBe('4.9m/s^2'); expect(scaled('200 deg/s', 1.5)).toBe('300 deg/s'); });
it('writes values in Bangla', () => { expect(bnValue('2.6kg')).toBe('২.৬ কেজি'); expect(bnValue('45m/s')).toBe('৪৫ মিটার/সেকেন্ড'); expect(bnValue('30g')).toBe('৩০ গ্রাম'); expect(bnValue('15mm')).toBe('১৫ মিমি'); });
