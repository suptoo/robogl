import { describe, expect, it } from 'vitest';
import { EXPLAIN } from '../src/lang/diagnostics';
import { lex } from '../src/lang/lexer';
import { D, sameDim, show } from '../src/lang/units';
import { Project } from '../src/project';

const codes = (src: string) => new Project(src).diagnostics.map((d) => d.code);
const inScene = (body: string, more = '') => `scene S { Arm1 arm  Amr2 amr { at: (2m, 0, 0) }  Rover4 rover { at: (-2m, 0, 0) }  Box cube { mass: 50g; at: (20cm, 0, 0) } }\nbehavior b { ${body} }\n${more}`;

describe('units', () => {
  const v = (s: string) => lex(s)[0];
  it('reads compound units', () => {
    expect(v('9.81 m/s^2').value).toBeCloseTo(9.81); expect(sameDim(v('9.81 m/s^2').dim!, D.accel)).toBe(true);
    expect(v('11kgcm').value).toBeCloseTo(1.0787, 4); expect(v('60rpm').value).toBeCloseTo(6.28318, 4); expect(v('2200mAh').value).toBe(7920); expect(v('80%').value).toBeCloseTo(0.8);
  });
  it('does not take words for units', () => { const t = lex('repeat 3 times'); expect(t.map((x) => x.text)).toEqual(['repeat', '3', 'times', '']); expect(t[1].unit).toBeUndefined(); });
  it('prints values the way people say them', () => { expect(show(0.055, D.mass)).toBe('55g'); expect(show(0.123, D.length)).toBe('12.3cm'); expect(show(1.5707963, D.angle)).toBe('90deg'); });
  it('rejects unknown units', () => expect(codes('let x = 5 furlongs')).toEqual(['T102']));
});

describe('type checker', () => {
  it('keeps turning speed and driving speed apart', () => { expect(codes(inScene('amr.left.speed = 0.3m/s'))).toEqual(['T101']); expect(codes(inScene('amr.left.speed = 5rad/s'))).toEqual([]); });
  it('allows v / r as a turning speed and w * r as a speed', () => { expect(codes(inScene('amr.left.speed = 0.3m/s / 4.5cm'))).toEqual([]); expect(codes(inScene('steer amr at amr.left.speed * amr.tyre_l.diameter / 2'))).toEqual([]); });
  it('does not take a rate for a turning speed', () => expect(codes(inScene('amr.left.speed = 5Hz'))).toEqual(['T101']));
  it('wants units on numbers', () => expect(codes(inScene('turn arm.elbow to 30'))).toEqual(['T102']));
  it('lets zero go without a unit', () => expect(codes(inScene('turn arm.elbow to 0'))).toEqual([]));
  it('checks functions by where they are used', () => { expect(codes('fn half(x) = x / 2\nlet a = half(4cm) + 1cm')).toEqual([]); expect(codes('fn half(x) = x / 2\nlet a = half(4cm) + 1s')).toEqual(['T101']); });
  it('finds unknown names and suggests', () => { const p = new Project(inScene('turn arm.elbo to 0')); expect(p.diagnostics[0].fix).toContain('elbow'); });
  it('knows which angle a joint can reach', () => expect(codes(inScene('turn arm.elbow to 170deg'))).toEqual(['B309']));
  it('checks calls between behaviors', () => { expect(codes(inScene('do c(3cm)', 'behavior c(t: time) { wait t }'))).toEqual(['T101']); expect(codes(inScene('do c()', 'behavior c(t: time) { wait t }'))).toEqual(['T105']); });
});

describe('what a real robot can know', () => {
  it('warns about true positions but not about sensors or declared places', () => { expect(codes(inScene('move arm.hand to cube.position'))).toEqual(['S201']); expect(codes(inScene('move arm.hand to arm.eye.find(cube)'))).toEqual([]); expect(codes(inScene('move arm.hand to cube.at'))).toEqual([]); });
  it('knows hobby servos give no feedback', () => expect(codes('robot W { Block b { anchored: yes  MG996R s }  Bench6V p }\nscene S { W w }\nbehavior b { if w.s.angle > 5deg { stop } }')).toEqual(['S202']));
  it('refuses distances without encoders', () => { expect(codes(inScene('drive rover forward 1m'))).toEqual(['S203']); expect(codes(inScene('steer rover at 0.2m/s'))).toEqual([]); });
  it('lets the referee see everything', () => expect(codes(inScene('wait 1s', 'verify "x" { run b  finally cube.position.z < 10cm }'))).toEqual([]));
});

describe('buildability', () => {
  const arm = (servo: string, extra = '', len = '20cm') => `robot A { ${extra} Block b { size: 10cm; mass: 2kg; anchored: yes  ${servo} j { axis: side  Tube t { length: ${len}; diameter: 2cm  Block w { size: 5cm; mass: 500g } } } }  Bench6V p }`;
  it('computes the worst holding torque', () => {
    const p = new Project(arm('MG996R')), j = p.reports.get('A')!.joints[0];
    const tube = Math.PI * (0.01 ** 2 - 0.008 ** 2) * 0.2 * 2700; // horizontal arm: tube at 10 cm, weight at 22.5 cm
    expect(j.need).toBeCloseTo(9.80665 * (tube * 0.1 + 0.5 * 0.225), 3); expect(codes(arm('MG996R'))).toEqual(['B301']);
  });
  it('accepts a strong enough one', () => expect(codes(arm('MG996R', '', '3cm').replace('500g', '100g'))).toEqual([]));
  it('checks wiring', () => { expect(codes(arm('MG996R').replace('Bench6V p', ''))).toEqual(['B303']); expect(codes(arm('XM430').replace('500g', '50g'))).toEqual(['B304']); });
  it('has an explanation for every code it can print', async () => {
    const { readFileSync, readdirSync } = await import('node:fs'); const files = (d: string): string[] => readdirSync(d, { withFileTypes: true }).flatMap((f) => (f.isDirectory() ? files(`${d}/${f.name}`) : [`${d}/${f.name}`]));
    const used = new Set(files('src').filter((f) => f.endsWith('.ts')).flatMap((f) => [...readFileSync(f, 'utf8').matchAll(/'([LTSBR]\d{3})'/g)].map((m) => m[1])));
    for (const c of used) expect(EXPLAIN, c).toHaveProperty(c);
  });
});

describe('making robots your own', () => {
  it('overrides, swaps, removes and adds', () => {
    const p = new Project('robot Mine: Arm1 { payload: 50g  upper.length: 20cm  swap elbow for XM430  remove hand  Foot tip on roll }'), m = p.robotModel('Mine')!;
    expect(p.diagnostics.filter((d) => d.severity === 'error')).toEqual([]); expect(m.els.get('upper')!.props.length.v).toBeCloseTo(0.2); expect(m.els.get('elbow')!.type).toBe('XM430'); expect(m.els.get('elbow')!.children.map((c) => c.name)).toEqual(['fore']); expect(m.els.has('hand')).toBe(false); expect(m.els.get('tip')!.parent!.name).toBe('roll');
  });
  it('names the part that does not exist', () => expect(new Project('robot M: Arm1 { uper.length: 20cm }').diagnostics[0].fix).toContain('upper'));
});

describe('syntax errors', () => {
  it.each([['robot A {', 'L001'], ['robt A {}', 'L001'], ['robot A { Block b { mass 5kg } }', 'L001'], ['scene S { Box a { at: (1cm, 2cm) } }', 'T106'], ['let s = "abc', 'L001'], ['scene S {} behavior b { fly arm }', 'L001']])('%s', (src, code) => expect(codes(src)[0]).toBe(code));
  it('never throws on broken input', async () => {
    const { EXAMPLES } = await import('../src/stdlib.gen'); const src = Object.values(EXAMPLES).join('\n'); let s = 7;
    for (let i = 0; i < 400; i++) { s = (s * 48271) % 2147483647; const a = s % src.length, n = 20 + (s % 600); expect(() => new Project(src.slice(a, a + n))).not.toThrow(); }
    const one = Object.values(EXAMPLES)[1]; for (let i = 0; i < 300; i++) { s = (s * 48271) % 2147483647; const a = s % one.length; expect(() => new Project(one.slice(0, a) + one.slice(a + 1 + (s % 9)))).not.toThrow(); }
  });
});
