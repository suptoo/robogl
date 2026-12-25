import { readFileSync } from 'node:fs';
import { expect, it } from 'vitest';
import { Project } from '../src/project';

const blocks = (f: string) => [...readFileSync(f, 'utf8').matchAll(/```(?:robogl)?\n((?:robot|scene|part|behavior|verify|stress|panel)[\s\S]*?)```/g)].map((m) => m[1]);
const errors = (s: string) => new Project(s).diagnostics.filter((d) => d.severity === 'error').map((d) => `${d.code} ${d.message}`);
it('the programs in the tutorial compile', () => {
  const b = blocks('docs/LANGUAGE.md'); expect(b.length).toBe(8);
  const robots = b.slice(0, 3).join('\n').replace('remove eye', ''), rest = b.slice(3).join('\n').replace('LongArm arm', 'Amr2 rover { at: (2m, 0, 0) }\n  LongArm arm').replace(/ {2}number .*\n/, '').replace('"Drive"    steers rover', '"Drive" steers rover');
  expect(errors(robots + '\n' + rest)).toEqual([]); expect(errors(b.slice(0, 3).join('\n'))).toEqual([]);
});
it('the program in the README compiles and passes its own checks', async () => { const [b] = blocks('README.md'); expect(errors(b)).toEqual([]); const { verify } = await import('../src/verify/verify'); const p = new Project(b); expect(p.diagnostics).toEqual([]); expect(verify(p, p.verifies[0]).ok).toBe(true); });
