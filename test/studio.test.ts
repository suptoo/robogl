import { describe, expect, it } from 'vitest';
import { Project } from '../src/project';
import { insertPart, removePart, setProp, swapPart } from '../src/studio/edits';

const T = (el: string, robot = 'arm') => ({ robot, el });
const lib = () => new Project('scene S {\n  Arm1 arm\n}\n', 'x.rgl');
const OWN = 'robot R {\n  Block base {\n    size: 10cm; anchored: yes\n    ST3215 j { axis: side }\n  }\n  Bench12V p\n}\nscene S { R arm }\n';
const own = () => new Project(OWN, 'x.rgl');
const clean = (s: string) => { const p = new Project(s, 'x.rgl'); expect(p.diagnostics.filter((d) => d.severity === 'error'), s).toEqual([]); return p; };

describe('edits made in the Studio', () => {
  it('gives a ready-made robot its own version on the first change', () => { const s = setProp(lib(), T('upper'), 'length', '20cm')!; expect(s).toBe('robot MyArm1: Arm1 {\n  upper.length: 20cm\n}\n\nscene S {\n  MyArm1 arm\n}\n'); clean(s); });
  it('changes the same setting in place the second time', () => { const p = clean(setProp(lib(), T('upper'), 'length', '20cm')!); expect(setProp(p, T('upper'), 'length', '21cm')).toContain('upper.length: 21cm\n}'); });
  it('edits own parts where they are written', () => { expect(setProp(own(), T('base'), 'size', '12cm')).toBe(OWN.replace('10cm', '12cm')); clean(setProp(own(), T('j'), 'range', '-10deg..10deg')!); });
  it('swaps', () => { expect(swapPart(own(), T('j'), 'XM430')).toBe(OWN.replace('ST3215', 'XM430')); clean(swapPart(lib(), T('elbow'), 'XM430')!); });
  it('adds parts anywhere', () => { for (const [p, el] of [[own(), 'base'], [own(), 'j'], [lib(), 'fore'], [lib(), 'pedestal']] as const) for (const ty of ['LaserRange', 'Tube', 'ST3215', 'Imu', 'Block', 'Servo', 'WideCamera', 'LiPo3S', 'Battery']) { const r = insertPart(p, T(el), ty)!; const q = clean(r.source); expect(q.scene()!.robots[0].model.els.has(r.name)).toBe(true); } });
  it('removes', () => { expect(clean(removePart(own(), T('j'))!).scene()!.robots[0].model.els.has('j')).toBe(false); expect(clean(removePart(lib(), T('hand'))!).scene()!.robots[0].model.els.has('hand')).toBe(false); });
});
