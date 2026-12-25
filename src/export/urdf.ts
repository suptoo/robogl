import type { RobotModel } from '../model/build';
import { rpy, scale, toRpy, type Pose, type V3 } from '../engine/m3';
import type { Shape } from '../engine/shapes';

export const f = (x: number) => { const s = Math.abs(x) < 1e-12 ? '0' : x.toPrecision(12); return s.includes('.') && !s.includes('e') ? s.replace(/\.?0+$/, '') : s; };
const v = (a: V3) => a.map(f).join(' ');
const esc = (s: string) => s.replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]!);
const origin = (T: Pose) => `<origin xyz="${v(T.p)}" rpy="${v(toRpy(T.R))}"/>`;
const geom = (s: Shape) => (s.t === 'box' ? `<box size="${v(scale(s.h, 2))}"/>` : s.t === 'sphere' ? `<sphere radius="${f(s.r)}"/>` : `<cylinder radius="${f(s.r)}" length="${f(2 * s.h)}"/>`);
const rgba = (c: string) => `${[1, 3, 5].map((i) => f(parseInt(c.slice(i, i + 2), 16) / 255)).join(' ')} 1`;

/** URDF for use with ROS tools. Batteries, sensors, motor curves, behaviours and claims have no place in URDF and are left out. */
export function toUrdf(m: RobotModel): string {
  const o: string[] = [`<?xml version="1.0"?>`, `<!-- Written by RoboGL. Edit the .rgl file, not this one. -->`, `<robot name="${esc(m.type)}">`];
  if (m.def.fixed) o.push(`  <link name="world"/>`, `  <joint name="world_joint" type="fixed"><parent link="world"/><child link="${esc(m.def.links[0].name)}"/>${origin({ p: [0, 0, m.drop], R: rpy(0, 0, 0) })}</joint>`);
  m.def.links.forEach((l, i) => {
    const I = l.inertia;
    o.push(`  <link name="${esc(l.name)}">`, `    <inertial>${origin({ p: l.com, R: rpy(0, 0, 0) })}<mass value="${f(l.mass)}"/><inertia ixx="${f(I[0])}" ixy="${f(I[1])}" ixz="${f(I[2])}" iyy="${f(I[4])}" iyz="${f(I[5])}" izz="${f(I[8])}"/></inertial>`);
    m.visuals.filter((x) => x.link === i).forEach((x, k) => o.push(`    <visual name="${esc(x.el)}_${k}">${origin(x.pose)}<geometry>${geom(x.shape)}</geometry><material name="${esc(x.color)}"><color rgba="${rgba(x.color)}"/></material></visual>`));
    for (const c of l.colliders) o.push(`    <collision>${origin(c.pose)}<geometry>${geom(c.shape)}</geometry></collision>`);
    o.push(`  </link>`);
  });
  for (const l of m.def.links) {
    const j = l.joint; if (!j) continue;
    const e = m.els.get(j.name) ?? m.els.get(j.name.replace(/_(left|right)$/, ''))!, eff = (e.props.stall?.v ?? e.props.force?.v ?? 0) as number, sp = (e.props.speed?.v ?? 100) as number, free = !isFinite(j.lo);
    o.push(`  <joint name="${esc(j.name)}_joint" type="${j.type === 'prismatic' ? 'prismatic' : free ? 'continuous' : 'revolute'}">`, `    <parent link="${esc(m.def.links[l.parent].name)}"/><child link="${esc(l.name)}"/>${origin(j.pose)}<axis xyz="${v(j.axis)}"/>`, `    <limit ${free ? '' : `lower="${f(j.lo)}" upper="${f(j.hi)}" `}effort="${f(eff)}" velocity="${f(sp)}"/><dynamics damping="${f(j.damping)}" friction="${f(j.friction)}"/>`, `  </joint>`);
  }
  o.push('</robot>', '');
  return o.join('\n');
}
