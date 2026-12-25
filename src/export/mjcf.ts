import type { RobotModel, SceneModel } from '../model/build';
import { mToQuat, rpy, type Pose, type V3 } from '../engine/m3';
import { solidInertia, type Shape } from '../engine/shapes';
import { f } from './urdf';

const v = (a: readonly number[]) => a.map(f).join(' ');
const at = (T: Pose) => `pos="${v(T.p)}" quat="${v(mToQuat(T.R))}"`;
const geom = (s: Shape) => (s.t === 'box' ? `type="box" size="${v(s.h)}"` : s.t === 'sphere' ? `type="sphere" size="${f(s.r)}"` : `type="cylinder" size="${f(s.r)} ${f(s.h)}"`);
const inertial = (m: number, com: V3, I: readonly number[]) => `<inertial pos="${v(com)}" mass="${f(m)}" fullinertia="${v([I[0], I[4], I[8], I[1], I[2], I[5]])}"/>`;

function body(m: RobotModel, name: string, T: Pose, ind: string): string[] {
  const kids = (i: number, pad: string): string[] => {
    const l = m.def.links[i], o: string[] = [], j = l.joint;
    o.push(`${pad}<body name="${name}.${l.name}" ${at(j ? j.pose : T)}>`);
    if (!j && !m.def.fixed) o.push(`${pad}  <freejoint name="${name}.free"/>`);
    if (j) o.push(`${pad}  <joint name="${name}.${j.name}" type="${j.type === 'prismatic' ? 'slide' : 'hinge'}" axis="${v(j.axis)}" ${isFinite(j.lo) ? `range="${f(j.lo)} ${f(j.hi)}" limited="true"` : 'limited="false"'} armature="${f(j.armature)}" damping="${f(j.damping)}" frictionloss="${f(j.friction)}"/>`);
    o.push(`${pad}  ${inertial(l.mass, l.com, l.inertia)}`);
    for (const c of l.colliders) o.push(`${pad}  <geom ${geom(c.shape)} ${at(c.pose)} friction="${f(c.friction)} 0.005 0.0001"/>`);
    m.def.links.forEach((q, k) => { if (q.parent === i) o.push(...kids(k, pad + '  ')); });
    o.push(`${pad}</body>`);
    return o;
  };
  return kids(0, ind);
}
/** MJCF for MuJoCo: the same masses, inertias, joints and shapes the RoboGL engine uses. */
export function toMjcf(s: SceneModel): string {
  const o = [`<!-- Written by RoboGL. Edit the .rgl file, not this one. -->`, `<mujoco model="${s.name}">`, `  <compiler angle="radian" autolimits="false"/>`, `  <option timestep="${f(s.props.step.v as number)}" gravity="0 0 ${f(-(s.props.gravity.v as number))}" integrator="implicitfast" cone="elliptic"/>`, `  <default><geom condim="3" contype="1" conaffinity="1"/></default>`, `  <worldbody>`, `    <geom name="floor" type="plane" size="20 20 0.1" friction="${f(s.floor.friction)} 0.005 0.0001"/>`];
  const act: string[] = [], excl: string[] = [], eq: string[] = [];
  for (const r of s.robots) {
    o.push(...body(r.model, r.name, { p: [r.at[0], r.at[1], r.at[2] + r.model.drop], R: rpy(0, 0, r.heading) }, '    '));
    const L = r.model.def.links; for (let i = 0; i < L.length; i++) for (let k = i + 1; k < L.length; k++) excl.push(`    <exclude body1="${r.name}.${L[i].name}" body2="${r.name}.${L[k].name}"/>`);
    for (const l of L) if (l.joint) act.push(`    <motor name="${r.name}.${l.joint.name}" joint="${r.name}.${l.joint.name}"/>`);
    for (const [a, b] of r.model.def.couple ?? []) eq.push(`    <joint joint1="${r.name}.${L[a].joint!.name}" joint2="${r.name}.${L[b].joint!.name}"/>`);
  }
  for (const b of s.objects) if (b.shape) o.push(b.mass > 0 ? `    <body name="${b.name}" ${at(b.pose)}><freejoint/>${inertial(b.mass, [0, 0, 0], solidInertia(b.shape, b.mass))}<geom ${geom(b.shape)} friction="${f(b.friction)} 0.005 0.0001"/></body>` : `    <geom name="${b.name}" ${geom(b.shape)} ${at(b.pose)} friction="${f(b.friction)} 0.005 0.0001"/>`);
  o.push('  </worldbody>');
  if (excl.length) o.push('  <contact>', ...excl, '  </contact>');
  if (eq.length) o.push('  <equality>', ...eq, '  </equality>');
  if (act.length) o.push('  <actuator>', ...act, '  </actuator>');
  o.push('</mujoco>', '');
  return o.join('\n');
}
