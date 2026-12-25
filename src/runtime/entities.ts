/**
 * What can be read from robots, parts and objects.
 *
 * One table serves the type checker (types, and whether a real robot could know the value), the
 * running program (getters) and the documentation.
 */
import type { El, ObjectModel, RobotModel, SceneModel } from '../model/build';
import type { PropSpec, PropType } from '../model/kinds';
import type { Entity, FieldInfo, MethodInfo, Ty } from '../lang/types';
import { BOOL, num, TEXT, vec } from '../lang/types';
import type { EntityVal, Val } from '../lang/eval';
import { D, type DimName } from '../lang/units';
import { RoboError } from '../lang/diagnostics';
import { acos, atan2, clamp, cos, wrapAngle } from '../engine/dmath';
import { add, compose, mv, norm, type V3 } from '../engine/m3';
import type { RobotRt, Sim } from './sim';

export interface Who { scene: SceneModel; robot?: { name: string; model: RobotModel }; el?: El; obj?: ObjectModel }
type Sense = Pick<FieldInfo, 'sense' | 'why' | 'code'>;
export interface FieldSpec { ty: Ty; doc: string; sense: Sense | ((w: Who) => Sense); get: (s: Sim, w: Who) => Val }
export interface MethodSpec { ty: Ty; doc: string; sig: string; params: MethodInfo['params']; sense: Sense; call: (s: Sim, w: Who, a: Val[]) => Val }

const SENSED: Sense = { sense: 'sensed' }, CONST: Sense = { sense: 'const' };
const truth = (why: string): Sense => ({ sense: 'truth', why });
const rob = (s: Sim, w: Who): RobotRt => s.robots.get(w.robot!.name)!;
const act = (s: Sim, w: Who): El => rob(s, w).el(w.el!.name);
const feedback = (w: Who): Sense => (w.el!.props.feedback?.v ? SENSED : { sense: 'truth', code: 'S202', why: `${w.el!.type} moves to the angle it is given but does not report back` });
const encoder = (w: Who): Sense => (w.el!.props.encoder?.v ? SENSED : truth(`${w.el!.type} has no encoder`));
const odo = (w: Who): Sense => { const ms = w.robot!.model.order.filter((e) => e.kind === 'Motor'); return ms.length && ms.every((m) => m.props.encoder.v) ? SENSED : { sense: 'truth', code: 'S203', why: 'the motors have no encoders' }; };
const NOWHERE = 'no sensor on the robot reports it';

export const ROBOT_FIELDS: Record<string, FieldSpec> = {
  position: { ty: vec(D.length), doc: 'True position of the middle of its first part.', sense: truth(NOWHERE), get: (s, w) => { const r = rob(s, w); return compose(r.art.linkPose(0), r.model.root.mid).p; } },
  heading: { ty: num(D.angle), doc: 'True heading.', sense: truth(NOWHERE), get: (s, w) => { const R = rob(s, w).art.linkPose(0).R; return atan2(R[3], R[0]); } },
  height: { ty: num(D.length), doc: 'True height of the middle of its first part.', sense: truth(NOWHERE), get: (s, w) => { const r = rob(s, w); return compose(r.art.linkPose(0), r.model.root.mid).p[2]; } },
  speed: { ty: num(D.speed), doc: 'True speed over the ground.', sense: truth(NOWHERE), get: (s, w) => { const r = rob(s, w), v = r.art.pointVel(0, compose(r.art.linkPose(0), r.model.root.mid).p); return Math.sqrt(v[0] * v[0] + v[1] * v[1]); } },
  tilt: { ty: num(D.angle), doc: 'True tilt away from upright.', sense: truth('reading tilt needs an Imu'), get: (s, w) => acos(rob(s, w).art.linkPose(0).R[8]) },
  tipped: { ty: BOOL, doc: 'Whether it has fallen: tilted by more than 45deg.', sense: truth('reading tilt needs an Imu'), get: (s, w) => rob(s, w).art.linkPose(0).R[8] < 0.7071067811865476 },
  collided: { ty: BOOL, doc: 'Whether it touches something fixed other than the floor, or another robot, right now.', sense: truth(NOWHERE), get: (s, w) => { const id = rob(s, w).id, robots = new Set([...s.robots.values()].map((r) => r.id)); return s.world.contacts.some((c) => { const o = c.a.art === id ? c.b : c.b.art === id ? c.a : null; return !!o && c.fn > 1e-6 && o !== s.world.floor && (o.art < 0 || robots.has(o.art)); }); } },
  odometry: { ty: vec(D.length), doc: 'Where it thinks it is, from its encoders and gyro.', sense: odo, get: (s, w) => { const b = rob(s, w).belief; return [b.x, b.y, 0]; } },
  odometry_heading: { ty: num(D.angle), doc: 'Which way it thinks it faces.', sense: odo, get: (s, w) => wrapAngle(rob(s, w).belief.th) },
  travelled: { ty: num(D.length), doc: 'Distance driven according to the encoders.', sense: odo, get: (s, w) => rob(s, w).belief.dist },
  battery: { ty: num(D.none), doc: 'Charge left in the battery, 0% to 100%.', sense: SENSED, get: (s, w) => Math.min(1, ...[...rob(s, w).supplies.values()].filter((x) => x.el.kind === 'Battery').map((x) => x.charge)) },
  voltage: { ty: num(D.voltage), doc: 'Voltage of the main supply.', sense: SENSED, get: (s, w) => [...rob(s, w).supplies.values()][0]?.volts ?? 0 },
  current: { ty: num(D.current), doc: 'Current drawn from the main supply.', sense: SENSED, get: (s, w) => [...rob(s, w).supplies.values()][0]?.amps ?? 0 },
  overloaded: { ty: BOOL, doc: 'Whether a supply is asked for more current than it is rated for.', sense: SENSED, get: (s, w) => [...rob(s, w).supplies.values()].some((x) => x.overload) },
  mass: { ty: num(D.mass), doc: 'Total mass.', sense: CONST, get: (s, w) => w.robot!.model.mass },
};
const partPose = (s: Sim, w: Who) => { const e = act(s, w); return e.tip ? compose(rob(s, w).art.linkPose(e.tip.link), e.tip.pose) : s.worldPose(rob(s, w), e); };
const PART_FIELDS: Record<string, FieldSpec> = {
  position: { ty: vec(D.length), doc: 'True position of the part (for a gripper: the point between the fingertips).', sense: truth(NOWHERE), get: (s, w) => partPose(s, w).p },
  height: { ty: num(D.length), doc: 'True height.', sense: truth(NOWHERE), get: (s, w) => partPose(s, w).p[2] },
};
const load = (s: Sim, w: Who) => { const e = act(s, w); return Math.abs(s.shaft(rob(s, w), e)) / s.strength(e); };
const JOINT = (what: 'angle' | 'travel'): Record<string, FieldSpec> => ({
  [what]: { ty: num(what === 'angle' ? D.angle : D.length), doc: what === 'angle' ? 'Present angle. Assign to it to command a new one.' : 'Present position along its track. Assign to it to command a new one.', sense: feedback, get: (s, w) => { const r = rob(s, w); return r.art.q[r.dof(act(s, w))]; } },
  target: { ty: num(what === 'angle' ? D.angle : D.length), doc: 'Where it was last told to go.', sense: SENSED, get: (s, w) => { const r = rob(s, w); return r.art.drives[r.dof(act(s, w))].target; } },
  speed: { ty: num(what === 'angle' ? D.spin : D.speed), doc: 'Present speed.', sense: feedback, get: (s, w) => { const r = rob(s, w); return r.art.v[r.dof(act(s, w))]; } },
  [what === 'angle' ? 'torque' : 'push']: { ty: num(what === 'angle' ? D.torque : D.force), doc: 'What the motor delivers right now.', sense: feedback, get: (s, w) => s.shaft(rob(s, w), act(s, w)) },
  load: { ty: num(D.none), doc: 'Effort as a share of what stalls it.', sense: feedback, get: load },
  current: { ty: num(D.current), doc: 'Current it draws.', sense: feedback, get: (s, w) => s.amps(rob(s, w), act(s, w)) },
});
const reading = (key: string, ty: Ty, doc: string, map: (v: any) => Val = (v) => v): FieldSpec => ({ ty, doc, sense: SENSED, get: (s, w) => map(rob(s, w).sensors.get(w.el!.name)!.data[key] ?? 0) });
const scanMin = (from: number, to: number) => (scan: number[]) => { const N = scan.length; let m = Infinity; for (let i = 0; i < N; i++) { const a = wrapAngle((i * 6.283185307179586) / N - (from + to) / 2); if (Math.abs(a) <= (to - from) / 2 + 1e-9) m = Math.min(m, scan[i]); } return m; };
const DEG = 0.017453292519943295;

export const EL_FIELDS: Record<string, Record<string, FieldSpec>> = {
  Servo: { ...PART_FIELDS, ...JOINT('angle') },
  Slider: { ...PART_FIELDS, ...JOINT('travel') },
  Motor: {
    ...PART_FIELDS,
    speed: { ty: num(D.spin), doc: 'Present turning speed. Assign to it to command a new one.', sense: encoder, get: (s, w) => { const r = rob(s, w); return r.art.v[r.dof(act(s, w))]; } },
    turned: { ty: num(D.angle), doc: 'Total angle turned since the start.', sense: encoder, get: (s, w) => { const r = rob(s, w); return r.art.q[r.dof(act(s, w))]; } },
    torque: { ty: num(D.torque), doc: 'Torque it delivers.', sense: truth('no torque sensor'), get: (s, w) => s.shaft(rob(s, w), act(s, w)) },
    load: { ty: num(D.none), doc: 'Effort as a share of what stalls it.', sense: truth('no torque sensor'), get: load },
    current: { ty: num(D.current), doc: 'Current it draws.', sense: truth('no current sensor'), get: (s, w) => s.amps(rob(s, w), act(s, w)) },
  },
  Gripper: {
    ...PART_FIELDS,
    width: { ty: num(D.length), doc: 'Gap between the fingers. Assign to it to command a new one.', sense: SENSED, get: (s, w) => { const r = rob(s, w), f = act(s, w).fingers!; return r.art.q[r.art.dof[f[0]]] + r.art.q[r.art.dof[f[1]]]; } },
    holding: { ty: BOOL, doc: 'Whether the fingers were told to close and got stuck on something.', sense: SENSED, get: (s, w) => { const r = rob(s, w), e = act(s, w), [a, b] = e.fingers!.map((f) => r.art.dof[f]); return !!r.gripClosed.get(e.name) && r.art.q[a] + r.art.q[b] > r.art.drives[a].target * 2 + 0.002 && Math.abs(r.art.v[a]) + Math.abs(r.art.v[b]) < 0.004; } },
    push: { ty: num(D.force), doc: 'Squeezing force of one finger.', sense: SENSED, get: (s, w) => Math.abs(s.shaft(rob(s, w), act(s, w))) },
  },
  Lidar: {
    ...PART_FIELDS,
    nearest: reading('scan', num(D.length), 'Shortest distance all around.', (v: number[]) => v.reduce((a, b) => Math.min(a, b), Infinity)),
    nearest_direction: reading('scan', num(D.angle), 'Direction of the nearest thing. 0 is straight ahead, positive is left.', (v: number[]) => { let b = 0; v.forEach((x, i) => { if (x < v[b]) b = i; }); return wrapAngle((b * 6.283185307179586) / v.length); }),
    front: reading('scan', num(D.length), 'Shortest distance within 25deg of straight ahead.', scanMin(-25 * DEG, 25 * DEG)),
    left: reading('scan', num(D.length), 'Shortest distance on the left (65deg to 115deg).', scanMin(65 * DEG, 115 * DEG)),
    right: reading('scan', num(D.length), 'Shortest distance on the right.', scanMin(-115 * DEG, -65 * DEG)),
    back: reading('scan', num(D.length), 'Shortest distance behind.', scanMin(155 * DEG, 205 * DEG)),
  },
  Distance: { ...PART_FIELDS, distance: reading('distance', num(D.length), 'Distance to whatever is straight ahead.') },
  Imu: {
    ...PART_FIELDS,
    tilt: reading('tilt', num(D.angle), 'Angle away from upright.'), pitch: reading('pitch', num(D.angle), 'Leaning forward is positive.'), roll: reading('roll', num(D.angle), 'Leaning right is positive.'),
    pitch_rate: reading('pitch_rate', num(D.spin), 'How fast it pitches.'), roll_rate: reading('roll_rate', num(D.spin), 'How fast it rolls.'), yaw_rate: reading('yaw_rate', num(D.spin), 'How fast it turns.'),
  },
  Camera: { ...PART_FIELDS },
};
export const EL_METHODS: Record<string, Record<string, MethodSpec>> = {
  Camera: {
    sees: { sig: 'sees(thing)', doc: 'Whether the thing is in view and not hidden.', ty: BOOL, params: ['entity'], sense: SENSED, call: (s, w, [o]) => (o as EntityVal).path in (rob(s, w).sensors.get(w.el!.name)!.data.seen ?? {}) },
    find: { sig: 'find(thing)', doc: 'Measured position of the thing, from where it was last seen.', ty: vec(D.length), params: ['entity'], sense: SENSED, call: (s, w, [o]) => { const r = rob(s, w), p = r.sensors.get(w.el!.name)!.data.last?.[(o as EntityVal).path] as V3 | undefined; if (!p) throw new RoboError('R401', `${w.robot!.name}.${w.el!.name} has not seen ${(o as EntityVal).path}, so it cannot say where it is.`, undefined, 'Check that the thing is inside the view cone and not hidden, or ask `sees(...)` first.'); const T = s.believedPose(r, w.el!.name); return add(T.p, mv(T.R, p)); } },
  },
  Lidar: { at: { sig: 'at(direction)', doc: 'Distance in one direction. 0 is straight ahead, positive is left.', ty: num(D.length), params: [D.angle], sense: SENSED, call: (s, w, [a]) => { const v = rob(s, w).sensors.get(w.el!.name)!.data.scan as number[], N = v.length; return v[((Math.floor(((a as number) / 6.283185307179586) * N + 0.5) % N) + N) % N]; } } },
};
export const OBJECT_FIELDS: Record<string, FieldSpec> = {
  position: { ty: vec(D.length), doc: 'True position of its middle.', sense: truth(NOWHERE), get: (s, w) => s.objectPose(s.objects.get(w.obj!.name)!).p },
  height: { ty: num(D.length), doc: 'True height of its middle.', sense: truth(NOWHERE), get: (s, w) => s.objectPose(s.objects.get(w.obj!.name)!).p[2] },
  speed: { ty: num(D.speed), doc: 'True speed.', sense: truth(NOWHERE), get: (s, w) => { const o = s.objects.get(w.obj!.name)!; return o.art ? norm([o.art.v[0], o.art.v[1], o.art.v[2]]) : 0; } },
  tilt: { ty: num(D.angle), doc: 'True tilt away from upright.', sense: truth(NOWHERE), get: (s, w) => acos(clamp(s.objectPose(s.objects.get(w.obj!.name)!).R[8], -1, 1)) },
};

export function propTy(t: PropType): Ty | undefined {
  if (t === 'number') return num(D.none);
  if (t === 'bool') return BOOL;
  if (t === 'text' || t === 'color' || t === 'material' || t === 'supply') return TEXT;
  if (t === 'direction') return vec(D.none);
  if (t === 'size') return vec(D.length);
  if (t === 'place') return undefined;
  if (t.startsWith('vec:')) return vec(D[t.slice(4) as DimName]);
  if (t.startsWith('range:')) return undefined;
  return num(D[t as DimName]);
}
/** Declared numbers may be read as constants: the programmer wrote them, so the robot may know them. */
function declared(spec: Record<string, PropSpec>, props: Record<string, { v: Val }>, name: string): { ty: Ty; v: Val } | undefined {
  const s = spec[name], p = props[name];
  if (!s || !p) return undefined;
  const ty = propTy(s.type);
  return ty && { ty, v: p.v };
}

/** Everything that behaviours, claims and panels can name in a scene. */
export function sceneNames(scene: SceneModel): Map<string, Who> {
  const m = new Map<string, Who>();
  for (const r of scene.robots) m.set(r.name, { scene, robot: r });
  for (const o of scene.objects) m.set(o.name, { scene, obj: o });
  return m;
}
export const pathOf = (w: Who) => (w.obj ? w.obj.name : w.el ? `${w.robot!.name}.${w.el.name}` : w.robot!.name);
const fieldsOf = (w: Who) => (w.obj ? OBJECT_FIELDS : w.el ? (EL_FIELDS[w.el.kind] ?? PART_FIELDS) : ROBOT_FIELDS);
const specOf = (w: Who): [Record<string, PropSpec>, Record<string, { v: Val }>] => (w.obj ? [w.obj.spec, w.obj.props] : w.el ? [w.el.spec, w.el.props] : [{}, {}]);
export const entityWho = new WeakMap<Entity, Who>();

export function entity(w: Who): Entity {
  const F = fieldsOf(w), M = w.el ? (EL_METHODS[w.el.kind] ?? {}) : {}, [spec, props] = specOf(w);
  const e: Entity = {
    kind: w.obj ? 'object' : w.el ? 'part' : 'robot', path: pathOf(w),
    field(n) {
      if (Object.prototype.hasOwnProperty.call(F, n)) { const f = F[n]; return { ty: f.ty, ...(typeof f.sense === 'function' ? f.sense(w) : f.sense) }; }
      if (w.robot && !w.el) { const el = w.robot.model.els.get(n); if (el) return { ty: { k: 'ref', ref: entity({ ...w, el }) }, sense: 'const' }; }
      const d = declared(spec, props, n); return d && { ty: d.ty, sense: 'const' };
    },
    method(n) { const m = Object.prototype.hasOwnProperty.call(M, n) ? M[n] : undefined; return m && { ty: m.ty, params: m.params, ...m.sense }; },
    names: () => [...Object.keys(F), ...Object.keys(M), ...(w.robot && !w.el ? w.robot.model.els.keys() : []), ...Object.keys(spec).filter((k) => props[k] && propTy(spec[k].type))],
  };
  entityWho.set(e, w);
  return e;
}
export function entityVal(s: Sim, w: Who): EntityVal & { who: Who } {
  const F = fieldsOf(w), [spec, props] = specOf(w);
  return {
    entity: true, path: pathOf(w), who: w,
    get(n) {
      if (Object.prototype.hasOwnProperty.call(F, n)) return F[n].get(s, w);
      if (w.robot && !w.el) { const el = w.robot.model.els.get(n); if (el) return entityVal(s, { ...w, el }); }
      return declared(spec, props, n)!.v;
    },
    call: (n, a) => EL_METHODS[w.el!.kind][n].call(s, w, a),
  };
}
export { cos };
