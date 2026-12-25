/** A running scene: physics, motor controllers, power, sensors and what the robot believes. */
import type { ElementNode } from '../lang/ast';
import type { El, ObjectModel, RobotModel, SceneModel } from '../model/build';
import { isConsumer, isSupply, ratedVolts, supplyVolts } from '../model/power';
import { acos, atan2, clamp, cos, Rng, sin, wrapAngle } from '../engine/dmath';
import { add, compose, dot, inverse, mm, mv, norm, pose, rpy, scale, sub, unit, type Pose, type V3 } from '../engine/m3';
import { solidInertia } from '../engine/shapes';
import { World, type Articulation, type Collider } from '../engine/world';
import { Kin } from './ik';

export const TICK_STEPS = 5;
interface SupplyRt { el: El; from?: SupplyRt; charge: number; volts: number; amps: number; overload: boolean }
export interface WheelRt { el: El; motor: El; dof: number; radius: number; y: number }
interface SensorRt { el: El; rng: Rng; next: number; data: Record<string, any> }
export interface LogEntry { t: number; kind: 'say' | 'warn' | 'fail' | 'info'; text: string; span?: { start: number; end: number; line: number } }

export class RobotRt {
  art: Articulation; id = 0;
  kin: Kin; // nominal kinematics
  supplies = new Map<string, SupplyRt>();
  wheels: WheelRt[] = [];
  track = 0;
  sensors = new Map<string, SensorRt>();
  /** Where the robot thinks it is: from encoders and gyro, starting at its declared place. */
  belief = { x: 0, y: 0, z: 0, th: 0, dist: 0 };
  hasOdometry: boolean;
  cmd: { steer?: { v: number; w: number } } = {};
  gripClosed = new Map<string, boolean>();
  private lastWheel: number[] = [];
  constructor(public name: string, public model: RobotModel, public nominal: RobotModel, art: Articulation, nomAt: V3, nomHeading: number, seed: number) {
    this.art = art; this.kin = new Kin(nominal);
    for (const e of model.order.filter(isSupply)) this.supplies.set(e.name, { el: e, charge: e.kind === 'Battery' ? (e.props.charge.v as number) : 1, volts: 0, amps: 0, overload: false });
    for (const s of this.supplies.values()) if (s.el.supply) s.from = this.supplies.get(s.el.supply);
    this.belief = { x: nomAt[0], y: nomAt[1], z: nomAt[2] + nominal.drop, th: nomHeading, dist: 0 };
    this.kin.set(this.kin.home());
    for (const w of nominal.order.filter((e) => e.kind === 'Wheel' && e.parent!.kind === 'Motor')) {
      const c = this.kin.frame({ link: w.link, pose: w.mid });
      this.wheels.push({ el: w, motor: model.els.get(w.parent!.name)!, dof: art.dof[model.els.get(w.name)!.link], radius: (w.props.diameter.v as number) / 2, y: c.p[1] });
    }
    const L = this.wheels.filter((w) => w.y > 0), R = this.wheels.filter((w) => w.y < 0), avg = (a: WheelRt[]) => a.reduce((s, w) => s + w.y, 0) / (a.length || 1);
    this.track = L.length && R.length ? avg(L) - avg(R) : 0;
    this.hasOdometry = this.track > 0 && this.wheels.every((w) => w.motor.props.encoder.v);
    this.lastWheel = this.wheels.map(() => 0);
    let h = seed >>> 0; for (const c of name) h = Math.imul(h ^ c.charCodeAt(0), 16777619) >>> 0;
    for (const e of model.order.filter((x) => ['Camera', 'Lidar', 'Distance', 'Imu'].includes(x.kind))) { let g = h; for (const c of e.name) g = Math.imul(g ^ c.charCodeAt(0), 16777619) >>> 0; this.sensors.set(e.name, { el: e, rng: new Rng(g), next: 0, data: {} }); }
  }
  dof(e: El) { return this.art.dof[e.joint]; }
  el(name: string) { return this.model.els.get(name)!; }
  gyro() { return [...this.sensors.values()].find((s) => s.el.kind === 'Imu'); }
  updateBelief(dt: number) {
    if (!this.hasOdometry) return;
    let l = 0, r = 0, nl = 0, nr = 0;
    this.wheels.forEach((w, i) => { const q = this.art.q[w.dof], d = (q - this.lastWheel[i]) * w.radius; this.lastWheel[i] = q; if (w.y > 0) { l += d; nl++; } else { r += d; nr++; } });
    l /= nl; r /= nr;
    const g = this.gyro(), d = (l + r) / 2, dth = g ? (g.data.yaw_rate ?? 0) * dt : (r - l) / this.track;
    const b = this.belief, th = b.th + dth / 2;
    b.x += d * cos(th); b.y += d * sin(th); b.th += dth; b.dist += d;
  }
  volts(e: El) { const s = e.supply ? this.supplies.get(e.supply) : undefined; return s ? s.volts : 0; }
}
export interface ObjectRt { name: string; model: ObjectModel; art: Articulation | null; id: number; collider: Collider | null }

export class Sim {
  world: World;
  robots = new Map<string, RobotRt>();
  objects = new Map<string, ObjectRt>();
  log: LogEntry[] = [];
  rng: Rng;
  noise: number;
  tickDt: number;
  /** The scene as declared; behaviours only ever see this one. */
  constructor(public nominal: SceneModel, public actual: SceneModel, public seed = 1, /** Physics steps per declared step. The robot still thinks at the same rate. */ private fine = 1) {
    const g = actual.props.gravity.v as number, dt = actual.props.step.v as number;
    this.rng = new Rng(seed); this.noise = actual.props.noise.v as number; this.tickDt = dt * TICK_STEPS;
    this.world = new World({ gravity: [0, 0, -g], dt: dt / fine, floor: { friction: actual.floor.friction } });
    for (const o of actual.objects) {
      const rt: ObjectRt = { name: o.name, model: o, art: null, id: -1, collider: null };
      this.objects.set(o.name, rt);
      if (!o.shape) continue;
      const col = { shape: o.shape, pose: o.pose, friction: o.friction, bounce: o.bounce, tag: o.name };
      if (o.mass > 0) {
        rt.id = this.world.arts.length;
        rt.art = this.world.add({ name: o.name, fixed: false, pose: o.pose, links: [{ name: o.name, parent: -1, mass: o.mass, com: [0, 0, 0], inertia: solidInertia(o.shape, o.mass), colliders: [{ ...col, pose: pose() }] }] });
      } else rt.collider = this.world.addStatic(col);
    }
    for (const r of actual.robots) {
      const nom = nominal.robots.find((x) => x.name === r.name)!;
      const id = this.world.arts.length;
      const art = this.world.add({ ...r.model.def, name: r.name, pose: { p: [r.at[0], r.at[1], r.at[2] + r.model.drop], R: rpy(0, 0, r.heading) } });
      const rt = new RobotRt(r.name, r.model, nom.model, art, nom.at, nom.heading, seed);
      rt.id = id; this.robots.set(r.name, rt);
      for (const e of r.model.order) {
        if (e.kind === 'Servo' || e.kind === 'Slider') { const k = rt.dof(e), d = art.drives[k]; d.mode = 'position'; d.target = e.props.home.v as number; }
        if (e.kind === 'Gripper') { const closed = e.props.starts.v === 'closed'; rt.gripClosed.set(e.name, closed); for (const f of e.fingers!) { const d = art.drives[art.dof[f]]; d.mode = 'position'; d.target = closed ? 0 : (e.props.opening.v as number) / 2; } }
      }
    }
    this.power(0); this.applyDrives(); this.sense();
  }
  get time() { return this.world.time; }

  // ---- power and motors -------------------------------------------------
  shaft(rt: RobotRt, e: El): number { // torque (or force) at the output, without gear friction
    const A = rt.art;
    if (e.kind === 'Gripper') { const k = A.dof[e.fingers![0]]; return A.driveImpulse[k] / this.world.dt - A.D[k] * A.v[k]; }
    const k = rt.dof(e); return A.driveImpulse[k] / this.world.dt - A.D[k] * A.v[k];
  }
  strength(e: El) { return e.kind === 'Slider' || e.kind === 'Gripper' ? (e.props.force.v as number) : (e.props.stall.v as number); }
  amps(rt: RobotRt, e: El): number {
    const v = Math.max(rt.volts(e), 0.1);
    if (e.kind === 'Board') return (e.props.draw.v as number) / v;
    const st = e.props.stall_current.v as number, idle = (e.props.idle_current?.v as number) ?? 0.02;
    return idle + (st - idle) * clamp(Math.abs(this.shaft(rt, e)) / this.strength(e), 0, 1.2);
  }
  private power(dt: number) {
    for (const rt of this.robots.values()) {
      for (const s of rt.supplies.values()) s.amps = 0;
      if (dt > 0) for (const e of rt.model.order) if (isConsumer(e) && e.supply) rt.supplies.get(e.supply)!.amps += this.amps(rt, e);
      const regs = [...rt.supplies.values()].filter((s) => s.el.kind === 'Regulator'), src = [...rt.supplies.values()].filter((s) => s.el.kind !== 'Regulator');
      for (const s of regs) if (s.from) s.from.amps += (s.amps * supplyVolts(s.el)) / ((s.el.props.efficiency.v as number) * Math.max(1, s.from.volts || supplyVolts(s.from.el)));
      for (const s of src) {
        const nom = supplyVolts(s.el), max = s.el.props.max_current.v as number;
        let v = nom;
        if (s.el.kind === 'Battery') {
          s.charge = Math.max(0, s.charge - (s.amps * dt) / (s.el.props.capacity.v as number));
          v = s.charge > 0 ? nom * (0.89 + 0.245 * s.charge) - s.amps * (s.el.props.resistance.v as number) : 0;
        }
        s.overload = s.amps > max; if (s.overload) v *= max / s.amps;
        s.volts = Math.max(0, v);
      }
      for (const s of regs) { const vi = s.from?.volts ?? 0, max = s.el.props.max_current.v as number; s.overload = s.amps > max; s.volts = Math.min(supplyVolts(s.el), vi) * (s.overload ? max / s.amps : 1); }
    }
  }
  /** How much of the rated drive a motor can get at the present voltage. */
  private ratio(rt: RobotRt, e: El) { const r = ratedVolts(e); return r > 0 ? clamp(rt.volts(e) / r, 0, 1.25) : 0; }
  private applyDrives() {
    for (const rt of this.robots.values()) for (const e of rt.model.order) {
      const A = rt.art;
      if (e.kind === 'Servo' || e.kind === 'Slider') {
        const d = A.drives[rt.dof(e)], st = this.strength(e);
        d.limit = st * this.ratio(rt, e); d.stiffness = st / (e.props.droop.v as number); d.damping = d.stiffness * 0.02;
      } else if (e.kind === 'Gripper') for (const f of e.fingers!) { const d = A.drives[A.dof[f]], st = this.strength(e); d.limit = st * this.ratio(rt, e); d.stiffness = st / 0.001; d.damping = d.stiffness * 0.005; }
      else if (e.kind === 'Motor') {
        const d = A.drives[rt.dof(e)], st = this.strength(e), w0 = e.props.speed.v as number, u = this.ratio(rt, e);
        if (d.mode !== 'velocity') { d.limit = 0; continue; }
        if (e.props.encoder.v) { d.limit = st * u; d.targetVel = d.target; d.damping = st / (0.02 * w0); }
        else { const duty = clamp(d.target / w0, -u, u); d.limit = st * Math.abs(duty); d.targetVel = duty < 0 ? -1e4 : 1e4; d.damping = st / (0.02 * w0); }
      }
    }
  }
  setAngle(rt: RobotRt, e: El, q: number, vel = 0) { const j = rt.model.def.links[e.joint].joint!, d = rt.art.drives[rt.dof(e)]; d.mode = 'position'; d.target = clamp(q, j.lo, j.hi); d.targetVel = vel; }
  setSpin(rt: RobotRt, e: El, w: number) { const d = rt.art.drives[rt.dof(e)]; d.mode = 'velocity'; const m = e.props.speed.v as number; d.target = clamp(w, -m, m); }
  setWidth(rt: RobotRt, e: El, w: number) { rt.gripClosed.set(e.name, w < (e.props.opening.v as number) * 0.999); for (const f of e.fingers!) rt.art.drives[rt.art.dof[f]].target = clamp(w / 2, 0, (e.props.opening.v as number) / 2); }
  steer(rt: RobotRt, v: number, w: number) { for (const x of rt.wheels) this.setSpin(rt, x.motor, (v - w * x.y) / x.radius); rt.cmd.steer = { v, w }; }
  target(rt: RobotRt): number[] { const A = rt.art, out = Array.from(A.q.slice(A.base)); for (const e of rt.model.order) if (e.kind === 'Servo' || e.kind === 'Slider') out[rt.dof(e) - A.base] = A.drives[rt.dof(e)].target; return out; }

  // ---- one control tick ---------------------------------------------------
  tick() {
    this.applyDrives();
    const wind = this.actual.props.wind.v as V3, windy = wind.some((x) => x !== 0);
    // A motor that follows a path is told where to be and how fast. Between two ticks its target moves on at that speed.
    const moving = this.world.arts.flatMap((A) => A.drives.filter((d) => d.mode === 'position' && d.targetVel !== 0).map((d) => ({ d, from: d.target })));
    for (let i = 0; i < TICK_STEPS * this.fine; i++) { if (windy) this.blow(wind); for (const m of moving) m.d.target = m.from + m.d.targetVel * (i + 1) * this.world.dt; this.world.step(); }
    for (const m of moving) m.d.target = m.from;
    this.power(this.tickDt);
    this.sense();
    for (const r of this.robots.values()) r.updateBelief(this.tickDt);
  }
  private blow(w: V3) {
    for (const A of this.world.arts) A.ext.fill(0);
    for (const c of this.world.colliders) if (c.art >= 0) {
      const A = this.world.arts[c.art], rel = sub(w, A.pointVel(c.link, c.p)), s = norm(rel), area = 3.141592653589793 * c.r * c.r * 0.6;
      const f = scale(rel, 0.5 * 1.2 * 1.1 * area * s), o = 6 * c.link, p = c.p;
      A.ext[o] += p[1] * f[2] - p[2] * f[1]; A.ext[o + 1] += p[2] * f[0] - p[0] * f[2]; A.ext[o + 2] += p[0] * f[1] - p[1] * f[0];
      A.ext[o + 3] += f[0]; A.ext[o + 4] += f[1]; A.ext[o + 5] += f[2];
    }
  }

  // ---- sensors -------------------------------------------------------------
  worldPose(rt: RobotRt, e: El): Pose { return compose(rt.art.linkPose(e.link), e.mid); }
  /** Where the robot believes one of its parts is, from nominal sizes, commanded or measured angles and odometry. */
  believedPose(rt: RobotRt, name: string): Pose {
    const e = rt.nominal.els.get(name)!, q = this.target(rt), A = rt.art;
    for (const x of rt.model.order) if ((x.kind === 'Servo' || x.kind === 'Slider') && x.props.feedback.v) q[rt.dof(x) - A.base] = A.q[rt.dof(x)];
    rt.kin.set(q);
    return compose(this.believedBase(rt), rt.kin.frame({ link: e.link, pose: e.mid }));
  }
  believedBase(rt: RobotRt): Pose { const b = rt.belief; return { p: [b.x, b.y, b.z], R: rpy(0, 0, b.th) }; }
  private sense() {
    for (const rt of this.robots.values()) for (const s of rt.sensors.values()) {
      if (this.world.time + 1e-9 < s.next) continue;
      const e = s.el, n = (sd: number) => (this.noise > 0 ? sd * this.noise * s.rng.normal() : 0);
      s.next += 1 / (e.props.rate.v as number);
      const T = this.worldPose(rt, e), fwd: V3 = [T.R[2], T.R[5], T.R[8]], reach = e.props.reach?.v as number;
      if (e.kind === 'Distance') {
        const o = add(T.p, scale(fwd, e.half[2] + 0.001));
        const half = (e.props.cone.v as number) / 2; let near = this.world.ray(o, fwd, reach, rt.id).dist;
        for (let i = 0; i < 8; i++) for (const f of [0.5, 1]) { const a = (i * 6.283185307179586) / 8, k = half * f, d = mv(T.R, [sin(k) * cos(a), sin(k) * sin(a), cos(k)]), h = this.world.ray(o, d, reach, rt.id); if (h.hit !== this.world.floor) near = Math.min(near, h.dist); }
        s.data.distance = clamp(near + n(e.props.noise.v as number), 0, reach);
      } else if (e.kind === 'Lidar') {
        const N = Math.max(4, Math.floor(e.props.rays.v as number)), out: number[] = [];
        for (let i = 0; i < N; i++) { const a = (i * 6.283185307179586) / N, d = mv(T.R, [cos(a), sin(a), 0]), h = this.world.ray(T.p, d, reach, rt.id).dist; out.push(h >= reach ? reach : clamp(h + n(e.props.noise.v as number), 0, reach)); }
        s.data.scan = out;
      } else if (e.kind === 'Imu') {
        const L = rt.art.linkPose(e.link).R, V = rt.art.V, o = 6 * e.link, w: V3 = [V[o], V[o + 1], V[o + 2]];
        // the sensor reports in body axes of the part it is mounted on
        const wb: V3 = [L[0] * w[0] + L[3] * w[1] + L[6] * w[2], L[1] * w[0] + L[4] * w[1] + L[7] * w[2], L[2] * w[0] + L[5] * w[1] + L[8] * w[2]], sd = e.props.noise.v as number;
        s.data.pitch = atan2(-L[6], Math.sqrt(L[7] * L[7] + L[8] * L[8])) + n(sd); s.data.roll = atan2(L[7], L[8]) + n(sd); s.data.tilt = acos(L[8]) + n(sd);
        s.data.roll_rate = wb[0] + n(sd); s.data.pitch_rate = wb[1] + n(sd); s.data.yaw_rate = wb[2] + n(sd * 0.5);
      } else if (e.kind === 'Camera') {
        s.data.seen = {};
        const o = add(T.p, scale(fwd, e.half[2] + 0.001)), half = (e.props.view.v as number) / 2, inv = inverse(T);
        const things: [string, V3, number, Collider | null][] = [...this.objects.values()].map((x) => [x.name, this.objectPose(x).p, x.id, x.collider]);
        for (const [name, p, id, col] of things) {
          const d = sub(p, o), r = norm(d);
          if (r > reach || r < 1e-6 || dot(d, fwd) / r < cos(half)) continue;
          const h = this.world.ray(o, scale(d, 1 / r), r, rt.id);
          if (h.hit && !(id >= 0 ? h.hit.art === id : h.hit === col)) continue;
          const sd = e.props.noise.v as number;
          s.data.seen[name] = add(add(inv.p, mv(inv.R, p)), [n(sd), n(sd), n(sd)]);
        }
        s.data.last = { ...(s.data.last ?? {}), ...s.data.seen };
      }
    }
  }
  objectPose(o: ObjectRt): Pose { return o.art ? { p: o.art.root.p, R: o.art.linkPose(0).R } : o.model.pose; }

  touching(a: number | Collider, b: number | Collider): boolean {
    const is = (c: Collider, x: number | Collider) => (typeof x === 'number' ? c.art === x : c === x);
    return this.world.contacts.some((c) => c.fn > 1e-6 && ((is(c.a, a) && is(c.b, b)) || (is(c.a, b) && is(c.b, a))));
  }
  /** Both fingers press on the object. */
  holds(rt: RobotRt, e: El, obj: ObjectRt): boolean {
    if (obj.id < 0) return false;
    return e.fingers!.every((f) => this.world.contacts.some((c) => c.fn > 0.01 && ((c.a.art === rt.id && c.a.link === f && c.b.art === obj.id) || (c.b.art === rt.id && c.b.link === f && c.a.art === obj.id))));
  }
  say(kind: LogEntry['kind'], text: string, span?: LogEntry['span']) { if (this.log.length < 2000) this.log.push({ t: this.time, kind, text, span }); }
}
export type { ElementNode };
export { wrapAngle, unit, mm };
