/** Runs behaviours. Each one is a coroutine that gives control back once per control tick. */
import type { BehaviorDecl, Expr, Stmt } from '../lang/ast';
import { RoboError, type Span } from '../lang/diagnostics';
import { evaluate, type Env, type EntityVal, type Val } from '../lang/eval';
import { D, show } from '../lang/units';
import { atan2, clamp, wrapAngle } from '../engine/dmath';
import { add, inverse, mtv, norm, scale, sub, unit, apply, type V3 } from '../engine/m3';
import type { El } from '../model/build';
import { entityVal, sceneNames, type Who } from './entities';
import { solveIk } from './ik';
import type { RobotRt, Sim } from './sim';

export type Task = Generator<void, void, void>;
type Flow = 'break' | 'return' | undefined;
type Vars = Map<string, Val>;
export interface Library { behaviors: Map<string, BehaviorDecl>; lets: Map<string, Val>; fns: Map<string, { params: { name: string }[]; body: Expr }> }

const minJerk = (u: number) => u * u * u * (10 + u * (-15 + 6 * u));

export class Interp {
  private world: Map<string, EntityVal>;
  /** The statement each running task is at, for highlighting in the Studio. */
  current = new Set<Stmt>();
  constructor(public sim: Sim, private lib: Library) {
    this.world = new Map([...sceneNames(sim.nominal)].map(([n, w]) => [n, entityVal(sim, w)]));
  }
  env(vars: Vars[]): Env {
    const sim = this.sim;
    const objOf = (v: EntityVal) => { const w = (v as any).who as Who; return w.obj ? sim.objects.get(w.obj.name) : undefined; };
    const side = (v: EntityVal) => { const o = objOf(v); if (o) return o.id >= 0 ? o.id : o.collider!; const w = (v as any).who as Who; return sim.robots.get(w.robot!.name)!.id; };
    return {
      get: (n) => { for (let i = vars.length - 1; i >= 0; i--) if (vars[i].has(n)) return vars[i].get(n); return this.world.get(n) ?? this.lib.lets.get(n) ?? (n === 'time' ? sim.time : undefined); },
      fn: (n) => this.lib.fns.get(n),
      random: () => sim.rng.next(),
      touching: (a, b) => sim.touching(side(a), side(b)),
      holds: (a, b) => { const w = (a as any).who as Who, o = objOf(b); if (!w.el || w.el.kind !== 'Gripper' || !o) return false; const r = sim.robots.get(w.robot!.name)!; return sim.holds(r, r.el(w.el.name), o); },
    };
  }
  value(e: Expr, vars: Vars[] = []): Val { return evaluate(e, this.env(vars)); }

  *run(name: string, args: Val[], named: Record<string, Val> = {}, depth = 0): Task {
    const b = this.lib.behaviors.get(name)!;
    if (depth > 40) throw new RoboError('R401', `${name} keeps starting itself.`, b.nameSpan);
    const vars: Vars = new Map();
    b.params.forEach((p, i) => { const v = i < args.length ? args[i] : named[p.name] ?? (p.def ? this.value(p.def) : undefined); if (v !== undefined) vars.set(p.name, v); });
    yield* this.block(b.body, [vars], depth);
  }
  private *block(body: Stmt[], vars: Vars[], depth: number): Generator<void, Flow, void> {
    const scope = [...vars, new Map<string, Val>()];
    for (const s of body) {
      this.current.add(s);
      try { const f = yield* this.stmt(s, scope, depth); if (f) return f; }
      catch (e) { if (e instanceof RoboError && e.span.start === 0 && e.span.end === 0) e.span = s.span; throw e; }
      finally { this.current.delete(s); }
    }
    return undefined;
  }
  private who(e: Expr, vars: Vars[]) { const v = this.value(e, vars) as EntityVal & { who: Who }; const w = v.who, rt = this.sim.robots.get(w.robot!.name)!; return { rt, el: w.el ? rt.el(w.el.name) : undefined, nom: w.el, path: v.path }; }
  private num(e: Expr, vars: Vars[]) { return this.value(e, vars) as number; }
  private *sleep(t: number): Task { const end = this.sim.time + t; while (this.sim.time < end - 1e-9) yield; }
  private pos(e: Expr, vars: Vars[]): V3 { const v = this.value(e, vars); return Array.isArray(v) ? v : ((v as EntityVal).get('position') as V3); }

  private *stmt(s: Stmt, vars: Vars[], depth: number): Generator<void, Flow, void> {
    const sim = this.sim, top = vars[vars.length - 1];
    switch (s.k) {
      case 'let': top.set(s.name, this.value(s.value, vars)); return;
      case 'assign': {
        const v = this.value(s.value, vars);
        if (s.target.k === 'name') { for (let i = vars.length - 1; i >= 0; i--) if (vars[i].has((s.target as any).name)) { vars[i].set((s.target as any).name, v); return; } return; }
        const t = s.target as Extract<Expr, { k: 'field' }>, { rt, el } = this.who(t.obj, vars);
        if (el!.kind === 'Servo' || el!.kind === 'Slider') sim.setAngle(rt, el!, v as number);
        else if (el!.kind === 'Motor') sim.setSpin(rt, el!, v as number);
        else sim.setWidth(rt, el!, v as number);
        return;
      }
      case 'say': sim.say('say', s.parts.map((p) => this.text(p, vars)).join(' '), s.span); return;
      case 'fail': throw new RoboError('R401', s.message ? String(this.value(s.message, vars)) : 'The behavior gave up.', s.span);
      case 'wait': {
        if (s.time) { yield* this.sleep(this.num(s.time, vars)); return; }
        const end = s.upTo ? sim.time + this.num(s.upTo, vars) : Infinity;
        while (!this.value(s.until!, vars)) { if (sim.time >= end - 1e-9) throw new RoboError('R401', `Waited ${show(this.num(s.upTo!, vars), D.time)}, but it never became true.`, s.span); yield; }
        return;
      }
      case 'if': return yield* this.block(this.value(s.cond, vars) ? s.then : s.else ?? [], vars, depth);
      case 'while': case 'repeat': case 'for': {
        const n = s.k === 'repeat' ? (s.times ? this.num(s.times, vars) : Infinity) : s.k === 'for' ? 0 : Infinity;
        const range = s.k === 'for' ? (this.value(s.range, vars) as { lo: number; hi: number }) : undefined;
        for (let i = 0; ; i++) {
          if (s.k === 'while' ? !this.value(s.cond, vars) : range ? range.lo + i > range.hi + 1e-9 : i >= n) return;
          const t0 = sim.time, sc: Vars[] = s.k === 'for' ? [...vars, new Map<string, Val>([[s.name, range!.lo + i]])] : vars;
          const f = yield* this.block(s.body, sc, depth);
          if (f === 'break') return; if (f) return f;
          if (sim.time === t0 && s.k !== 'for' && !(s.k === 'repeat' && s.times)) yield; // an empty endless loop must not freeze time
        }
      }
      case 'every': {
        const T = Math.max(this.num(s.period, vars), sim.tickDt); let next = sim.time;
        for (;;) { const f = yield* this.block(s.body, vars, depth); if (f === 'break') return; if (f) return f; next += T; if (next <= sim.time) next = sim.time + sim.tickDt; while (sim.time < next - 1e-9) yield; }
      }
      case 'together': {
        const run = s.branches.map((b) => this.block([b], vars, depth));
        let live = run.map((g) => ({ g, done: false }));
        for (;;) { for (const b of live) b.done = !!b.g.next().done; live = live.filter((b) => !b.done); if (!live.length) return; yield; }
      }
      case 'do': yield* this.run(s.name, s.args.map((a) => this.value(a, vars)), Object.fromEntries(s.named.map((a) => [a.name, this.value(a.value, vars)])), depth + 1); return;
      case 'break': case 'return': return s.k;
      case 'stop': {
        for (const rt of s.target ? [this.who(s.target, vars).rt] : sim.robots.values()) { sim.steer(rt, 0, 0); rt.cmd.steer = undefined; }
        return;
      }
      case 'open': case 'close': {
        const { rt, el } = this.who(s.target!, vars), open = el!.props.opening.v as number;
        sim.setWidth(rt, el!, s.k === 'open' ? open : 0);
        yield* this.sleep((open / 2 / (el!.props.speed.v as number)) * 1.1 + 0.15); return;
      }
      case 'steer': { const { rt } = this.who(s.target, vars); sim.steer(rt, this.num(s.speed, vars), s.turning ? this.num(s.turning, vars) : 0); return; }
      case 'turn': yield* this.turn(s, vars); return;
      case 'move': yield* this.move(s, vars); return;
      case 'drive': yield* this.drive(s, vars); return;
    }
  }
  private text(e: Expr, vars: Vars[]): string {
    const v = this.value(e, vars), d = this.dims.get(e);
    if (typeof v === 'number') return show(v, d ?? D.none);
    if (typeof v === 'boolean') return v ? 'yes' : 'no';
    if (Array.isArray(v)) return `(${v.map((x) => show(x, d ?? D.none)).join(', ')})`;
    return typeof v === 'string' ? v : (v as EntityVal).path ?? '';
  }
  /** Filled in by the checker so `say` can print units. */
  dims = new Map<Expr, readonly [number, number, number, number, number]>();

  // ---- motions ------------------------------------------------------------
  private limitCheck(rt: RobotRt, moves: { el: El; from: number; to: number }[], T: number, span: Span) {
    for (const m of moves) {
      const top = m.el.props.speed.v as number, peak = (1.875 * Math.abs(m.to - m.from)) / T;
      if (peak > top * 1.02) this.sim.say('warn', `${rt.name}.${m.el.name} would have to move ${(peak / top).toFixed(1)} times faster than it can, so it will lag behind. Give it more time.`, span);
    }
  }
  private *turn(s: Extract<Stmt, { k: 'turn' }>, vars: Vars[]): Task {
    const sim = this.sim, { rt, el, path } = this.who(s.target, vars);
    if (!el) { // a whole robot turning on the spot
      const d = s.by ? this.num(s.by, vars) : wrapAngle(this.num(s.to!, vars) - rt.belief.th);
      const goal = rt.belief.th + d, wmax = s.speed ? Math.abs(this.num(s.speed, vars)) : 1.5;
      yield* this.spin(rt, goal, s.over ? Math.max(0.2, (1.5 * Math.abs(d)) / this.num(s.over, vars)) : wmax); return;
    }
    const k = rt.dof(el), from = rt.art.drives[k].target, j = rt.model.def.links[el.joint].joint!;
    const to = s.by ? from + this.num(s.by, vars) : this.num(s.to!, vars), dim = el.kind === 'Slider' ? D.length : D.angle;
    if (to < j.lo - 1e-6 || to > j.hi + 1e-6) throw new RoboError('R401', `${path} cannot go to ${show(to, dim)}. Its range is ${show(j.lo, dim)} to ${show(j.hi, dim)}.`, s.span);
    const top = el.props.speed.v as number, v = s.speed ? Math.abs(this.num(s.speed, vars)) : top * 0.5;
    const T = s.over ? this.num(s.over, vars) : Math.max(0.25, (1.5 * Math.abs(to - from)) / v);
    this.limitCheck(rt, [{ el, from, to }], T, s.span);
    const t0 = sim.time;
    for (;;) { const u = clamp((sim.time - t0) / T, 0, 1), h = 1e-3; sim.setAngle(rt, el, from + (to - from) * minJerk(u), u < 1 ? ((to - from) * (minJerk(Math.min(1, u + h)) - minJerk(u))) / (h * T) : 0); if (u >= 1) break; yield; }
    yield* this.sleep(0.12);
  }
  private *move(s: Extract<Stmt, { k: 'move' }>, vars: Vars[]): Task {
    const sim = this.sim, { rt, el, nom, path } = this.who(s.target, vars), kin = rt.kin;
    const tip = nom!.tip ?? { link: nom!.link, pose: nom!.mid };
    const base = sim.believedBase(rt), inv = inverse(base);
    const goal = apply(inv, this.pos(s.to, vars)), dir = s.facing ? unit(mtv(base.R, this.value(s.facing, vars) as V3)) : undefined;
    const q0 = sim.target(rt);
    const end = solveIk(kin, tip, { p: goal, dir }, q0);
    if (!end.ok) {
      const noDir = dir ? solveIk(kin, tip, { p: goal }, q0) : end;
      if (dir && noDir.ok) throw new RoboError('R401', `${path} can reach this point, but not while facing that way (${show(end.angle, D.angle)} off at best).`, s.span, 'Leave out "facing", or choose a point closer to the robot.');
      const err = new RoboError('B309', `${path} cannot reach this point. The closest it gets is ${show(noDir.miss, D.length)} away.`, s.span, 'Choose a closer point, or make the links longer.'); err.miss = noDir.miss; throw err;
    }
    kin.set(q0); const p0 = kin.frame(tip).p, d0 = kin.frame(tip).R, z0: V3 = [d0[2], d0[5], d0[8]];
    const dofs = kin.chain(tip.link).map((l) => ({ k: kin.dof(l), el: [...rt.model.els.values()].find((e) => e.joint === l)! })).filter((x) => x.el.kind !== 'Gripper');
    // way points on a straight line; if the line leaves the reachable space, move the joints directly
    const N = Math.max(2, Math.ceil(norm(sub(goal, p0)) / 0.015)), path_: number[][] = [q0]; let straight = true, q = q0;
    for (let i = 1; i <= N && straight; i++) {
      const u = i / N, g = { p: add(p0, scale(sub(goal, p0), u)), dir: dir && norm(add(scale(z0, 1 - u), scale(dir, u))) > 1e-3 ? unit(add(scale(z0, 1 - u), scale(dir, u))) : dir };
      const r = solveIk(kin, tip, g, q, true);
      const jump = dofs.some(({ k }) => Math.abs(r.q[k] - q[k]) > 0.6);
      if (r.miss > 2e-3 || r.angle > 0.05 || jump) { straight = false; break; }
      q = r.q; path_.push(q);
    }
    if (!straight) { path_.length = 0; path_.push(q0, end.q); }
    let need = 0.3;
    for (let i = 1; i < path_.length; i++) for (const { k, el: e } of dofs) need = Math.max(need, (1.875 * Math.abs(path_[i][k] - path_[i - 1][k]) * (path_.length - 1)) / (0.6 * (e.props.speed.v as number)));
    const T = s.over ? this.num(s.over, vars) : s.speed ? Math.max(0.2, (1.5 * norm(sub(goal, p0))) / this.num(s.speed, vars)) : need;
    if (need * 0.6 > T * 1.02) sim.say('warn', `${path} is asked to move faster than its joints can (it needs about ${show(need * 0.6, D.time)}), so it will lag behind.`, s.span);
    const t0 = sim.time, L = path_.length - 1, at = (u: number, k: number) => { const x = clamp(minJerk(clamp(u, 0, 1)) * L, 0, L), i = Math.min(L - 1, Math.floor(x)); return path_[i][k] + (path_[i + 1][k] - path_[i][k]) * (x - i); };
    for (;;) { const u = clamp((sim.time - t0) / T, 0, 1); for (const { k, el: e } of dofs) sim.setAngle(rt, e, at(u, k), u < 1 ? (at(u + 0.01, k) - at(u - 0.01, k)) / (0.02 * T) : 0); if (u >= 1) break; yield; }
    yield* this.sleep(0.15);
    void el;
  }
  private *spin(rt: RobotRt, goal: number, wmax: number): Task {
    const sim = this.sim; let calm = 0; const end = sim.time + 30;
    while (calm < 5) {
      const e = goal - rt.belief.th; if (Math.abs(e) < 0.006) calm++; else calm = 0;
      const w = clamp(e * 5, -wmax, wmax); sim.steer(rt, 0, Math.abs(e) < 0.004 ? 0 : w);
      if (sim.time > end) throw new RoboError('R401', `${rt.name} did not manage to turn within 30s. Its wheels may be slipping or blocked.`);
      yield;
    }
    sim.steer(rt, 0, 0); yield* this.sleep(0.1);
  }
  private *drive(s: Extract<Stmt, { k: 'drive' }>, vars: Vars[]): Task {
    const sim = this.sim, { rt } = this.who(s.target, vars), v = s.speed ? Math.abs(this.num(s.speed, vars)) : 0.3, b = rt.belief, acc = 0.8;
    const line = function* (dist: () => number, head: () => number, sign: number): Task {
      let sp = 0, still = 0, last = b.dist; const end = sim.time + Math.max(20, (6 * Math.abs(dist())) / v);
      for (;;) {
        const rest = dist(); if (rest < 0.002) break;
        sp = Math.min(v, sp + acc * sim.tickDt, Math.sqrt(2 * acc * rest) * 0.9 + 0.01);
        sim.steer(rt, sign * sp, clamp(wrapAngle(head() - b.th) * 4, -1.5, 1.5));
        still = Math.abs(b.dist - last) < 1e-5 ? still + sim.tickDt : 0; last = b.dist;
        if (still > 2 || sim.time > end) throw new RoboError('R401', `${rt.name} stopped getting closer with ${show(rest, D.length)} to go. It may be blocked.`, s.span);
        yield;
      }
      sim.steer(rt, 0, 0);
    };
    if (s.to) {
      const g = this.pos(s.to, vars), dx = () => g[0] - b.x, dy = () => g[1] - b.y;
      const far = () => Math.sqrt(dx() * dx() + dy() * dy());
      if (far() < 0.003) return;
      const a0 = headTo(dx(), dy()), start = { x: b.x, y: b.y }, D0 = far(), ux = dx() / D0, uy = dy() / D0;
      yield* this.spin(rt, b.th + wrapAngle(a0 - b.th), 1.5);
      const along = () => D0 - ((b.x - start.x) * ux + (b.y - start.y) * uy);
      yield* line(along, () => (far() > 0.06 ? headTo(dx(), dy()) : a0), 1);
    } else {
      const d = this.num(s.dist!, vars), sign = (s.dir === 'back' ? -1 : 1) * (d < 0 ? -1 : 1), s0 = b.dist, h0 = b.th;
      yield* line(() => Math.abs(d) - sign * (b.dist - s0), () => h0, sign);
    }
    yield* this.sleep(0.15);
  }
}
const headTo = (dx: number, dy: number) => atan2(dy, dx);
