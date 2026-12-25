/** A loaded RoboGL program: names, types, models, checks and runs. */
import type * as A from './lang/ast';
import { closest, Diagnostics, NOSPAN, RoboError, type Diagnostic, type Span } from './lang/diagnostics';
import { evaluate, type Env, type Val } from './lang/eval';
import { parse } from './lang/parser';
import { ANY, BOOL, cmpDim, fits, FUNCTIONS, mismatch, need, num, TEXT, tyName, typeOf, vec, type FieldInfo, type Entity, type Ty, type TypeScope } from './lang/types';
import { D, sameDim, type Dim, type DimName } from './lang/units';
import { Builder, type El, type Overrides, type RobotModel, type SceneModel } from './model/build';
import { preflight, type Report } from './model/preflight';
import { wire } from './model/power';
import { entity, entityWho, sceneNames, type Who } from './runtime/entities';
import { Interp, type Library } from './runtime/interp';
import { Sim } from './runtime/sim';
import { PARTS, ROBOTS, VERSION } from './stdlib.gen';

export { VERSION };
export type Resolve = (path: string, from?: string) => string;

interface Std { parts: Map<string, A.PartDecl>; robots: Map<string, A.RobotDecl> }
let std: Std | undefined;
function library(): Std {
  if (std) return std;
  std = { parts: new Map(), robots: new Map() };
  for (const d of parse(PARTS, 'parts.rgl').decls) if (d.k === 'part') std.parts.set(d.name, d);
  for (const [f, src] of Object.entries(ROBOTS)) for (const d of parse(src, `${f}.rgl`).decls) if (d.k === 'robot') std.robots.set(d.name, d);
  return std;
}
export const stdParts = () => library().parts;
export const stdRobots = () => library().robots;

const PARAM_TYPES: Record<string, Ty> = { number: num(D.none), position: vec(D.length), direction: vec(D.none), truth: BOOL, text: TEXT };
for (const k of Object.keys(D)) if (k !== 'none') PARAM_TYPES[k] = num(D[k as DimName]);

export class Project {
  dg = new Diagnostics();
  parts: Map<string, A.PartDecl>; robots: Map<string, A.RobotDecl>;
  scenes = new Map<string, A.SceneDecl>(); behaviors = new Map<string, A.BehaviorDecl>(); fns = new Map<string, A.FnDecl>(); letDecls = new Map<string, A.LetDecl>();
  verifies: A.VerifyDecl[] = []; stresses: A.StressDecl[] = []; panels: A.PanelDecl[] = [];
  lets = new Map<string, Val>(); private letTypes = new Map<string, Ty>();
  models = new Map<string, SceneModel>(); reports = new Map<string, Report>();
  /** Behaviours that read values only the simulator can know. */
  simOnly = new Map<string, { path: string; span: Span }[]>();
  source: string; own = new Set<string>();
  private dims = new Map<A.Expr, Dim>();

  constructor(source: string, public file?: string, private resolve?: Resolve) {
    this.source = source; const s = library();
    this.parts = new Map(s.parts); this.robots = new Map(s.robots);
    try { this.load(parse(source, file), new Set([file ?? ''])); this.analyse(); }
    catch (e) { if (e instanceof RoboError) this.dg.list.push(e.toDiagnostic()); else throw e; }
  }
  /** A problem in a part that came from a ready-made robot is shown at the robot the user wrote. */
  private athome(r: A.RobotDecl, from: number) { for (const d of this.dg.list.slice(from)) if (d.span.file !== r.nameSpan.file) d.span = r.nameSpan; }
  get diagnostics(): Diagnostic[] { const o = { error: 0, warning: 1, info: 2 }; return [...this.dg.list].sort((a, b) => o[a.severity] - o[b.severity] || a.span.start - b.span.start); }
  get ok() { return !this.dg.hasErrors; }

  private load(p: A.Program, seen: Set<string>) {
    const mine = p.file === this.file, put = <T extends { name: string; nameSpan: Span }>(m: Map<string, T>, d: T, what: string) => { if (m.has(d.name) && this.own.has(`${what}:${d.name}`)) this.dg.error('T107', d.nameSpan, `There is already a ${what} called "${d.name}".`, 'Give one of them another name.'); this.own.add(`${what}:${d.name}`); m.set(d.name, d); };
    for (const d of p.decls) switch (d.k) {
      case 'use': {
        if (!this.resolve) { this.dg.error('T103', d.span, 'Other files cannot be loaded here.', 'Copy what you need into this file. All ready-made parts and robots are available without "use".'); break; }
        if (seen.has(d.path)) break; seen.add(d.path);
        let src: string; try { src = this.resolve(d.path, p.file); } catch { this.dg.error('T103', d.span, `Cannot open "${d.path}".`); break; }
        this.load(parse(src, d.path), seen); break;
      }
      case 'part': put(this.parts, d, 'part'); break;
      case 'robot': put(this.robots, d, 'robot'); break;
      case 'scene': put(this.scenes, d, 'scene'); break;
      case 'behavior': put(this.behaviors, d, 'behavior'); break;
      case 'fn': if (FUNCTIONS[d.name]) this.dg.error('T107', d.nameSpan, `"${d.name}" is a built-in function.`, 'Choose another name.'); else put(this.fns, d, 'fn'); break;
      case 'let': put(this.letDecls, d, 'let'); break;
      case 'verify': if (mine) this.verifies.push(d); break;
      case 'stress': if (mine) this.stresses.push(d); break;
      case 'panel': if (mine) this.panels.push(d); break;
    }
  }
  private baseEnv: Env = { get: (n) => this.lets.get(n), fn: (n) => this.fns.get(n) };
  private baseTypes: TypeScope = { lookup: (n) => this.letTypes.get(n), names: () => [...this.letTypes.keys()], fn: (n) => this.fns.get(n) };
  private builder(dg = this.dg) { return new Builder(this.parts, this.robots, this.baseTypes, this.baseEnv, dg); }

  private analyse() {
    for (const l of this.letDecls.values()) {
      const e0 = this.errors(), t = typeOf(l.value, this.baseTypes, this.dg); this.letTypes.set(l.name, t);
      if (this.errors() === e0 && t.k !== 'any') this.lets.set(l.name, evaluate(l.value, this.baseEnv));
    }
    // parts are checked even when no robot uses them
    const b = this.builder();
    for (const p of this.parts.values()) if (this.own.has(`part:${p.name}`) && !b.kindOf(p.name)) { const g = closest(p.base, b.typeNames('robot')); this.dg.error('T103', p.baseSpan, `There is no part called "${p.base}" to build on.`, g ? `Did you mean "${g}"?` : undefined); }
    const g0 = 9.80665;
    for (const r of this.robots.values()) if (this.own.has(`robot:${r.name}`)) { const from = this.dg.list.length, m = b.robot(r); if (m) { const e = this.errors(); wire(m, this.dg); if (this.errors() === e) this.reports.set(r.name, preflight(m, this.dg, g0)); } this.athome(r, from); }
    for (const s of this.scenes.values()) {
      const quiet = new Diagnostics(), before = this.errors();
      const m = b.scene(s);
      for (const r of m.robots) wire(r.model, quiet); // robots of this program were reported above
      // ready-made robots are checked here, because a scene may change gravity
      for (const r of m.robots) { const g = m.props.gravity?.v as number, own = this.own.has(`robot:${r.model.type}`); if (!own || Math.abs(g - g0) > 0.5) { const d = new Diagnostics(); wire(r.model, d); const rep = preflight(r.model, d, g); if (!this.reports.has(r.model.type)) this.reports.set(r.model.type, rep); for (const x of d.list) if (x.severity === 'error' && !(own && !(g > g0))) this.dg.add(x.severity, x.code, r.node.typeSpan, x.message + (Math.abs(g - g0) > 0.5 ? ` (in this scene's gravity)` : ''), x.fix); } }
      if (this.errors() === before || m.robots.length || m.objects.length) this.models.set(s.name, m);
    }
    for (const x of this.behaviors.values()) this.checkBehavior(x);
    for (const v of this.verifies) this.checkVerify(v);
    for (const s of this.stresses) this.checkStress(s);
    for (const p of this.panels) this.checkPanel(p);
  }
  private errors() { return this.dg.list.filter((d) => d.severity === 'error').length; }

  /** The scene something belongs to: the one it names, or the only one there is. */
  sceneFor(name: string | undefined, span: Span | undefined, at: Span): SceneModel | undefined {
    if (name) { const m = this.models.get(name); if (!m && !this.scenes.has(name)) { const g = closest(name, this.scenes.keys()); this.dg.error('T103', span ?? at, `There is no scene called "${name}".`, g ? `Did you mean "${g}"?` : undefined); } return m; }
    if (this.scenes.size === 0) { this.dg.error('T105', at, 'This needs a scene to happen in.', 'Add one, for example: scene Table { Arm1 arm }'); return undefined; }
    return [...this.models.values()][0];
  }
  private scopeFor(scene: SceneModel | undefined, vars: Map<string, Ty>[], onRead?: TypeScope['onRead']): TypeScope {
    const names = scene ? sceneNames(scene) : new Map<string, Who>();
    return {
      lookup: (n) => { for (let i = vars.length - 1; i >= 0; i--) if (vars[i].has(n)) return vars[i].get(n); const w = names.get(n); if (w) return { k: 'ref', ref: entity(w) }; return this.letTypes.get(n) ?? (n === 'time' ? num(D.time) : undefined); },
      names: () => [...vars.flatMap((v) => [...v.keys()]), ...names.keys(), ...this.letTypes.keys(), 'time'], fn: (n) => this.fns.get(n), onRead,
    };
  }

  // ---- behaviours -----------------------------------------------------------
  private checkBehavior(b: A.BehaviorDecl) {
    const scene = this.sceneFor(b.scene, b.sceneSpan, b.nameSpan); if (!scene) return;
    const dg = this.dg, reads: { path: string; span: Span }[] = [];
    const onRead = (e: Entity, f: string, i: FieldInfo, span: Span) => { if (i.sense === 'truth') { reads.push({ path: `${e.path}.${f}`, span }); dg.warn(i.code ?? 'S201', span, `A real robot cannot know "${e.path}.${f}": ${i.why}.`, i.code === 'S202' ? 'Use a servo with feedback such as ST3215, or remember the angle you asked for (.target).' : i.code === 'S203' ? 'Use motors with encoders such as Gear37D.' : e.kind === 'object' ? `Look at it with a camera (eye.find(${e.path})), or use the place you put it (${e.path}.at).` : 'Read a sensor instead.'); } };
    const params = new Map<string, Ty>();
    for (const p of b.params) {
      let t: Ty | undefined;
      if (p.type) { t = PARAM_TYPES[p.type]; if (!t) { const g = closest(p.type, Object.keys(PARAM_TYPES)); dg.error('T103', p.span, `"${p.type}" is not a kind of value.`, g ? `Did you mean "${g}"?` : `Use one of ${Object.keys(PARAM_TYPES).join(', ')}.`); } }
      if (p.def) { const d = typeOf(p.def, this.baseTypes, dg); if (t && t.k === 'num' && !fits(d, t.d)) mismatch(dg, p.def.span, `"${p.name}"`, d, t.d); t ??= d; }
      if (!t) dg.error('T105', p.span, `What kind of value is "${p.name}"?`, `Give it a kind or a start value: ${p.name}: length   or   ${p.name} = 5cm`);
      params.set(p.name, t ?? ANY);
    }
    this.block(b.body, scene, [params], onRead);
    if (reads.length) this.simOnly.set(b.name, reads);
  }
  private block(body: A.Stmt[], scene: SceneModel, vars: Map<string, Ty>[], onRead: TypeScope['onRead']) {
    const dg = this.dg, scope = [...vars, new Map<string, Ty>()], s = this.scopeFor(scene, scope, onRead), top = scope[scope.length - 1];
    const T = (e: A.Expr) => typeOf(e, s, dg), cond = (e: A.Expr) => { const t = T(e); if (t.k !== 'bool' && t.k !== 'any') dg.error('T106', e.span, `Expected yes or no here, but this is ${tyName(t)}.`, 'Compare it with something, for example: x > 5cm'); };
    const silent = this.scopeFor(scene, scope);
    const target = (e: A.Expr, want: string, ok: (w: Who) => boolean, fix: (w?: Who) => string): Who | undefined => {
      const t = typeOf(e, silent, dg); if (t.k === 'any') return;
      const w = t.k === 'ref' ? entityWho.get(t.ref) : undefined;
      if (!w || !ok(w)) { dg.error('T106', e.span, `${want}, but this is ${w ? describe(w) : tyName(t)}.`, fix(w)); return; }
      return w;
    };
    const robot = (e: A.Expr, verb: string) => target(e, `Only a robot can ${verb}`, (w) => !!w.robot && !w.el, (w) => (w?.robot ? `Write ${verb} ${w.robot.name} ...` : `Name a robot in this scene: ${scene.robots.map((r) => r.name).join(', ') || 'there is none yet'}.`));
    const canSteer = (w: Who | undefined, e: A.Expr, verb: string) => { if (!w) return false; const ms = w.robot!.model.order.filter((x) => x.kind === 'Wheel' && x.parent!.kind === 'Motor'), ys = ms.map((x) => (x.parent!.mid.p[1])); if (!ms.length || !(ys.some((y) => y > 0) && ys.some((y) => y < 0))) { dg.error('T106', e.span, `${w.robot!.name} cannot ${verb}: it needs driven wheels on its left and on its right.`); return false; } return true; };
    const encoders = (w: Who, e: A.Expr, verb: string, alt: string) => { const ms = w.robot!.model.order.filter((x) => x.kind === 'Wheel' && x.parent!.kind === 'Motor').map((x) => x.parent!); const bad = ms.find((x) => !x.props.encoder.v); if (bad) dg.error('S203', e.span, `${w.robot!.name} cannot ${verb}, because its motors (${bad.type}) have no encoders and it cannot tell how far it has gone.`, alt); };
    const position = (e: A.Expr) => { const t = T(e); if (t.k === 'ref') { const p = t.ref.field('position'); if (p) { onRead?.(t.ref, 'position', p, e.span); return; } } if (t.k === 'vec' && (t.zero || sameDim(t.d, D.length))) return; if (t.k === 'vec') mismatch(dg, e.span, 'Each value of the position', { k: 'num', d: t.d, bare: t.d.every((x) => x === 0) }, D.length); else if (t.k !== 'any') dg.error('T106', e.span, `Expected a position here, but this is ${tyName(t)}.`, 'A position looks like (20cm, 0, 5cm).'); };
    const dur = (e?: A.Expr) => { if (e) need(e, D.time, 'The duration', s, dg); };

    for (const x of body) switch (x.k) {
      case 'let': { const t = T(x.value); if (sceneNames(scene).has(x.name)) dg.error('T107', x.nameSpan, `"${x.name}" is already the name of something in the scene.`, 'Choose another name.'); top.set(x.name, t); break; }
      case 'assign': {
        const v = T(x.value);
        if (x.target.k === 'name') {
          const name = x.target.name, old = [...scope].reverse().find((m) => m.has(name))?.get(name);
          if (!old) { dg.error('T103', x.target.span, this.letDecls.has(name) ? `"${name}" is a constant of the whole program.` : `Nothing here is called "${name}".`, `To make a new value, write: let ${name} = ...`); break; }
          if (old.k === 'num' && !fits(v, old.d)) mismatch(dg, x.value.span, `"${name}"`, v, old.d); else if (old.k !== v.k && old.k !== 'any' && v.k !== 'any') dg.error('T106', x.value.span, `"${name}" is ${tyName(old)}, but this is ${tyName(v)}.`);
          if (old.k === 'num' && old.zero && v.k === 'num') for (const m of scope) if (m.get(name) === old) m.set(name, v); // `let x = 0` takes its unit from the first use
          break;
        }
        if (x.target.k !== 'field') { dg.error('T106', x.target.span, 'This cannot be set.'); break; }
        const f = x.target.name, w = target(x.target.obj, 'Only joints, motors and grippers can be set', (q) => !!q.el, () => 'For example: arm.elbow.angle = 30deg'); if (!w) break;
        const can: Record<string, [string, Dim]> = { Servo: ['angle', D.angle], Slider: ['travel', D.length], Motor: ['speed', D.spin], Gripper: ['width', D.length] }, c = can[w.el!.kind];
        if (!c) { dg.error('T106', x.target.span, `${w.el!.type} "${w.el!.name}" does not move, so nothing about it can be set.`); break; }
        if (f !== c[0]) { dg.error('T106', x.target.nameSpan, `"${f}" of ${w.el!.name} cannot be set, but "${c[0]}" can.`); break; }
        if (!fits(v, c[1])) mismatch(dg, x.value.span, `"${f}" of ${w.el!.name}`, v, c[1]); else this.constRange(x.value, w.el!, scope);
        break;
      }
      case 'move': {
        const w = target(x.target, 'Only a gripper or another part at the end of an arm can be moved to a position', (q) => !!q.el && hasJoint(q.robot!.model, q.el), (q) => { const h = q?.robot?.model.order.find((e) => e.kind === 'Gripper'); return h ? `Write: move ${q!.robot!.name}.${h.name} to ...` : 'To turn one joint, write: turn arm.elbow to 30deg'; });
        position(x.to); dur(x.over); if (x.speed) need(x.speed, D.speed, 'The speed', s, dg);
        if (x.facing) { const t = T(x.facing); if (t.k !== 'any' && t.k !== 'vec') dg.error('T106', x.facing.span, `"facing" needs a direction, but this is ${tyName(t)}.`, 'Use down, up, forward, back, left or right.'); }
        void w; break;
      }
      case 'turn': {
        const w = target(x.target, 'Only a joint or a wheeled robot can turn', (q) => (!!q.robot && !q.el) || q.el?.kind === 'Servo' || q.el?.kind === 'Slider', () => 'For example: turn arm.elbow to 30deg');
        const lin = w?.el?.kind === 'Slider', d = lin ? D.length : D.angle;
        for (const e of [x.to, x.by]) if (e) { if (need(e, d, lin ? 'The position' : 'The angle', s, dg) && w?.el && x.to) this.constRange(e, w.el, scope); }
        dur(x.over); if (x.speed) need(x.speed, lin ? D.speed : D.spin, 'The speed', s, dg);
        if (w && !w.el && canSteer(w, x.target, 'turn on the spot')) encoders(w, x.target, 'turn by an angle', `Turn for a time instead: steer ${w.robot!.name} at 0m/s turning 60deg/s   then   wait 1.5s`);
        break;
      }
      case 'drive': {
        const w = robot(x.target, 'drive');
        if (x.dist) need(x.dist, D.length, 'The distance', s, dg); if (x.to) position(x.to); if (x.speed) need(x.speed, D.speed, 'The speed', s, dg);
        if (canSteer(w, x.target, 'drive')) encoders(w!, x.target, 'drive a distance', `Drive for a time instead: steer ${w!.robot!.name} at 0.2m/s   then   wait 2s   then   stop`);
        break;
      }
      case 'steer': { canSteer(robot(x.target, 'steer'), x.target, 'steer'); need(x.speed, D.speed, 'The speed', s, dg); if (x.turning) need(x.turning, D.spin, 'The turning speed', s, dg); break; }
      case 'open': case 'close': target(x.target!, `Only a gripper can ${x.k}`, (q) => q.el?.kind === 'Gripper', (q) => { const h = q?.robot?.model.order.find((e) => e.kind === 'Gripper'); return h ? `Write: ${x.k} ${q!.robot!.name}.${h.name}` : 'This robot has no gripper yet. Add one: RobotHand hand'; }); break;
      case 'stop': if (x.target) robot(x.target, 'stop'); break;
      case 'wait': if (x.time) dur(x.time); if (x.until) cond(x.until); dur(x.upTo); break;
      case 'if': cond(x.cond); this.block(x.then, scene, scope, onRead); if (x.else) this.block(x.else, scene, scope, onRead); break;
      case 'while': cond(x.cond); this.block(x.body, scene, scope, onRead); break;
      case 'repeat': if (x.times) need(x.times, D.none, 'The number of times', s, dg); this.block(x.body, scene, scope, onRead); break;
      case 'every': need(x.period, D.time, 'The period', s, dg); this.block(x.body, scene, scope, onRead); break;
      case 'for': { const t = T(x.range); if (t.k !== 'range' && t.k !== 'any') dg.error('T106', x.range.span, `"for" needs a range such as 1..5, but this is ${tyName(t)}.`); else if (t.k === 'range' && t.d.some((q) => q)) dg.error('T101', x.range.span, 'Count with plain numbers, such as 1..5.', 'Multiply inside the loop, for example i * 2cm.'); this.block(x.body, scene, [...scope, new Map([[x.name, num(D.none)]])], onRead); break; }
      case 'together': this.block(x.branches, scene, scope, onRead); break;
      case 'do': this.checkCall(x.name, x.nameSpan, x.args, x.named, s); break;
      case 'say': for (const p of x.parts) { const t = T(p); if (t.k === 'num' || t.k === 'vec') this.dims.set(p, t.d); } break;
      case 'fail': if (x.message) T(x.message); break;
    }
  }
  private constRange(e: A.Expr, el: El, scope: Map<string, Ty>[]) {
    if (!isConst(e, scope)) return; let v: number; try { v = evaluate(e, this.baseEnv) as number; } catch { return; }
    const r = el.kind === 'Gripper' ? { lo: 0, hi: el.props.opening.v as number } : (el.props.range?.v as { lo: number; hi: number } | undefined);
    if (r && (v < r.lo - 1e-6 || v > r.hi + 1e-6)) this.dg.error('B309', e.span, `"${el.name}" cannot go there: its range is ${rangeText(el, r)}.`, 'Choose a value inside the range, or widen "range" if the real part allows it.');
  }
  checkCall(name: string, span: Span, args: A.Expr[], named: { name: string; value: A.Expr }[], s: TypeScope) {
    const b = this.behaviors.get(name), dg = this.dg;
    if (!b) { const g = closest(name, this.behaviors.keys()); dg.error('T103', span, `There is no behavior called "${name}".`, g ? `Did you mean "${g}"?` : undefined); return; }
    if (args.length > b.params.length) dg.error('T106', span, `${name} takes ${b.params.length} value${b.params.length === 1 ? '' : 's'} but got ${args.length}.`);
    const got = new Set<string>();
    const one = (p: A.Param, e: A.Expr) => { got.add(p.name); const t = typeOf(e, s, dg), w = p.type ? PARAM_TYPES[p.type] : p.def ? typeOf(p.def, this.baseTypes, new Diagnostics()) : undefined; if (w?.k === 'num' && !fits(t, w.d)) mismatch(dg, e.span, `"${p.name}"`, t, w.d); else if (w && t.k !== 'any' && w.k !== t.k) dg.error('T106', e.span, `"${p.name}" of ${name} is ${tyName(w)}, but this is ${tyName(t)}.`); };
    args.forEach((e, i) => { if (b.params[i]) one(b.params[i], e); });
    for (const n of named) { const p = b.params.find((x) => x.name === n.name); if (!p) dg.error('T104', n.value.span, `${name} has no value called "${n.name}".`, b.params.length ? `It has: ${b.params.map((x) => x.name).join(', ')}.` : undefined); else one(p, n.value); }
    for (const p of b.params) if (!got.has(p.name) && !p.def) dg.error('T105', span, `${name} needs a value for "${p.name}".`);
  }

  // ---- verify, stress, panel --------------------------------------------------
  private checkVerify(v: A.VerifyDecl) {
    const scene = this.sceneFor(v.scene, v.sceneSpan, v.titleSpan), dg = this.dg, s = this.scopeFor(scene, []); if (!scene) return;
    if (v.run) this.checkCall(v.run.name, v.run.nameSpan, v.run.args, v.run.named, s);
    if (v.limit) need(v.limit, D.time, 'The limit', s, dg);
    if (!v.claims.length) dg.error('T105', v.titleSpan, 'This verify block claims nothing.', 'Add at least one claim, for example: finally distance(cube, tray) < 3cm');
    for (const c of v.claims) {
      if (c.cond) { const t = typeOf(c.cond, s, dg); if (t.k !== 'bool' && t.k !== 'any') dg.error('T106', c.cond.span, `A claim has to be yes or no, but this is ${tyName(t)}.`, 'Compare it with something, for example: arm.elbow.load < 80%'); }
      for (const e of [c.by, c.from, c.to, c.hold]) if (e) need(e, D.time, 'This', s, dg);
      if (c.op === 'finishes' && !v.run) dg.error('T106', c.span, 'Nothing runs here, so nothing can finish.', 'Add: run name_of_a_behavior');
      if (c.op === 'finishes' && !c.by) dg.error('T105', c.span, 'By when should it finish?', 'For example: finishes by 12s');
      if (c.by && c.op !== 'eventually' && c.op !== 'finishes') dg.error('T106', c.by.span, `"by" only makes sense with "eventually" and "finishes".`, 'Use "from 0s to 5s" to limit the time.');
      if (c.hold && c.op !== 'eventually') dg.error('T106', c.hold.span, `"for" only makes sense with "eventually".`);
    }
  }
  private checkStress(s: A.StressDecl) {
    const dg = this.dg, sc = this.baseTypes;
    const v = s.of !== undefined ? this.verifies.find((x) => x.title === s.of) : this.verifies[0];
    if (!v) { const g = s.of && closest(s.of, this.verifies.map((x) => x.title)); dg.error('T103', s.ofSpan ?? s.titleSpan, s.of ? `There is no verify block called "${s.of}".` : 'A stress test needs a verify block to repeat.', g ? `Did you mean "${g}"?` : undefined); return; }
    if (s.runs) need(s.runs, D.none, 'The number of runs', sc, dg); if (s.seed) need(s.seed, D.none, 'The seed', sc, dg); if (s.require) need(s.require, D.none, '"require"', sc, dg);
    const scene = this.sceneFor(v.scene, v.sceneSpan, v.titleSpan); if (!scene) return;
    if (!s.vary.length) dg.error('T105', s.titleSpan, 'This stress test varies nothing.', 'For example: vary cube.mass from 20g to 120g');
    for (const x of s.vary) {
      const base = varied(scene, x.path);
      if (!base) { dg.error('T103', x.span, `"${x.path.join('.')}" is not a number that can be varied.`, 'Name a setting that is written in the scene or in the robot, for example cube.mass, floor.grip, gravity or arm.upper.length.'); continue; }
      const isV = Array.isArray(base.v);
      if (x.by) { const t = typeOf(x.by, sc, dg); if (t.k === 'num' && !fits(t, base.d)) mismatch(dg, x.by.span, 'The spread', t, base.d); }
      if (x.range) { if (isV) dg.error('T106', x.span, 'A position is varied with "by".', `For example: vary ${x.path.join('.')} by 1cm`); const t = typeOf(x.range, sc, dg); if (t.k === 'range' && !sameDim(t.d, base.d) && !(evaluate(x.range, this.baseEnv) as any).lo === false) mismatch(dg, x.range.span, `"${x.path.join('.')}"`, num(t.d), base.d); }
    }
  }
  private checkPanel(p: A.PanelDecl) {
    const scene = this.sceneFor(p.scene, p.sceneSpan, p.span), dg = this.dg, s = this.scopeFor(scene, []); if (!scene) return;
    for (const i of p.items) {
      if (i.k === 'button') this.checkCall(i.run, i.runSpan, i.args, i.named, s);
      else if (i.k === 'slider') { const e = i.target, t = e.k === 'field' ? typeOf(e.obj, s, dg) : undefined, w = t?.k === 'ref' ? entityWho.get(t.ref) : undefined, ok = { Servo: 'angle', Slider: 'travel', Motor: 'speed', Gripper: 'width' }[w?.el?.kind as string]; if (t?.k !== 'any' && (!ok || (e as any).name !== ok)) dg.error('T106', e.span, 'A slider has to set a joint angle, a motor speed or a gripper width.', 'For example: slider "Elbow" sets arm.elbow.angle'); if (i.range) { const r = typeOf(i.range, s, dg), d = ok === 'angle' ? D.angle : ok === 'speed' ? D.spin : D.length; if (r.k === 'range' && !sameDim(r.d, d)) mismatch(dg, i.range.span, 'The range of the slider', num(r.d), d); } }
      else if (i.k === 'joystick') { const t = typeOf(i.target, s, dg); if (t.k !== 'any' && !(t.k === 'ref' && t.ref.kind === 'robot')) dg.error('T106', i.target.span, 'A joystick steers a robot.'); }
      else if (i.k !== 'title') for (const e of i.shows) { const t = typeOf(e, s, dg); const want = i.k === 'lamp' ? 'bool' : 'num'; if (t.k !== want && t.k !== 'any') dg.error('T106', e.span, i.k === 'lamp' ? 'A lamp shows yes or no.' : `A ${i.k} shows a number, but this is ${tyName(t)}.`); if (t.k === 'num') this.dims.set(e, t.d); }
    }
  }
  dimOf(e: A.Expr): Dim | undefined { return this.dims.get(e) ?? cmpDim.get(e); }

  /** A datasheet number of a part, following the part it is based on. */
  partNumber(type: string, key: string): number { const d = this.parts.get(type); if (!d) return 0; const q = [...d.props].reverse().find((x) => x.name === key); return q ? (evaluate(q.value, this.baseEnv) as number) : this.partNumber(d.base, key); }
  scopeOf(scene: SceneModel) { return this.scopeFor(scene, []); }
  scratch() { return new Diagnostics(); }
  kindOf(type: string) { return this.builder(new Diagnostics()).kindOf(type); }

  // ---- running ------------------------------------------------------------------
  library(): Library { return { behaviors: this.behaviors, lets: this.lets, fns: this.fns }; }
  scene(name?: string): SceneModel | undefined { return name ? this.models.get(name) : [...this.models.values()][0]; }
  /** Build a fresh simulation. Overrides change the world but not what behaviours believe. */
  simulate(sceneName?: string, overrides?: Overrides, seed = 1, fine = 1): { sim: Sim; interp: Interp } {
    const nominal = this.scene(sceneName); if (!nominal) throw new RoboError('T105', 'There is no scene to simulate.', NOSPAN);
    let actual = nominal;
    if (overrides?.size) { const dg = new Diagnostics(); actual = this.builder(dg).scene(nominal.decl, overrides); if (dg.hasErrors) throw new RoboError('T106', dg.list[0].message, NOSPAN); for (const r of actual.robots) wire(r.model); }
    const sim = new Sim(nominal, actual, seed, fine), interp = new Interp(sim, this.library()); interp.dims = this.dims;
    return { sim, interp };
  }
  robotModel(name: string): RobotModel | undefined { const r = this.robots.get(name); if (!r) return; const m = this.builder(new Diagnostics()).robot(r); if (m) wire(m); return m; }
  robotReport(name: string): { report: Report; diagnostics: Diagnostic[] } | undefined { const m = this.robotModel(name); if (!m) return; const d = new Diagnostics(); wire(m, d); return { report: preflight(m, d), diagnostics: d.list }; }
}

const describe = (w: Who) => (w.obj ? `the ${w.obj.kind} "${w.obj.name}"` : w.el ? `the ${w.el.kind} "${w.el.name}"` : `the robot "${w.robot!.name}"`);
function hasJoint(m: RobotModel, e: El) { let l = (e.tip ?? e.out).link; while (l >= 0) { if (m.def.links[l].joint) return true; l = m.def.links[l].parent; } return false; }
function isConst(e: A.Expr, scope: Map<string, Ty>[]): boolean {
  switch (e.k) { case 'num': return true; case 'name': return !scope.some((m) => m.has(e.name)); case 'un': return isConst(e.e, scope); case 'bin': return isConst(e.a, scope) && isConst(e.b, scope); default: return false; }
}
import { show } from './lang/units';
const rangeText = (el: El, r: { lo: number; hi: number }) => { const d = el.kind === 'Servo' ? D.angle : D.length; return `${show(r.lo, d)} to ${show(r.hi, d)}`; };

/** The declared value behind a path such as cube.mass, arm.elbow.stall, floor.grip or gravity. */
export function varied(scene: SceneModel, path: string[]): { v: Val; d: Dim } | undefined {
  const pick = (props: Record<string, { v: Val }>, spec: Record<string, { type: string }>, k: string) => { const p = props[k], t = spec[k]?.type; if (!p || !t) return undefined; const d = t === 'number' ? D.none : t === 'size' || t === 'place' ? D.length : t.startsWith('vec:') ? D[t.slice(4) as DimName] : D[t as DimName]; return d && (typeof p.v === 'number' || Array.isArray(p.v)) ? { v: p.v, d } : undefined; };
  if (path.length === 1) return pick(scene.props, SCENE_PROPS, path[0]);
  if (path[0] === 'floor' && path[1] === 'grip') return { v: scene.floor.friction, d: D.none };
  const o = scene.objects.find((x) => x.name === path[0]); if (o && path.length === 2) return pick(o.props, o.spec, path[1]);
  const r = scene.robots.find((x) => x.name === path[0]); if (!r) return undefined;
  if (path.length === 2) return pick(r.props, ROBOT_PLACE, path[1]) ?? pick(r.model.props, ROBOT_PROPS, path[1]);
  const e = r.model.els.get(path[1]); return e && path.length === 3 ? pick(e.props, e.spec, path[2]) : undefined;
}
import { ROBOT_PLACE, ROBOT_PROPS, SCENE_PROPS } from './model/kinds';
