/**
 * Why did it fail? Finds the number or the part in the program that caused a failed check.
 *
 * Runs are identical to the last bit, so when one number in the program is changed and the run
 * comes out differently, that number is the only possible reason. This turns "what caused it?" into an
 * experiment instead of a guess:
 *
 *  1. Every number in the robot, the scene and the behaviors is a suspect. So is every motor, servo and gripper.
 *  2. A suspect whose change leaves the whole run bit-for-bit the same had no influence and is cleared.
 *  3. For each remaining suspect, search the smallest change that makes the check pass, and keeps it passing when
 *     the world is nudged a little. Without the nudges, a robot that survives by luck would pass for a repaired one.
 *  4. The suspect that needs the smallest change comes first. Its repair has been run, not predicted.
 */
import type { ElementNode, Expr, Program, Stmt, VerifyDecl } from '../lang/ast';
import { parse } from '../lang/parser';
import { D, show, type Dim } from '../lang/units';
import { Project } from '../project';
import type { Overrides } from '../model/build';
import type { Interp } from '../runtime/interp';
import type { Sim } from '../runtime/sim';
import { Check, type VerifyResult } from './verify';

export type EventKind = 'tipped' | 'collided' | 'dropped' | 'overloaded' | 'saturated' | 'slipped' | 'sliding' | 'gave_up';
export interface PhysicalEvent { kind: EventKind; t: number; who: string; what?: string; line?: number }
export interface Suspect { id: string; line: number; start: number; end: number; text: string; owner: string; setting: string; dim: Dim; kind: 'number' | 'part' }
export interface Cause { suspect: Suspect; from: string; to: string; cost: number; source: string; /** factor of the repair, and the nearest one that fails */ f: number; miss: number; /** how many neighbouring changes repair it too */ width: number }
export interface Explanation {
  verify: string; failed: string; at: number; events: PhysicalEvent[]; causes: Cause[];
  /** Suspects whose change left every bit of the run unchanged. */
  cleared: number; suspects: number; runs: number; activeLine?: number;
}

// ---- what happened, physically ---------------------------------------------------------
export class Recorder {
  events: PhysicalEvent[] = []; private seen = new Set<string>(); private hold = new Map<string, number>(); activeLine?: number;
  private add(kind: EventKind, t: number, who: string, what?: string) { const k = `${kind}|${who}|${what ?? ''}`; if (this.seen.has(k)) return; this.seen.add(k); this.events.push({ kind, t, who, what, line: this.activeLine }); }
  private lasting(key: string, on: boolean, t: number, need: number) { if (!on) { this.hold.delete(key); return false; } if (!this.hold.has(key)) this.hold.set(key, t); return t - this.hold.get(key)! >= need; }
  see(sim: Sim, interp: Interp) {
    const t = sim.time; const s = [...interp.current].filter((x: Stmt) => !['while', 'repeat', 'every', 'if', 'for', 'together'].includes(x.k)); if (s.length) this.activeLine = s[s.length - 1].span.line;
    for (const r of sim.robots.values()) {
      if (!r.model.def.fixed && r.art.linkPose(0).R[8] < 0.7071067811865476) this.add('tipped', t, r.name);
      for (const c of sim.world.contacts) { const o = c.a.art === r.id ? c.b : c.b.art === r.id ? c.a : null; if (o && c.fn > 1e-6 && o !== sim.world.floor && o.art < 0) this.add('collided', t, r.name, o.def.tag); }
      if ([...r.supplies.values()].some((x) => x.overload)) this.add('overloaded', t, r.name);
      for (const e of r.model.order) {
        if ((e.kind === 'Servo' || e.kind === 'Slider') && this.lasting(`${r.name}.${e.name}`, Math.abs(r.art.driveImpulse[r.dof(e)]) / sim.world.dt >= 0.98 * r.art.drives[r.dof(e)].limit, t, 0.15)) this.add('saturated', t, `${r.name}.${e.name}`);
        if (e.kind === 'Gripper') for (const o of sim.objects.values()) { const k = `${r.name}.${e.name}>${o.name}`, h = sim.holds(r, e, o);
          if (o.art) { const p = sim.objectPose(o).p, a = r.art.pointVel(e.link, p), b = o.art.pointVel(0, p); if (this.lasting(`slide ${k}`, h && Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) > 0.02, t, 0.1)) this.add('sliding', t, `${r.name}.${e.name}`, o.name); } if (this.lasting(k, h, t, 0.1)) this.hold.set(`held ${k}`, t); else if (!h && this.hold.has(`held ${k}`) && r.gripClosed.get(e.name) && t - this.hold.get(`held ${k}`)! > 0.1) this.add('dropped', t, `${r.name}.${e.name}`, o.name); }
      }
      if (r.wheels.length) { const v = r.art.pointVel(0, r.art.root.p), w = r.wheels.reduce((a, x) => a + r.art.v[x.dof] * x.radius, 0) / r.wheels.length, R = r.art.linkPose(0).R, f = v[0] * R[0] + v[1] * R[3]; if (this.lasting(`slip ${r.name}`, Math.abs(w - f) > 0.12, t, 0.25)) this.add('slipped', t, r.name); }
    }
  }
}

// ---- who could be to blame ---------------------------------------------------------------
/** Every number and every powered part in the program, except in the claims: a claim is the referee, not a suspect. */
export function suspects(p: Project): Suspect[] {
  const src = p.source, out: Suspect[] = [], seen = new Set<number>(); let prog: Program; try { prog = parse(src, p.file); } catch { return []; }
  const num = (e: Expr, owner: string, setting: string) => {
    switch (e.k) {
      case 'num': if (e.value !== 0 && !seen.has(e.span.start)) { seen.add(e.span.start); out.push({ id: `n${e.span.start}`, line: e.span.line, start: e.span.start, end: e.span.end, text: src.slice(e.span.start, e.span.end), owner, setting, dim: e.dim, kind: 'number' }); } break;
      case 'vec': e.items.forEach((x, i) => num(x, owner, `${setting} ${'xyz'[i]}`)); break;
      case 'range': num(e.lo, owner, `${setting} from`); num(e.hi, owner, `${setting} to`); break;
      case 'un': num(e.e, owner, setting); break; case 'bin': num(e.a, owner, setting); num(e.b, owner, setting); break;
      case 'call': e.args.forEach((x) => num(x, owner, setting)); e.named.forEach((x) => num(x.value, owner, x.name)); break; case 'field': num(e.obj, owner, setting); break;
    }
  };
  const el = (n: ElementNode, where: string) => {
    const name = n.name ?? n.type; for (const q of n.props) num(q.value, name, q.name);
    const k = p.kindOf(n.type); if (where === 'robot' && k && ['Servo', 'Motor', 'Gripper'].includes(k) && p.parts.has(n.type)) out.push({ id: `t${n.typeSpan.start}`, line: n.typeSpan.line, start: n.typeSpan.start, end: n.typeSpan.end, text: n.type, owner: name, setting: 'type', dim: D.none, kind: 'part' });
    n.children.forEach((c) => el(c, where));
  };
  const stmt = (s: Stmt, owner: string) => { for (const [k, v] of Object.entries(s)) { if (k === 'span' || k === 'nameSpan') continue; if (Array.isArray(v)) v.forEach((x) => { if (x && typeof x === 'object') { if ('value' in x && 'name' in x) num(x.value, owner, x.name); else if (isStmt(x)) stmt(x, owner); else if ('span' in x) num(x as Expr, owner, s.k); } }); else if (v && typeof v === 'object' && 'k' in v) num(v as Expr, owner, s.k === 'let' ? s.name : s.k === 'assign' && s.target.k === 'field' ? s.target.name : `${s.k} ${k}`); } };
  for (const d of prog.decls) switch (d.k) {
    case 'robot': for (const q of d.props) num(q.value, q.path.length > 1 ? q.path[0] : d.name, q.name); for (const s of d.swaps) { for (const q of s.props) num(q.value, s.name, q.name); } d.children.forEach((c) => el(c, 'robot')); break;
    case 'part': for (const q of d.props) num(q.value, d.name, q.name); break;
    case 'scene': for (const q of d.props) num(q.value, d.name, q.name); d.children.forEach((c) => el(c, 'scene')); break;
    case 'let': num(d.value, d.name, 'let'); break; case 'fn': num(d.body, d.name, 'formula'); break;
    case 'behavior': for (const q of d.params) if (q.def) num(q.def, d.name, q.name); d.body.forEach((s) => stmt(s, d.name)); break;
  }
  return out;
}
const STMT = new Set(['let', 'assign', 'move', 'turn', 'drive', 'steer', 'open', 'close', 'stop', 'wait', 'if', 'while', 'repeat', 'every', 'for', 'together', 'do', 'say', 'fail', 'break', 'return']);
const isStmt = (x: any): x is Stmt => STMT.has(x.k) && 'span' in x;
/** The same literal, scaled, in the unit it was written in. */
export function scaled(text: string, f: number): string {
  const m = /^([\d_]+(?:\.\d+)?(?:[eE][+-]?\d+)?)(\s*)(.*)$/.exec(text.replace(/^-/, '')); if (!m) return text; const v = Number(m[1].replace(/_/g, '')) * f;
  return `${text.startsWith('-') ? '-' : ''}${Number(v.toPrecision(v >= 100 ? 3 : 2))}${m[2]}${m[3]}`;
}
const splice = (src: string, s: { start: number; end: number }, text: string) => src.slice(0, s.start) + text + src.slice(s.end);

// ---- the experiments --------------------------------------------------------------------
/** Small, fixed changes of the world: gravity, floor friction, weight and place of loose objects, sensor noise. */
function nudged(p: Project, scene: string | undefined, i: number): Overrides {
  const s = p.scene(scene)!, o: Overrides = new Map(), f = [1, -1, 0.6, -0.6][i % 4], g = [1, 1, -1, -1][i % 4];
  o.set('gravity', (s.props.gravity.v as number) * (1 + 0.01 * f)); o.set('floor.grip', s.floor.friction * (1 - 0.06 * g));
  for (const x of s.objects) if (x.mass > 0) { o.set(`${x.name}.mass`, x.mass * (1 + 0.04 * f)); const a = x.props.at.v as [number, number, number]; o.set(`${x.name}.at`, [a[0] + 0.002 * f, a[1] + 0.002 * g, a[2]]); }
  return o;
}
export interface Trial { result: VerifyResult; events: PhysicalEvent[]; activeLine?: number; /** passed here and in every nudged world */ solid: boolean; runs: number }
/** Run a version of the program. Undefined when it is not a valid program. */
export function trial(src: string, file: string | undefined, title: string, seed: number, nudges: number): Trial | undefined {
  const q = new Project(src, file); if (!q.ok) return undefined; const v = q.verifies.find((x) => x.title === title); if (!v) return undefined;
  const c = new Check(q, v, seed, undefined, true), rec = new Recorder(); c.recorder = rec; const r = c.run(); let solid = r.ok, runs = 1;
  if (r.error) rec.events.push({ kind: 'gave_up', t: r.error.at, who: v.run?.name ?? '', what: r.error.message, line: r.error.span?.line });
  for (let i = 0; i < nudges && solid; i++) { runs++; solid = new Check(q, v, seed + 1 + i, nudged(q, v.scene, i), true).run().ok; }
  return { result: r, events: rec.events.sort((a, b) => a.t - b.t), activeLine: rec.activeLine, solid, runs };
}
/** Changes that are tried on every suspect. */
export const GRID = [0.2, 0.4, 0.67, 0.83, 1.2, 1.5, 2.5, 5];
const isCount = (t: string) => /^\d+$/.test(t);
const changed = (t: string, f: number) => (isCount(t) ? String(Math.max(0, Math.round(Number(t) * f + (f > 1 ? 0.49 : -0.49)))) : scaled(t, f));
export interface Tried { f: number; to: string; solid: boolean; /** symptoms of the failed run that are gone */ relief: number; source: string }
export interface Evidence { suspect: Suspect; tried: Tried[]; influence: boolean }
const key = (e: PhysicalEvent) => `${e.kind}|${e.who}|${e.what ?? ''}`;

/** Everything there is to know about one suspect. */
export function examine(p: Project, v: VerifyDecl, s: Suspect, base: Trial, seed: number, nudges: number, count: (n: number) => void): Evidence {
  const symptoms = new Set(base.events.filter((e) => e.kind !== 'gave_up').map(key)), tried: Tried[] = []; let influence = false;
  const go = (f: number, to: string) => {
    if (to === s.text || tried.some((x) => x.to === to)) return; const source = splice(p.source, s, to), t = trial(source, p.file, v.title, seed, nudges); if (!t) return; count(t.runs);
    if (t.result.hash !== base.result.hash || t.result.error?.message !== base.result.error?.message) influence = true;
    const left = new Set(t.events.map(key)); tried.push({ f, to, solid: t.solid, relief: symptoms.size ? [...symptoms].filter((k) => !left.has(k)).length / symptoms.size : 1, source });
  };
  if (s.kind === 'part') { const kind = p.kindOf(s.text)!, k = kind === 'Gripper' ? 'force' : 'stall', now = p.partNumber(s.text, k); for (const n of [...p.parts.keys()].filter((x) => x !== s.text && p.kindOf(x) === kind && p.partNumber(x, k) > now * 1.05).sort((a, b) => p.partNumber(a, k) - p.partNumber(b, k))) go(p.partNumber(n, k) / now, n); return { suspect: s, tried, influence }; }
  // A number that is five times too big may do the same harm at three times, so the extremes are tried as well.
  for (const f of [0.67, 1.5, 0.2, 5]) go(f, changed(s.text, f));
  if (influence) for (const f of GRID) go(f, changed(s.text, f));
  tried.sort((a, b) => a.f - b.f); return { suspect: s, tried, influence };
}
/**
 * Orders the suspects. The widest repair comes first: when a number is wrong, a whole stretch of better values works,
 * while a number that only makes up for somebody else's mistake has to be hit exactly. Among equals, the smallest
 * change wins. Chosen on the development programs of research/why, before looking at the held-out ones.
 */
const stretch = (tried: Tried[]) => { let best = 0, n = 0; for (const t of tried) { n = t.solid ? n + 1 : 0; if (n > best) best = n; } return best; };
export function rank(ev: Evidence[]): Cause[] {
  const out: Cause[] = [];
  for (const e of ev) { const ok = e.tried.filter((t) => t.solid).sort((a, b) => Math.abs(Math.log(a.f)) - Math.abs(Math.log(b.f)))[0]; if (!ok) continue; const near = e.tried.filter((t) => !t.solid && t.f > 1 === ok.f > 1 && Math.abs(Math.log(t.f)) < Math.abs(Math.log(ok.f))).map((t) => t.f).sort((a, b) => Math.abs(Math.log(b)) - Math.abs(Math.log(a)))[0] ?? 1; out.push({ suspect: e.suspect, from: e.suspect.text, to: ok.to, f: ok.f, miss: near, cost: Math.abs(Math.log(ok.f)), width: stretch(e.tried), source: ok.source }); }
  return out.sort((a, b) => b.width - a.width || a.cost - b.cost || a.suspect.line - b.suspect.line);
}
export interface WhyOptions { seed?: number; keep?: number; /** nudged worlds a repair must survive */ nudges?: number }
/** A generator, so an editor can stay responsive. Yields the share of suspects examined. */
export function* why(p: Project, v: VerifyDecl, opt: WhyOptions = {}): Generator<number, Explanation | undefined, void> {
  const seed = opt.seed ?? 1, keep = opt.keep ?? 3, nudges = opt.nudges ?? 2; let runs = 1; const base = trial(p.source, p.file, v.title, seed, 0); if (!base || base.result.ok) return undefined;
  const all = suspects(p), ev: Evidence[] = []; let i = 0; for (const s of all) { ev.push(examine(p, v, s, base, seed, nudges, (n) => { runs += n; })); yield ++i / all.length; }
  // The experiments stop at the first broken claim. To tell the story, the failed run is played to its end once.
  const c = new Check(p, v, seed), rec = new Recorder(); c.recorder = rec; const r = c.run(); runs++;
  const lost = r.claims.filter((x) => !x.ok), broken = lost.filter((x) => /^(always|never)/.test(x.text)).sort((a, b) => (a.at ?? 0) - (b.at ?? 0))[0], bad = broken ?? lost[0], at = r.error?.at ?? broken?.at ?? r.time;
  if (r.error) rec.events.push({ kind: 'gave_up', t: r.error.at, who: v.run?.name ?? '', what: r.error.message, line: r.error.span?.line });
  const causes = rank(ev).slice(0, keep); for (const c of causes) runs += refine(p, v, c, seed, nudges);
  return { verify: v.title, failed: r.error?.message ?? bad?.text ?? '', at, events: rec.events.sort((a, b) => a.t - b.t), causes, cleared: ev.filter((e) => !e.influence).length, suspects: all.length, runs, activeLine: rec.activeLine };
}
/** Move the repair from the grid towards the smallest change that still holds. */
function refine(p: Project, v: VerifyDecl, c: Cause, seed: number, nudges: number): number {
  if (c.suspect.kind === 'part' || isCount(c.from)) return 0; let good = Math.log(c.f), bad = Math.log(c.miss), runs = 0;
  for (let i = 0; i < 3; i++) { const mid = (good + bad) / 2, to = changed(c.from, Math.exp(mid)); if (to === c.to || to === c.from) break; const t = trial(splice(p.source, c.suspect, to), p.file, v.title, seed, nudges); runs += t?.runs ?? 0; if (t?.solid) { good = mid; c.to = to; c.source = splice(p.source, c.suspect, to); } else bad = mid; }
  return runs;
}
export function whyNow(p: Project, v: VerifyDecl, opt?: WhyOptions) { const g = why(p, v, opt); let x = g.next(); while (!x.done) x = g.next(); return x.value; }

// ---- in words ----------------------------------------------------------------------------
/** Bangla genitive: কেজি becomes কেজির, গ্রাম becomes গ্রামের. */
const of = (s: string) => (/[িী]$/.test(s) ? `${s}র` : /(গ্রাম|মিটার|সেকেন্ড|নিউটন)$/.test(s) ? `${s}ের` : `${s}-এর`);
export const bnDigits = (s: string) => s.replace(/\d/g, (d) => '০১২৩৪৫৬৭৮৯'[Number(d)]);
const BN_UNIT: [RegExp, string][] = [[/deg\/s/g, ' ডিগ্রি/সেকেন্ড'], [/m\/s/g, ' মিটার/সেকেন্ড'], [/deg/g, ' ডিগ্রি'], [/kgcm/g, ' কেজি-সেমি'], [/kg/g, ' কেজি'], [/cm/g, ' সেমি'], [/mm/g, ' মিমি'], [/Nm/g, ' নিউটন-মিটার'], [/ms/g, ' মিলিসেকেন্ড'], [/(?<=\d ?)g(?![a-z])/g, ' গ্রাম'], [/(?<=\d ?)m(?![a-z])/g, ' মিটার'], [/(?<=\d ?)s(?![a-z])/g, ' সেকেন্ড'], [/(?<=\d ?)N(?![a-z])/g, ' নিউটন']];
export const bnValue = (s: string) => bnDigits(BN_UNIT.reduce((a, [r, t]) => a.replace(r, t), s)).replace(/ {2,}/g, ' ');
const BN_SET: Record<string, string> = { length: 'দৈর্ঘ্য', mass: 'ভর', size: 'মাপ', diameter: 'ব্যাস', payload: 'বোঝা', stall: 'সর্বোচ্চ টর্ক', speed: 'গতি', grip: 'ঘর্ষণ', force: 'চাপ', opening: 'হাতের ফাঁক', home: 'শুরুর কোণ', gravity: 'মাধ্যাকর্ষণ', at: 'অবস্থান', range: 'সীমা', height: 'উচ্চতা', 'turn to': 'ঘোরার কোণ', 'turn over': 'ঘোরার সময়', 'move over': 'যাওয়ার সময়', 'drive speed': 'চলার গতি', 'drive dist': 'চলার দূরত্ব', 'wait time': 'অপেক্ষার সময়', finger: 'আঙুলের দৈর্ঘ্য', type: 'পার্ট', 'if cond': 'শর্ত', 'while cond': 'শর্ত', 'steer turning': 'ঘোরার গতি', 'steer speed': 'চলার গতি', angle: 'কোণ', let: 'মান', formula: 'সূত্র', 'every period': 'সময়ের ব্যবধান', 'move to': 'লক্ষ্যের অবস্থান', 'repeat times': 'কতবার', 'turn by': 'ঘোরার কোণ', wait: 'অপেক্ষার সময়' };
const EV_BN: Record<EventKind, (e: PhysicalEvent) => string> = { tipped: (e) => `${e.who} উল্টে পড়ে গেছে`, collided: (e) => `${e.who} গিয়ে ${e.what}-এ ধাক্কা খেয়েছে`, dropped: (e) => `${e.who} থেকে ${e.what} পিছলে পড়ে গেছে`, overloaded: (e) => `${e.who}-এর বিদ্যুৎ সরবরাহে কুলায়নি`, saturated: (e) => `${e.who} মোটর পুরো শক্তি দিয়েও পারছিল না`, slipped: (e) => `${e.who}-এর চাকা পিছলেছে`, sliding: (e) => `${e.who} ধরে থাকলেও ${e.what} পিছলে যাচ্ছিল`, gave_up: (e) => `${e.who} কাজটা মাঝপথে থেমে গেছে` };
const EV_EN: Record<EventKind, (e: PhysicalEvent) => string> = { tipped: (e) => `${e.who} fell over`, collided: (e) => `${e.who} hit ${e.what}`, dropped: (e) => `${e.what} slipped out of ${e.who}`, overloaded: (e) => `${e.who} asked its supply for too much current`, saturated: (e) => `${e.who} pushed with full force and could not keep up`, slipped: (e) => `the wheels of ${e.who} slipped`, sliding: (e) => `${e.what} was sliding in the grip of ${e.who}`, gave_up: (e) => `${e.who} gave up: ${e.what}` };

export function tell(x: Explanation, lang: 'bn' | 'en'): { what: string; cause: string; fix: string; proof: string; others: string[] } {
  const bn = lang === 'bn', ev = x.events.length > 2 ? [x.events[0], x.events[x.events.length - 1]] : x.events, num = (s: string) => (bn ? bnValue(s) : s), T = (t: number) => (bn ? `${bnDigits(t.toFixed(1))} সেকেন্ডে` : `at ${show(t, D.time)}`), set = (s: Suspect) => (bn ? s.setting.split(' ').map((w, i, a) => (i === 0 ? BN_SET[a.slice(0, 2).join(' ')] ?? BN_SET[w] ?? w : BN_SET[a.slice(0, 2).join(' ')] ? '' : w)).join(' ').trim() : s.setting);
  const what = ev.length ? ev.map((e) => `${(bn ? EV_BN : EV_EN)[e.kind](e)} (${T(e.t)})`).join(bn ? '। তারপর ' : ', then ') : bn ? `শর্ত পূরণ হয়নি: ${x.failed}` : `not true: ${x.failed}`;
  const c = x.causes[0]; if (!c) return { what, cause: bn ? 'একটি সংখ্যা বা একটি পার্ট বদলে এটা ঠিক করা যায়নি। কারণ একাধিক হতে পারে।' : 'No single number or part repairs this. There may be more than one cause.', fix: '', proof: bn ? `${bnDigits(String(x.runs))} বার চালিয়ে দেখা হয়েছে।` : `${x.runs} runs were tried.`, others: [] };
  const line = (s: Suspect) => (bn ? `লাইন ${bnDigits(String(s.line))}` : `line ${s.line}`);
  const say = (k: Cause) => (k.suspect.kind === 'part' ? (bn ? `${line(k.suspect)}, ${k.suspect.owner}: ${k.from} যথেষ্ট শক্তিশালী নয়` : `${line(k.suspect)}, ${k.suspect.owner}: ${k.from} is not strong enough`) : bn ? `${line(k.suspect)}, ${k.suspect.owner}-এর ${set(k.suspect)} ${num(k.from)}` : `${line(k.suspect)}, ${set(k.suspect)} of ${k.suspect.owner} is ${k.from}`);
  return { what, cause: say(c), fix: bn ? `${of(num(c.from))} বদলে ${num(c.to)} দিন` : `Use ${c.to} instead of ${c.from}`, proof: bn ? `এই বদলটা করে আবার চালানো হয়েছে, সব শর্ত পূরণ হয়। মোট ${bnDigits(String(x.runs))} বার চালানো হয়েছে; ${bnDigits(String(x.suspects))}টির মধ্যে ${bnDigits(String(x.cleared))}টি সংখ্যা ও পার্টের কোনো প্রভাবই ছিল না।` : `This change was run again and every claim holds. ${x.runs} runs in all; ${x.cleared} of ${x.suspects} numbers and parts had no influence at all.`, others: x.causes.slice(1).map((k) => `${say(k)} ${bn ? '→' : '->'} ${num(k.to)}`) };
}
