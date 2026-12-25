/** Runs verify and stress blocks: temporal claims with margins, and seeded variation of the world. */
import type { Claim, Expr, StressDecl, VerifyDecl } from '../lang/ast';
import { RoboError, type Span } from '../lang/diagnostics';
import type { Env, Val } from '../lang/eval';
import { evaluate } from '../lang/eval';
import { D, percent, show, type Dim } from '../lang/units';
import { Rng } from '../engine/dmath';
import type { Overrides } from '../model/build';
import { cmpDim } from '../lang/types';
import { varied, VERSION, type Project } from '../project';
import type { Interp, Task } from '../runtime/interp';
import type { LogEntry, Sim } from '../runtime/sim';
import { sha256, Sha256 } from './sha256';

/** How true something is: positive holds, negative fails. `rel` compares unlike quantities, `raw` has a unit. */
interface Margin { ok: boolean; rel: number; raw?: number; dim?: Dim; pct?: boolean }
const INF = 1e30;
function robust(e: Expr, env: Env): Margin {
  if (e.k === 'un' && e.op === 'not') { const m = robust(e.e, env); return { ...m, ok: !m.ok, rel: -m.rel, raw: m.raw === undefined ? undefined : -m.raw }; }
  if (e.k === 'bin') {
    if (e.op === 'and') { const a = robust(e.a, env), b = robust(e.b, env); return a.rel <= b.rel ? a : b; }
    if (e.op === 'or') { const a = robust(e.a, env), b = robust(e.b, env); return a.rel >= b.rel ? a : b; }
    if (['<', '<=', '>', '>='].includes(e.op)) {
      const a = evaluate(e.a, env) as number, b = evaluate(e.b, env) as number, raw = e.op[0] === '<' ? b - a : a - b, ok = e.op === '<' ? a < b : e.op === '<=' ? a <= b : e.op === '>' ? a > b : a >= b;
      const scale = Math.max(Math.abs(e.b.k === 'num' ? b : e.a.k === 'num' ? a : b), 1e-3);
      return { ok, raw, rel: raw / scale, dim: cmpDim.get(e), pct: (e.a.k === 'num' && e.a.unit === '%') || (e.b.k === 'num' && e.b.unit === '%') };
    }
  }
  const v = evaluate(e, env) as boolean; return { ok: v, rel: v ? INF : -INF };
}

export interface ClaimResult { text: string; ok: boolean; at?: number; margin?: string; note?: string; span: Span; rel: number; /** signed distance to the edge, in SI units; positive holds */ raw?: number; dim?: Dim; pct?: boolean }
export interface VerifyResult { title: string; ok: boolean; claims: ClaimResult[]; error?: { message: string; fix?: string; at: number; span?: Span; miss?: number }; time: number; finishedAt?: number; hash: string; log: LogEntry[]; seed: number; /** worst velocity error the contact solver left behind, in m/s */ solver: number }

class Watch {
  private best?: Margin & { t: number }; private worst?: Margin & { t: number }; private last?: Margin; private since = -1; private heldAt = -1; private failAt = -1; private okAt = -1;
  /** An always or never claim that has been broken cannot recover. */
  get lost() { return (this.c.op === 'always' || this.c.op === 'never') && this.failAt >= 0; }
  constructor(private c: Claim, private num: (e?: Expr) => number | undefined) {}
  see(t: number, env: Env) {
    const c = this.c, from = this.num(c.from) ?? 0, to = this.num(c.to) ?? Infinity;
    if (!c.cond || t < from - 1e-9 || t > to + 1e-9) return;
    const by = this.num(c.by); if (c.op === 'eventually' && by !== undefined && t > by + 1e-9) return;
    let m = robust(c.cond, env); if (c.op === 'never') m = { ...m, ok: !m.ok, rel: -m.rel, raw: m.raw === undefined ? undefined : -m.raw };
    this.last = m;
    if (!this.best || m.rel > this.best.rel) this.best = { ...m, t };
    if (!this.worst || m.rel < this.worst.rel) this.worst = { ...m, t };
    if (!m.ok && this.failAt < 0) this.failAt = t;
    if (m.ok) { if (this.since < 0) this.since = t; if (this.okAt < 0) this.okAt = t; const h = this.num(c.hold); if (h !== undefined && this.heldAt < 0 && t - this.since >= h - 1e-9) this.heldAt = this.since; } else this.since = -1;
  }
  result(finishedAt: number | undefined, end: number): ClaimResult {
    const c = this.c, base = { text: c.text, span: c.span }, m = (x?: Margin) => (x?.raw === undefined ? undefined : x.pct ? percent(Math.abs(x.raw)) : show(Math.abs(x.raw), x.dim ?? D.none));
    const u = (x: Margin) => ({ raw: x.raw, dim: x.dim, pct: x.pct });
    if (c.op === 'finishes') { const by = this.num(c.by)!, ok = finishedAt !== undefined && finishedAt <= by + 1e-9; return { ...base, ok, at: finishedAt, rel: ok ? 1 : -1, note: finishedAt === undefined ? `still running after ${show(end, D.time)}` : `finished at ${show(finishedAt, D.time)}` }; }
    if (!this.last || !this.worst || !this.best) return { ...base, ok: false, rel: -1, note: 'the run ended before this could be judged' };
    if (c.op === 'finally') return { ...base, ok: this.last.ok, at: end, margin: m(this.last), rel: this.last.rel, ...u(this.last) };
    if (c.op === 'eventually') {
      if (c.hold) { const ok = this.heldAt >= 0; return { ...base, ok, at: ok ? this.heldAt : undefined, margin: m(this.best), rel: ok ? this.best.rel : -Math.abs(this.best.rel), ...u(this.best), note: ok ? undefined : 'never held long enough' }; }
      return { ...base, ok: this.okAt >= 0, at: this.okAt >= 0 ? this.okAt : this.best.t, margin: m(this.best), rel: this.best.rel, ...u(this.best) };
    }
    return { ...base, ok: this.failAt < 0, at: this.failAt >= 0 ? this.failAt : this.worst.t, margin: m(this.worst), rel: this.worst.rel, ...u(this.worst), note: this.failAt >= 0 && this.worst.t !== this.failAt ? `worst at ${show(this.worst.t, D.time)}` : undefined };
  }
}

/** One run of a verify block, advanced a tick at a time so an editor can draw it. */
export class Check {
  sim: Sim; interp: Interp; private task?: Task; private watches: Watch[]; private limit: number; private env: Env;
  private hash = new Sha256(); done = false; finishedAt?: number; error?: VerifyResult['error'];
  /** What went wrong physically, in the order it happened. Filled when a recorder is attached. */
  recorder?: { see(sim: Sim, interp: Interp): void };
  constructor(private p: Project, public v: VerifyDecl, public seed = 1, overrides?: Overrides, private quick = false, fine = 1) {
    ({ sim: this.sim, interp: this.interp } = p.simulate(v.scene, overrides, seed, fine));
    this.env = this.interp.env([]);
    const num = (e?: Expr) => (e ? (evaluate(e, this.env) as number) : undefined);
    this.watches = v.claims.map((c) => new Watch(c, num));
    this.limit = num(v.limit) ?? (v.run ? 30 : 3);
    if (v.run) this.task = this.interp.run(v.run.name, v.run.args.map((a) => evaluate(a, this.env)), Object.fromEntries(v.run.named.map((a) => [a.name, evaluate(a.value, this.env)])));
    this.look();
  }
  private look() { for (const w of this.watches) w.see(this.sim.time, this.env); for (const x of this.sim.world.state()) this.hash.float(x); }
  step() {
    if (this.done) return;
    if (this.task && this.finishedAt === undefined && !this.error) {
      try { if (this.task.next().done) this.finishedAt = this.sim.time; }
      catch (e) { if (!(e instanceof RoboError)) throw e; this.error = { message: e.message, fix: e.fix, at: this.sim.time, span: e.span, miss: e.miss }; this.sim.say('fail', e.message, e.span); this.done = true; return; }
    }
    this.sim.tick(); this.look(); this.recorder?.see(this.sim, this.interp);
    if (this.quick && this.watches.some((w) => w.lost)) this.done = true;
    const t = this.sim.time;
    if (![...this.sim.world.state()].every((x) => x === x && Math.abs(x) < 1e6)) { this.error = { message: 'The simulation became unstable.', fix: 'Try a smaller time step in the scene: step: 0.5ms', at: t }; this.done = true; }
    if (t >= this.limit - 1e-9 || (this.finishedAt !== undefined && t >= this.finishedAt + 1 - 1e-9)) this.done = true;
  }
  result(): VerifyResult {
    const claims = this.watches.map((w) => w.result(this.finishedAt, this.sim.time));
    return { title: this.v.title, ok: !this.error && claims.every((c) => c.ok), claims, error: this.error, time: this.sim.time, finishedAt: this.finishedAt, hash: this.hash.hex(), log: this.sim.log, seed: this.seed, solver: this.sim.world.worstResidual };
  }
  run(): VerifyResult { while (!this.done) this.step(); return this.result(); }
}
export const verify = (p: Project, v: VerifyDecl, seed = 1, o?: Overrides) => new Check(p, v, seed, o).run();

/** Whether the answer depends on the time step: the same check again with 2 and 4 physics steps for every one. */
export interface Convergence { title: string; same: boolean; verdicts: boolean[]; /** `drift` is the largest change of a margin; `tight` means the time step could decide this claim */ claims: { text: string; drift?: number; margin?: number; tight: boolean; shown?: string }[] }
export function converge(p: Project, v: VerifyDecl, seed = 1): Convergence {
  const [a, b, c] = [1, 2, 4].map((fine) => new Check(p, v, seed, undefined, false, fine).run());
  const claims = a.claims.map((k, i) => {
    const kb = b.claims[i], kc = c.claims[i], flips = k.ok !== kb.ok || k.ok !== kc.ok; if (k.raw === undefined || kb.raw === undefined || kc.raw === undefined || !k.dim) return { text: k.text, tight: flips };
    const drift = Math.max(Math.abs(k.raw - kc.raw), Math.abs(kb.raw - kc.raw)), f = (x: number) => (k.pct ? percent(x) : show(x, k.dim!));
    return { text: k.text, drift, margin: k.raw, tight: flips || drift > Math.abs(k.raw), shown: `${f(Math.abs(k.raw))} ${k.ok ? 'to spare' : 'short'}, moves by ${f(drift)}` };
  });
  return { title: v.title, same: a.ok === b.ok && b.ok === c.ok, verdicts: [a.ok, b.ok, c.ok], claims };
}

export interface StressRun { ok: boolean; seed: number; values: Record<string, Val>; shown: Record<string, string>; failed?: string; result: VerifyResult }
export interface StressResult { title: string; ok: boolean; passed: number; runs: StressRun[]; require: number; worst?: { text: string; margin?: string; run: number }; blame?: { path: string; text: string } }
export function* stress(p: Project, s: StressDecl): Generator<StressRun, StressResult, void> {
  const env: Env = { get: (n) => p.lets.get(n), fn: (n) => p.fns.get(n) }, n = (e: Expr | undefined, d: number) => (e ? (evaluate(e, env) as number) : d);
  const v = s.of !== undefined ? p.verifies.find((x) => x.title === s.of)! : p.verifies[0], scene = p.scene(v.scene)!;
  const N = Math.max(1, Math.floor(n(s.runs, 20))), seed = Math.floor(n(s.seed, 1)), req = n(s.require, 1), rng = new Rng(seed), runs: StressRun[] = [];
  const vars = s.vary.map((x) => ({ x, base: varied(scene, x.path)!, key: x.path.join('.'), perm: [] as number[] }));
  // Latin hypercube: every variable visits each of its N slices exactly once
  for (const q of vars) { q.perm = Array.from({ length: N }, (_, i) => i); for (let i = N - 1; i > 0; i--) { const j = Math.floor(rng.next() * (i + 1)); [q.perm[i], q.perm[j]] = [q.perm[j], q.perm[i]]; } }
  for (let i = 0; i < N; i++) {
    const o: Overrides = new Map(), shown: Record<string, string> = {}, values: Record<string, Val> = {};
    for (const { x, base, key, perm } of vars) {
      const u = () => rng.next(), slice = (perm[i] + u()) / N; let val: Val;
      if (x.range) { const r = evaluate(x.range, env) as { lo: number; hi: number }; val = r.lo + (r.hi - r.lo) * slice; }
      else { const w = evaluate(x.by!, env); if (Array.isArray(base.v)) { const b = base.v, sp = Array.isArray(w) ? w : [w as number, w as number, 0]; val = [b[0] + sp[0] * (2 * slice - 1), b[1] + sp[1] * (2 * u() - 1), b[2] + sp[2] * (2 * u() - 1)]; } else val = (base.v as number) + (w as number) * (2 * slice - 1); }
      o.set(key, val); values[key] = val; shown[key] = Array.isArray(val) ? `(${val.map((c) => show(c, base.d)).join(', ')})` : show(val as number, base.d);
    }
    const rs = (seed * 7919 + i * 104729) >>> 0, result = verify(p, v, rs, o), run: StressRun = { ok: result.ok, seed: rs, values, shown, failed: result.error?.message ?? result.claims.find((c) => !c.ok)?.text, result };
    runs.push(run); yield run;
  }
  const passed = runs.filter((r) => r.ok).length;
  let worst: StressResult['worst'], wr = Infinity;
  runs.forEach((r, i) => r.result.claims.forEach((c) => { if (c.rel < wr && c.margin) { wr = c.rel; worst = { text: c.text, margin: `${c.ok ? 'only' : 'missed by'} ${c.margin}${c.ok ? ' to spare' : ''}`, run: i + 1 }; } }));
  return { title: s.title, ok: passed >= req * N - 1e-9, passed, runs, require: req, worst, blame: blame(runs, vars.map((q) => ({ key: q.key, d: q.base.d }))) };
}
/** The varied number that best separates the failed runs from the passed ones. */
function blame(runs: StressRun[], vars: { key: string; d: Dim }[]): StressResult['blame'] {
  const bad = runs.filter((r) => !r.ok), good = runs.filter((r) => r.ok);
  if (bad.length < 2 || good.length < 2) return undefined;
  let best: { s: number; path: string; text: string } | undefined;
  for (const { key, d } of vars) {
    if (typeof runs[0].values[key] !== 'number') continue;
    const xs = runs.map((r) => ({ v: r.values[key] as number, ok: r.ok })).sort((a, b) => a.v - b.v);
    for (let i = 1; i < xs.length; i++) for (const above of [true, false]) {
      const hit = xs.filter((x, j) => (above ? j >= i : j < i) === !x.ok).length / xs.length;
      if (hit > (best?.s ?? 0.8)) { const cut = (xs[i - 1].v + xs[i].v) / 2; best = { s: hit, path: key, text: `Failures go together with ${key} ${above ? 'above' : 'below'} ${show(cut, d)} (explains ${Math.round(hit * 100)}% of the runs).` }; }
    }
  }
  return best && { path: best.path, text: best.text };
}

// ---- receipts -----------------------------------------------------------------
export interface Receipt { robogl: string; source: string; runs: { verify: string; seed: number; passed: boolean; time: number; trace: string }[] }
export const normalise = (s: string) => s.replace(/\r\n/g, '\n').trimEnd() + '\n';
export function receipt(p: Project, results: VerifyResult[]): Receipt {
  return { robogl: VERSION, source: sha256(normalise(p.source)), runs: results.map((r) => ({ verify: r.title, seed: r.seed, passed: r.ok, time: Math.round(r.time * 1e6) / 1e6, trace: r.hash })) };
}
