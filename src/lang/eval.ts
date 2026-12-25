import type { Expr } from './ast';
import * as dm from '../engine/dmath';
import { add, cross, norm, scale, sub, type V3 } from '../engine/m3';
import { DIRECTIONS } from '../model/kinds';
import { RoboError } from './diagnostics';

export type Val = number | boolean | string | V3 | { lo: number; hi: number } | EntityVal;
/** The running side of an entity. */
export interface EntityVal { entity: true; path: string; get(name: string): Val; call(name: string, args: Val[]): Val }
export interface Env {
  get(name: string): Val | undefined;
  fn(name: string): { params: { name: string }[]; body: Expr } | undefined;
  random?(): number;
  touching?(a: EntityVal, b: EntityVal): boolean;
  holds?(a: EntityVal, b: EntityVal): boolean;
}
const isVec = (v: Val): v is V3 => Array.isArray(v);
const isEnt = (v: Val): v is EntityVal => typeof v === 'object' && 'entity' in v;
const pos = (v: Val): V3 => (isEnt(v) ? (v.get('position') as V3) : (v as V3));

/** Evaluate a checked expression. Types have been verified before, so this trusts them. */
export function evaluate(e: Expr, env: Env): Val {
  switch (e.k) {
    case 'num': return e.value;
    case 'str': return e.value;
    case 'bool': return e.value;
    case 'name': {
      const v = env.get(e.name);
      if (v !== undefined) return v;
      if (DIRECTIONS[e.name]) return DIRECTIONS[e.name];
      throw new RoboError('T103', `Nothing here is called "${e.name}".`, e.span);
    }
    case 'vec': return e.items.map((i) => evaluate(i, env) as number) as V3;
    case 'range': return { lo: evaluate(e.lo, env) as number, hi: evaluate(e.hi, env) as number };
    case 'un': { const v = evaluate(e.e, env); return e.op === 'not' ? !v : isVec(v) ? scale(v, -1) : -(v as number); }
    case 'field': {
      const o = evaluate(e.obj, env);
      if (isVec(o)) return o[e.name === 'x' ? 0 : e.name === 'y' ? 1 : 2];
      return (o as EntityVal).get(e.name);
    }
    case 'bin': {
      if (e.op === 'and') return !!evaluate(e.a, env) && !!evaluate(e.b, env);
      if (e.op === 'or') return !!evaluate(e.a, env) || !!evaluate(e.b, env);
      const a = evaluate(e.a, env), b = evaluate(e.b, env);
      switch (e.op) {
        case '+': return isVec(a) ? add(a, b as V3) : (a as number) + (b as number);
        case '-': return isVec(a) ? sub(a, b as V3) : (a as number) - (b as number);
        case '*': return isVec(a) ? scale(a, b as number) : isVec(b) ? scale(b, a as number) : (a as number) * (b as number);
        case '/': return isVec(a) ? scale(a, 1 / (b as number)) : (a as number) / (b as number);
        case '^': { let r = 1; const n = Math.abs(b as number); for (let i = 0; i < n; i++) r *= a as number; return (b as number) < 0 ? 1 / r : r; }
        case '<': return (a as number) < (b as number);
        case '<=': return (a as number) <= (b as number);
        case '>': return (a as number) > (b as number);
        case '>=': return (a as number) >= (b as number);
        case '==': return isEnt(a) && isEnt(b) ? a.path === b.path : a === b;
        case '!=': return isEnt(a) && isEnt(b) ? a.path !== b.path : a !== b;
      }
      throw new RoboError('L001', `Unknown operator ${e.op}`, e.span);
    }
    case 'call': {
      if (e.fn.k === 'field') { const o = evaluate(e.fn.obj, env) as EntityVal; return o.call(e.fn.name, e.args.map((a) => evaluate(a, env))); }
      const f = (e.fn as { name: string }).name, user = env.fn(f);
      const A = e.args.map((a) => evaluate(a, env));
      if (user) return evaluate(user.body, { ...env, fn: env.fn, get: (n) => { const i = user.params.findIndex((p) => p.name === n); return i >= 0 ? A[i] : env.get(n); } });
      const x = A[0] as number, y = A[1] as number;
      switch (f) {
        case 'sin': return dm.sin(x); case 'cos': return dm.cos(x); case 'tan': return dm.tan(x);
        case 'asin': return dm.asin(x); case 'acos': return dm.acos(x); case 'atan2': return dm.atan2(x, y);
        case 'sqrt': return Math.sqrt(Math.max(0, x)); case 'abs': return Math.abs(x); case 'sign': return x > 0 ? 1 : x < 0 ? -1 : 0;
        case 'floor': return Math.floor(x); case 'round': return Math.floor(x + 0.5); case 'mod': return x - y * Math.floor(x / y); case 'wrap': return dm.wrapAngle(x);
        case 'min': return (A as number[]).reduce((a, b) => (b < a ? b : a)); case 'max': return (A as number[]).reduce((a, b) => (b > a ? b : a)); case 'clamp': return dm.clamp(x, y, A[2] as number);
        case 'length': return norm(A[0] as V3); case 'distance': return norm(sub(pos(A[0]), pos(A[1]))); case 'flat': { const p = pos(A[0]); return [p[0], p[1], 0]; }
        case 'random': return x + (y - x) * (env.random?.() ?? 0.5);
        case 'touching': return env.touching?.(A[0] as EntityVal, A[1] as EntityVal) ?? false;
        case 'holds': return env.holds?.(A[0] as EntityVal, A[1] as EntityVal) ?? false;
      }
      throw new RoboError('T103', `There is no function called "${f}".`, e.span);
    }
  }
}
export { cross };
