import type { Expr } from './ast';
import { closest, Diagnostics, type Span } from './diagnostics';
import { D, dimExample, dimName, divDim, mulDim, powDim, sameDim, type Dim } from './units';

/** Static types. `ratio` marks length/length and the like, which may stand for an angle (v / r is a turning speed). */
export type Ty =
  | { k: 'num'; d: Dim; ratio?: boolean; zero?: boolean; bare?: boolean }
  | { k: 'vec'; d: Dim; zero?: boolean }
  | { k: 'range'; d: Dim }
  | { k: 'bool' } | { k: 'text' } | { k: 'none' }
  | { k: 'ref'; ref: Entity }
  | { k: 'any' };

/** Something with a name in a scene: a robot, one of its parts, or an object. */
export interface Entity {
  kind: 'robot' | 'part' | 'object';
  /** e.g. arm.elbow */
  path: string;
  field(name: string): FieldInfo | undefined;
  method(name: string): MethodInfo | undefined;
  names(): string[];
}
export interface FieldInfo {
  ty: Ty;
  /** sensed: a real robot could know it. truth: only the simulator knows. */
  sense: 'sensed' | 'truth' | 'const';
  why?: string; // for truth: what is missing
  code?: string;
}
export interface MethodInfo extends FieldInfo { params: ('entity' | Dim)[] }

export const num = (d: Dim): Ty => ({ k: 'num', d });
export const vec = (d: Dim): Ty => ({ k: 'vec', d });
export const BOOL: Ty = { k: 'bool' };
export const TEXT: Ty = { k: 'text' };
export const ANY: Ty = { k: 'any' };

export function tyName(t: Ty): string {
  switch (t.k) {
    case 'num': return t.bare ? 'a number without a unit' : dimName(t.d);
    case 'vec': return `a position or direction (three values, each ${dimName(t.d)})`;
    case 'range': return `a range (each end ${dimName(t.d)})`;
    case 'bool': return 'yes or no';
    case 'text': return 'text';
    case 'ref': return t.ref.path;
    case 'none': return 'nothing';
    default: return 'a value';
  }
}
export function fits(t: Ty, d: Dim): boolean {
  if (t.k === 'any') return true;
  if (t.k !== 'num') return false;
  if (t.zero) return true;
  if (sameDim(t.d, d)) return true;
  // a ratio of like quantities can stand for an angle: v / r is in rad/s
  return !!t.ratio && d[4] === 1 && t.d[4] === 0 && sameDim([t.d[0], t.d[1], t.d[2], t.d[3], 1], d);
}

export interface TypeScope {
  lookup(name: string): Ty | undefined;
  names(): string[];
  fn(name: string): { params: { name: string }[]; body: Expr } | undefined;
  /** Called whenever an entity's field is read. */
  onRead?(e: Entity, field: string, info: FieldInfo, span: Span): void;
  depth?: number;
}

export const FUNCTIONS: Record<string, { sig: string; doc: string }> = {
  sin: { sig: 'sin(angle)', doc: 'Sine.' }, cos: { sig: 'cos(angle)', doc: 'Cosine.' }, tan: { sig: 'tan(angle)', doc: 'Tangent.' },
  asin: { sig: 'asin(number)', doc: 'Angle whose sine this is.' }, acos: { sig: 'acos(number)', doc: 'Angle whose cosine this is.' }, atan2: { sig: 'atan2(y, x)', doc: 'Direction of the point (x, y).' },
  sqrt: { sig: 'sqrt(x)', doc: 'Square root. The unit is halved too.' }, abs: { sig: 'abs(x)', doc: 'Size without sign.' }, sign: { sig: 'sign(x)', doc: '-1, 0 or 1.' },
  min: { sig: 'min(a, b, ...)', doc: 'Smallest value.' }, max: { sig: 'max(a, b, ...)', doc: 'Largest value.' }, clamp: { sig: 'clamp(x, lo, hi)', doc: 'x kept between lo and hi.' },
  floor: { sig: 'floor(number)', doc: 'Round down.' }, round: { sig: 'round(number)', doc: 'Round to the nearest whole number.' }, mod: { sig: 'mod(a, b)', doc: 'Remainder.' }, wrap: { sig: 'wrap(angle)', doc: 'The same angle between -180deg and 180deg.' },
  length: { sig: 'length(vector)', doc: 'Length of a vector.' }, distance: { sig: 'distance(a, b)', doc: 'Distance between two positions or things.' }, flat: { sig: 'flat(vector)', doc: 'The vector with its height set to zero.' },
  random: { sig: 'random(lo, hi)', doc: 'A random value. The same seed gives the same values.' },
  touching: { sig: 'touching(a, b)', doc: 'Whether two things touch. For verify blocks.' }, holds: { sig: 'holds(gripper, thing)', doc: 'Whether both fingers press on the thing. For verify blocks.' },
};
export const DIR_NAMES = ['up', 'down', 'forward', 'back', 'left', 'right', 'side'];

/** Works out the type of an expression, reporting problems on the way. */
export function typeOf(e: Expr, s: TypeScope, dg: Diagnostics): Ty {
  switch (e.k) {
    case 'num': return { k: 'num', d: e.dim, zero: e.value === 0 && !e.unit, bare: !e.unit };
    case 'str': return TEXT;
    case 'bool': return BOOL;
    case 'name': {
      const t = s.lookup(e.name);
      if (t) return t;
      if (DIR_NAMES.includes(e.name)) return vec(D.none);
      const g = closest(e.name, [...s.names(), ...Object.keys(FUNCTIONS)]);
      dg.error('T103', e.span, `Nothing here is called "${e.name}".`, g ? `Did you mean "${g}"?` : undefined);
      return ANY;
    }
    case 'vec': {
      if (e.items.length !== 3) { dg.error('T106', e.span, `A position needs three values (x, y, z), but this has ${e.items.length}.`, 'Add the missing value; use 0 for the height if it is on the floor.'); return ANY; }
      const ts = e.items.map((i) => typeOf(i, s, dg));
      let d: Dim | undefined;
      ts.forEach((t, i) => {
        if (t.k === 'any') return;
        if (t.k !== 'num') { dg.error('T106', e.items[i].span, `Expected a number here but found ${tyName(t)}.`); return; }
        if (t.zero) return;
        if (!d) d = t.d; else if (!sameDim(d, t.d)) dg.error('T101', e.items[i].span, `This is ${tyName(t)}, but the other values are ${dimName(d)}.`, hint(t, d));
      });
      return { k: 'vec', d: d ?? D.none, zero: !d };
    }
    case 'range': {
      const a = typeOf(e.lo, s, dg), b = typeOf(e.hi, s, dg);
      if (a.k !== 'num' || b.k !== 'num') { if (a.k !== 'any' && b.k !== 'any') dg.error('T106', e.span, 'A range needs a number on each side of "..".'); return ANY; }
      const d = a.zero ? b.d : a.d;
      if (!a.zero && !b.zero && !sameDim(a.d, b.d)) dg.error('T101', e.span, `The two ends of this range do not match: ${tyName(a)} and ${tyName(b)}.`);
      return { k: 'range', d };
    }
    case 'un': {
      const t = typeOf(e.e, s, dg);
      if (e.op === 'not') { if (t.k !== 'bool' && t.k !== 'any') dg.error('T106', e.e.span, `"not" needs yes or no, but this is ${tyName(t)}.`); return BOOL; }
      if (t.k !== 'num' && t.k !== 'vec' && t.k !== 'any') { dg.error('T106', e.span, `Cannot take the negative of ${tyName(t)}.`); return ANY; }
      return t;
    }
    case 'field': {
      const o = typeOf(e.obj, s, dg);
      if (o.k === 'any') return ANY;
      if (o.k === 'vec' && ['x', 'y', 'z'].includes(e.name)) return num(o.d);
      if (o.k === 'ref') {
        const f = o.ref.field(e.name);
        if (f) { s.onRead?.(o.ref, e.name, f, e.nameSpan); return f.ty; }
        const g = closest(e.name, o.ref.names());
        dg.error('T103', e.nameSpan, `${o.ref.path} has nothing called "${e.name}".`, g ? `Did you mean "${g}"?` : `It has: ${o.ref.names().slice(0, 14).join(', ')}.`);
        return ANY;
      }
      dg.error('T106', e.nameSpan, `Cannot read ".${e.name}" of ${tyName(o)}.`);
      return ANY;
    }
    case 'call': return callType(e, s, dg);
    case 'bin': return binType(e, s, dg);
  }
}

function hint(t: Ty, d: Dim): string | undefined {
  if (t.k === 'num' && t.bare) { const x = dimExample(d); return x ? `Write the unit next to the number, for example ${x}.` : 'Write the unit next to the number.'; }
  if (t.k === 'num' && sameDim(t.d, D.spin) && sameDim(d, D.speed)) return 'To turn wheel spin into driving speed, multiply it by the wheel radius.';
  if (t.k === 'num' && sameDim(t.d, D.speed) && sameDim(d, D.spin)) return 'To turn driving speed into wheel spin, divide it by the wheel radius.';
  const x = dimExample(d);
  return x ? `Something like ${x} would fit.` : undefined;
}
export function mismatch(dg: Diagnostics, span: Span, want: string, t: Ty, d: Dim) {
  if (t.k === 'any') return;
  if (t.k === 'num' && t.bare && !sameDim(d, D.none)) dg.error('T102', span, `${want} needs a unit, because a bare number could mean anything.`, hint(t, d));
  else dg.error(t.k === 'num' ? 'T101' : 'T106', span, `${want} has to be ${dimName(d)}, but this is ${tyName(t)}.`, hint(t, d));
}
/** Require an expression to have a dimension. */
export function need(e: Expr, d: Dim, want: string, s: TypeScope, dg: Diagnostics): boolean {
  const t = typeOf(e, s, dg);
  if (fits(t, d)) return true;
  mismatch(dg, e.span, want, t, d);
  return false;
}

/** Dimension of the two sides of each comparison, so margins can be printed with a unit. */
export const cmpDim = new WeakMap<Expr, Dim>();

/** Next to a length or a mass, an angle is just a number: arc length = angle x radius. */
const arc = (d: Dim): Dim => (d[4] !== 0 && (d[0] !== 0 || d[1] !== 0) ? [d[0], d[1], d[2], d[3], 0] : d);

function binType(e: Extract<Expr, { k: 'bin' }>, s: TypeScope, dg: Diagnostics): Ty {
  const a = typeOf(e.a, s, dg), b = typeOf(e.b, s, dg);
  if (e.op === 'and' || e.op === 'or') {
    for (const [t, x] of [[a, e.a], [b, e.b]] as [Ty, Expr][]) if (t.k !== 'bool' && t.k !== 'any') dg.error('T106', x.span, `"${e.op}" needs yes or no on both sides, but this is ${tyName(t)}.`);
    return BOOL;
  }
  const cmp = ['<', '<=', '>', '>=', '==', '!='].includes(e.op);
  if (cmp && a.k === 'num' && b.k === 'num') cmpDim.set(e, a.zero ? b.d : a.d);
  if (a.k === 'any' || b.k === 'any') return cmp ? BOOL : ANY;
  if (cmp) {
    if (a.k === 'num' && b.k === 'num') { if (!a.zero && !b.zero && !fits(a, b.d) && !fits(b, a.d)) { if (b.bare) mismatch(dg, e.b.span, 'The right side', b, a.d); else dg.error('T101', e.span, `Cannot compare ${tyName(a)} with ${tyName(b)}.`, hint(b, a.d)); } return BOOL; }
    if ((e.op === '==' || e.op === '!=') && a.k === b.k && a.k !== 'vec') return BOOL;
    dg.error('T106', e.span, `Cannot compare ${tyName(a)} with ${tyName(b)}.`, a.k === 'vec' && b.k === 'vec' ? 'Use distance(a, b) < 1cm to ask whether two positions are close.' : undefined);
    return BOOL;
  }
  if (e.op === '+' || e.op === '-') {
    if (a.k === 'num' && b.k === 'num') {
      if (a.zero) return b; if (b.zero) return a;
      if (!fits(a, b.d) && !fits(b, a.d)) { dg.error('T101', e.span, `Cannot ${e.op === '+' ? 'add' : 'subtract'} ${tyName(a)} and ${tyName(b)}.`, hint(b, a.d)); return ANY; }
      return a.ratio ? b : a;
    }
    if (a.k === 'vec' && b.k === 'vec') { if (a.zero) return b; if (!b.zero && !sameDim(a.d, b.d)) { dg.error('T101', e.span, `Cannot combine ${tyName(a)} with ${tyName(b)}.`); return ANY; } return a; }
    if (a.k === 'ref' || b.k === 'ref') dg.error('T106', e.span, `Cannot do arithmetic with ${tyName(a.k === 'ref' ? a : b)} itself.`, `Use its position: ${(a.k === 'ref' ? a : (b as any)).ref.path}.position`);
    else dg.error('T106', e.span, `Cannot ${e.op === '+' ? 'add' : 'subtract'} ${tyName(a)} and ${tyName(b)}.`);
    return ANY;
  }
  if (e.op === '^') {
    if (a.k !== 'num' || e.b.k !== 'num' || !Number.isInteger(e.b.value)) { dg.error('T106', e.span, 'Powers need a number and a whole exponent, such as x^2.'); return ANY; }
    return num(powDim(a.d, e.b.value));
  }
  // * and /
  if (a.k === 'num' && b.k === 'num') {
    const d = arc(e.op === '*' ? mulDim(a.d, b.d) : divDim(a.d, b.d));
    const cancels = [0, 1].some((i) => a.d[i] !== 0 && b.d[i] !== 0 && d[i] === 0) && d[4] === 0;
    // angle x (1/time) and friends keep the angle; length x angle loses it by the arc-length rule
    return { k: 'num', d, ratio: cancels || ((a.ratio || b.ratio) && d[0] === 0 && d[1] === 0 && d[4] === 0) || undefined, zero: a.zero && e.op === '*' ? true : undefined };
  }
  if (a.k === 'vec' && b.k === 'num') return vec(e.op === '*' ? mulDim(a.d, b.d) : divDim(a.d, b.d));
  if (a.k === 'num' && b.k === 'vec' && e.op === '*') return vec(mulDim(a.d, b.d));
  dg.error('T106', e.span, `Cannot ${e.op === '*' ? 'multiply' : 'divide'} ${tyName(a)} and ${tyName(b)}.`);
  return ANY;
}

function callType(e: Extract<Expr, { k: 'call' }>, s: TypeScope, dg: Diagnostics): Ty {
  if (e.fn.k === 'field') {
    const o = typeOf(e.fn.obj, s, dg), name = e.fn.name;
    if (o.k !== 'ref') { if (o.k !== 'any') dg.error('T106', e.fn.nameSpan, `${tyName(o)} has no "${name}".`); return ANY; }
    const m = o.ref.method(name);
    if (!m) { dg.error('T103', e.fn.nameSpan, `${o.ref.path} cannot do "${name}(...)".`, o.ref.field(name) ? `Write ${o.ref.path}.${name} without parentheses.` : undefined); return ANY; }
    s.onRead?.(o.ref, name, m, e.fn.nameSpan);
    if (e.args.length !== m.params.length) dg.error('T106', e.span, `${name} takes ${m.params.length} value${m.params.length === 1 ? '' : 's'} but got ${e.args.length}.`);
    m.params.forEach((p, i) => { const x = e.args[i]; if (!x) return; if (p === 'entity') { const t = typeOf(x, s, dg); if (t.k !== 'ref' && t.k !== 'any') dg.error('T106', x.span, `Expected the name of a thing here, but found ${tyName(t)}.`); } else need(x, p, 'This', s, dg); });
    return m.ty;
  }
  if (e.fn.k !== 'name') return ANY;
  const f = e.fn.name, A = e.args;
  const user = s.fn(f);
  if (user) {
    if (A.length !== user.params.length) { dg.error('T106', e.span, `${f} takes ${user.params.length} value${user.params.length === 1 ? '' : 's'} but got ${A.length}.`); return ANY; }
    if ((s.depth ?? 0) > 24) { dg.error('T106', e.span, `${f} calls itself without end.`); return ANY; }
    const ts = A.map((a) => typeOf(a, s, dg));
    const inner: TypeScope = { lookup: (n) => { const i = user.params.findIndex((p) => p.name === n); return i >= 0 ? ts[i] : s.lookup(n); }, names: () => [...user.params.map((p) => p.name), ...s.names()], fn: s.fn, onRead: s.onRead, depth: (s.depth ?? 0) + 1 };
    return typeOf(user.body, inner, dg);
  }
  if (!FUNCTIONS[f]) {
    const g = closest(f, Object.keys(FUNCTIONS));
    dg.error('T103', e.fn.span, `There is no function called "${f}".`, g ? `Did you mean ${FUNCTIONS[g].sig}?` : undefined); return ANY;
  }
  const count = (lo: number, hi = lo) => { if (A.length < lo || A.length > hi) { dg.error('T106', e.span, `Use it like this: ${FUNCTIONS[f].sig}.`); return false; } return true; };
  const position = (x: Expr): Ty => { const t = typeOf(x, s, dg); if (t.k === 'ref') { const p = t.ref.field('position'); if (p) { s.onRead?.(t.ref, 'position', p, x.span); return p.ty; } } return t; };
  switch (f) {
    case 'sin': case 'cos': case 'tan': if (count(1)) need(A[0], D.angle, `The value for ${f}`, s, dg); return num(D.none);
    case 'asin': case 'acos': if (count(1)) need(A[0], D.none, `The value for ${f}`, s, dg); return num(D.angle);
    case 'atan2': { if (count(2)) { const a = typeOf(A[0], s, dg), b = typeOf(A[1], s, dg); if (a.k === 'num' && b.k === 'num' && !a.zero && !b.zero && !sameDim(a.d, b.d)) dg.error('T101', e.span, `atan2 needs two values of the same kind, not ${tyName(a)} and ${tyName(b)}.`); } return num(D.angle); }
    case 'sqrt': { if (!count(1)) return ANY; const t = typeOf(A[0], s, dg); if (t.k !== 'num') { if (t.k !== 'any') dg.error('T106', A[0].span, `Cannot take the square root of ${tyName(t)}.`); return ANY; } if (t.d.some((x) => x % 2)) { dg.error('T101', A[0].span, `The square root of ${tyName(t)} has no meaning.`); return ANY; } return num(powDim(t.d, 0.5)); }
    case 'abs': case 'floor': case 'round': { if (!count(1)) return ANY; const t = typeOf(A[0], s, dg); if (t.k !== 'num' && t.k !== 'any') { dg.error('T106', A[0].span, `${f} needs a number, not ${tyName(t)}.`); return ANY; } if (f !== 'abs' && t.k === 'num' && !fits(t, D.none)) dg.error('T101', A[0].span, `${f} needs a plain number, not ${tyName(t)}.`, 'Divide by a unit first, for example round(x / 1cm).'); return t; }
    case 'sign': if (count(1)) typeOf(A[0], s, dg); return num(D.none);
    case 'wrap': if (count(1)) need(A[0], D.angle, 'The value for wrap', s, dg); return num(D.angle);
    case 'min': case 'max': case 'clamp': case 'random': case 'mod': {
      if (!count(f === 'clamp' ? 3 : 2, f === 'min' || f === 'max' ? 16 : f === 'clamp' ? 3 : 2)) return ANY;
      const ts = A.map((a) => typeOf(a, s, dg)); let d: Ty | undefined;
      ts.forEach((t, i) => { if (t.k === 'any') return; if (t.k !== 'num') { dg.error('T106', A[i].span, `${f} needs numbers, not ${tyName(t)}.`); return; } if (t.zero) return; if (!d) d = t; else if (d.k === 'num' && !fits(t, d.d)) mismatch(dg, A[i].span, 'This value', t, d.d); });
      return d ?? num(D.none);
    }
    case 'length': { if (!count(1)) return ANY; const t = typeOf(A[0], s, dg); if (t.k === 'vec') return num(t.d); if (t.k !== 'any') dg.error('T106', A[0].span, `length needs a vector, not ${tyName(t)}.`); return ANY; }
    case 'flat': { if (!count(1)) return ANY; const t = position(A[0]); if (t.k !== 'vec' && t.k !== 'any') dg.error('T106', A[0].span, `flat needs a position, not ${tyName(t)}.`); return t; }
    case 'distance': { if (!count(2)) return ANY; const [a, b] = A.map(position); for (const [t, x] of [[a, A[0]], [b, A[1]]] as [Ty, Expr][]) if (t.k !== 'vec' && t.k !== 'any') dg.error('T106', x.span, `distance needs positions or things, not ${tyName(t)}.`); return num(a.k === 'vec' && !a.zero ? a.d : D.length); }
    case 'touching': case 'holds': {
      if (count(2)) for (const x of A) { const t = typeOf(x, s, dg); if (t.k !== 'ref' && t.k !== 'any') dg.error('T106', x.span, `Expected the name of a thing here, but found ${tyName(t)}.`); else if (t.k === 'ref') s.onRead?.(t.ref, f, { ty: BOOL, sense: 'truth', why: 'no sensor reports this' }, e.span); }
      return BOOL;
    }
  }
  return ANY;
}
