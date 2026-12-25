/** Turns robot and scene declarations into bodies, joints, sensors and wiring. */
import type { ElementNode, Expr, PartDecl, Prop, RobotDecl, SceneDecl } from '../lang/ast';
import { closest, Diagnostics, NOSPAN, type Span } from '../lang/diagnostics';
import { evaluate, type Env, type Val } from '../lang/eval';
import { parse } from '../lang/parser';
import { fits, mismatch, typeOf, tyName, type TypeScope } from '../lang/types';
import { D, sameDim, type DimName } from '../lang/units';
import { add, aimZ, apply, axisAngle, compose, inverse, mm, mv, norm, pose, rotInertia, rpy, scale, shiftInertia, sub, unit, type M3, type Pose, type V3 } from '../engine/m3';
import { solidInertia, supportPoints, type Shape } from '../engine/shapes';
import { Articulation, type ArticulationDef, type ColliderDef, type LinkDef } from '../engine/world';
import { COLORS, DIRECTIONS, FACES, KINDS, MATERIALS, ROBOT_PLACE, ROBOT_PROPS, SCENE_PROPS, type KindName, type Props, type PropSpec } from './kinds';

export interface PV { v: Val; span: Span; expr: Expr; from: 'default' | 'part' | 'here' }
export interface Visual { shape: Shape; link: number; pose: Pose; color: string; el: string; soft?: boolean; role?: string }
export interface El {
  name: string; kind: KindName; type: string; props: Record<string, PV>; spec: Props;
  parent: El | null; children: El[]; node?: ElementNode; span: Span;
  link: number; joint: number; // link moved by this element's joint, or -1
  mid: Pose; half: V3; // body in its link
  out: { link: number; pose: Pose };
  tip?: { link: number; pose: Pose };
  fingers?: [number, number];
  side?: number; // motors: which way the shaft points
  supply?: string;
}
export interface RobotModel {
  type: string; decl: RobotDecl; props: Record<string, PV>;
  els: Map<string, El>; order: El[]; root: El;
  def: ArticulationDef; visuals: Visual[];
  /** Lowest point below the root origin in the start pose. */
  drop: number;
  mass: number;
}
export interface ObjectModel { name: string; kind: KindName; props: Record<string, PV>; spec: Props; node?: ElementNode; span: Span; shape: Shape | null; pose: Pose; mass: number; friction: number; bounce: number; color: string; half: V3 }
export interface SceneModel {
  name: string; decl: SceneDecl; props: Record<string, PV>;
  robots: { name: string; model: RobotModel; at: V3; heading: number; node: ElementNode; props: Record<string, PV> }[];
  objects: ObjectModel[]; floor: { friction: number; color?: string };
}

/** Values changed by a stress test, keyed by path below the scene, e.g. "cube.mass". */
export type Overrides = Map<string, Val>;

const num = (p?: PV) => p!.v as number;
const V = (p?: PV) => p!.v as V3;
const defaults = new Map<string, Expr>();
function defaultExpr(src: string): Expr {
  let e = defaults.get(src);
  if (!e) { e = (parse(`let x = ${src}`).decls[0] as { value: Expr }).value; defaults.set(src, e); }
  return e;
}

interface ENode { type: string; typeSpan: Span; name?: string; nameSpan?: Span; on?: string; onSpan?: Span; props: Prop[]; children: ENode[]; node?: ElementNode; span: Span }
const toENode = (n: ElementNode): ENode => ({ type: n.type, typeSpan: n.typeSpan, name: n.name, nameSpan: n.nameSpan, on: n.on, onSpan: n.onSpan, props: [...n.props], children: n.children.map(toENode), node: n, span: n.span });

export class Builder {
  constructor(
    private parts: Map<string, PartDecl>, private robots: Map<string, RobotDecl>,
    private types: TypeScope, private env: Env, private dg: Diagnostics,
  ) {}

  typeNames(where: 'robot' | 'scene') { return [...Object.keys(KINDS).filter((k) => KINDS[k as KindName].where === where), ...[...this.parts.keys()].filter((p) => this.kindOf(p) && KINDS[this.kindOf(p)!].where === where), ...(where === 'scene' ? this.robots.keys() : [])]; }
  kindOf(type: string): KindName | undefined {
    const seen = new Set<string>();
    let t = type;
    while (!Object.prototype.hasOwnProperty.call(KINDS, t)) { if (seen.has(t)) return undefined; seen.add(t); const p = this.parts.get(t); if (!p) return undefined; t = p.base; }
    return t as KindName;
  }
  private partProps(type: string): Prop[] { const p = this.parts.get(type); return p ? [...this.partProps(p.base), ...p.props] : []; }

  /** Check one value against its spec and evaluate it. */
  value(p: { value: Expr; span: Span; name: string }, spec: PropSpec, from: PV['from'], owner: string): PV | undefined {
    const e = p.value, t = spec.type, dg = this.dg, what = `"${p.name}" of ${owner}`;
    const ok = (v: Val): PV => ({ v, span: e.span, expr: e, from });
    const word = e.k === 'name' ? e.name : e.k === 'str' ? e.value : undefined;
    if (t === 'color') {
      if (word && (COLORS[word] || /^#[0-9a-fA-F]{6}$/.test(word))) return ok(COLORS[word] ?? word);
      dg.error('T106', e.span, `${what} has to be a colour.`, `Use one of ${Object.keys(COLORS).slice(0, 12).join(', ')}, or a code such as "#3a76d0".`); return;
    }
    if (t === 'material') { if (word && MATERIALS[word]) return ok(word); const g = word && closest(word, Object.keys(MATERIALS)); dg.error('T106', e.span, `${what} has to be a material.`, g ? `Did you mean ${g}?` : `Use one of ${Object.keys(MATERIALS).join(', ')}.`); return; }
    if (t === 'supply') { if (word) return ok(word); dg.error('T106', e.span, `${what} has to be the name of a battery or regulator.`); return; }
    if (t === 'place' && word && FACES.includes(word)) return ok(word);
    if (t === 'text') { if (e.k === 'str') return ok(e.value); dg.error('T106', e.span, `${what} has to be text in quotes.`); return; }
    const n0 = dg.list.filter((d) => d.severity === 'error').length;
    const ty = typeOf(e, this.types, dg);
    if (dg.list.filter((d) => d.severity === 'error').length > n0 || ty.k === 'any') return;
    const run = () => { try { return ok(evaluate(e, this.env)); } catch (x) { dg.error('T106', e.span, (x as Error).message); return undefined; } };
    if (t === 'bool') { if (ty.k === 'bool') return run(); dg.error('T106', e.span, `${what} has to be yes or no, but this is ${tyName(ty)}.`); return; }
    if (t === 'direction' || t === 'place' || t === 'size' || t.startsWith('vec:')) {
      const d = t === 'direction' ? D.none : t === 'place' || t === 'size' ? D.length : D[t.slice(4) as DimName];
      if (ty.k === 'vec' && (ty.zero || sameDim(ty.d, d))) return run();
      if (t === 'size' && fits(ty, d)) { const r = run(); return r && { ...r, v: [r.v as number, r.v as number, r.v as number] as V3 }; }
      if (t === 'direction') dg.error('T106', e.span, `${what} has to be a direction.`, 'Use up, down, forward, back, left, right or side.');
      else if (ty.k === 'vec') mismatch(dg, e.span, `Each value in ${what}`, { k: 'num', d: ty.d, bare: ty.d.every((x) => x === 0) }, d);
      else dg.error('T106', e.span, `${what} has to be three values (x, y, z), but this is ${tyName(ty)}.`);
      return;
    }
    if (t.startsWith('range:')) {
      const d = D[t.slice(6) as DimName];
      if (ty.k === 'range' && (sameDim(ty.d, d) || ty.d.every((x) => x === 0))) {
        if (!sameDim(ty.d, d)) { const r = run(); const rg = r?.v as { lo: number; hi: number }; if (!r || rg.lo !== 0 || rg.hi !== 0) { mismatch(dg, e.span, what, { k: 'num', d: ty.d, bare: true }, d); return; } }
        const r = run(); const rg = r?.v as { lo: number; hi: number } | undefined;
        if (rg && rg.lo > rg.hi) { dg.error('T106', e.span, `${what} goes from high to low.`, 'Write the smaller value first.'); return; }
        return r;
      }
      if (ty.k === 'range') mismatch(dg, e.span, what, { k: 'num', d: ty.d }, d); else dg.error('T106', e.span, `${what} has to be a range such as -90deg..90deg.`);
      return;
    }
    const d = t === 'number' ? D.none : D[t as DimName];
    if (fits(ty, d)) return run();
    mismatch(dg, e.span, what[0].toUpperCase() + what.slice(1), ty, d);
  }
  props(spec: Props, sets: { list: Prop[]; from: PV['from'] }[], owner: string, span: Span, over?: (name: string) => Val | undefined): Record<string, PV> {
    const out: Record<string, PV> = {}, given = new Set<string>();
    for (const [k, s] of Object.entries(spec)) if (s.def !== undefined) out[k] = this.value({ value: defaultExpr(s.def), span: NOSPAN, name: k }, s, 'default', owner)!;
    for (const { list, from } of sets) for (const p of list) {
      const s = spec[p.name];
      if (!s || p.path.length > 1) { const g = closest(p.name, Object.keys(spec)); this.dg.error('T104', p.nameSpan, `${owner} has no setting called "${p.path.join('.')}".`, g ? `Did you mean "${g}"?` : `It has: ${Object.keys(spec).join(', ')}.`); continue; }
      const v = this.value(p, s, from, owner); given.add(p.name);
      if (v) out[p.name] = v;
    }
    for (const [k, s] of Object.entries(spec)) {
      if (s.required && !out[k] && !given.has(k)) this.dg.error('T105', span, `${owner} needs "${k}".`, s.doc);
      const o = over?.(k);
      if (o !== undefined && (out[k] || s.type === 'mass')) out[k] = { ...(out[k] ?? { span, expr: defaultExpr('0'), from: 'here' }), v: o };
    }
    return out;
  }
  private positive(props: Record<string, PV>, owner: string) {
    for (const k of ['length', 'diameter', 'width', 'wall', 'height', 'stall', 'force', 'speed', 'capacity', 'opening', 'finger', 'voltage', 'output', 'max_current']) {
      const p = props[k]; if (p && typeof p.v === 'number' && !(p.v > 0)) this.dg.error('T106', p.span, `"${k}" of ${owner} has to be more than zero.`);
    }
    for (const k of ['size', 'palm']) { const p = props[k]; if (p && (p.v as V3).some((x) => !(x > 0))) this.dg.error('T106', p.span, `"${k}" of ${owner} has to be more than zero in every direction.`); }
    if (props.mass && !(num(props.mass) > 0)) this.dg.error('T106', props.mass.span, `The mass of ${owner} has to be more than zero.`);
  }

  /** Resolve inheritance, overrides, swaps and removals into one tree. */
  private expand(r: RobotDecl, trail: string[] = []): { props: Prop[]; tree: ENode[] } {
    let props: Prop[] = [], tree: ENode[] = [];
    if (r.base) {
      const b = this.robots.get(r.base);
      if (!b) { const g = closest(r.base, this.robots.keys()); this.dg.error('T103', r.baseSpan!, `There is no robot called "${r.base}".`, g ? `Did you mean "${g}"?` : undefined); }
      else if (trail.includes(r.base) || r.base === r.name) this.dg.error('T103', r.baseSpan!, `${r.name} is built from itself.`);
      else ({ props, tree } = this.expand(b, [...trail, r.name]));
    }
    const find = (name: string, list = tree): { n: ENode; list: ENode[] } | undefined => { for (const n of list) { if (n.name === name) return { n, list }; const f = find(name, n.children); if (f) return f; } return undefined; };
    const names = (list = tree): string[] => list.flatMap((n) => [...(n.name ? [n.name] : []), ...names(n.children)]);
    const missing = (name: string, span: Span) => { const g = closest(name, names()); this.dg.error('T103', span, `${r.base ?? r.name} has no part called "${name}".`, g ? `Did you mean "${g}"?` : `It has: ${names().join(', ')}.`); };
    for (const x of r.removes) { const f = find(x.name); if (!f) missing(x.name, x.span); else f.list.splice(f.list.indexOf(f.n), 1); }
    for (const s of r.swaps) {
      const f = find(s.name); if (!f) { missing(s.name, s.nameSpan); continue; }
      const ka = this.kindOf(f.n.type), kb = this.kindOf(s.type);
      if (kb && ka !== kb && f.n.children.length) this.dg.error('T108', s.typeSpan, `Cannot swap ${s.name} (a ${ka}) for a ${kb}, because other parts hang on it.`);
      const keep = ['at', 'aim', 'turn', 'axis', 'range', 'home', 'color', 'power'];
      f.n.type = s.type; f.n.typeSpan = s.typeSpan; f.n.props = [...f.n.props.filter((p) => keep.includes(p.name)), ...s.props];
    }
    for (const p of r.props) {
      if (p.path.length === 1) { props = [...props, p]; continue; }
      const f = p.path.length === 2 ? find(p.path[0]) : undefined;
      if (!f) { missing(p.path[0], p.nameSpan); continue; }
      f.n.props = [...f.n.props, { ...p, path: [p.name] }];
    }
    for (const c of r.children) {
      const n = toENode(c);
      if (n.on) { const f = find(n.on); if (!f) missing(n.on, n.onSpan!); else f.n.children.push(n); }
      else tree.push(n);
    }
    return { props, tree };
  }

  robot(r: RobotDecl, over?: Overrides, prefix = ''): RobotModel | undefined {
    const dg = this.dg, n0 = dg.list.filter((d) => d.severity === 'error').length;
    const { props: rp, tree } = this.expand(r);
    const ov = (el: string) => (k: string) => over?.get(`${prefix}${el}${el ? '.' : ''}${k}`);
    const props = this.props(ROBOT_PROPS, [{ list: rp, from: 'here' }], r.name, r.nameSpan, ov(''));
    const els = new Map<string, El>(), order: El[] = [];
    const links: { m: number; h: V3; I: M3; colliders: ColliderDef[]; parent: number; joint?: LinkDef['joint']; name: string }[] = [];
    const visuals: Visual[] = [], couple: [number, number][] = [];
    const addMass = (l: number, m: number, at: Pose, shape: Shape) => { const L = links[l], I = shiftInertia(rotInertia(solidInertia(shape, m), at.R), m, at.p); L.m += m; L.h = add(L.h, scale(at.p, m)); L.I = L.I.map((x, i) => x + I[i]) as M3; };
    const newLink = (name: string, parent: number, joint?: LinkDef['joint']) => { links.push({ m: 0, h: [0, 0, 0], I: [0, 0, 0, 0, 0, 0, 0, 0, 0], colliders: [], parent, joint, name }); return links.length - 1; };
    const collide = (l: number, shape: Shape, p: Pose, friction: number, tag: string) => links[l].colliders.push({ shape, pose: p, friction, tag });
    const show = (l: number, shape: Shape, p: Pose, color: string, el: string, extra: Partial<Visual> = {}) => visuals.push({ shape, link: l, pose: p, color, el, ...extra });

    const visit = (n: ENode, parent: El | null) => {
      const kind = this.kindOf(n.type);
      if (!kind || KINDS[kind].where !== 'robot') {
        const g = closest(n.type, this.typeNames('robot'));
        dg.error('T103', n.typeSpan, this.robots.has(n.type) ? `${n.type} is a whole robot, so it cannot be a part of another one.` : kind ? `${n.type} belongs in a scene, not in a robot.` : `There is no part called "${n.type}".`, this.robots.has(n.type) ? `Start from it instead: robot ${r.name}: ${n.type} { ... }` : g ? `Did you mean "${g}"?` : 'See `robogl parts` for the parts shelf.');
        return;
      }
      let name = n.name ?? '';
      if (!name) { const b = n.type[0].toLowerCase() + n.type.slice(1); name = b; let i = 2; while (els.has(name)) name = b + i++; }
      if (els.has(name)) { dg.error('T107', n.nameSpan ?? n.typeSpan, `This robot already has a part called "${name}".`, 'Give one of them another name.'); return; }
      const spec = KINDS[kind].props;
      const p = this.props(spec, [{ list: this.partProps(n.type), from: 'part' }, { list: n.props, from: 'here' }], `${n.type} "${name}"`, n.nameSpan ?? n.typeSpan, ov(name));
      this.positive(p, `"${name}"`);
      if (Object.entries(spec).some(([k, s]) => s.required && !p[k])) return;
      if (kind === 'Wheel' && !(parent && (parent.kind === 'Motor' || parent.kind === 'Axle'))) { dg.error('T108', n.typeSpan, `Wheel "${name}" has nothing to turn it.`, 'Put it inside the braces of a Motor or an Axle.'); return; }
      const el: El = { name, kind, type: n.type, props: p, spec, parent, children: [], node: n.node, span: n.nameSpan ?? n.typeSpan, link: 0, joint: -1, mid: pose(), half: [0, 0, 0], out: { link: 0, pose: pose() } };
      els.set(name, el); order.push(el); parent?.children.push(el);
      const tint = (d: string) => (p.color ? (p.color.v as string) : COLORS[d]);

      if (kind === 'WallSupply') { if (parent) { el.link = parent.out.link; el.out = parent.out; } n.children.forEach((c) => visit(c, el)); return; }
      // ---- where it sits
      let base: Pose, link: number, centred = false;
      if (!parent) { link = links.length ? 0 : newLink(name, -1); base = pose(); }
      else {
        link = parent.out.link;
        const at = p.at?.v, moving = parent.joint >= 0 && parent.kind !== 'Gripper';
        const ref = moving ? parent.out.pose : parent.mid, half: V3 = moving ? [0, 0, 0] : parent.half;
        if (!moving) link = at === undefined ? parent.out.link : parent.link;
        if (at === undefined) base = parent.out.pose;
        else if (typeof at === 'string') { const d: V3 = at === 'top' ? [0, 0, half[2]] : at === 'bottom' ? [0, 0, -half[2]] : at === 'front' ? [half[0], 0, 0] : at === 'back' ? [-half[0], 0, 0] : at === 'left' ? [0, half[1], 0] : at === 'right' ? [0, -half[1], 0] : [0, 0, 0]; base = compose(ref, pose(d)); if (at === 'center') centred = true; else if (p.aim?.from === 'default') p.aim = { ...p.aim, v: unit(d[0] || d[1] || d[2] ? d : at === 'bottom' ? [0, 0, -1] : at === 'front' ? [1, 0, 0] : at === 'back' ? [-1, 0, 0] : at === 'left' ? [0, 1, 0] : at === 'right' ? [0, -1, 0] : [0, 0, 1]) }; }
        else { base = compose(ref, pose(at as V3)); centred = kind !== 'Tube'; }
      }
      const aim = p.aim ? (p.aim.v as V3) : ([0, 0, 1] as V3);
      if (norm(aim) < 1e-9) { dg.error('T106', p.aim.span, `"aim" of ${name} has no direction.`); return; }
      const t = p.turn ? V(p.turn) : ([0, 0, 0] as V3);
      base = { p: base.p, R: mm(mm(base.R, aimZ(aim)), rpy(t[0], t[1], t[2])) };
      el.link = link;

      const body = (size: V3, m: number, color: string, opt: { round?: boolean; collides?: number; soft?: boolean; role?: string } = {}) => {
        const h: V3 = [size[0] / 2, size[1] / 2, size[2] / 2];
        const shape: Shape = opt.round ? { t: 'cyl', r: Math.max(h[0], h[1]), h: h[2] } : { t: 'box', h };
        el.half = h; el.mid = centred ? base : compose(base, pose([0, 0, h[2]]));
        addMass(link, m, el.mid, shape);
        if (opt.collides !== undefined) collide(link, shape, el.mid, opt.collides, name);
        show(link, shape, el.mid, color, name, { soft: opt.soft, role: opt.role });
        el.out = { link, pose: compose(el.mid, pose([0, 0, h[2]])) };
      };
      const joint = (type: 'revolute' | 'prismatic', at: Pose, axis: V3, lo: number, hi: number, home: number, armature: number, damping: number, friction: number) => {
        const l = newLink(name, link, { name, type, pose: at, axis: unit(axis), lo, hi, home, armature, damping, friction });
        addMass(l, 0.003, pose(), { t: 'sphere', r: 0.008 }); // the horn or shaft
        el.joint = l; return l;
      };

      switch (kind) {
        case 'Block': {
          const s = V(p.size), round = p.round.v as boolean, vol = s[0] * s[1] * s[2] * (round ? 3.141592653589793 / 4 : 1);
          body(s, p.mass ? num(p.mass) : vol * MATERIALS[p.material.v as string].density * num(p.fill), tint('gray'), { round, collides: num(p.grip), role: 'shell' });
          break;
        }
        case 'Tube': {
          const L = num(p.length), r = num(p.diameter) / 2, w = Math.min(num(p.wall), r), mat = MATERIALS[p.material.v as string];
          const m = p.mass ? num(p.mass) : 3.141592653589793 * (r * r - (r - w) * (r - w)) * L * mat.density;
          body([2 * r, 2 * r, L], m, tint('silver'), { round: true, collides: num(p.grip), role: 'tube' });
          break;
        }
        case 'Servo': {
          const s = V(p.size), axis = V(p.axis), up = Math.abs(unit(axis)[2]) > 0.9;
          body(s, num(p.mass), tint('graphite'), { role: 'servo' });
          const at = up ? el.out.pose : el.mid, rg = p.range.v as { lo: number; hi: number }, stall = num(p.stall), home = num(p.home);
          if (home < rg.lo || home > rg.hi) dg.error('T106', p.home.span, `"${name}" starts outside its own range.`, 'Set "home" to an angle inside "range".');
          const l = joint('revolute', at, axis, rg.lo, rg.hi, home, num(p.rotor), stall / num(p.speed), stall * num(p.friction));
          show(l, { t: 'cyl', r: Math.min(s[0], s[1]) * 0.42, h: up ? 0.002 : Math.max(s[1] / 2 + 0.003, 0.012) }, pose([0, 0, 0], aimZ(axis)), COLORS.silver, name, { role: 'horn' });
          el.out = { link: l, pose: pose() };
          break;
        }
        case 'Motor': case 'Axle': {
          const L = num(p.length), r = num(p.diameter) / 2, atv = p.at?.v;
          el.side = Array.isArray(atv) && (atv as V3)[1] < 0 ? -1 : 1;
          el.half = [r, L / 2, r]; el.mid = centred ? base : compose(base, pose([0, 0, r]));
          const sh: Shape = { t: 'cyl', r, h: L / 2 }, lay = compose(el.mid, pose([0, 0, 0], aimZ([0, 1, 0])));
          addMass(link, num(p.mass), lay, sh); show(link, sh, lay, tint('silver'), name, { role: 'motor' });
          const at = compose(el.mid, pose([0, (el.side * L) / 2, 0]));
          const st = kind === 'Motor' ? num(p.stall) : 0;
          const l = joint('revolute', at, [0, 1, 0], -Infinity, Infinity, 0, kind === 'Motor' ? num(p.rotor) : 1e-6, st ? st / num(p.speed) : 1e-5, st ? st * num(p.friction) : 0);
          el.out = { link: l, pose: pose() };
          break;
        }
        case 'Slider': {
          body(V(p.size), num(p.mass), tint('graphite'), { role: 'servo' });
          const rg = p.range.v as { lo: number; hi: number }, f = num(p.force);
          const l = joint('prismatic', el.out.pose, V(p.axis), rg.lo, rg.hi, num(p.home), num(p.rotor), f / num(p.speed), f * num(p.friction));
          show(l, { t: 'cyl', r: 0.006, h: Math.max(0.01, (rg.hi - rg.lo) / 2) }, pose([0, 0, -Math.max(0.01, (rg.hi - rg.lo) / 2)]), COLORS.silver, name, { role: 'horn' });
          el.out = { link: l, pose: pose() };
          break;
        }
        case 'Wheel': {
          const r = num(p.diameter) / 2, w = num(p.width), sh: Shape = { t: 'cyl', r, h: w / 2, thin: true };
          el.half = [r, w / 2, r]; el.mid = pose([0, parent!.side! * (num(p.gap) + w / 2), 0]);
          const lay = compose(el.mid, pose([0, 0, 0], aimZ([0, 1, 0])));
          addMass(link, num(p.mass), lay, sh); collide(link, sh, lay, num(p.grip), name); show(link, sh, lay, tint('black'), name, { role: 'wheel' });
          el.out = { link, pose: el.mid };
          break;
        }
        case 'Caster': case 'Foot': {
          const r = num(p.diameter) / 2, sh: Shape = { t: 'sphere', r };
          el.half = [r, r, r]; el.mid = base; addMass(link, num(p.mass), base, sh); collide(link, sh, base, num(p.grip), name); show(link, sh, base, tint(kind === 'Foot' ? 'black' : 'silver'), name);
          el.out = { link, pose: base }; el.tip = { link, pose: base };
          break;
        }
        case 'Gripper': {
          const s = V(p.palm), L = num(p.finger), open = num(p.opening) / 2, m = num(p.mass), F = num(p.force), th = 0.008, wd = Math.min(0.02, s[0]);
          body(s, m * 0.7, tint('orange'), { collides: 0.5, role: 'shell' });
          const start = (p.starts.v as string) === 'closed' ? 0 : open, fl: number[] = [];
          for (const sgn of [1, -1]) {
            const at = compose(el.mid, pose([0, 0, s[2] / 2]));
            links.push({ m: 0, h: [0, 0, 0], I: [0, 0, 0, 0, 0, 0, 0, 0, 0], colliders: [], parent: link, name: `${name}_${sgn > 0 ? 'left' : 'right'}_finger`, joint: { name: `${name}_${sgn > 0 ? 'left' : 'right'}`, type: 'prismatic', pose: at, axis: [0, sgn, 0], lo: 0, hi: open, home: start, armature: 0.05, damping: F / num(p.speed), friction: 0 } });
            const l = links.length - 1, sh: Shape = { t: 'box', h: [wd / 2, th / 2, L / 2] }, c = pose([0, (sgn * th) / 2, L / 2]);
            addMass(l, m * 0.15, c, sh); collide(l, sh, c, num(p.grip), name); show(l, sh, c, COLORS.graphite, name, { role: 'finger' });
            fl.push(l);
          }
          el.fingers = [fl[0], fl[1]]; el.joint = fl[0]; couple.push([fl[0], fl[1]]);
          el.tip = { link, pose: compose(el.mid, pose([0, 0, s[2] / 2 + Math.max(L / 2, L - 0.012)])) };
          el.out = { link, pose: el.tip.pose };
          break;
        }
        default: { // boxes with a job: batteries, boards, sensors
          const s = V(p.size), look = kind === 'Lidar';
          body(s, num(p.mass), tint(kind === 'Board' ? 'green' : kind === 'Battery' ? 'blue' : 'black'), { round: look, role: kind.toLowerCase() });
        }
      }
      n.children.forEach((c) => visit(c, el));
    };

    const bodies = tree.filter((n) => this.kindOf(n.type) !== 'WallSupply');
    if (!bodies.length) { dg.error('T105', r.nameSpan, `${r.name} has no body yet.`, 'Add a first part, for example: Block base { size: 10cm }'); return undefined; }
    for (const x of bodies.slice(1)) dg.error('T108', x.nameSpan ?? x.typeSpan, `"${x.name ?? x.type}" is not attached to anything.`, `Put it inside the braces of another part, or say what it sits on: ${x.type} ${x.name ?? 'name'} on ${bodies[0].name ?? 'base'} { ... }`);
    visit(bodies[0], null);
    for (const w of tree.filter((n) => this.kindOf(n.type) === 'WallSupply')) visit(w, null);
    if (dg.list.filter((d) => d.severity === 'error').length > n0 || !links.length) return undefined;

    const defs: LinkDef[] = links.map((l) => {
      const com = l.m > 0 ? scale(l.h, 1 / l.m) : ([0, 0, 0] as V3);
      const I = shiftInertia([0, 0, 0, 0, 0, 0, 0, 0, 0], -l.m, com).map((x, i) => x + l.I[i]) as M3;
      return { name: l.name, parent: l.parent, mass: l.m, com, inertia: I, joint: l.joint, colliders: l.colliders };
    });
    const root = order.find((e) => e.kind !== 'WallSupply')!;
    const fixed = !!root.props.anchored?.v;
    const def: ArticulationDef = { name: r.name, links: defs, fixed, pose: pose(), couple };
    return { type: r.name, decl: r, props, els, order, root, def, visuals, drop: lowest(def), mass: defs.reduce((a, l) => a + l.mass, 0) };
  }

  scene(s: SceneDecl, over?: Overrides): SceneModel {
    const dg = this.dg;
    const props = this.props(SCENE_PROPS, [{ list: s.props, from: 'here' }], `scene ${s.name}`, s.nameSpan, (k) => over?.get(k));
    const out: SceneModel = { name: s.name, decl: s, props, robots: [], objects: [], floor: { friction: 0.8 } };
    const f0 = over?.get('floor.grip'); if (f0 !== undefined) out.floor.friction = f0 as number;
    const taken = new Set<string>(['time', 'floor']);
    for (const n of s.children) {
      const rd = this.robots.get(n.type), kind = this.kindOf(n.type);
      if (!rd && (!kind || KINDS[kind].where !== 'scene')) {
        const g = closest(n.type, this.typeNames('scene'));
        dg.error('T103', n.typeSpan, kind ? `${n.type} is a robot part, so it cannot stand alone in a scene.` : `There is no robot or object called "${n.type}".`, kind ? 'Put it inside a robot { ... } block.' : g ? `Did you mean "${g}"?` : undefined); continue;
      }
      let name = n.name ?? '';
      if (!name) { const b = n.type[0].toLowerCase() + n.type.slice(1); name = b; let i = 2; while (taken.has(name) && kind !== 'Floor') name = b + i++; }
      if (taken.has(name) && kind !== 'Floor') { dg.error('T107', n.nameSpan ?? n.typeSpan, `This scene already has something called "${name}".`, 'Give one of them another name.'); continue; }
      taken.add(name);
      for (const c of n.children) dg.error('T108', c.typeSpan, `Nothing can be nested inside "${name}" here.`, rd ? `To change the robot, make your own version: robot My${n.type}: ${n.type} { ... }` : 'Place it next to it in the scene.');
      const ov = (k: string) => over?.get(`${name}.${k}`);
      if (rd) {
        const p = this.props(ROBOT_PLACE, [{ list: n.props.filter((x) => x.path.length === 1), from: 'here' }], `robot "${name}"`, n.typeSpan, ov);
        for (const x of n.props) if (x.path.length > 1) dg.error('T104', x.nameSpan, `Robots are changed where they are defined, not in the scene.`, `Make your own version: robot My${n.type}: ${n.type} { ${x.path.join('.')}: ... }`);
        const model = this.robot(rd, over, `${name}.`);
        if (model) out.robots.push({ name, model, at: V(p.at), heading: num(p.heading), node: n, props: p });
        continue;
      }
      const spec = KINDS[kind!].props;
      const p = this.props(spec, [{ list: this.partProps(n.type), from: 'part' }, { list: n.props, from: 'here' }], `"${name}"`, n.nameSpan ?? n.typeSpan, ov);
      this.positive(p, `"${name}"`);
      if (kind === 'Floor') { out.floor = { friction: (f0 as number) ?? num(p.grip), color: p.color?.v as string }; continue; }
      const at = V(p.at), R = p.turn ? rpy(...V(p.turn)) : pose().R;
      let shape: Shape | null = null, up = 0, half: V3 = [0, 0, 0];
      if (kind === 'Box') { const z = V(p.size); half = scale(z, 0.5); shape = { t: 'box', h: half }; up = half[2]; }
      else if (kind === 'Ball') { up = num(p.diameter) / 2; half = [up, up, up]; shape = { t: 'sphere', r: up }; }
      else if (kind === 'Can') { up = num(p.height) / 2; const r = num(p.diameter) / 2; half = [r, r, up]; shape = { t: 'cyl', r, h: up }; }
      else half = [num(p.diameter) / 2, num(p.diameter) / 2, 0];
      out.objects.push({ name, kind: kind!, props: p, spec, node: n, span: n.nameSpan ?? n.typeSpan, shape, pose: { p: add(at, mv(R, [0, 0, up])), R }, mass: p.mass ? num(p.mass) : 0, friction: p.grip ? num(p.grip) : 0, bounce: p.bounce ? num(p.bounce) : 0, color: (p.color?.v as string) ?? (p.mass ? COLORS.orange : kind === 'Marker' ? COLORS.green : COLORS.silver), half });
    }
    return out;
  }
}

/** How far the robot's lowest point is below its root origin, in the start pose. */
export function lowest(def: ArticulationDef): number {
  const a = new Articulation({ ...def, fixed: true, pose: pose() });
  let z = Infinity;
  def.links.forEach((l, i) => l.colliders.forEach((c) => { const T = compose(a.linkPose(i), c.pose); for (const q of supportPoints(c.shape, T.p, T.R, [0, 0, 1])) z = Math.min(z, q[2]); }));
  return z === Infinity ? 0 : -z;
}
export { apply, inverse, axisAngle, sub, DIRECTIONS };
