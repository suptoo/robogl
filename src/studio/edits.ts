/** Changes made in the 3D view or the inspector, written back into the program text. */
import type { ElementNode, Prop, RobotDecl } from '../lang/ast';
import type { El } from '../model/build';
import { KINDS, type KindName } from '../model/kinds';
import { Project } from '../project';

interface Change { from: number; to: number; text: string }
export function apply(src: string, changes: Change[]): string {
  let s = src; for (const c of [...changes].sort((a, b) => b.from - a.from)) s = s.slice(0, c.from) + c.text + s.slice(c.to); return s;
}
const indentAt = (src: string, pos: number) => /^[ \t]*/.exec(src.slice(src.lastIndexOf('\n', pos - 1) + 1))![0];

/** Add text inside a { } block, matching how the block is written. */
function into(src: string, node: { bodyStart?: number; bodyEnd?: number; span: { start: number; end: number } }, text: string, end = false): Change {
  if (node.bodyStart === undefined) return { from: node.span.end, to: node.span.end, text: ` { ${text} }` };
  const body = src.slice(node.bodyStart, node.bodyEnd), ind = indentAt(src, node.span.start) + '  ';
  if (!body.includes('\n') && !text.includes('\n')) return body.trim() === '' ? { from: node.bodyStart, to: node.bodyEnd!, text: ` ${text} ` } : end ? { from: node.bodyEnd!, to: node.bodyEnd!, text: `; ${text} `.replace(/^; /, body.endsWith(' ') ? ' ' : '  ') } : { from: node.bodyStart, to: node.bodyStart, text: ` ${text};` };
  if (end) { const cut = node.bodyStart + body.trimEnd().length; return { from: cut, to: node.bodyEnd!, text: `\n${ind}${text.replace(/\n/g, `\n${ind}`)}\n${indentAt(src, node.span.start)}` }; }
  return { from: node.bodyStart, to: node.bodyStart, text: `\n${ind}${text}` };
}

export interface Target { scene?: string; robot: string; el: string }
interface Place { kind: 'own'; node: ElementNode } 
interface Inherited { kind: 'inherited'; decl: RobotDecl }
interface Readymade { kind: 'readymade'; type: string }

function locate(p: Project, t: Target): Place | Inherited | Readymade | undefined {
  const r = p.scene(t.scene)?.robots.find((x) => x.name === t.robot), el = r?.model.els.get(t.el); if (!r || !el) return undefined;
  if (el.node && el.node.typeSpan.file === p.file) return { kind: 'own', node: el.node };
  return r.model.decl.nameSpan.file === p.file ? { kind: 'inherited', decl: r.model.decl } : { kind: 'readymade', type: r.model.type };
}
/** Ready-made robots are not edited in place: the program gets its own version of them first. */
export function makeOwn(p: Project, t: Target): { source: string; name: string } | undefined {
  const r = p.scene(t.scene)?.robots.find((x) => x.name === t.robot); if (!r) return undefined;
  let name = `My${r.model.type}`, i = 2; while (p.robots.has(name)) name = `My${r.model.type}${i++}`;
  const sc = p.scene(t.scene)!.decl, line = p.source.lastIndexOf('\n', sc.span.start - 1) + 1;
  return { name, source: apply(p.source, [{ from: r.node.typeSpan.start, to: r.node.typeSpan.end, text: name }, { from: line, to: line, text: `robot ${name}: ${r.model.type} {\n}\n\n` }]) };
}
function own(p: Project, t: Target): { p: Project; at: Place | Inherited } | undefined {
  const at = locate(p, t); if (!at) return undefined; if (at.kind !== 'readymade') return { p, at };
  const m = makeOwn(p, t); if (!m) return undefined; const q = new Project(m.source, p.file), a = locate(q, t); return a && a.kind !== 'readymade' ? { p: q, at: a } : undefined;
}

export function setProp(p0: Project, t: Target, prop: string, value: string): string | undefined {
  const o = own(p0, t); if (!o) return undefined; const { p, at } = o, last = (l: Prop[]) => l[l.length - 1];
  const list = at.kind === 'own' ? at.node.props.filter((x) => x.name === prop && x.path.length === 1) : at.decl.props.filter((x) => x.path.length === 2 && x.path[0] === t.el && x.name === prop);
  if (list.length) { const s = last(list).value.span; return apply(p.source, [{ from: s.start, to: s.end, text: value }]); }
  return apply(p.source, [at.kind === 'own' ? into(p.source, at.node, `${prop}: ${value}`) : into(p.source, at.decl, `${t.el}.${prop}: ${value}`)]);
}
export function swapPart(p0: Project, t: Target, type: string): string | undefined {
  const o = own(p0, t); if (!o) return undefined; const { p, at } = o;
  if (at.kind === 'own') return apply(p.source, [{ from: at.node.typeSpan.start, to: at.node.typeSpan.end, text: type }]);
  const s = at.decl.swaps.find((x) => x.name === t.el);
  return apply(p.source, [s ? { from: s.typeSpan.start, to: s.typeSpan.end, text: type } : into(p.source, at.decl, `swap ${t.el} for ${type}`)]);
}
export function removePart(p0: Project, t: Target): string | undefined {
  const o = own(p0, t); if (!o) return undefined; const { p, at } = o;
  if (at.kind !== 'own') return apply(p.source, [into(p.source, at.decl, `remove ${t.el}`)]);
  let { start, end } = at.node.span; const ls = p.source.lastIndexOf('\n', start - 1) + 1, le = p.source.indexOf('\n', end);
  if (p.source.slice(ls, start).trim() === '' && p.source.slice(end, le < 0 ? undefined : le).trim() === '') { start = ls; end = le < 0 ? p.source.length : le + 1; }
  return apply(p.source, [{ from: start, to: end, text: '' }]);
}
const START: Partial<Record<KindName, string>> = { Tube: 'length: 10cm', Block: 'size: 5cm', Servo: 'axis: side', Distance: 'at: front', Camera: 'at: front', Slider: 'force: 40N; speed: 5cm/s; voltage: 6V..12.6V', Battery: '', Motor: 'at: (0, 5cm, 0)' };
export function insertPart(p0: Project, t: Target, type: string): { source: string; name: string } | undefined {
  const o = own(p0, t); if (!o) return undefined; const { p, at } = o, r = p.scene(t.scene)!.robots.find((x) => x.name === t.robot)!.model;
  const kind = p.kindOf(type); if (!kind) return undefined;
  const stem = (KINDS as Record<string, unknown>)[type] ? type.toLowerCase() : kind.toLowerCase(); let name = stem, i = 2; while (r.els.has(name)) name = stem + i++;
  const isKind = Object.prototype.hasOwnProperty.call(KINDS, type); let set = START[kind] ?? '';
  if (isKind && kind === 'Servo') set = 'stall: 1Nm; speed: 60rpm; ' + set; if (isKind && kind === 'Motor') set = 'stall: 0.5Nm; speed: 200rpm; ' + set; if (isKind && kind === 'Battery') set = 'voltage: 7.4V; capacity: 1500mAh; max_current: 20A';
  if (!isKind && kind === 'Slider') set = '';
  const tail = set ? ` { ${set} }` : '';
  return { name, source: apply(p.source, [at.kind === 'own' ? into(p.source, at.node, `${type} ${name}${tail}`, true) : into(p.source, at.decl, `${type} ${name} on ${t.el}${tail}`, true)]) };
}
export const fromLibrary = (p: Project, el: El) => !(el.node && el.node.typeSpan.file === p.file);
