import { autocompletion, closeBrackets, closeBracketsKeymap, type Completion, type CompletionContext, type CompletionResult } from '@codemirror/autocomplete';
import { defaultKeymap, history, historyKeymap, indentWithTab } from '@codemirror/commands';
import { bracketMatching, HighlightStyle, indentOnInput, indentUnit, StreamLanguage, syntaxHighlighting } from '@codemirror/language';
import { lintGutter, setDiagnostics } from '@codemirror/lint';
import { EditorState, StateEffect, StateField } from '@codemirror/state';
import { Decoration, type DecorationSet, drawSelection, EditorView, highlightActiveLine, keymap, lineNumbers } from '@codemirror/view';
import { tags as t } from '@lezer/highlight';
import type { Diagnostic } from '../lang/diagnostics';
import { FUNCTIONS, typeOf } from '../lang/types';
import { UNITS } from '../lang/units';
import { KINDS, type KindName } from '../model/kinds';
import type { Project } from '../project';

const KEY = new Set('use part robot scene behavior behaviour verify stress panel fn let on in remove swap for move turn drive steer open close stop wait until up to by at over facing turning forward back if else while repeat times every together do say fail break return run limit always never eventually finally finishes after from vary of runs shows sets steers title button slider gauge chart lamp number joystick and or not yes no'.split(' '));
const lang = StreamLanguage.define<{ c: boolean }>({
  startState: () => ({ c: false }),
  token(s, st) {
    if (st.c) { if (s.match(/.*?\*\//)) st.c = false; else s.skipToEnd(); return 'comment'; }
    if (s.eatSpace()) return null;
    if (s.match('//')) { s.skipToEnd(); return 'comment'; }
    if (s.match('/*')) { st.c = true; return 'comment'; }
    if (s.match(/"(?:[^"\\]|\\.)*"?/)) return 'string';
    if (s.match(/\d[\d_]*(?:\.\d+)?(?:e[+-]?\d+)?/i)) { const m = s.match(/ ?([A-Za-z]+|°|%)(\^-?\d)?(?:[/*·][A-Za-z]+(\^-?\d)?)*/, false) as RegExpMatchArray | null; if (m && UNITS[m[1]]) { s.match(m[0]); } return 'number'; }
    if (s.match(/[A-Za-z_]\w*/)) { const w = s.current(); if (s.match(/\s*:/, false)) return 'propertyName'; if (/^[A-Z]/.test(w)) return 'typeName'; if (KEY.has(w)) return 'keyword'; if (s.match('(', false)) return 'function'; return 'variableName'; }
    s.next(); return 'punctuation';
  },
  tokenTable: { function: t.function(t.variableName) },
  languageData: { commentTokens: { line: '//', block: { open: '/*', close: '*/' } }, closeBrackets: { brackets: ['(', '{', '"'] }, indentOnInput: /^\s*\}$/ },
});
const look = HighlightStyle.define([
  { tag: t.keyword, color: 'var(--c-key)', fontWeight: '600' }, { tag: t.typeName, color: 'var(--c-type)', fontWeight: '600' }, { tag: t.propertyName, color: 'var(--c-prop)' }, { tag: t.number, color: 'var(--c-num)' },
  { tag: t.string, color: 'var(--c-str)' }, { tag: t.comment, color: 'var(--c-com)' }, { tag: t.function(t.variableName), color: 'var(--c-key)' }, { tag: t.punctuation, color: 'var(--c-pun)' },
]);
const setLines = StateEffect.define<{ from: number; to: number }[]>(), line = Decoration.line({ class: 'cm-running' });
const running = StateField.define<DecorationSet>({ create: () => Decoration.none, update(d, tr) { d = d.map(tr.changes); for (const e of tr.effects) if (e.is(setLines)) d = Decoration.set(e.value.filter((r) => r.from <= tr.state.doc.length).map((r) => line.range(tr.state.doc.lineAt(r.from).from)).filter((r, i, a) => !i || r.from !== a[i - 1].from), true); return d; }, provide: (f) => EditorView.decorations.from(f) });

export class Editor {
  view: EditorView; private quiet = false;
  constructor(host: HTMLElement, doc: string, private project: () => Project | null, onChange: (s: string) => void, onCursor: (pos: number) => void) {
    this.view = new EditorView({ parent: host, state: EditorState.create({ doc, extensions: [
      lineNumbers(), history(), drawSelection(), indentUnit.of('  '), EditorState.tabSize.of(2), indentOnInput(), bracketMatching(), closeBrackets(), highlightActiveLine(), lang, syntaxHighlighting(look), lintGutter(), running, EditorView.lineWrapping,
      autocompletion({ override: [(c) => this.complete(c)], icons: false }), keymap.of([...closeBracketsKeymap, ...defaultKeymap, ...historyKeymap, indentWithTab]), EditorView.contentAttributes.of({ 'aria-label': 'RoboGL program', autocapitalize: 'off', autocorrect: 'off', spellcheck: 'false' }),
      EditorView.updateListener.of((u) => { if (u.docChanged && !this.quiet) onChange(u.state.doc.toString()); if (u.selectionSet && !u.docChanged && u.transactions.some((x) => x.isUserEvent('select.pointer'))) onCursor(u.state.selection.main.head); }),
    ] }) });
  }
  get text() { return this.view.state.doc.toString(); }
  /** Replace the text but keep undo history: only the part that differs is changed. */
  set(s: string, silent = false) { const o = this.text; if (o === s) return; let a = 0; while (a < o.length && a < s.length && o[a] === s[a]) a++; let b = 0; while (b < o.length - a && b < s.length - a && o[o.length - 1 - b] === s[s.length - 1 - b]) b++; this.quiet = silent; this.view.dispatch({ changes: { from: a, to: o.length - b, insert: s.slice(a, s.length - b) }, userEvent: 'input' }); this.quiet = false; }
  problems(list: Diagnostic[], file?: string) { const n = this.view.state.doc.length; this.view.dispatch(setDiagnostics(this.view.state, list.filter((d) => d.span.file === file).map((d) => ({ from: Math.min(d.span.start, n), to: Math.min(Math.max(d.span.end, d.span.start + 1), n), severity: d.severity, message: d.fix ? `${d.message}\n${d.fix}` : d.message })))); }
  mark(r: { from: number; to: number }[]) { this.view.dispatch({ effects: setLines.of(r) }); }
  goto(from: number, to: number, focus = false) { const n = this.view.state.doc.length; this.view.dispatch({ selection: { anchor: Math.min(from, n), head: Math.min(to, n) }, effects: EditorView.scrollIntoView(Math.min(from, n), { y: 'center' }) }); if (focus) this.view.focus(); }

  private complete(c: CompletionContext): CompletionResult | null {
    const p = this.project(), doc = c.state.doc.toString(), dot = c.matchBefore(/[A-Za-z_][\w.]*\.\w*/);
    if (dot && p) { // after a dot: what this thing has
      const path = dot.text.split('.'), last = path.pop()!, scene = p.scene(); if (!scene) return null;
      const e = path.slice(1).reduce<any>((o, n) => ({ k: 'field', obj: o, name: n, nameSpan: NS, span: NS }), { k: 'name', name: path[0], span: NS }); let ty; try { ty = typeOf(e, p.scopeOf(scene), p.scratch()); } catch { return null; } if (ty.k !== 'ref') return null; const ref = ty.ref;
      return { from: c.pos - last.length, options: ref.names().map((n) => { const f = ref.field(n) ?? ref.method(n); return { label: n, apply: ref.method(n) ? `${n}()` : n, detail: f?.sense === 'truth' ? 'simulation only' : f?.ty.k === 'ref' ? 'part' : '', boost: f?.sense === 'truth' ? -5 : f?.ty.k === 'ref' ? 2 : 0 } satisfies Completion; }) };
    }
    const w = c.matchBefore(/\w+/); if (!w && !c.explicit) return null; const from = w?.from ?? c.pos, before = doc.slice(0, from);
    const o: Completion[] = []; let depth = 0, i = before.length - 1; while (i >= 0) { if (before[i] === '}') depth++; else if (before[i] === '{') { if (!depth) break; depth--; } i--; }
    const head = i >= 0 ? /([A-Za-z]\w*)(?:\s+\w+)?(?:\s+on\s+\w+)?\s*$/.exec(before.slice(Math.max(0, i - 120), i)) : null, kind = head && p?.kindOf(head[1]) as KindName | undefined;
    if (kind && /[{;,\n]\s*$/.test(before)) for (const [k, s] of Object.entries(KINDS[kind].props)) o.push({ label: k, apply: `${k}: `, detail: s.def ?? '', info: s.doc, boost: 5 });
    if (p) for (const n of [...p.parts.keys()]) o.push({ label: n, detail: p.parts.get(n)!.base, info: p.parts.get(n)!.doc }); for (const [k, v] of Object.entries(KINDS)) o.push({ label: k, detail: v.group, info: v.doc }); if (p) for (const [k, r] of p.robots) o.push({ label: k, detail: 'robot', info: r.doc });
    const sc = p?.scene(); if (sc) for (const n of [...sc.robots.map((r) => r.name), ...sc.objects.map((x) => x.name)]) o.push({ label: n, detail: 'in the scene', boost: 3 });
    if (p) for (const n of p.behaviors.keys()) o.push({ label: n, detail: 'behavior' }); for (const [n, f] of Object.entries(FUNCTIONS)) o.push({ label: n, detail: f.sig, info: f.doc, boost: -2 }); for (const k of KEY) o.push({ label: k, boost: -1 });
    return { from, options: o, validFor: /^\w*$/ };
  }
}
const NS = { start: 0, end: 0, line: 1, col: 1 };
