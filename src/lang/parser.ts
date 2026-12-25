import type * as A from './ast';
import { closest, RoboError, type Span } from './diagnostics';
import { lex, type Token } from './lexer';

const TOP = ['use', 'part', 'robot', 'scene', 'behavior', 'behaviour', 'verify', 'stress', 'panel', 'fn', 'let'];
const STMTS = ['let', 'move', 'turn', 'drive', 'steer', 'open', 'close', 'stop', 'wait', 'if', 'while', 'repeat', 'every', 'for', 'together', 'do', 'say', 'fail', 'break', 'return'];

export function parse(source: string, file?: string): A.Program {
  return new Parser(source, file).program();
}

class Parser {
  toks: Token[];
  p = 0;
  constructor(private src: string, private file?: string) { this.toks = lex(src, file); }

  get t() { return this.toks[this.p]; }
  peek(n = 1) { return this.toks[Math.min(this.p + n, this.toks.length - 1)]; }
  next() { const t = this.t; if (this.p < this.toks.length - 1) this.p++; return t; }
  is(text: string, t = this.t) { return (t.kind === 'op' || t.kind === 'ident') && t.text === text; }
  eat(text: string) { if (this.is(text)) return this.next(); return undefined; }
  /** Keyword that must be on the same line. */
  eatHere(text: string) { if (!this.t.nl && this.is(text)) return this.next(); return undefined; }
  describe(t: Token) { return t.kind === 'eof' ? 'the end of the file' : t.kind === 'str' ? `the text "${t.text}"` : `"${t.text}"`; }
  fail(want: string, t = this.t, fix?: string): never {
    const b = this.toks[this.toks.indexOf(t) - 1];
    if (b?.kind === 'num' && !b.unit && t.kind === 'ident' && !t.nl) throw new RoboError('T102', `"${t.text}" is not a unit RoboGL knows.`, t, 'Common units: mm cm m, g kg, deg rad, rpm deg/s, s ms, N Nm kgcm, V A mAh, %.');
    throw new RoboError('L001', `Expected ${want} but found ${this.describe(t)}.`, t, fix); }
  expect(text: string, why?: string) { return this.eat(text) ?? this.fail(`"${text}"${why ? ` ${why}` : ''}`); }
  ident(what: string) { if (this.t.kind === 'ident') return this.next(); return this.fail(what); }
  str(what: string) { if (this.t.kind === 'str') return this.next(); return this.fail(`${what} in quotes`); }
  span(from: Span): Span { const e = this.toks[Math.max(0, this.p - 1)]; return { start: from.start, end: Math.max(from.end, e.end), line: from.line, col: from.col, file: this.file }; }
  text(from: Span) { return this.src.slice(from.start, this.span(from).end).replace(/\s+/g, ' '); }
  sep() { while (this.is(',') || this.is(';')) this.next(); }

  program(): A.Program {
    const decls: A.Decl[] = [];
    this.sep();
    while (this.t.kind !== 'eof') { decls.push(this.decl()); this.sep(); }
    return { decls, file: this.file, source: this.src };
  }

  decl(): A.Decl {
    const t = this.t, doc = t.doc;
    if (t.kind !== 'ident') this.fail('robot, scene, behavior, verify, stress, panel, part, fn or let');
    switch (t.text) {
      case 'use': { this.next(); const s = this.str('a file name'); return { k: 'use', path: s.text, span: this.span(t) }; }
      case 'let': { this.next(); const n = this.ident('a name'); this.expect('='); const value = this.expr(); return { k: 'let', name: n.text, nameSpan: n, value, doc, span: this.span(t) }; }
      case 'fn': {
        this.next(); const n = this.ident('a function name'); this.expect('(');
        const params: A.FnDecl['params'] = [];
        while (!this.is(')')) { const q = this.ident('a parameter name'); params.push({ name: q.text, span: q }); if (!this.eat(',')) break; }
        this.expect(')'); this.expect('=', 'before the formula');
        const body = this.expr();
        return { k: 'fn', name: n.text, nameSpan: n, params, body, doc, span: this.span(t) };
      }
      case 'part': {
        this.next(); const n = this.ident('a name for the part'); this.expect(':', 'and the kind of part it is');
        const b = this.ident('the kind of part, such as Servo');
        const props: A.Prop[] = [];
        this.expect('{');
        this.sep();
        while (!this.is('}')) { props.push(this.prop()); this.sep(); }
        this.expect('}');
        return { k: 'part', name: n.text, nameSpan: n, base: b.text, baseSpan: b, props, doc, span: this.span(t) };
      }
      case 'robot': return this.robot(doc);
      case 'scene': {
        this.next(); const n = this.ident('a name for the scene');
        const open = this.expect('{');
        const { props, children } = this.block();
        const close = this.toks[this.p - 1];
        return { k: 'scene', name: n.text, nameSpan: n, props, children, doc, span: this.span(t), bodyStart: open.end, bodyEnd: close.start };
      }
      case 'behavior': case 'behaviour': {
        this.next(); const n = this.ident('a name for the behavior');
        const params: A.Param[] = [];
        if (this.eat('(')) {
          while (!this.is(')')) {
            const q = this.ident('a parameter name');
            const type = this.eat(':') ? this.ident('a kind such as length, angle, time, number or position').text : undefined;
            const def = this.eat('=') ? this.expr() : undefined;
            params.push({ name: q.text, span: q, type, def });
            if (!this.eat(',')) break;
          }
          this.expect(')');
        }
        const [scene, sceneSpan] = this.inScene();
        return { k: 'behavior', name: n.text, nameSpan: n, params, scene, sceneSpan, body: this.body(), doc, span: this.span(t) };
      }
      case 'verify': return this.verify(doc);
      case 'stress': return this.stress(doc);
      case 'panel': return this.panel(doc);
    }
    const g = closest(t.text, TOP);
    return this.fail('robot, scene, behavior, verify, stress, panel, part, fn or let', t, g ? `Did you mean "${g}"?` : undefined);
  }

  inScene(): [string | undefined, Span | undefined] {
    if (this.eatHere('in')) { const s = this.ident('a scene name'); return [s.text, s]; }
    return [undefined, undefined];
  }

  robot(doc?: string): A.RobotDecl {
    const t = this.next(); const n = this.ident('a name for the robot');
    const base = this.eat(':') ? this.ident('the robot to start from') : undefined;
    const open = this.expect('{');
    const props: A.Prop[] = [], children: A.ElementNode[] = [], removes: A.RobotDecl['removes'] = [], swaps: A.Swap[] = [];
    this.sep();
    while (!this.is('}')) {
      if (this.t.kind === 'eof') this.fail('"}" to close the robot');
      if (this.is('remove') && this.peek().kind === 'ident' && !this.is(':', this.peek())) {
        const s = this.next(); const r = this.ident('the part to remove'); removes.push({ name: r.text, span: this.span(s) });
      } else if (this.is('swap') && this.peek().kind === 'ident') {
        const s = this.next(); const r = this.ident('the part to replace'); this.expect('for', 'and the new kind of part');
        const ty = this.ident('the new kind of part');
        let ps: A.Prop[] = [];
        if (this.eatHere('{')) { const b = this.block(); ps = b.props; }
        swaps.push({ name: r.text, nameSpan: r, type: ty.text, typeSpan: ty, props: ps, span: this.span(s) });
      } else if (this.isProp()) props.push(this.prop());
      else children.push(this.element());
      this.sep();
    }
    const close = this.expect('}');
    return { k: 'robot', name: n.text, nameSpan: n, base: base?.text, baseSpan: base, props, children, removes, swaps, doc, span: this.span(t), bodyStart: open.end, bodyEnd: close.start };
  }

  isProp() {
    if (this.t.kind !== 'ident') return false;
    let i = 1;
    while (this.is('.', this.peek(i)) && this.peek(i + 1).kind === 'ident') i += 2;
    return this.is(':', this.peek(i));
  }
  prop(): A.Prop {
    const t = this.ident('a setting name'); const path = [t.text];
    while (this.eat('.')) path.push(this.ident('a setting name').text);
    const nameSpan = this.span(t);
    this.expect(':', `after "${path.join('.')}"`);
    const value = this.expr();
    return { name: path[path.length - 1], path, value, span: this.span(t), nameSpan };
  }
  /** After "{": settings and nested parts up to and including "}". */
  block() {
    const props: A.Prop[] = [], children: A.ElementNode[] = [];
    this.sep();
    while (!this.is('}')) {
      if (this.t.kind === 'eof') this.fail('"}" to close this block');
      if (this.isProp()) props.push(this.prop()); else children.push(this.element());
      this.sep();
    }
    this.expect('}');
    return { props, children };
  }
  element(): A.ElementNode {
    const ty = this.ident('a part such as Servo or Tube, or a setting such as "mass: 1kg"');
    const doc = ty.doc;
    if (this.t.kind === 'num' || this.t.kind === 'str' || this.is('=')) this.fail(`":" after "${ty.text}"`, this.t, `Settings are written as name: value, for example ${ty.text}: ${this.is('=') ? 'value' : this.t.text}`);
    let name: Token | undefined, on: Token | undefined;
    if (this.t.kind === 'ident' && !this.t.nl && !this.is('on')) name = this.next();
    if (this.eatHere('on')) on = this.ident('the part to attach to');
    let props: A.Prop[] = [], children: A.ElementNode[] = [], bodyStart: number | undefined, bodyEnd: number | undefined;
    if (this.is('{')) {
      bodyStart = this.next().end;
      ({ props, children } = this.block());
      bodyEnd = this.toks[this.p - 1].start;
    }
    return { k: 'element', type: ty.text, typeSpan: ty, name: name?.text, nameSpan: name, on: on?.text, onSpan: on, props, children, doc, span: this.span(ty), bodyStart, bodyEnd };
  }

  // ---- behaviours -------------------------------------------------------
  body(): A.Stmt[] {
    this.expect('{');
    const out: A.Stmt[] = [];
    this.sep();
    while (!this.is('}')) {
      if (this.t.kind === 'eof') this.fail('"}" to close this block');
      out.push(this.stmt()); this.sep();
    }
    this.expect('}');
    return out;
  }
  callArgs() {
    const args: A.Expr[] = [], named: { name: string; value: A.Expr }[] = [];
    if (!this.t.nl && this.eat('(')) {
      while (!this.is(')')) {
        if (this.t.kind === 'ident' && this.is(':', this.peek())) { const n = this.next(); this.next(); named.push({ name: n.text, value: this.expr() }); }
        else args.push(this.expr());
        if (!this.eat(',')) break;
      }
      this.expect(')');
    }
    return { args, named };
  }
  stmt(): A.Stmt {
    const t = this.t;
    // `x = ...` and `arm.elbow.angle = ...` win over keywords, so a robot may be called "drive".
    const kw = t.kind === 'ident' && STMTS.includes(t.text) && !this.is('=', this.peek()) && !this.is('.', this.peek());
    if (!kw) {
      if (t.kind !== 'ident') this.fail('an action such as move, turn, drive, wait or let');
      const target = this.postfix();
      if (this.eat('=')) { const value = this.expr(); return { k: 'assign', target, value, span: this.span(t) }; }
      const g = target.k === 'name' ? closest(target.name, STMTS) : undefined;
      this.fail('"=" or an action', this.t, g ? `Did you mean "${g}"?` : target.k === 'call' ? 'To run another behavior, write: do name(...)' : undefined);
    }
    this.next();
    switch (t.text) {
      case 'let': { const n = this.ident('a name'); this.expect('='); const value = this.expr(); return { k: 'let', name: n.text, nameSpan: n, value, span: this.span(t) }; }
      case 'move': {
        const target = this.postfix(); this.expect('to', 'and a position');
        const to = this.expr(); let over: A.Expr | undefined, speed: A.Expr | undefined, facing: A.Expr | undefined;
        for (;;) {
          if (this.eatHere('over')) over = this.expr(); else if (this.eatHere('at')) speed = this.expr(); else if (this.eatHere('facing')) facing = this.expr(); else break;
        }
        return { k: 'move', target, to, over, speed, facing, span: this.span(t) };
      }
      case 'turn': {
        const target = this.postfix(); let to: A.Expr | undefined, by: A.Expr | undefined, over: A.Expr | undefined, speed: A.Expr | undefined;
        if (this.eat('to')) to = this.expr(); else { this.expect('by', 'or "to", and an angle'); by = this.expr(); }
        for (;;) { if (this.eatHere('over')) over = this.expr(); else if (this.eatHere('at')) speed = this.expr(); else break; }
        return { k: 'turn', target, to, by, over, speed, span: this.span(t) };
      }
      case 'drive': {
        const target = this.postfix(); let dir: 'forward' | 'back' | undefined, dist: A.Expr | undefined, to: A.Expr | undefined, speed: A.Expr | undefined;
        if (this.eat('forward')) { dir = 'forward'; dist = this.expr(); } else if (this.eat('back')) { dir = 'back'; dist = this.expr(); }
        else { this.expect('to', ', "forward" or "back"'); to = this.expr(); }
        if (this.eatHere('at')) speed = this.expr();
        return { k: 'drive', target, dir, dist, to, speed, span: this.span(t) };
      }
      case 'steer': {
        const target = this.postfix(); this.expect('at', 'and a speed'); const speed = this.expr();
        const turning = this.eatHere('turning') ? this.expr() : undefined;
        return { k: 'steer', target, speed, turning, span: this.span(t) };
      }
      case 'open': case 'close': return { k: t.text, target: this.postfix(), span: this.span(t) };
      case 'stop': { const target = this.t.kind === 'ident' && !this.t.nl ? this.postfix() : undefined; return { k: 'stop', target, span: this.span(t) }; }
      case 'wait': {
        if (this.eat('until')) { const until = this.expr(); let upTo: A.Expr | undefined; if (this.eatHere('for')) { this.expect('up'); this.expect('to'); upTo = this.expr(); } return { k: 'wait', until, upTo, span: this.span(t) }; }
        return { k: 'wait', time: this.expr(), span: this.span(t) };
      }
      case 'if': {
        const cond = this.expr(); const then = this.body(); let els: A.Stmt[] | undefined;
        if (this.eat('else')) els = this.is('if') ? [this.stmt()] : this.body();
        return { k: 'if', cond, then, else: els, span: this.span(t) };
      }
      case 'while': { const cond = this.expr(); return { k: 'while', cond, body: this.body(), span: this.span(t) }; }
      case 'repeat': { let times: A.Expr | undefined; if (!this.is('{')) { times = this.expr(); this.eat('times'); } return { k: 'repeat', times, body: this.body(), span: this.span(t) }; }
      case 'every': { const period = this.expr(); return { k: 'every', period, body: this.body(), span: this.span(t) }; }
      case 'for': { const n = this.ident('a name'); this.expect('in'); const range = this.expr(); return { k: 'for', name: n.text, nameSpan: n, range, body: this.body(), span: this.span(t) }; }
      case 'together': return { k: 'together', branches: this.body(), span: this.span(t) };
      case 'do': { const n = this.ident('the behavior to run'); const { args, named } = this.callArgs(); return { k: 'do', name: n.text, nameSpan: n, args, named, span: this.span(t) }; }
      case 'say': { const parts = [this.expr()]; while (this.eat(',')) parts.push(this.expr()); return { k: 'say', parts, span: this.span(t) }; }
      case 'fail': { const message = this.t.kind === 'str' && !this.t.nl ? this.expr() : undefined; return { k: 'fail', message, span: this.span(t) }; }
      default: return { k: t.text as 'break' | 'return', span: this.span(t) };
    }
  }

  // ---- verify, stress, panel -------------------------------------------
  verify(doc?: string): A.VerifyDecl {
    const t = this.next(); const title = this.str('a sentence saying what should be true');
    const [scene, sceneSpan] = this.inScene();
    this.expect('{');
    const v: A.VerifyDecl = { k: 'verify', title: title.text, titleSpan: title, scene, sceneSpan, claims: [], doc, span: t };
    this.sep();
    while (!this.is('}')) {
      const s = this.t;
      if (this.eat('run')) { const n = this.ident('the behavior to run'); v.run = { name: n.text, nameSpan: n, ...this.callArgs() }; }
      else if (this.is('limit')) { this.next(); this.expect(':'); v.limit = this.expr(); }
      else if (s.kind === 'ident' && ['always', 'never', 'eventually', 'finally', 'finishes'].includes(s.text)) v.claims.push(this.claim());
      else {
        const g = closest(s.text, ['always', 'never', 'eventually', 'finally', 'finishes', 'run', 'limit']);
        this.fail('run, limit, always, never, eventually, finally or finishes', s, g ? `Did you mean "${g}"?` : undefined);
      }
      this.sep();
    }
    this.expect('}');
    v.span = this.span(t);
    return v;
  }
  claim(): A.Claim {
    const t = this.next(); const op = t.text as A.Claim['op'];
    const c: A.Claim = { op, text: '', span: t };
    if (op !== 'finishes') c.cond = this.expr();
    for (;;) {
      if (this.eatHere('by')) c.by = this.expr();
      else if (this.eatHere('after')) c.from = this.expr();
      else if (this.eatHere('from')) { c.from = this.expr(); this.expect('to'); c.to = this.expr(); }
      else if (this.eatHere('for')) c.hold = this.expr();
      else break;
    }
    c.span = this.span(t); c.text = this.text(t);
    return c;
  }
  stress(doc?: string): A.StressDecl {
    const t = this.next(); const title = this.str('a title');
    this.expect('{');
    const s: A.StressDecl = { k: 'stress', title: title.text, titleSpan: title, vary: [], doc, span: t };
    this.sep();
    while (!this.is('}')) {
      const q = this.t;
      if (this.eat('of')) { const o = this.str('the title of a verify block'); s.of = o.text; s.ofSpan = o; }
      else if (this.eat('vary')) {
        const f = this.ident('something to vary, such as cube.mass'); const path = [f.text];
        while (this.eat('.')) path.push(this.ident('a setting name').text);
        const v: A.Vary = { path, span: q, text: '' };
        if (this.eat('by')) v.by = this.expr();
        else { this.expect('from', 'or "by"'); const lo = this.expr(); this.expect('to'); const hi = this.expr(); v.range = { k: 'range', lo, hi, span: this.span(q) }; }
        v.span = this.span(q); v.text = this.text(q); s.vary.push(v);
      } else if (this.is('runs') || this.is('seed') || this.is('require')) {
        const key = this.next().text as 'runs' | 'seed' | 'require'; this.expect(':'); s[key] = this.expr();
      } else this.fail('of, vary, runs, seed or require');
      this.sep();
    }
    this.expect('}');
    s.span = this.span(t);
    return s;
  }
  panel(doc?: string): A.PanelDecl {
    const t = this.next(); const [scene, sceneSpan] = this.inScene();
    this.expect('{');
    const items: A.PanelItem[] = [];
    this.sep();
    while (!this.is('}')) {
      const s = this.ident('title, button, slider, gauge, chart, number, lamp or joystick');
      if (s.text === 'title') this.eat(':');
      const label = this.str('a label').text;
      switch (s.text) {
        case 'title': items.push({ k: 'title', label, span: this.span(s) }); break;
        case 'button': { this.expect('runs', 'and a behavior'); const n = this.ident('the behavior to run'); const { args, named } = this.callArgs(); items.push({ k: 'button', label, run: n.text, runSpan: n, args, named, span: this.span(s) }); break; }
        case 'slider': { this.expect('sets', 'and what it controls'); const target = this.postfix(); const range = this.eatHere('from') ? this.fromTo() : undefined; items.push({ k: 'slider', label, target, range, span: this.span(s) }); break; }
        case 'joystick': { this.expect('steers', 'and a robot'); items.push({ k: 'joystick', label, target: this.postfix(), span: this.span(s) }); break; }
        case 'gauge': case 'chart': case 'lamp': case 'number': {
          this.expect('shows', 'and a value'); const shows = [this.expr()];
          while (this.eat(',')) shows.push(this.expr());
          const range = this.eatHere('from') ? this.fromTo() : undefined;
          items.push({ k: s.text, label, shows, range, span: this.span(s) }); break;
        }
        default: this.fail('title, button, slider, gauge, chart, number, lamp or joystick', s);
      }
      this.sep();
    }
    this.expect('}');
    return { k: 'panel', scene, sceneSpan, items, doc, span: this.span(t) };
  }
  fromTo(): A.Expr { const a = this.t; const lo = this.expr(); this.expect('to'); const hi = this.expr(); return { k: 'range', lo, hi, span: this.span(a) }; }

  // ---- expressions ------------------------------------------------------
  private depth = 0; // inside parentheses, line breaks do not end an expression
  private op(...names: string[]) { return (this.depth > 0 || !this.t.nl) && names.some((n) => this.is(n)) ? this.next().text : undefined; }
  expr(): A.Expr {
    const s = this.t; const lo = this.or();
    if (this.op('..')) { const hi = this.or(); return { k: 'range', lo, hi, span: this.span(s) }; }
    return lo;
  }
  private left(sub: () => A.Expr, ...ops: string[]): A.Expr {
    const s = this.t; let a = sub.call(this); let o: string | undefined;
    while ((o = this.op(...ops))) { const b = sub.call(this); a = { k: 'bin', op: o, a, b, span: this.span(s) }; }
    return a;
  }
  or() { return this.left(this.and, 'or'); }
  and() { return this.left(this.not, 'and'); }
  not(): A.Expr { const s = this.t; if (this.op('not') ?? (this.is('not') ? this.next() : undefined)) { const e = this.not(); return { k: 'un', op: 'not', e, span: this.span(s) }; } return this.cmp(); }
  cmp(): A.Expr {
    const s = this.t; const a = this.add(); const o = this.op('<', '<=', '>', '>=', '==', '!=');
    if (!o) return a;
    const b = this.add();
    if (['<', '<=', '>', '>='].some((x) => this.is(x)) && !this.t.nl) this.fail('"and"', this.t, 'Write a < b and b < c instead of a < b < c.');
    return { k: 'bin', op: o, a, b, span: this.span(s) };
  }
  add() { return this.left(this.mul, '+', '-'); }
  mul() { return this.left(this.unary, '*', '/'); }
  unary(): A.Expr { const s = this.t; if (this.is('-')) { this.next(); const e = this.unary(); return e.k === 'num' ? { ...e, value: -e.value, span: this.span(s) } : { k: 'un', op: '-', e, span: this.span(s) }; } return this.pow(); }
  pow(): A.Expr { const s = this.t; const a = this.postfix(); if (this.op('^')) { const b = this.unary(); return { k: 'bin', op: '^', a, b, span: this.span(s) }; } return a; }
  postfix(): A.Expr {
    const s = this.t; let e = this.primary();
    for (;;) {
      if (this.is('.') && (this.depth > 0 || !this.t.nl)) { this.next(); const n = this.ident('a name after "."'); e = { k: 'field', obj: e, name: n.text, nameSpan: n, span: this.span(s) }; }
      else if (this.is('(') && !this.t.nl && !this.t.sp && (e.k === 'name' || e.k === 'field')) { this.depth++; const { args, named } = this.callArgs(); this.depth--; e = { k: 'call', fn: e, args, named, span: this.span(s) }; }
      else return e;
    }
  }
  primary(): A.Expr {
    const t = this.t;
    if (t.kind === 'num') { this.next(); return { k: 'num', value: t.value!, dim: t.dim!, unit: t.unit, span: t }; }
    if (t.kind === 'str') { this.next(); return { k: 'str', value: t.text, span: t }; }
    if (t.kind === 'ident') {
      this.next();
      if (t.text === 'yes' || t.text === 'true') return { k: 'bool', value: true, span: t };
      if (t.text === 'no' || t.text === 'false') return { k: 'bool', value: false, span: t };
      return { k: 'name', name: t.text, span: t };
    }
    if (this.is('(')) {
      this.next(); this.depth++;
      const items = [this.expr()];
      while (this.eat(',')) { if (this.is(')')) break; items.push(this.expr()); }
      this.depth--;
      this.expect(')');
      return items.length === 1 ? items[0] : { k: 'vec', items, span: this.span(t) };
    }
    return this.fail('a value');
  }
}
