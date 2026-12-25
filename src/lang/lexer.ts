import { RoboError, type Span } from './diagnostics';
import { D, UNITS, mulDim, divDim, powDim, type Dim } from './units';

export type TokKind = 'num' | 'str' | 'ident' | 'op' | 'eof';
export interface Token extends Span {
  kind: TokKind;
  text: string;
  /** True when a line break comes before this token. */
  nl: boolean;
  /** True when white space comes before this token. */
  sp: boolean;
  value?: number;
  dim?: Dim;
  /** Unit as written, or undefined for a bare number. */
  unit?: string;
  /** Doc comment (`///`) directly above. */
  doc?: string;
}

const OPS = ['..', '->', '<=', '>=', '==', '!=', '{', '}', '(', ')', ',', ':', ';', '.', '+', '-', '*', '/', '^', '<', '>', '='];
const UNIT_WORD = /^(?:[A-Za-z]+|°|%)/;
const isIdStart = (c: string) => /[A-Za-z_]/.test(c);
const isId = (c: string) => /[A-Za-z0-9_]/.test(c);

export function lex(src: string, file?: string): Token[] {
  const out: Token[] = [];
  let i = 0, line = 1, lineStart = 0, nl = true, sp = false;
  let doc: string[] = [];
  const at = (start: number, end: number, ln = line, ls = lineStart): Span => ({ start, end, line: ln, col: start - ls + 1, file });
  const push = (kind: TokKind, start: number, extra: Partial<Token> = {}) => {
    out.push({ kind, text: src.slice(start, i), ...at(start, i), nl, sp, doc: doc.length ? doc.join('\n') : undefined, ...extra });
    nl = false; sp = false; doc = [];
  };

  while (i < src.length) {
    const c = src[i];
    if (c === '\n') { i++; line++; lineStart = i; nl = true; sp = true; continue; }
    if (c === ' ' || c === '\t' || c === '\r' || c === '\u00a0') { i++; sp = true; continue; }
    if (c === '/' && src[i + 1] === '/') {
      const isDoc = src[i + 2] === '/';
      const s = i + (isDoc ? 3 : 2);
      while (i < src.length && src[i] !== '\n') i++;
      if (isDoc) doc.push(src.slice(s, i).trim()); else doc = [];
      continue;
    }
    if (c === '/' && src[i + 1] === '*') {
      const s = i; const ln = line, ls = lineStart;
      i += 2;
      while (i < src.length && !(src[i] === '*' && src[i + 1] === '/')) { if (src[i] === '\n') { line++; lineStart = i + 1; nl = true; } i++; }
      if (i >= src.length) throw new RoboError('L001', 'This comment is never closed.', at(s, s + 2, ln, ls), 'Add */ where the comment should end.');
      i += 2; sp = true; continue;
    }
    if (c === '"') {
      const s = i; i++;
      let v = '';
      while (i < src.length && src[i] !== '"') {
        if (src[i] === '\n') throw new RoboError('L001', 'This text is missing its closing quote.', at(s, i), 'Add " at the end of the text.');
        if (src[i] === '\\' && i + 1 < src.length) { i++; v += src[i] === 'n' ? '\n' : src[i]; i++; continue; }
        v += src[i++];
      }
      if (i >= src.length) throw new RoboError('L001', 'This text is missing its closing quote.', at(s, s + 1), 'Add " at the end of the text.');
      i++;
      push('str', s, { text: v });
      continue;
    }
    if (/[0-9]/.test(c) || (c === '.' && /[0-9]/.test(src[i + 1] ?? '') && out[out.length - 1]?.text !== '.')) {
      const s = i;
      while (/[0-9_]/.test(src[i] ?? '')) i++;
      if (src[i] === '.' && /[0-9]/.test(src[i + 1] ?? '')) { i++; while (/[0-9_]/.test(src[i] ?? '')) i++; }
      const exp = /^[eE][+-]?[0-9]+/.exec(src.slice(i, i + 8));
      if (exp) i += exp[0].length;
      let value = Number(src.slice(s, i).replace(/_/g, ''));
      let dim: Dim = D.none, unit: string | undefined;
      // A unit may follow directly or after spaces, on the same line.
      let j = i;
      while (src[j] === ' ') j++;
      const word = readUnit(src, j);
      if (word) {
        const uStart = j;
        let scale = UNITS[word].scale;
        dim = UNITS[word].dim;
        j += word.length;
        const p0 = readPow(src, j);
        if (p0) { scale = scale ** p0.n; dim = powDim(dim, p0.n); j += p0.len; }
        // Compound units are written without spaces: m/s^2, N*m, deg/s
        while (src[j] === '/' || src[j] === '*' || src[j] === '·') {
          const w = readUnit(src, j + 1);
          if (!w) break;
          let k = j + 1 + w.length;
          const p = readPow(src, k);
          const n = p?.n ?? 1;
          if (p) k += p.len;
          const f = UNITS[w].scale ** n, fd = powDim(UNITS[w].dim, n);
          if (src[j] === '/') { scale /= f; dim = divDim(dim, fd); } else { scale *= f; dim = mulDim(dim, fd); }
          j = k;
        }
        unit = src.slice(uStart, j);
        value *= scale;
        i = j;
      } else if (src[i] && isIdStart(src[i])) {
        let k = i; while (isId(src[k] ?? '')) k++;
        const w = src.slice(i, k);
        throw new RoboError('T102', `"${w}" is not a unit RoboGL knows.`, at(i, k), 'Common units: mm cm m, g kg, deg rad, rpm deg/s, s ms, N Nm kgcm, V A mAh, %.');
      }
      push('num', s, { value, dim, unit });
      continue;
    }
    if (isIdStart(c)) {
      const s = i;
      while (i < src.length && isId(src[i])) i++;
      push('ident', s);
      continue;
    }
    const op = OPS.find((o) => src.startsWith(o, i));
    if (op) { const s = i; i += op.length; push('op', s); continue; }
    throw new RoboError('L001', `"${c}" has no meaning in RoboGL.`, at(i, i + 1), 'Delete it, or put it inside quotes if it is text.');
  }
  const s = i;
  push('eof', s);
  return out;
}

function readUnit(src: string, j: number): string | undefined {
  const m = UNIT_WORD.exec(src.slice(j, j + 8));
  if (!m) return undefined;
  const w = m[0];
  if (!Object.prototype.hasOwnProperty.call(UNITS, w)) return undefined;
  if (w !== '%' && /[A-Za-z0-9_]/.test(src[j + w.length] ?? '')) return undefined;
  return w;
}
function readPow(src: string, j: number): { n: number; len: number } | undefined {
  const m = /^\^(-?[0-9])/.exec(src.slice(j, j + 3));
  return m ? { n: Number(m[1]), len: m[0].length } : undefined;
}
