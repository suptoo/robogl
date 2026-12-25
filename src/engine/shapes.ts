import { add, cross, dot, mtv, mv, norm, scale, sub, unit, type M3, type V3 } from './m3';

/** Shapes are centred on their own frame. Cylinders lie along local z. */
export type Shape =
  | { t: 'box'; h: V3 }
  | { t: 'sphere'; r: number }
  | { t: 'cyl'; r: number; h: number /* half length */; thin?: boolean /* a wheel: touches the floor in one point */ };

export const boundR = (s: Shape) => (s.t === 'box' ? norm(s.h) : s.t === 'sphere' ? s.r : Math.sqrt(s.r * s.r + s.h * s.h));

/** Points of a shape that can touch a surface whose outward normal (towards the shape) is n. */
export function supportPoints(s: Shape, p: V3, R: M3, n: V3): V3[] {
  if (s.t === 'sphere') return [sub(p, scale(n, s.r))];
  if (s.t === 'box') {
    const out: V3[] = [];
    for (let i = 0; i < 8; i++) out.push(add(p, mv(R, [i & 1 ? s.h[0] : -s.h[0], i & 2 ? s.h[1] : -s.h[1], i & 4 ? s.h[2] : -s.h[2]])));
    return out;
  }
  const ax: V3 = [R[2], R[5], R[8]];
  const along = dot(n, ax);
  let d = sub(scale(n, -1), scale(ax, -along)); // direction within the disc that points at the surface
  const len = norm(d);
  d = len > 1e-4 ? scale(d, 1 / len) : [R[0], R[3], R[6]];
  if (s.thin) return [add(p, scale(d, s.r))];
  const e = cross(ax, d), out: V3[] = [];
  const C = -0.5, S = 0.8660254037844386;
  for (const side of [-s.h, s.h]) {
    const c = add(p, scale(ax, side));
    out.push(add(c, scale(d, s.r)), add(c, scale(add(scale(d, C), scale(e, S)), s.r)), add(c, scale(add(scale(d, C), scale(e, -S)), s.r)));
  }
  return out;
}

/** Signed gap (negative = inside) and outward normal of the shape's surface nearest to q. */
export function surface(s: Shape, p: V3, R: M3, q: V3): { gap: number; n: V3 } {
  const d = sub(q, p);
  if (s.t === 'sphere') { const r = norm(d); return { gap: r - s.r, n: r > 1e-12 ? scale(d, 1 / r) : [0, 0, 1] }; }
  const l = mtv(R, d);
  if (s.t === 'box') {
    const ex = Math.abs(l[0]) - s.h[0], ey = Math.abs(l[1]) - s.h[1], ez = Math.abs(l[2]) - s.h[2];
    if (ex <= 0 && ey <= 0 && ez <= 0) {
      const n: V3 = ex >= ey && ex >= ez ? [l[0] < 0 ? -1 : 1, 0, 0] : ey >= ez ? [0, l[1] < 0 ? -1 : 1, 0] : [0, 0, l[2] < 0 ? -1 : 1];
      return { gap: Math.max(ex, ey, ez), n: mv(R, n) };
    }
    const o: V3 = [Math.max(ex, 0) * (l[0] < 0 ? -1 : 1), Math.max(ey, 0) * (l[1] < 0 ? -1 : 1), Math.max(ez, 0) * (l[2] < 0 ? -1 : 1)];
    const g = norm(o);
    return { gap: g, n: mv(R, scale(o, 1 / g)) };
  }
  const rad = Math.sqrt(l[0] * l[0] + l[1] * l[1]);
  const er = rad - s.r, eh = Math.abs(l[2]) - s.h;
  const nr: V3 = rad > 1e-12 ? [l[0] / rad, l[1] / rad, 0] : [1, 0, 0], nz: V3 = [0, 0, l[2] < 0 ? -1 : 1];
  if (er <= 0 && eh <= 0) return er > eh ? { gap: er, n: mv(R, nr) } : { gap: eh, n: mv(R, nz) };
  const o = add(scale(nr, Math.max(er, 0)), scale(nz, Math.max(eh, 0)));
  const g = norm(o);
  return { gap: g, n: mv(R, scale(o, 1 / g)) };
}

/** Distance along a unit ray to the shape, or Infinity. */
export function raycast(s: Shape, p: V3, R: M3, o: V3, dir: V3): number {
  const m = sub(o, p);
  if (s.t === 'sphere') {
    const b = dot(m, dir), c = dot(m, m) - s.r * s.r;
    if (c > 0 && b > 0) return Infinity;
    const disc = b * b - c;
    if (disc < 0) return Infinity;
    return Math.max(0, -b - Math.sqrt(disc));
  }
  const lo = mtv(R, m), ld = mtv(R, dir);
  if (s.t === 'box') {
    let t0 = 0, t1 = Infinity;
    for (let i = 0; i < 3; i++) {
      if (Math.abs(ld[i]) < 1e-12) { if (Math.abs(lo[i]) > s.h[i]) return Infinity; continue; }
      let a = (-s.h[i] - lo[i]) / ld[i], b = (s.h[i] - lo[i]) / ld[i];
      if (a > b) { const t = a; a = b; b = t; }
      t0 = Math.max(t0, a); t1 = Math.min(t1, b);
      if (t0 > t1) return Infinity;
    }
    return t0;
  }
  let best = Infinity;
  const a = ld[0] * ld[0] + ld[1] * ld[1], b = lo[0] * ld[0] + lo[1] * ld[1], c = lo[0] * lo[0] + lo[1] * lo[1] - s.r * s.r;
  if (a > 1e-14) {
    const disc = b * b - a * c;
    if (disc >= 0) { const t = (-b - Math.sqrt(disc)) / a; if (t >= 0 && Math.abs(lo[2] + t * ld[2]) <= s.h) best = t; }
  }
  if (Math.abs(ld[2]) > 1e-12) for (const z of [-s.h, s.h]) {
    const t = (z - lo[2]) / ld[2], x = lo[0] + t * ld[0], y = lo[1] + t * ld[1];
    if (t >= 0 && t < best && x * x + y * y <= s.r * s.r) best = t;
  }
  return best;
}

/** Inertia about the centre for a solid of uniform density. */
export function solidInertia(s: Shape, m: number): M3 {
  if (s.t === 'sphere') { const i = 0.4 * m * s.r * s.r; return [i, 0, 0, 0, i, 0, 0, 0, i]; }
  if (s.t === 'box') { const [x, y, z] = s.h.map((v) => (2 * v) ** 2), k = m / 12; return [k * (y + z), 0, 0, 0, k * (x + z), 0, 0, 0, k * (x + y)]; }
  const L = 2 * s.h, a = (m * (3 * s.r * s.r + L * L)) / 12;
  return [a, 0, 0, 0, a, 0, 0, 0, 0.5 * m * s.r * s.r];
}
export { unit };

export interface Hit { p: V3; n: V3; gap: number }
const axisOf = (R: M3, i: number): V3 => [R[i], R[i + 3], R[i + 6]];

/** Keep at most four points that span the contact patch. */
function reduce(pts: Hit[]): Hit[] {
  if (pts.length <= 4) return pts;
  let a = 0; pts.forEach((q, i) => { if (q.gap < pts[a].gap - 1e-9) a = i; });
  const far = (f: (q: Hit) => number) => { let b = 0, m = -1; pts.forEach((q, i) => { const v = f(q); if (v > m + 1e-12) { m = v; b = i; } }); return b; };
  const A = pts[a].p, b = far((q) => norm(sub(q.p, A))), AB = sub(pts[b].p, A), n = pts[a].n;
  const c = far((q) => dot(cross(AB, sub(q.p, A)), n)), d = far((q) => -dot(cross(AB, sub(q.p, A)), n));
  return [...new Set([a, b, c, d])].sort((x, y) => x - y).map((i) => pts[i]);
}

/** Contact patch between two boxes: separating axes, then face clipping. Normals point from A to B. */
export function boxBox(ha: V3, pa: V3, Ra: M3, hb: V3, pb: V3, Rb: M3, margin: number): Hit[] {
  const d = sub(pb, pa), A = [axisOf(Ra, 0), axisOf(Ra, 1), axisOf(Ra, 2)], B = [axisOf(Rb, 0), axisOf(Rb, 1), axisOf(Rb, 2)];
  const reach = (h: V3, X: V3[], L: V3) => h[0] * Math.abs(dot(X[0], L)) + h[1] * Math.abs(dot(X[1], L)) + h[2] * Math.abs(dot(X[2], L));
  let face = -Infinity, fi = 0, edge = -Infinity, ei = 0, en: V3 = [0, 0, 1];
  for (let i = 0; i < 6; i++) { const L = i < 3 ? A[i] : B[i - 3], s = Math.abs(dot(d, L)) - reach(ha, A, L) - reach(hb, B, L); if (s > margin) return []; if (s > face + 1e-7) { face = s; fi = i; } }
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
    let L = cross(A[i], B[j]); const l = norm(L); if (l < 1e-3) continue; L = scale(L, 1 / l);
    const s = Math.abs(dot(d, L)) - reach(ha, A, L) - reach(hb, B, L); if (s > margin) return [];
    if (s > edge) { edge = s; ei = 3 * i + j; en = dot(d, L) < 0 ? scale(L, -1) : L; }
  }
  if (edge > face + 5e-4) {
    const i = Math.floor(ei / 3), j = ei % 3; let p = pa, q = pb;
    for (let k = 0; k < 3; k++) { if (k !== i) p = add(p, scale(A[k], dot(A[k], en) > 0 ? ha[k] : -ha[k])); if (k !== j) q = add(q, scale(B[k], dot(B[k], en) > 0 ? -hb[k] : hb[k])); }
    const u = A[i], v = B[j], w = sub(p, q), b = dot(u, v), den = 1 - b * b, s = den > 1e-9 ? (b * dot(v, w) - dot(u, w)) / den : 0, t = den > 1e-9 ? (dot(v, w) - b * dot(u, w)) / den : 0;
    return [{ p: scale(add(add(p, scale(u, s)), add(q, scale(v, t))), 0.5), n: en, gap: edge }];
  }
  const refA = fi < 3, X = refA ? A : B, Y = refA ? B : A, hx = refA ? ha : hb, hy = refA ? hb : ha, px = refA ? pa : pb, py = refA ? pb : pa, ax = fi % 3;
  const dir = refA ? d : scale(d, -1), n = dot(dir, X[ax]) < 0 ? scale(X[ax], -1) : X[ax]; // out of the reference box
  let k = 0, m = 0; for (let i = 0; i < 3; i++) { const c = Math.abs(dot(Y[i], n)); if (c > m + 1e-9) { m = c; k = i; } }
  const fc = add(py, scale(Y[k], dot(Y[k], n) > 0 ? -hy[k] : hy[k])), a1 = (k + 1) % 3, a2 = (k + 2) % 3;
  let poly: V3[] = [[1, 1], [-1, 1], [-1, -1], [1, -1]].map(([s, t]) => add(add(fc, scale(Y[a1], s * hy[a1])), scale(Y[a2], t * hy[a2])));
  for (const c of [(ax + 1) % 3, (ax + 2) % 3]) for (const sg of [1, -1]) {
    const out: V3[] = [], f = (q: V3) => sg * dot(sub(q, px), X[c]) - hx[c];
    for (let i = 0; i < poly.length; i++) { const a = poly[i], b = poly[(i + 1) % poly.length], fa = f(a), fb = f(b); if (fa <= 0) out.push(a); if ((fa < 0 && fb > 0) || (fa > 0 && fb < 0)) out.push(add(a, scale(sub(b, a), fa / (fa - fb)))); }
    poly = out; if (!poly.length) return [];
  }
  const top = dot(px, n) + hx[ax], N = refA ? n : scale(n, -1);
  return reduce(poly.map((q) => ({ p: q, n: N, gap: dot(q, n) - top })).filter((h) => h.gap < margin));
}

/**
 * The side of a cylinder against a box: a gripped can, a lying roller, a post at a corner. Normals point out of the box.
 * Works from the axis of the cylinder, which stays outside the box even when the surfaces overlap a little.
 * Returns undefined when an end of the cylinder faces the box instead, or the overlap is deep.
 */
export function cylinderSide(s: Extract<Shape, { t: 'cyl' }>, p: V3, R: M3, h: V3, bp: V3, bR: M3, margin: number): Hit[] | undefined {
  if (s.thin) return undefined;
  const c = mtv(bR, sub(p, bp)), u = mtv(bR, axisOf(R, 2)), clamp = (x: number, m: number) => (x < -m ? -m : x > m ? m : x);
  let t = 0, w: V3 = [0, 0, 0]; // nearest points of the axis and the box, by projecting back and forth
  for (let k = 0; k < 12; k++) {
    const q: V3 = [c[0] + t * u[0], c[1] + t * u[1], c[2] + t * u[2]], b: V3 = [clamp(q[0], h[0]), clamp(q[1], h[1]), clamp(q[2], h[2])];
    w = sub(q, b); const next = clamp(dot(sub(b, c), u), s.h); if (Math.abs(next - t) < 1e-9) break; t = next;
  }
  const g = norm(w); if (g < 0.3 * s.r) return undefined;
  const n = scale(w, 1 / g), along = dot(n, u); if (Math.abs(along) > 0.5) return undefined;
  if (g - s.r * Math.sqrt(1 - along * along) > margin) return [];
  let lo = -s.h, hi = s.h; // the stretch of the axis that lies over the box
  for (let i = 0; i < 3; i++) {
    if (Math.abs(n[i]) > 0.3) continue;
    if (Math.abs(u[i]) < 1e-9) continue;
    let a = (-h[i] - c[i]) / u[i], b = (h[i] - c[i]) / u[i]; if (a > b) [a, b] = [b, a]; lo = Math.max(lo, a); hi = Math.min(hi, b);
  }
  const out: Hit[] = [];
  for (const x of hi - lo < 1e-6 ? [t] : [lo, hi]) {
    const q: V3 = [c[0] + x * u[0], c[1] + x * u[1], c[2] + x * u[2]], o: V3 = [q[0] - clamp(q[0], h[0]), q[1] - clamp(q[1], h[1]), q[2] - clamp(q[2], h[2])], d = norm(o); if (d < 1e-9) continue;
    const m = scale(o, 1 / d), a = dot(m, u), k = Math.sqrt(1 - a * a); if (k < 0.5) continue;
    const gap = d - s.r * k; if (gap < margin) out.push({ p: add(bp, mv(bR, sub(q, scale(sub(m, scale(u, a)), s.r / k)))), n: mv(bR, m), gap });
  }
  return out;
}
