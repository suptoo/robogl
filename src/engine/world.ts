/**
 * The RoboGL physics engine.
 *
 * Reduced-coordinate articulated bodies (joints cannot drift apart), a dense mass matrix per
 * robot from the composite-rigid-body algorithm, and one projected Gauss-Seidel solve per step
 * for everything that is a constraint: contacts with Coulomb friction, joint limits, motors with a
 * torque ceiling, gear friction and coupled fingers. Semi-implicit Euler, fixed step.
 *
 * Only + - * / and Math.sqrt are used on state, plus the functions in dmath.ts, so the same
 * program gives the same bits on every machine with IEEE-754 doubles.
 */
import { cos, sin } from './dmath';
import { cross, dot, mToQuat, mm, mv, norm, quatToM, scale, sub, unit, type M3, type Pose, type Quat, type V3 } from './m3';
import { boundR, boxBox, cylinderSide, raycast, supportPoints, surface, type Shape } from './shapes';

export interface ColliderDef { shape: Shape; pose: Pose; friction: number; bounce?: number; tag: string }
export interface LinkDef {
  name: string;
  parent: number; // -1 for the root
  mass: number; com: V3; inertia: M3; // about the centre of mass, link axes
  joint?: JointDef;
  colliders: ColliderDef[];
}
export interface JointDef {
  name: string;
  type: 'revolute' | 'prismatic';
  pose: Pose; // in the parent link
  axis: V3; // in the joint frame
  lo: number; hi: number; // -Infinity / Infinity when free
  home: number;
  armature: number; // inertia of the motor seen at the output
  damping: number; // viscous, includes back-EMF of the motor
  friction: number; // Coulomb friction of the gears
}
export interface ArticulationDef {
  name: string;
  links: LinkDef[];
  fixed: boolean;
  pose: Pose;
  /** Pairs of joints (by link index) that a gear forces to move together. */
  couple?: [number, number][];
}
export interface Drive {
  mode: 'off' | 'position' | 'velocity';
  target: number;
  targetVel: number;
  stiffness: number;
  damping: number;
  limit: number; // torque or force available right now
}
export interface Contact { a: Collider; b: Collider; p: V3; n: V3; gap: number; fn: number; ft: number }
export interface Collider { id: number; still: boolean; art: number; link: number; def: ColliderDef; r: number; p: V3; R: M3; group: number }

const sq = Math.sqrt;

export class Articulation {
  n: number; // degrees of freedom
  base: number; // 0 or 6
  nl: number;
  q: Float64Array; // joint positions, by dof (floating part unused)
  v: Float64Array;
  root: { p: V3; q: Quat };
  dof: number[]; // link -> dof index of its joint, or -1
  dofLink: number[]; // joint dof -> link
  // world kinematics
  P: Float64Array; // link origins, 3 per link
  R: Float64Array; // 9 per link
  S: Float64Array; // 6 per dof: [w, v0]
  V: Float64Array; // 6 per link
  // dynamics scratch
  private Sd: Float64Array;
  private A: Float64Array;
  private F: Float64Array;
  private Im: Float64Array; // m, h(3), I(6) per link
  private Ic: Float64Array;
  M: Float64Array;
  L: Float64Array;
  C: Float64Array;
  D: Float64Array; // diagonal damping
  arm: Float64Array;
  drives: Drive[]; // by dof
  driveImpulse: Float64Array;
  frictionImpulse: Float64Array;
  coupleImpulse: number[];
  ancestors: Int32Array[]; // link -> dofs that move it
  ext: Float64Array; // external wrench per link, about the world origin [torque, force]

  constructor(public def: ArticulationDef) {
    const nl = (this.nl = def.links.length);
    this.base = def.fixed ? 0 : 6;
    this.dof = []; this.dofLink = new Array(this.base).fill(0);
    let n = this.base;
    for (let i = 0; i < nl; i++) { if (def.links[i].joint) { this.dof.push(n++); this.dofLink.push(i); } else this.dof.push(-1); }
    this.n = n;
    const f = (k: number) => new Float64Array(k);
    this.q = f(n); this.v = f(n); this.P = f(3 * nl); this.R = f(9 * nl); this.S = f(6 * n); this.Sd = f(6 * n); this.V = f(6 * nl); this.A = f(6 * nl); this.F = f(6 * nl);
    this.Im = f(10 * nl); this.Ic = f(10 * nl); this.M = f(n * n); this.L = f(n * n); this.C = f(n); this.D = f(n); this.arm = f(n); this.driveImpulse = f(n); this.frictionImpulse = f(n); this.ext = f(6 * nl);
    this.drives = [];
    for (let k = 0; k < n; k++) this.drives.push({ mode: 'off', target: 0, targetVel: 0, stiffness: 0, damping: 0, limit: 0 });
    this.coupleImpulse = (def.couple ?? []).map(() => 0);
    this.root = { p: [...def.pose.p] as V3, q: mToQuat(def.pose.R) };
    this.ancestors = [];
    for (let i = 0; i < nl; i++) {
      const l = def.links[i], a: number[] = [];
      if (l.parent >= 0) a.push(...this.ancestors[l.parent]); else for (let k = 0; k < this.base; k++) a.push(k);
      if (this.dof[i] >= 0) a.push(this.dof[i]);
      this.ancestors.push(Int32Array.from(a));
      if (l.joint) { const k = this.dof[i]; this.q[k] = l.joint.home; this.D[k] = l.joint.damping; this.arm[k] = l.joint.armature; }
    }
    this.kinematics();
  }

  linkPose(i: number): Pose {
    const P = this.P, R = this.R, a = 3 * i, b = 9 * i;
    return { p: [P[a], P[a + 1], P[a + 2]], R: [R[b], R[b + 1], R[b + 2], R[b + 3], R[b + 4], R[b + 5], R[b + 6], R[b + 7], R[b + 8]] };
  }
  /** Velocity of a world point that moves with link i. */
  pointVel(i: number, p: V3): V3 {
    const V = this.V, o = 6 * i;
    return [V[o + 3] + V[o + 1] * p[2] - V[o + 2] * p[1], V[o + 4] + V[o + 2] * p[0] - V[o] * p[2], V[o + 5] + V[o] * p[1] - V[o + 1] * p[0]];
  }

  kinematics() {
    const { nl, def, P, R, S, Sd, V, v, base } = this;
    if (base) {
      const [x, y, z] = this.root.p;
      // linear dofs: S = [0; e], angular dofs about the root origin: S = [e; p x e]
      S.fill(0, 0, 36); Sd.fill(0, 0, 36);
      S[3] = 1; S[10] = 1; S[17] = 1;
      S[18] = 1; S[22] = z; S[23] = -y;
      S[25] = 1; S[27] = -z; S[29] = x;
      S[32] = 1; S[33] = y; S[34] = -x;
      const vx = v[0], vy = v[1], vz = v[2];
      Sd[22] = vz; Sd[23] = -vy; Sd[27] = -vz; Sd[29] = vx; Sd[33] = vy; Sd[34] = -vx;
    }
    for (let i = 0; i < nl; i++) {
      const l = def.links[i], j = l.joint, o = 6 * i;
      let p: V3, Rm: M3;
      if (l.parent < 0) {
        p = [...this.root.p] as V3; Rm = quatToM(this.root.q);
        for (let c = 0; c < 6; c++) { let s = 0; for (let k = 0; k < base; k++) s += S[6 * k + c] * v[k]; V[o + c] = s; }
      } else {
        const pr = this.linkPose(l.parent), pp = 6 * l.parent;
        for (let c = 0; c < 6; c++) V[o + c] = V[pp + c];
        const J = j!, k = this.dof[i], jp = mv(pr.R, J.pose.p), JR = mm(pr.R, J.pose.R), a = mv(JR, J.axis);
        p = [pr.p[0] + jp[0], pr.p[1] + jp[1], pr.p[2] + jp[2]];
        const s = 6 * k;
        if (J.type === 'revolute') {
          const q = this.q[k], c = cos(q), sn = sin(q), t = 1 - c, [x, y, z] = J.axis;
          Rm = mm(JR, [t * x * x + c, t * x * y - sn * z, t * x * z + sn * y, t * x * y + sn * z, t * y * y + c, t * y * z - sn * x, t * x * z - sn * y, t * y * z + sn * x, t * z * z + c]);
          S[s] = a[0]; S[s + 1] = a[1]; S[s + 2] = a[2];
          S[s + 3] = p[1] * a[2] - p[2] * a[1]; S[s + 4] = p[2] * a[0] - p[0] * a[2]; S[s + 5] = p[0] * a[1] - p[1] * a[0];
        } else {
          const q = this.q[k];
          p = [p[0] + a[0] * q, p[1] + a[1] * q, p[2] + a[2] * q]; Rm = JR;
          S[s] = S[s + 1] = S[s + 2] = 0; S[s + 3] = a[0]; S[s + 4] = a[1]; S[s + 5] = a[2];
        }
        // Sdot = V_parent x S
        const w0 = V[pp], w1 = V[pp + 1], w2 = V[pp + 2], u0 = V[pp + 3], u1 = V[pp + 4], u2 = V[pp + 5];
        const a0 = S[s], a1 = S[s + 1], a2 = S[s + 2], b0 = S[s + 3], b1 = S[s + 4], b2 = S[s + 5];
        Sd[s] = w1 * a2 - w2 * a1; Sd[s + 1] = w2 * a0 - w0 * a2; Sd[s + 2] = w0 * a1 - w1 * a0;
        Sd[s + 3] = w1 * b2 - w2 * b1 + u1 * a2 - u2 * a1; Sd[s + 4] = w2 * b0 - w0 * b2 + u2 * a0 - u0 * a2; Sd[s + 5] = w0 * b1 - w1 * b0 + u0 * a1 - u1 * a0;
        const qd = v[k];
        for (let c = 0; c < 6; c++) V[o + c] += S[s + c] * qd;
      }
      P[3 * i] = p[0]; P[3 * i + 1] = p[1]; P[3 * i + 2] = p[2];
      for (let c = 0; c < 9; c++) R[9 * i + c] = Rm[c];
    }
  }

  /** Mass matrix and bias forces for the current state. */
  dynamics(g: V3, dt: number) {
    const { nl, n, def, P, R, S, Sd, V, A, F, Im, Ic, M, C, v, ext } = this;
    for (let i = 0; i < nl; i++) {
      const l = def.links[i], r = 9 * i, a = 3 * i, o = 10 * i, m = l.mass, c = l.com;
      const cx = P[a] + R[r] * c[0] + R[r + 1] * c[1] + R[r + 2] * c[2], cy = P[a + 1] + R[r + 3] * c[0] + R[r + 4] * c[1] + R[r + 5] * c[2], cz = P[a + 2] + R[r + 6] * c[0] + R[r + 7] * c[1] + R[r + 8] * c[2];
      // R I R^T
      const I = l.inertia;
      let xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
      for (let p = 0; p < 3; p++) for (let q = 0; q < 3; q++) {
        const e = I[3 * p + q]; if (e === 0) continue;
        xx += R[r + p] * e * R[r + q]; xy += R[r + p] * e * R[r + 3 + q]; xz += R[r + p] * e * R[r + 6 + q];
        yy += R[r + 3 + p] * e * R[r + 3 + q]; yz += R[r + 3 + p] * e * R[r + 6 + q]; zz += R[r + 6 + p] * e * R[r + 6 + q];
      }
      Im[o] = m; Im[o + 1] = m * cx; Im[o + 2] = m * cy; Im[o + 3] = m * cz;
      Im[o + 4] = xx + m * (cy * cy + cz * cz); Im[o + 5] = xy - m * cx * cy; Im[o + 6] = xz - m * cx * cz;
      Im[o + 7] = yy + m * (cx * cx + cz * cz); Im[o + 8] = yz - m * cy * cz; Im[o + 9] = zz + m * (cx * cx + cy * cy);
    }
    Ic.set(Im);
    // forward: accelerations with qdd = 0, then link forces
    for (let i = 0; i < nl; i++) {
      const par = def.links[i].parent, o = 6 * i;
      if (par < 0) {
        A[o] = 0; A[o + 1] = 0; A[o + 2] = 0; A[o + 3] = -g[0]; A[o + 4] = -g[1]; A[o + 5] = -g[2];
        for (let k = 3; k < this.base; k++) for (let c = 0; c < 6; c++) A[o + c] += Sd[6 * k + c] * v[k];
      } else { const pp = 6 * par, k = this.dof[i]; for (let c = 0; c < 6; c++) A[o + c] = A[pp + c] + Sd[6 * k + c] * v[k]; }
      const e = 10 * i, m = Im[e], hx = Im[e + 1], hy = Im[e + 2], hz = Im[e + 3], xx = Im[e + 4], xy = Im[e + 5], xz = Im[e + 6], yy = Im[e + 7], yz = Im[e + 8], zz = Im[e + 9];
      const w0 = V[o], w1 = V[o + 1], w2 = V[o + 2], u0 = V[o + 3], u1 = V[o + 4], u2 = V[o + 5];
      const L0 = xx * w0 + xy * w1 + xz * w2 + hy * u2 - hz * u1, L1 = xy * w0 + yy * w1 + yz * w2 + hz * u0 - hx * u2, L2 = xz * w0 + yz * w1 + zz * w2 + hx * u1 - hy * u0;
      const p0 = m * u0 + w1 * hz - w2 * hy, p1 = m * u1 + w2 * hx - w0 * hz, p2 = m * u2 + w0 * hy - w1 * hx;
      const a0 = A[o], a1 = A[o + 1], a2 = A[o + 2], b0 = A[o + 3], b1 = A[o + 4], b2 = A[o + 5];
      F[o] = xx * a0 + xy * a1 + xz * a2 + hy * b2 - hz * b1 + (w1 * L2 - w2 * L1 + u1 * p2 - u2 * p1) - ext[o];
      F[o + 1] = xy * a0 + yy * a1 + yz * a2 + hz * b0 - hx * b2 + (w2 * L0 - w0 * L2 + u2 * p0 - u0 * p2) - ext[o + 1];
      F[o + 2] = xz * a0 + yz * a1 + zz * a2 + hx * b1 - hy * b0 + (w0 * L1 - w1 * L0 + u0 * p1 - u1 * p0) - ext[o + 2];
      F[o + 3] = m * b0 + a1 * hz - a2 * hy + (w1 * p2 - w2 * p1) - ext[o + 3];
      F[o + 4] = m * b1 + a2 * hx - a0 * hz + (w2 * p0 - w0 * p2) - ext[o + 4];
      F[o + 5] = m * b2 + a0 * hy - a1 * hx + (w0 * p1 - w1 * p0) - ext[o + 5];
    }
    M.fill(0);
    const fx = new Array(6);
    for (let i = nl - 1; i >= 0; i--) {
      const par = def.links[i].parent, o = 6 * i, e = 10 * i;
      const dofs = par < 0 ? this.base : 1;
      for (let d = 0; d < dofs; d++) {
        const k = par < 0 ? d : this.dof[i], s = 6 * k;
        C[k] = S[s] * F[o] + S[s + 1] * F[o + 1] + S[s + 2] * F[o + 2] + S[s + 3] * F[o + 3] + S[s + 4] * F[o + 4] + S[s + 5] * F[o + 5];
        const m = Ic[e], hx = Ic[e + 1], hy = Ic[e + 2], hz = Ic[e + 3], w0 = S[s], w1 = S[s + 1], w2 = S[s + 2], u0 = S[s + 3], u1 = S[s + 4], u2 = S[s + 5];
        fx[0] = Ic[e + 4] * w0 + Ic[e + 5] * w1 + Ic[e + 6] * w2 + hy * u2 - hz * u1;
        fx[1] = Ic[e + 5] * w0 + Ic[e + 7] * w1 + Ic[e + 8] * w2 + hz * u0 - hx * u2;
        fx[2] = Ic[e + 6] * w0 + Ic[e + 8] * w1 + Ic[e + 9] * w2 + hx * u1 - hy * u0;
        fx[3] = m * u0 + w1 * hz - w2 * hy; fx[4] = m * u1 + w2 * hx - w0 * hz; fx[5] = m * u2 + w0 * hy - w1 * hx;
        for (const j of this.ancestors[i]) {
          const t = 6 * j;
          const x = S[t] * fx[0] + S[t + 1] * fx[1] + S[t + 2] * fx[2] + S[t + 3] * fx[3] + S[t + 4] * fx[4] + S[t + 5] * fx[5];
          M[k * n + j] = x; M[j * n + k] = x;
        }
      }
      if (par >= 0) { for (let c = 0; c < 6; c++) F[6 * par + c] += F[o + c]; for (let c = 0; c < 10; c++) Ic[10 * par + c] += Ic[e + c]; }
    }
    for (let k = 0; k < n; k++) M[k * n + k] += this.arm[k];
    // Cholesky of M + dt D
    const L = this.L;
    for (let i = 0; i < n; i++) for (let j = 0; j <= i; j++) {
      let s = M[i * n + j] + (i === j ? dt * this.D[i] : 0);
      for (let k = 0; k < j; k++) s -= L[i * n + k] * L[j * n + k];
      L[i * n + j] = i === j ? sq(s > 1e-12 ? s : 1e-12) : s / L[j * n + j];
    }
  }
  solve(b: Float64Array, x: Float64Array) {
    const n = this.n, L = this.L;
    for (let i = 0; i < n; i++) { let s = b[i]; for (let k = 0; k < i; k++) s -= L[i * n + k] * x[k]; x[i] = s / L[i * n + i]; }
    for (let i = n - 1; i >= 0; i--) { let s = x[i]; for (let k = i + 1; k < n; k++) s -= L[k * n + i] * x[k]; x[i] = s / L[i * n + i]; }
  }
  mass() { let m = 0; for (const l of this.def.links) m += l.mass; return m; }
  com(): V3 {
    let x = 0, y = 0, z = 0, m = 0;
    for (let i = 0; i < this.nl; i++) { const l = this.def.links[i], T = this.linkPose(i), c = mv(T.R, l.com); x += l.mass * (T.p[0] + c[0]); y += l.mass * (T.p[1] + c[1]); z += l.mass * (T.p[2] + c[2]); m += l.mass; }
    return [x / m, y / m, z / m];
  }
  /** Kinetic plus potential energy, for validation. */
  energy(g: V3) {
    const { n, v, M } = this; let k = 0;
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) k += 0.5 * v[i] * M[i * n + j] * v[j];
    return k - this.mass() * dot(g, this.com());
  }
  integrate(dt: number) {
    const { v, base, n } = this;
    if (base) {
      const r = this.root; r.p = [r.p[0] + dt * v[0], r.p[1] + dt * v[1], r.p[2] + dt * v[2]];
      const wx = v[3], wy = v[4], wz = v[5], [w, x, y, z] = r.q, h = 0.5 * dt;
      const q: Quat = [w - h * (wx * x + wy * y + wz * z), x + h * (wx * w + wy * z - wz * y), y + h * (wy * w + wz * x - wx * z), z + h * (wz * w + wx * y - wy * x)];
      const s = 1 / sq(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
      r.q = [q[0] * s, q[1] * s, q[2] * s, q[3] * s];
    }
    for (let k = base; k < n; k++) this.q[k] += dt * v[k];
  }
}

/** Whether the ball around a collider stays clear of a box. Long walls have very large balls of their own, so this saves most of the work near them. */
function clear(box: Collider, o: Collider, margin: number): boolean {
  const s = box.def.shape; if (s.t !== 'box') return false;
  const R = box.R, x = o.p[0] - box.p[0], y = o.p[1] - box.p[1], z = o.p[2] - box.p[2], r = o.r + margin;
  const a = Math.abs(R[0] * x + R[3] * y + R[6] * z) - s.h[0], b = Math.abs(R[1] * x + R[4] * y + R[7] * z) - s.h[1], c = Math.abs(R[2] * x + R[5] * y + R[8] * z) - s.h[2];
  return (a > 0 ? a * a : 0) + (b > 0 ? b * b : 0) + (c > 0 ? c * c : 0) > r * r;
}

interface Row {
  a: Articulation | null; Ja: Float64Array; Wa: Float64Array;
  b: Articulation | null; Jb: Float64Array; Wb: Float64Array;
  diag: number; rhs: number; gamma: number; lo: number; hi: number; lam: number;
  mu: number; normal: Row | null; // friction rows come in pairs after their normal row
}

export interface WorldOptions { gravity: V3; dt: number; iterations?: number; floor?: { friction: number; bounce?: number } | null; wind?: V3 }

export class World {
  arts: Articulation[] = [];
  colliders: Collider[] = [];
  contacts: Contact[] = [];
  gravity: V3; dt: number; iterations: number;
  time = 0; steps = 0;
  /** Largest velocity error (m/s or rad/s) left by the last constraint solve, and the worst of the whole run. */
  lastResidual = 0; worstResidual = 0;
  /** Impulses of the last step by pair of colliders, to start the next solve from. */
  private cache = new Map<number, { p: V3; w: V3 }[]>();
  private pool: Row[] = [];
  private used = 0;
  private maxDof = 6;
  floor: Collider | null = null;
  constructor(public opts: WorldOptions) {
    this.gravity = opts.gravity; this.dt = opts.dt; this.iterations = opts.iterations ?? 40;
    if (opts.floor) this.floor = this.addCollider(-1, -1, { shape: { t: 'box', h: [1e3, 1e3, 1] }, pose: { p: [0, 0, -1], R: [1, 0, 0, 0, 1, 0, 0, 0, 1] }, friction: opts.floor.friction, bounce: opts.floor.bounce, tag: 'floor' });
  }
  private addCollider(art: number, link: number, def: ColliderDef): Collider {
    const c: Collider = { id: this.colliders.length, still: art < 0 || (this.arts[art].def.fixed && !this.arts[art].ancestors[link].length), art, link, def, r: boundR(def.shape), p: def.pose.p, R: def.pose.R, group: art };
    this.colliders.push(c); return c;
  }
  addStatic(def: ColliderDef) { return this.addCollider(-1, -1, def); }
  add(def: ArticulationDef): Articulation {
    const a = new Articulation(def), id = this.arts.length;
    this.arts.push(a);
    if (a.n > this.maxDof) { this.maxDof = a.n; this.pool = []; }
    def.links.forEach((l, i) => l.colliders.forEach((c) => this.addCollider(id, i, c)));
    this.place();
    return a;
  }
  private place() {
    for (const c of this.colliders) if (c.art >= 0) {
      const T = this.arts[c.art].linkPose(c.link), d = c.def.pose, o = mv(T.R, d.p);
      c.p = [T.p[0] + o[0], T.p[1] + o[1], T.p[2] + o[2]]; c.R = mm(T.R, d.R);
    }
  }

  private detect() {
    const out: Contact[] = [], cs = this.colliders, margin = 0.002;
    for (let i = 0; i < cs.length; i++) for (let j = i + 1; j < cs.length; j++) {
      const A = cs[i], B = cs[j];
      if (A.group === B.group || (A.still && B.still)) continue; // same robot, or both part of the scenery
      if (A !== this.floor) { const d = sub(A.p, B.p), r = A.r + B.r + margin; if (dot(d, d) > r * r || clear(A, B, margin) || clear(B, A, margin)) continue; }
      else if (B.p[2] - B.r > margin) continue;
      this.pair(A, B, margin, out);
    }
    this.contacts = out;
  }
  private pair(A: Collider, B: Collider, margin: number, out: Contact[]) {
    const sa = A.def.shape, sb = B.def.shape;
    // every normal is stored pointing from B to A
    const put = (p: V3, n: V3, gap: number, fromA: boolean) => { out.push({ a: A, b: B, p, n: fromA ? scale(n, -1) : n, gap, fn: 0, ft: 0 }); };
    if (sa.t === 'box' && sb.t === 'box' && A !== this.floor) { for (const h of boxBox(sa.h, A.p, A.R, sb.h, B.p, B.R, margin)) put(h.p, h.n, h.gap, true); return; }
    // otherwise: points of S against the surface of T
    const probe = (S: Collider, T: Collider) => {
      const ss = S.def.shape, ts = T.def.shape, fromA = T === A, c = surface(ts, T.p, T.R, S.p);
      if (ss.t === 'sphere') { if (c.gap - ss.r < margin) put(sub(S.p, scale(c.n, ss.r)), c.n, c.gap - ss.r, fromA); return; }
      if (ss.t === 'cyl' && ts.t === 'box' && T !== this.floor) { const side = cylinderSide(ss, S.p, S.R, ts.h, T.p, T.R, margin); if (side) { for (const h of side) put(h.p, h.n, h.gap, fromA); return; } }
      const pts = supportPoints(ss, S.p, S.R, c.n);
      for (const q of pts) { const f = surface(ts, T.p, T.R, q); if (f.gap < margin && dot(f.n, c.n) > 0.2) put(q, f.n, f.gap, fromA); }
    };
    if (sa.t === 'sphere') { probe(A, B); return; }
    const start = out.length; probe(B, A);
    if (sb.t !== 'sphere' && A !== this.floor) {
      const mid = out.length; probe(A, B);
      for (let k = out.length - 1; k >= mid; k--) for (let m = start; m < mid; m++) { const d = sub(out[k].p, out[m].p); if (dot(d, d) < 1e-6) { out.splice(k, 1); break; } }
    }
  }

  private row(): Row {
    if (this.used === this.pool.length) { const f = () => new Float64Array(this.maxDof); this.pool.push({ a: null, Ja: f(), Wa: f(), b: null, Jb: f(), Wb: f(), diag: 0, rhs: 0, gamma: 0, lo: 0, hi: 0, lam: 0, mu: 0, normal: null }); }
    const r = this.pool[this.used++];
    r.a = r.b = null; r.gamma = 0; r.lam = 0; r.mu = 0; r.normal = null; r.lo = -Infinity; r.hi = Infinity; r.rhs = 0;
    return r;
  }
  /** Fill one side of a row: a unit force along d at p on a link. */
  private side(c: Collider, p: V3, d: V3, sign: number, J: Float64Array, W: Float64Array): Articulation | null {
    if (c.art < 0) return null;
    const A = this.arts[c.art], S = A.S;
    J.fill(0);
    const m0 = p[1] * d[2] - p[2] * d[1], m1 = p[2] * d[0] - p[0] * d[2], m2 = p[0] * d[1] - p[1] * d[0];
    for (const k of A.ancestors[c.link]) { const s = 6 * k; J[k] = sign * (S[s] * m0 + S[s + 1] * m1 + S[s + 2] * m2 + S[s + 3] * d[0] + S[s + 4] * d[1] + S[s + 5] * d[2]); }
    A.solve(J, W);
    return A;
  }
  private finish(r: Row, lam: number) {
    let d = r.gamma;
    if (r.a) for (let k = 0; k < r.a.n; k++) d += r.Ja[k] * r.Wa[k];
    if (r.b) for (let k = 0; k < r.b.n; k++) d += r.Jb[k] * r.Wb[k];
    r.diag = d; r.lam = 0;
    if (lam !== 0) this.applyImpulse(r, lam);
  }
  private applyImpulse(r: Row, dl: number) {
    r.lam += dl;
    if (r.a) { const v = r.a.v, W = r.Wa; for (let k = 0; k < r.a.n; k++) v[k] += W[k] * dl; }
    if (r.b) { const v = r.b.v, W = r.Wb; for (let k = 0; k < r.b.n; k++) v[k] += W[k] * dl; }
  }
  private residual(r: Row) {
    let jv = 0;
    if (r.a) { const v = r.a.v, J = r.Ja; for (let k = 0; k < r.a.n; k++) jv += J[k] * v[k]; }
    if (r.b) { const v = r.b.v, J = r.Jb; for (let k = 0; k < r.b.n; k++) jv += J[k] * v[k]; }
    return (r.rhs - jv - r.gamma * r.lam) / r.diag;
  }

  step() {
    const { dt, gravity } = this;
    this.place();
    this.detect();
    this.used = 0;
    const tmp = new Float64Array(this.maxDof), dv = new Float64Array(this.maxDof);
    for (const A of this.arts) {
      // approach speeds for bounce are read before the free motion is applied
      A.dynamics(gravity, dt);
    }
    const pre = this.contacts.map((c) => (c.a.def.bounce || c.b.def.bounce ? this.relVel(c) : 0));
    for (const A of this.arts) {
      for (let k = 0; k < A.n; k++) tmp[k] = dt * (-A.C[k] - A.D[k] * A.v[k]);
      A.solve(tmp, dv);
      for (let k = 0; k < A.n; k++) A.v[k] += dv[k];
    }
    const drives: [Row, Articulation, number][] = [], fr: [Row, Articulation, number][] = [], coup: [Row, Articulation, number][] = [];
    const single = (A: Articulation, k: number) => { const r = this.row(); r.a = A; r.Ja.fill(0); r.Ja[k] = 1; A.solve(r.Ja, r.Wa); return r; };
    for (const A of this.arts) {
      A.def.couple?.forEach(([i, j], c) => {
        const r = this.row(), ki = A.dof[i], kj = A.dof[j]; r.a = A; r.Ja.fill(0); r.Ja[ki] = 1; r.Ja[kj] = -1; A.solve(r.Ja, r.Wa);
        r.rhs = (-0.2 * (A.q[ki] - A.q[kj])) / dt; this.finish(r, A.coupleImpulse[c]); coup.push([r, A, c]);
      });
      for (let k = A.base; k < A.n; k++) {
        const j = A.def.links[A.dofLink[k]].joint!, d = A.drives[k];
        if (d.mode !== 'off' && d.limit > 0) {
          const r = single(A, k), lim = d.limit * dt;
          const kd = (d.mode === 'position' ? dt * d.stiffness : 0) + d.damping;
          r.gamma = 1 / (dt * kd);
          r.rhs = ((d.mode === 'position' ? d.stiffness * (d.target - A.q[k]) : 0) + d.damping * d.targetVel) / kd;
          r.lo = -lim; r.hi = lim;
          const w = A.driveImpulse[k]; this.finish(r, w > lim ? lim : w < -lim ? -lim : w); drives.push([r, A, k]);
        } else A.driveImpulse[k] = 0;
        if (j.friction > 0) { const r = single(A, k), lim = j.friction * dt; r.lo = -lim; r.hi = lim; this.finish(r, A.frictionImpulse[k]); fr.push([r, A, k]); }
        if (A.q[k] - j.lo < 0.02) { const r = single(A, k), g = A.q[k] - j.lo; r.lo = 0; r.rhs = g > 0 ? -g / dt : (-0.2 * g) / dt; this.finish(r, 0); }
        if (j.hi - A.q[k] < 0.02) { const r = this.row(), g = j.hi - A.q[k]; r.a = A; r.Ja.fill(0); r.Ja[k] = -1; A.solve(r.Ja, r.Wa); r.lo = 0; r.rhs = g > 0 ? -g / dt : (-0.2 * g) / dt; this.finish(r, 0); }
      }
    }
    const crow: Row[] = [], next: typeof this.cache = new Map();
    this.contacts.forEach((c, ci) => {
      let w: V3 = [0, 0, 0], near = 1e-4;
      for (const o of this.cache.get(c.a.id * 4096 + c.b.id) ?? []) { const d = sub(o.p, c.p), r = dot(d, d); if (r < near) { near = r; w = o.w; } }
      const n = c.n, t1 = unit(Math.abs(n[2]) < 0.9 ? cross(n, [0, 0, 1]) : cross(n, [0, 1, 0])), t2 = cross(n, t1);
      const mk = (d: V3) => { const r = this.row(); r.a = this.side(c.a, c.p, d, 1, r.Ja, r.Wa); r.b = this.side(c.b, c.p, d, -1, r.Jb, r.Wb); return r; };
      const rn = mk(n); rn.lo = 0;
      const e = Math.max(c.a.def.bounce ?? 0, c.b.def.bounce ?? 0), depth = -c.gap;
      rn.rhs = c.gap > 0 ? -c.gap / dt : Math.min(0.5, (0.15 * Math.max(0, depth - 1e-4)) / dt);
      if (e > 0 && pre[ci] < -0.05 && c.gap < 5e-4) rn.rhs = Math.max(rn.rhs, -e * pre[ci]);
      this.finish(rn, w[0]);
      const mu = sq(c.a.def.friction * c.b.def.friction);
      const r1 = mk(t1), r2 = mk(t2);
      r1.mu = r2.mu = mu; r1.normal = r2.normal = rn;
      this.finish(r1, w[1]); this.finish(r2, w[2]);
      crow.push(rn, r1, r2);
    });
    // Rows that cannot be satisfied at all (both sides fixed) have diag 0 and are skipped.
    const rows = this.pool, m = this.used;
    // Easy steps stop after a few sweeps. Hard ones (tall stacks, a heavy box on a light one) may take up to ten times the budget.
    let left = 0;
    for (let it = 0; it < this.iterations * 10; it++) {
      let worst = 0;
      for (let i = 0; i < m; i++) {
        const r = rows[i];
        if (r.diag < 1e-14) continue;
        if (r.normal) {
          const s = rows[++i], lim = r.mu * r.normal.lam;
          if (s.diag < 1e-14) continue;
          let a = r.lam + this.residual(r), b = s.lam + this.residual(s);
          const len = sq(a * a + b * b);
          if (len > lim) { const f = len > 0 ? lim / len : 0; a *= f; b *= f; }
          const da = a - r.lam, db = b - s.lam;
          if (da !== 0) this.applyImpulse(r, da);
          if (db !== 0) this.applyImpulse(s, db);
          worst = Math.max(worst, Math.abs(da) * r.diag, Math.abs(db) * s.diag);
          continue;
        }
        let l = r.lam + this.residual(r);
        if (l < r.lo) l = r.lo; else if (l > r.hi) l = r.hi;
        const d = l - r.lam;
        if (d !== 0) { this.applyImpulse(r, d); worst = Math.max(worst, Math.abs(d) * r.diag); }
      }
      left = worst;
      if (worst < (it < this.iterations - 1 ? 1e-7 : 1e-4)) break;
    }
    this.lastResidual = left; if (left > this.worstResidual) this.worstResidual = left;
    for (const [r, A, k] of drives) A.driveImpulse[k] = r.lam;
    for (const [r, A, k] of fr) A.frictionImpulse[k] = r.lam;
    for (const [r, A, c] of coup) A.coupleImpulse[c] = r.lam;
    this.contacts.forEach((c, i) => {
      const a = crow[3 * i].lam, b = crow[3 * i + 1].lam, d = crow[3 * i + 2].lam;
      const key = c.a.id * 4096 + c.b.id, l = next.get(key), e = { p: c.p, w: [a, b, d] as V3 }; if (l) l.push(e); else next.set(key, [e]);
      c.fn = a / dt; c.ft = sq(b * b + d * d) / dt;
    });
    this.cache = next;
    for (const A of this.arts) { A.integrate(dt); A.kinematics(); }
    this.place();
    this.steps++; this.time = this.steps * dt;
  }
  private relVel(c: Contact) {
    const va = c.a.art >= 0 ? this.arts[c.a.art].pointVel(c.a.link, c.p) : ([0, 0, 0] as V3), vb = c.b.art >= 0 ? this.arts[c.b.art].pointVel(c.b.link, c.p) : ([0, 0, 0] as V3);
    return dot(sub(va, vb), c.n);
  }

  /** Nearest hit along a unit ray, ignoring one articulation. */
  ray(o: V3, d: V3, max: number, ignore: number): { dist: number; hit: Collider | null } {
    let dist = max, hit: Collider | null = null;
    for (const c of this.colliders) {
      if (c.art === ignore && ignore >= 0) continue;
      const m = sub(c.p, o), along = dot(m, d);
      if (along < -c.r || along - c.r > dist || dot(m, m) - along * along > c.r * c.r) continue;
      const t = raycast(c.def.shape, c.p, c.R, o, d);
      if (t < dist) { dist = t; hit = c; }
    }
    return { dist, hit };
  }
  /** Every number that defines the state, for hashing. */
  *state(): Generator<number> {
    for (const A of this.arts) {
      if (A.base) { yield* A.root.p; yield* A.root.q; }
      for (let k = A.base; k < A.n; k++) yield A.q[k];
      for (let k = 0; k < A.n; k++) yield A.v[k];
    }
  }
}
export { norm };
