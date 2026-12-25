/** Forward and inverse kinematics on the robot the programmer believes in (nominal dimensions). */
import type { RobotModel } from '../model/build';
import { atan2, clamp, wrapAngle } from '../engine/dmath';
import { add, apply, compose, cross, dot, norm, pose, scale, sub, unit, type Pose, type V3 } from '../engine/m3';
import { Articulation } from '../engine/world';

export class Kin {
  art: Articulation;
  constructor(public model: RobotModel) { this.art = new Articulation({ ...model.def, fixed: true, pose: pose() }); }
  /** Joints (links) between the root and a link, root first. */
  chain(link: number): number[] { const out: number[] = []; for (let i = link; i >= 0; i = this.model.def.links[i].parent) if (this.model.def.links[i].joint) out.unshift(i); return out; }
  dof(link: number) { return this.art.dof[link]; }
  set(q: Float64Array | number[]) { for (let k = 0; k < this.art.n; k++) this.art.q[k] = q[k]; this.art.kinematics(); }
  frame(at: { link: number; pose: Pose }): Pose { return compose(this.art.linkPose(at.link), at.pose); }
  home(): number[] { return this.model.def.links.filter((l) => l.joint).map((l) => l.joint!.home); }
}

export interface IkGoal { p: V3; dir?: V3 }
export interface IkResult { ok: boolean; q: number[]; miss: number; angle: number }

/** Damped least squares with joint limits. Tries several starts and keeps the one that moves least. */
export function solveIk(kin: Kin, tip: { link: number; pose: Pose }, goal: IkGoal, start: number[], quick = false): IkResult {
  const chain = kin.chain(tip.link), dofs = chain.map((l) => kin.dof(l)), joints = chain.map((l) => kin.model.def.links[l].joint!);
  const run = (q0: number[]): IkResult => {
    const q = [...q0];
    let miss = Infinity, ang = 0, lambda = 1e-3;
    let best = { miss: Infinity, ang: 0, q: [...q] };
    for (let it = 0; it < (quick ? 40 : 160); it++) {
      kin.set(q);
      const T = kin.frame(tip), e = sub(goal.p, T.p), z: V3 = [T.R[2], T.R[5], T.R[8]];
      const eo: V3 = goal.dir ? cross(z, goal.dir) : [0, 0, 0];
      const c = goal.dir ? dot(z, goal.dir) : 1;
      if (goal.dir && c < -0.99) { eo[1] = 1; } // pointing exactly the wrong way: pick a side
      miss = norm(e); ang = goal.dir ? atan2(norm(cross(z, goal.dir)), c) : 0;
      const w = 0.12; // metres per radian: how orientation trades against position
      if (miss + w * ang < best.miss + w * best.ang) best = { miss, ang, q: [...q] };
      if (miss < 2e-5 && ang < 1e-4) break;
      const r = [clamp(e[0], -0.08, 0.08), clamp(e[1], -0.08, 0.08), clamp(e[2], -0.08, 0.08), w * eo[0], w * eo[1], w * eo[2]];
      const m = goal.dir ? 6 : 3, n = dofs.length, J: number[][] = [];
      for (let j = 0; j < n; j++) {
        const s = 6 * dofs[j], S = kin.art.S, om: V3 = [S[s], S[s + 1], S[s + 2]], v = add([S[s + 3], S[s + 4], S[s + 5]], cross(om, T.p));
        J.push([v[0], v[1], v[2], w * om[0], w * om[1], w * om[2]]);
      }
      // joints pressed against a limit are left out if the step would push them further
      const free = J.map(() => true);
      let dq: number[] = [];
      for (let pass = 0; pass < 3; pass++) {
        const A: number[][] = [];
        for (let a = 0; a < m; a++) { A.push([]); for (let b = 0; b < m; b++) { let x = a === b ? lambda : 0; for (let j = 0; j < n; j++) if (free[j]) x += J[j][a] * J[j][b]; A[a].push(x); } A[a].push(r[a]); }
        const y = gauss(A);
        dq = J.map((col, j) => (free[j] ? col.reduce((acc, x, a) => (a < m ? acc + x * y[a] : acc), 0) : 0));
        let again = false;
        for (let j = 0; j < n; j++) if (free[j] && ((q[dofs[j]] <= joints[j].lo + 1e-9 && dq[j] < 0) || (q[dofs[j]] >= joints[j].hi - 1e-9 && dq[j] > 0))) { free[j] = false; again = true; }
        if (!again) break;
      }
      for (let j = 0; j < n; j++) q[dofs[j]] = clamp(q[dofs[j]] + clamp(dq[j], -0.35, 0.35), joints[j].lo, joints[j].hi);
      lambda = miss < 0.01 ? 1e-6 : 1e-4;
    }
    return { ok: best.miss < 1e-3 && best.ang < 0.02, q: best.q, miss: best.miss, angle: best.ang };
  };
  let best = run(start);
  if (best.ok || quick) return best;
  // Other starts: face the target with the first vertical joint, bend the rest in different ways.
  kin.set(start);
  const first = chain.find((l) => Math.abs(kin.art.S[6 * kin.dof(l) + 2]) > 0.9);
  const cost = (r: IkResult) => dofs.reduce((a, k) => a + Math.abs(r.q[k] - start[k]), 0);
  for (const bend of [0.3, 0.7, 0.5, 0.1, 0.9]) for (const flip of [0, 1]) {
    const q = [...start];
    chain.forEach((l, i) => {
      const j = joints[i], k = dofs[i];
      if (l === first) {
        const o = kin.frame({ link: l, pose: pose() }).p;
        q[k] = clamp(wrapAngle(atan2(goal.p[1] - o[1], goal.p[0] - o[0]) + flip * 3.141592653589793), j.lo, j.hi);
      } else if (isFinite(j.lo) && isFinite(j.hi)) q[k] = j.lo + (j.hi - j.lo) * (i % 2 ? bend : flip ? 1 - bend : bend);
    });
    const r = run(q);
    if ((r.ok && !best.ok) || (r.ok === best.ok && (r.ok ? cost(r) < cost(best) : r.miss + 0.12 * r.angle < best.miss + 0.12 * best.angle))) best = r;
    if (best.ok && bend === 0.7) break;
  }
  return best;
}
function gauss(A: number[][]): number[] {
  const n = A.length;
  for (let i = 0; i < n; i++) {
    let p = i; for (let r = i + 1; r < n; r++) if (Math.abs(A[r][i]) > Math.abs(A[p][i])) p = r;
    if (p !== i) { const t = A[i]; A[i] = A[p]; A[p] = t; }
    for (let r = i + 1; r < n; r++) { const f = A[r][i] / A[i][i]; if (f !== 0) for (let c = i; c <= n; c++) A[r][c] -= f * A[i][c]; }
  }
  const x = new Array(n).fill(0);
  for (let i = n - 1; i >= 0; i--) { let s = A[i][n]; for (let c = i + 1; c < n; c++) s -= A[i][c] * x[c]; x[i] = s / A[i][i]; }
  return x;
}
export { apply, unit, scale };
