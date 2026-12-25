/**
 * Buildability checks: would this robot work if you bought the parts?
 *
 * These run at compile time, before any simulation. Joint torques come from the engine's own
 * inverse dynamics with every body at rest, searched over the whole joint space with the declared payload.
 */
import type { Diagnostics } from '../lang/diagnostics';
import { D, percent, show } from '../lang/units';
import { clamp, PI, sin, tan } from '../engine/dmath';
import { compose, norm, pose, sub, type V3 } from '../engine/m3';
import { supportPoints } from '../engine/shapes';
import { Articulation } from '../engine/world';
import type { El, RobotModel } from './build';
import { MATERIALS } from './kinds';
import { isConsumer, isSupply, ratedVolts, supplyVolts } from './power';

export interface JointReport { name: string; type: string; need: number; have: number; unit: 'torque' | 'force'; share: number; pose: Record<string, number> }
export interface Report {
  mass: number; reach?: number; joints: JointReport[]; topSpeed?: number; slope?: number; tipMargin?: number;
  supplies: { name: string; volts: number; peak: number; hold: number; max: number }[]; idleHours?: number; parts: number;
}

export function preflight(m: RobotModel, dg: Diagnostics, g = 9.80665): Report {
  const rep: Report = { mass: m.mass, joints: [], supplies: [], parts: m.order.length };
  const A = new Articulation({ ...m.def, fixed: true, pose: pose() });
  const grav: V3 = [0, 0, -g], payload = m.props.payload.v as number;
  const servos = m.order.filter((e) => e.kind === 'Servo' || e.kind === 'Slider'), n = A.n, J = m.def.links.filter((l) => l.joint).map((l) => l.joint!);
  const hand = m.order.find((e) => e.kind === 'Gripper') ?? (servos.length ? undefined : m.root);
  const home = J.map((j) => j.home);
  const volts = (e: El) => { const s = m.els.get(e.supply ?? ''); return s ? supplyVolts(s) : ratedVolts(e); };
  const have = (e: El) => (e.kind === 'Servo' || e.kind === 'Motor' ? (e.props.stall.v as number) : (e.props.force.v as number)) * clamp(volts(e) / (ratedVolts(e) || 1), 0, 1);
  const setPose = (q: number[]) => { for (let k = 0; k < n; k++) A.q[k] = q[k]; A.kinematics(); };
  const tipAt = (e: El): V3 => compose(A.linkPose((e.tip ?? e.out).link), (e.tip ?? e.out).pose).p;
  const gravityTorque = (q: number[]) => {
    setPose(q); A.ext.fill(0);
    if (hand && payload > 0) { const p = tipAt(hand), l = (hand.tip ?? hand.out).link, f = -payload * g; A.ext[6 * l] = p[1] * f; A.ext[6 * l + 1] = -p[0] * f; A.ext[6 * l + 5] = f; }
    A.dynamics(grav, 1e-3); return A.C;
  };

  // ---- a deterministic set of poses that covers the joint space
  const feet = m.order.filter((e) => e.kind === 'Foot'), legged = feet.length >= 2 && !m.def.fixed;
  const act = servos.map((e) => A.dof[e.joint]);
  const poses: number[][] = [home];
  const primes = [2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43];
  const halton = (i: number, b: number) => { let f = 1, r = 0; while (i > 0) { f /= b; r += f * (i % b); i = Math.floor(i / b); } return r; };
  if (act.length && !legged) for (let i = 1; i <= 240; i++) { const q = [...home]; act.forEach((k, a) => { q[k] = J[k].lo + (J[k].hi - J[k].lo) * halton(i, primes[a % primes.length]); }); poses.push(q); }

  // ---- B301 / B302: can each joint hold its share?
  if (!legged) {
    const base = poses.map((q) => Float64Array.from(gravityTorque(q)));
    for (const e of servos) {
      const k = A.dof[e.joint];
      let bi = 0; base.forEach((c, i) => { if (Math.abs(c[k]) > Math.abs(base[bi][k])) bi = i; });
      const q = [...poses[bi]]; let best = Math.abs(base[bi][k]);
      for (let pass = 0; pass < 3; pass++) for (const d of act) { // coordinate ascent
        const lo = J[d].lo, hi = J[d].hi; let keep = q[d];
        const w = pass === 0 ? (hi - lo) / 2 : (hi - lo) / 12, c0 = pass === 0 ? (lo + hi) / 2 : q[d];
        for (let s = -6; s <= 6; s++) { q[d] = clamp(c0 + (w * s) / 6, lo, hi); const t = Math.abs(gravityTorque(q)[k]); if (t > best + 1e-9) { best = t; keep = q[d]; } }
        q[d] = keep;
      }
      const h = have(e), share = best / h, unit = e.kind === 'Servo' ? 'torque' : 'force', dim = D[unit];
      rep.joints.push({ name: e.name, type: e.type, need: best, have: h, unit, share, pose: Object.fromEntries(servos.map((x) => [x.name, q[A.dof[x.joint]]])) });
      const cont = e.props.continuous.v as number, what = payload > 0 ? ` with the ${show(payload, D.mass)} payload` : '';
      if (share > 1) dg.error('B301', e.span, `"${e.name}" needs ${show(best, dim)} to hold its worst pose${what}, but ${e.type} stalls at ${show(h, dim)}${volts(e) < ratedVolts(e) * 0.98 ? ` on ${show(volts(e), D.voltage)}` : ''}.`, `Use a stronger part, shorten what hangs on it, or lower the payload. It should have about ${show(best / cont, dim)} of stall ${unit}.`);
      else if (share > cont) dg.warn('B302', e.span, `"${e.name}" uses ${percent(share)} of its stall ${unit} in its worst pose${what}. ${e.type} should stay below ${percent(cont)} for long work.`, `For long work, choose one with about ${show(best / cont, dim)} of stall ${unit}.`);
    }
  } else {
    // standing on half of its feet, as in a trot
    gravityTorque(home); const W = m.mass * g + payload * g, F = W / Math.max(1, Math.ceil(feet.length / 2));
    A.ext.fill(0);
    for (const f of feet) { const p = tipAt(f), l = f.link; A.ext[6 * l] += p[1] * F; A.ext[6 * l + 1] += -p[0] * F; A.ext[6 * l + 5] += F; }
    A.dynamics(grav, 1e-3);
    for (const e of servos) {
      const best = Math.abs(A.C[A.dof[e.joint]]), h = have(e), share = best / h, cont = e.props.continuous.v as number;
      rep.joints.push({ name: e.name, type: e.type, need: best, have: h, unit: 'torque', share, pose: {} });
      if (share > 1) dg.error('B301', e.span, `"${e.name}" needs ${show(best, D.torque)} when the robot stands on half of its feet, but ${e.type} stalls at ${show(h, D.torque)}.`, 'Use a stronger servo, shorter legs or a lighter body.');
      else if (share > cont) dg.warn('B302', e.span, `"${e.name}" uses ${percent(share)} of its stall torque when the robot stands on half of its feet.`, `${e.type} should stay below ${percent(cont)} for long work.`);
    }
  }

  // ---- B310: gripper against payload
  for (const e of m.order.filter((x) => x.kind === 'Gripper')) {
    const hold = 2 * (e.props.grip.v as number) * 0.77 * have(e); // 0.77: a pad of 1.0 against an object of 0.6
    if (payload * g > hold) dg.error('B310', e.span, `"${e.name}" can hold at most ${show(hold / g, D.mass)} by friction, but the payload is ${show(payload, D.mass)}.`, 'Choose a gripper with more force or lower the payload.');
  }

  // ---- reach
  if (hand?.kind === 'Gripper' && servos.length) {
    const chainJ: number[] = []; for (let i = hand.link; i >= 0; i = m.def.links[i].parent) if (m.def.links[i].joint) chainJ.unshift(i);
    const side = chainJ.find((l) => { setPose(home); return Math.abs(A.S[6 * A.dof[l] + 2]) < 0.9; });
    if (side !== undefined) { let r = 0; for (const q of [...poses, home.map((h, k) => (J[k].lo <= 0 && J[k].hi >= 0 ? 0 : h))]) { setPose(q); r = Math.max(r, norm(sub(tipAt(hand), A.linkPose(side).p))); } rep.reach = r; }
  }

  // ---- B308: tubes
  for (const e of m.order.filter((x) => x.kind === 'Tube')) {
    let p = e.parent; while (p && p.kind !== 'Servo') p = p.parent;
    const j = rep.joints.find((x) => x.name === p?.name); if (!j || j.unit !== 'torque') continue;
    const mat = MATERIALS[e.props.material.v as string], Do = e.props.diameter.v as number, di = Math.max(0, Do - 2 * (e.props.wall.v as number)), L = e.props.length.v as number;
    const I = (PI / 64) * (Do ** 4 - di ** 4), M = 2 * j.need, stress = (M * Do) / 2 / I, sag = (j.need * L * L) / (3 * mat.E * I), sf = mat.yield / stress;
    if (sf < 1) dg.error('B308', e.span, `Tube "${e.name}" would break: ${show(stress, D.pressure)} of bending stress in ${e.props.material.v}, which takes ${show(mat.yield, D.pressure)}.`, 'Make it thicker, shorter or from a stronger material.');
    else if (sf < 2) dg.warn('B308', e.span, `Tube "${e.name}" has little strength to spare (safety factor ${sf.toFixed(1)}).`, 'Aim for 2 or more.');
    else if (sag > 0.02 * L) dg.warn('B308', e.span, `Tube "${e.name}" bends by ${show(sag, D.length)} under load.`, 'A thicker or stiffer tube keeps the hand on target.');
  }

  // ---- support, tipping
  if (!m.def.fixed) {
    setPose(home);
    const pts: [number, number][] = []; let low = Infinity; const all: V3[] = [];
    m.def.links.forEach((l, i) => l.colliders.forEach((c) => { const T = compose(A.linkPose(i), c.pose); for (const q of supportPoints(c.shape, T.p, T.R, [0, 0, 1])) { all.push(q); low = Math.min(low, q[2]); } }));
    for (const q of all) if (q[2] < low + 0.004) pts.push([q[0], q[1]]);
    const h = hull(pts), sup = m.props.balances.v as boolean;
    if (h.length < 3 && !sup) dg.error('B311', m.decl.nameSpan, `${m.type} touches the floor in ${h.length === 1 ? 'one point' : h.length === 2 ? 'only two points' : 'no point'}, so it falls over.`, 'Add a Caster or more wheels, or write `balances: yes` if a behavior keeps it upright.');
    else if (h.length >= 3 && !sup) {
      const margin = (q: number[]) => { setPose(q); const c = A.com(); let mm = m.mass, x = c[0] * mm, y = c[1] * mm; if (hand?.kind === 'Gripper' && payload > 0) { const p = tipAt(hand); x += payload * p[0]; y += payload * p[1]; mm += payload; } return inside(h, x / mm, y / mm); };
      const m0 = margin(home); let worst = m0, wq = home;
      if (!legged) for (const q of poses) { const x = margin(q); if (x < worst) { worst = x; wq = q; } }
      rep.tipMargin = worst;
      if (m0 < 0) dg.error('B306', m.decl.nameSpan, `${m.type} falls over by itself: its centre of mass is ${show(-m0, D.length)} outside its wheels and feet.`, 'Move heavy parts to the middle, or widen the base.');
      else if (worst < 0) dg.warn('B306', m.decl.nameSpan, `${m.type} tips over when ${servos.map((e) => `${e.name} is at ${show(wq[A.dof[e.joint]], e.kind === 'Slider' ? D.length : D.angle, 2)}`).join(', ')}${payload ? ' with its payload' : ''}.`, 'Make the base heavier or wider, or keep the arm close to the body.');
    }
  }

  // ---- B307: driving
  const wheels = m.order.filter((e) => e.kind === 'Wheel' && e.parent!.kind === 'Motor');
  if (wheels.length) {
    const W = (m.mass + payload) * g, climb = m.props.climb.v as number, force = wheels.reduce((a, w) => a + have(w.parent!) / ((w.props.diameter.v as number) / 2), 0);
    rep.topSpeed = Math.min(...wheels.map((w) => ((w.parent!.props.speed.v as number) * clamp(volts(w.parent!) / (ratedVolts(w.parent!) || 1), 0, 1.2) * (w.props.diameter.v as number)) / 2));
    const need = W * (sin(climb) + 0.02), mu = Math.min(...wheels.map((w) => Math.sqrt((w.props.grip.v as number) * 0.8)));
    const share = m.order.some((e) => e.kind === 'Caster') ? 0.7 : 1; // casters carry part of the weight without pushing
    let s = 0; for (let a = 0; a <= 45; a++) if (W * (sin((a * PI) / 180) + 0.02) < Math.min(0.5 * force, W * mu * share)) s = (a * PI) / 180; rep.slope = s;
    if (need > force) dg.error('B307', m.decl.nameSpan, `${m.type} needs ${show(need, D.force)} at the wheels${climb ? ` to climb ${show(climb, D.angle)}` : ''}, but its motors give ${show(force, D.force)} at most.`, 'Use stronger motors, smaller wheels or less mass.');
    else if (need > 0.5 * force) dg.warn('B307', m.decl.nameSpan, `${m.type} uses ${percent(need / force)} of its motor torque just to ${climb ? `climb ${show(climb, D.angle)}` : 'roll'}.`, 'Leave at least half for accelerating.');
    if (tan(climb) > mu * share) dg.warn('B307', m.decl.nameSpan, `The wheels of ${m.type} slip on a ${show(climb, D.angle)} slope.`, 'Use grippier tyres or put more weight on the driven wheels.');
  }

  // ---- B312: casters that lift the driven wheels
  if (wheels.length === 2 && !m.def.fixed) {
    setPose(home); const zx = (e: El): [number, number] => { const p = compose(A.linkPose(e.link), e.mid).p; return [p[0], p[2] - (e.props.diameter.v as number) / 2]; };
    const w = wheels.map(zx), wx = w[0][0], wz = Math.max(w[0][1], w[1][1]), low = m.order.filter((e) => e.kind === 'Caster' && zx(e)[1] < wz + 0.0005);
    if (low.some((e) => zx(e)[0] > wx + 0.01) && low.some((e) => zx(e)[0] < wx - 0.01)) dg.warn('B312', low[0].span, `The casters in front of and behind the wheels of ${m.type} are as low as the wheels, so they carry most of the weight and the wheels slip.`, 'Raise both casters by about 2mm. The robot then rests on its wheels and one caster.');
  }

  // ---- B305: supplies
  const sup = m.order.filter(isSupply), users = m.order.filter(isConsumer), amps = new Map<string, { peak: number; hold: number }>(sup.map((s) => [s.name, { peak: 0, hold: 0 }]));
  for (const u of users) {
    const a = amps.get(u.supply ?? ''); if (!a) continue;
    if (u.kind === 'Board') { const i = (u.props.draw.v as number) / volts(u); a.peak += i; a.hold += i; continue; }
    const st = u.props.stall_current.v as number, idle = (u.props.idle_current?.v as number) ?? 0.02, jr = rep.joints.find((x) => x.name === u.name);
    a.peak += st; a.hold += idle + (st - idle) * (jr ? Math.min(1, jr.share) : u.kind === 'Gripper' ? 1 : 0.15);
  }
  for (const r of sup.filter((x) => x.kind === 'Regulator')) { const a = amps.get(r.name)!, s = amps.get(r.supply ?? ''), src = m.els.get(r.supply ?? ''); if (s && src) { const f = supplyVolts(r) / ((r.props.efficiency.v as number) * supplyVolts(src)); s.peak += a.peak * f; s.hold += a.hold * f; } }
  for (const s of sup) {
    const a = amps.get(s.name)!, max = s.props.max_current.v as number;
    rep.supplies.push({ name: s.name, volts: supplyVolts(s), peak: a.peak, hold: a.hold, max });
    if (a.hold > max) dg.error('B305', s.span, `"${s.name}" is rated for ${show(max, D.current)}, but the robot draws about ${show(a.hold, D.current)} in ordinary use.`, 'Choose a supply that can deliver more current.');
    else if (a.peak > max) dg.warn('B305', s.span, `"${s.name}" is rated for ${show(max, D.current)}. If everything stalls at once the robot asks for ${show(a.peak, D.current)}, and the voltage collapses.`, 'Choose a supply with more current, or make sure not everything pushes at once.');
    if (s.kind === 'Battery' && a.hold > 0) rep.idleHours = ((s.props.capacity.v as number) * (s.props.charge.v as number)) / a.hold / 3600;
  }
  return rep;
}

function hull(p: [number, number][]): [number, number][] {
  const s = [...p].sort((a, b) => a[0] - b[0] || a[1] - b[1]).filter((q, i, a) => !i || Math.abs(q[0] - a[i - 1][0]) + Math.abs(q[1] - a[i - 1][1]) > 1e-6);
  if (s.length < 3) return s;
  const cr = (o: number[], a: number[], b: number[]) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const half = (q: [number, number][]) => { const h: [number, number][] = []; for (const x of q) { while (h.length > 1 && cr(h[h.length - 2], h[h.length - 1], x) <= 1e-9) h.pop(); h.push(x); } h.pop(); return h; };
  return [...half(s), ...half(s.reverse())];
}
/** Distance to the nearest edge of a counter-clockwise polygon; negative when outside. */
function inside(h: [number, number][], x: number, y: number): number {
  let m = Infinity;
  h.forEach((a, i) => { const b = h[(i + 1) % h.length], ex = b[0] - a[0], ey = b[1] - a[1]; m = Math.min(m, (ex * (y - a[1]) - ey * (x - a[0])) / Math.sqrt(ex * ex + ey * ey)); });
  return m;
}
