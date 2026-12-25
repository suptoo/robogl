/** Small vector and matrix helpers. Mat3 is row-major, quaternions are [w, x, y, z]. */
import { cos, sin, atan2, asin } from './dmath';
export type V3 = [number, number, number];
export type M3 = [number, number, number, number, number, number, number, number, number];
export type Quat = [number, number, number, number];
export interface Pose { p: V3; R: M3 }

export const I3: M3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];
export const add = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a: V3, b: V3): V3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a: V3, s: number): V3 => [a[0] * s, a[1] * s, a[2] * s];
export const dot = (a: V3, b: V3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: V3, b: V3): V3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const norm = (a: V3) => Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
export const unit = (a: V3): V3 => { const n = norm(a); return n > 0 ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 1]; };
export const mv = (R: M3, a: V3): V3 => [R[0] * a[0] + R[1] * a[1] + R[2] * a[2], R[3] * a[0] + R[4] * a[1] + R[5] * a[2], R[6] * a[0] + R[7] * a[1] + R[8] * a[2]];
export const mtv = (R: M3, a: V3): V3 => [R[0] * a[0] + R[3] * a[1] + R[6] * a[2], R[1] * a[0] + R[4] * a[1] + R[7] * a[2], R[2] * a[0] + R[5] * a[1] + R[8] * a[2]];
export const mm = (A: M3, B: M3): M3 => [
  A[0] * B[0] + A[1] * B[3] + A[2] * B[6], A[0] * B[1] + A[1] * B[4] + A[2] * B[7], A[0] * B[2] + A[1] * B[5] + A[2] * B[8],
  A[3] * B[0] + A[4] * B[3] + A[5] * B[6], A[3] * B[1] + A[4] * B[4] + A[5] * B[7], A[3] * B[2] + A[4] * B[5] + A[5] * B[8],
  A[6] * B[0] + A[7] * B[3] + A[8] * B[6], A[6] * B[1] + A[7] * B[4] + A[8] * B[7], A[6] * B[2] + A[7] * B[5] + A[8] * B[8],
];
export const tr = (A: M3): M3 => [A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]];
export const pose = (p: V3 = [0, 0, 0], R: M3 = I3): Pose => ({ p, R });
export const compose = (a: Pose, b: Pose): Pose => ({ p: add(a.p, mv(a.R, b.p)), R: mm(a.R, b.R) });
export const inverse = (a: Pose): Pose => { const R = tr(a.R); return { R, p: scale(mv(R, a.p), -1) }; };
export const apply = (a: Pose, v: V3): V3 => add(a.p, mv(a.R, v));

export function axisAngle(axis: V3, a: number): M3 {
  const [x, y, z] = axis, c = cos(a), s = sin(a), t = 1 - c;
  return [t * x * x + c, t * x * y - s * z, t * x * z + s * y, t * x * y + s * z, t * y * y + c, t * y * z - s * x, t * x * z - s * y, t * y * z + s * x, t * z * z + c];
}
/** Roll about x, then pitch about y, then yaw about z (the URDF convention). */
export const rpy = (r: number, p: number, y: number): M3 => mm(axisAngle([0, 0, 1], y), mm(axisAngle([0, 1, 0], p), axisAngle([1, 0, 0], r)));
export function toRpy(R: M3): V3 {
  const p = asin(-R[6]);
  if (Math.abs(R[6]) > 0.9999999) return [0, p, atan2(-R[1], R[4])];
  return [atan2(R[7], R[8]), p, atan2(R[3], R[0])];
}
/** The smallest rotation that takes +z to the given direction. */
export function aimZ(d: V3): M3 {
  const u = unit(d), c = u[2];
  if (c > 0.999999999) return I3;
  if (c < -0.999999999) return axisAngle([1, 0, 0], 3.141592653589793);
  const ax = unit([-u[1], u[0], 0]);
  const s = Math.sqrt(1 - c * c), t = 1 - c, [x, y] = ax;
  return [t * x * x + c, t * x * y, s * y, t * x * y, t * y * y + c, -s * x, -s * y, s * x, c];
}
export function quatToM(q: Quat): M3 {
  const [w, x, y, z] = q;
  return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
}
export function mToQuat(R: M3): Quat {
  const t = R[0] + R[4] + R[8];
  let q: Quat;
  if (t > 0) { const s = Math.sqrt(t + 1) * 2; q = [0.25 * s, (R[7] - R[5]) / s, (R[2] - R[6]) / s, (R[3] - R[1]) / s]; }
  else if (R[0] > R[4] && R[0] > R[8]) { const s = Math.sqrt(1 + R[0] - R[4] - R[8]) * 2; q = [(R[7] - R[5]) / s, 0.25 * s, (R[1] + R[3]) / s, (R[2] + R[6]) / s]; }
  else if (R[4] > R[8]) { const s = Math.sqrt(1 + R[4] - R[0] - R[8]) * 2; q = [(R[2] - R[6]) / s, (R[1] + R[3]) / s, 0.25 * s, (R[5] + R[7]) / s]; }
  else { const s = Math.sqrt(1 + R[8] - R[0] - R[4]) * 2; q = [(R[3] - R[1]) / s, (R[2] + R[6]) / s, (R[5] + R[7]) / s, 0.25 * s]; }
  return q;
}
/** Inertia tensor of a mass offset by d from its own centre (parallel axis theorem). */
export function shiftInertia(Ic: M3, m: number, d: V3): M3 {
  const k = dot(d, d);
  return [
    Ic[0] + m * (k - d[0] * d[0]), Ic[1] - m * d[0] * d[1], Ic[2] - m * d[0] * d[2],
    Ic[3] - m * d[1] * d[0], Ic[4] + m * (k - d[1] * d[1]), Ic[5] - m * d[1] * d[2],
    Ic[6] - m * d[2] * d[0], Ic[7] - m * d[2] * d[1], Ic[8] + m * (k - d[2] * d[2]),
  ];
}
export const rotInertia = (I: M3, R: M3): M3 => mm(mm(R, I), tr(R));
