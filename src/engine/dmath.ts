/**
 * Deterministic elementary functions.
 *
 * ECMAScript fixes the result of + - * / and Math.sqrt to the last bit, but leaves
 * Math.sin, Math.cos, Math.atan2 and Math.exp up to the implementation. A simulator that
 * calls them can print a different trajectory in Chrome than in Node. Everything
 * the engine integrates goes through this file, so a run is the same everywhere.
 *
 * The kernels are the classic fdlibm polynomials (Sun Microsystems, freely distributable).
 */
export const PI = 3.141592653589793;
export const TAU = 6.283185307179586;

const PIO2_HI = 1.5707963267341256; // first 33 bits of pi/2
const PIO2_LO = 6.077100506506192e-11; // pi/2 - PIO2_HI
const INV_PIO2 = 0.6366197723675814;

function kSin(x: number, y: number): number {
  const z = x * x;
  const v = z * x;
  const r =
    8.33333333332248946124e-3 +
    z * (-1.98412698298579493134e-4 + z * (2.75573137070700676789e-6 + z * (-2.50507602534068634195e-8 + z * 1.58969099521155010221e-10)));
  return x - (z * (0.5 * y - v * r) - y - v * -1.66666666666666324348e-1);
}

function kCos(x: number, y: number): number {
  const z = x * x;
  const r =
    z *
    (4.16666666666666019037e-2 +
      z * (-1.38888888888741095749e-3 + z * (2.48015872894767294178e-5 + z * (-2.75573143513906633035e-7 + z * (2.08757232129817482790e-9 + z * -1.13596475577881948265e-11)))));
  const hz = 0.5 * z;
  const w = 1 - hz;
  return w + (1 - w - hz + (z * r - x * y));
}

export function sin(x: number): number {
  if (x !== x || x === Infinity || x === -Infinity) return NaN;
  const n = Math.floor(x * INV_PIO2 + 0.5);
  const a = x - n * PIO2_HI;
  const w = n * PIO2_LO;
  const r = a - w;
  const y = a - r - w;
  switch (((n % 4) + 4) % 4) {
    case 0: return kSin(r, y);
    case 1: return kCos(r, y);
    case 2: return -kSin(r, y);
    default: return -kCos(r, y);
  }
}

export function cos(x: number): number {
  if (x !== x || x === Infinity || x === -Infinity) return NaN;
  const n = Math.floor(x * INV_PIO2 + 0.5);
  const a = x - n * PIO2_HI;
  const w = n * PIO2_LO;
  const r = a - w;
  const y = a - r - w;
  switch (((n % 4) + 4) % 4) {
    case 0: return kCos(r, y);
    case 1: return -kSin(r, y);
    case 2: return -kCos(r, y);
    default: return kSin(r, y);
  }
}

const ATAN_HI = [4.63647609000806093515e-1, 7.85398163397448278999e-1, 9.82793723247329054082e-1, 1.57079632679489655800];
const ATAN_LO = [2.26987774529616870924e-17, 3.06161699786838301793e-17, 1.39033110312309984516e-17, 6.12323399573676603587e-17];
const AT = [
  3.33333333333329318027e-1, -1.99999999998764832476e-1, 1.42857142725034663711e-1, -1.11111104054623557880e-1,
  9.09088713343650656196e-2, -7.69187620504482999495e-2, 6.66107313738753120669e-2, -5.83357013379057348645e-2,
  4.97687799461593236017e-2, -3.65315727442169155270e-2, 1.62858201153657823623e-2,
];

export function atan(x0: number): number {
  let x = x0;
  if (x !== x) return NaN;
  const neg = x < 0;
  if (neg) x = -x;
  if (x > 1e18) return neg ? -ATAN_HI[3] : ATAN_HI[3];
  let id = -1;
  if (x >= 0.4375) {
    if (x < 1.1875) {
      if (x < 0.6875) { id = 0; x = (2 * x - 1) / (2 + x); }
      else { id = 1; x = (x - 1) / (x + 1); }
    } else if (x < 2.4375) { id = 2; x = (x - 1.5) / (1 + 1.5 * x); }
    else { id = 3; x = -1 / x; }
  }
  const z = x * x;
  const w = z * z;
  const s1 = z * (AT[0] + w * (AT[2] + w * (AT[4] + w * (AT[6] + w * (AT[8] + w * AT[10])))));
  const s2 = w * (AT[1] + w * (AT[3] + w * (AT[5] + w * (AT[7] + w * AT[9]))));
  const r = id < 0 ? x - x * (s1 + s2) : ATAN_HI[id] - (x * (s1 + s2) - ATAN_LO[id] - x);
  return neg ? -r : r;
}

export function atan2(y: number, x: number): number {
  if (x !== x || y !== y) return NaN;
  if (x === 0 && y === 0) return 0;
  if (x === 0) return y > 0 ? PI / 2 : -PI / 2;
  const a = atan(y / x);
  if (x > 0) return a;
  return y >= 0 ? a + PI : a - PI;
}

export function asin(x: number): number {
  const c = x > 1 ? 1 : x < -1 ? -1 : x;
  return atan2(c, Math.sqrt((1 - c) * (1 + c)));
}
export function acos(x: number): number {
  const c = x > 1 ? 1 : x < -1 ? -1 : x;
  return atan2(Math.sqrt((1 - c) * (1 + c)), c);
}
export function tan(x: number): number {
  return sin(x) / cos(x);
}

export function clamp(x: number, lo: number, hi: number): number {
  return x < lo ? lo : x > hi ? hi : x;
}
export function wrapAngle(a: number): number {
  const w = a - TAU * Math.floor((a + PI) / TAU);
  return w;
}

/** sfc32: a small, fast generator that only uses 32-bit integer operations. */
export class Rng {
  private a: number;
  private b: number;
  private c: number;
  private d: number;
  constructor(seed: number) {
    // splitmix32 to spread the seed over the sfc32 state
    let s = seed >>> 0;
    const next = () => {
      s = (s + 0x9e3779b9) >>> 0;
      let t = s ^ (s >>> 16);
      t = Math.imul(t, 0x21f0aaad);
      t ^= t >>> 15;
      t = Math.imul(t, 0x735a2d97);
      return (t ^ (t >>> 15)) >>> 0;
    };
    this.a = next(); this.b = next(); this.c = next(); this.d = 1;
    for (let i = 0; i < 12; i++) this.u32();
  }
  u32(): number {
    const t = (((this.a + this.b) >>> 0) + this.d) >>> 0;
    this.d = (this.d + 1) >>> 0;
    this.a = this.b ^ (this.b >>> 9);
    this.b = (this.c + (this.c << 3)) >>> 0;
    this.c = (this.c << 21) | (this.c >>> 11);
    this.c = (this.c + t) >>> 0;
    return t;
  }
  /** uniform in [0, 1) */
  next(): number {
    return this.u32() / 4294967296;
  }
  range(lo: number, hi: number): number {
    return lo + (hi - lo) * this.next();
  }
  /** Approximately normal, mean 0, sd 1: sum of 12 uniforms. No log, no trig, so portable. */
  normal(): number {
    let s = -6;
    for (let i = 0; i < 12; i++) s += this.next();
    return s;
  }
}
