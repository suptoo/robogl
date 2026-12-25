/** Physical dimensions and units. Values are always stored in SI. */

/** Exponents of [length, mass, time, current, angle]. */
export type Dim = readonly [number, number, number, number, number];

export const D = {
  none: [0, 0, 0, 0, 0] as Dim,
  length: [1, 0, 0, 0, 0] as Dim,
  mass: [0, 1, 0, 0, 0] as Dim,
  time: [0, 0, 1, 0, 0] as Dim,
  current: [0, 0, 0, 1, 0] as Dim,
  angle: [0, 0, 0, 0, 1] as Dim,
  speed: [1, 0, -1, 0, 0] as Dim,
  accel: [1, 0, -2, 0, 0] as Dim,
  spin: [0, 0, -1, 0, 1] as Dim,
  frequency: [0, 0, -1, 0, 0] as Dim,
  force: [1, 1, -2, 0, 0] as Dim,
  torque: [2, 1, -2, 0, 0] as Dim,
  power: [2, 1, -3, 0, 0] as Dim,
  voltage: [2, 1, -3, -1, 0] as Dim,
  charge: [0, 0, 1, 1, 0] as Dim,
  density: [-3, 1, 0, 0, 0] as Dim,
  pressure: [-1, 1, -2, 0, 0] as Dim,
  resistance: [2, 1, -3, -2, 0] as Dim,
};
export type DimName = keyof typeof D;

const DEG = 3.141592653589793 / 180;
const G0 = 9.80665;

export interface Unit { scale: number; dim: Dim }
const u = (scale: number, dim: Dim): Unit => ({ scale, dim });

export const UNITS: Record<string, Unit> = {
  m: u(1, D.length), cm: u(0.01, D.length), mm: u(0.001, D.length), km: u(1000, D.length), um: u(1e-6, D.length), inch: u(0.0254, D.length), ft: u(0.3048, D.length),
  s: u(1, D.time), ms: u(0.001, D.time), min: u(60, D.time), h: u(3600, D.time),
  kg: u(1, D.mass), g: u(0.001, D.mass), mg: u(1e-6, D.mass), lb: u(0.45359237, D.mass),
  rad: u(1, D.angle), deg: u(DEG, D.angle), '°': u(DEG, D.angle), turn: u(360 * DEG, D.angle),
  rpm: u((360 * DEG) / 60, D.spin),
  N: u(1, D.force), mN: u(0.001, D.force), kN: u(1000, D.force), kgf: u(G0, D.force),
  Nm: u(1, D.torque), mNm: u(0.001, D.torque), Ncm: u(0.01, D.torque), kgcm: u(G0 * 0.01, D.torque),
  V: u(1, D.voltage), mV: u(0.001, D.voltage),
  A: u(1, D.current), mA: u(0.001, D.current),
  Ah: u(3600, D.charge), mAh: u(3.6, D.charge),
  W: u(1, D.power), mW: u(0.001, D.power), kW: u(1000, D.power),
  J: u(1, D.torque), Wh: u(3600, D.torque),
  ohm: u(1, D.resistance),
  Hz: u(1, D.frequency), kHz: u(1000, D.frequency),
  Pa: u(1, D.pressure), MPa: u(1e6, D.pressure), GPa: u(1e9, D.pressure),
  gee: u(G0, D.accel),
  '%': u(0.01, D.none),
};

export function mulDim(a: Dim, b: Dim): Dim {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2], a[3] + b[3], a[4] + b[4]];
}
export function divDim(a: Dim, b: Dim): Dim {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2], a[3] - b[3], a[4] - b[4]];
}
export function powDim(a: Dim, n: number): Dim {
  return [a[0] * n, a[1] * n, a[2] * n, a[3] * n, a[4] * n];
}

/**
 * Two dimensions agree when the SI exponents agree and the angle exponent agrees.
 *
 * Angle is tracked as if it were a base dimension, because "radians per second given
 * where metres per second were wanted" is the classic wheel-speed bug. The one place where
 * angle may vanish is next to a length or mass (arc length = angle x radius), and there the
 * angle exponent is ignored.
 */
export function sameDim(a: Dim, b: Dim): boolean {
  if (a[0] !== b[0] || a[1] !== b[1] || a[2] !== b[2] || a[3] !== b[3]) return false;
  return a[4] === b[4] || a[0] !== 0 || a[1] !== 0;
}

const NAMES: [Dim, string][] = [
  [D.none, 'a plain number'], [D.length, 'a length'], [D.mass, 'a mass'], [D.time, 'a time'], [D.current, 'a current'],
  [D.angle, 'an angle'], [D.speed, 'a speed'], [D.accel, 'an acceleration'], [D.spin, 'a turning speed'], [D.frequency, 'a rate'],
  [D.force, 'a force'], [D.torque, 'a torque'], [D.power, 'a power'], [D.voltage, 'a voltage'], [D.charge, 'a battery capacity'],
  [D.density, 'a density'], [D.pressure, 'a pressure'], [D.resistance, 'a resistance'],
];
const EXAMPLES: [Dim, string][] = [
  [D.none, '0.8 or 80%'], [D.length, '12cm'], [D.mass, '250g'], [D.time, '1.5s'], [D.current, '2A'], [D.angle, '30deg'],
  [D.speed, '0.3m/s'], [D.accel, '9.8m/s^2'], [D.spin, '60rpm or 90deg/s'], [D.frequency, '50Hz'], [D.force, '5N'],
  [D.torque, '1.2Nm or 11kgcm'], [D.power, '20W'], [D.voltage, '7.4V'], [D.charge, '2200mAh'], [D.density, '1250kg/m^3'], [D.pressure, '40MPa'],
];

function exact(a: Dim, b: Dim) { return a.every((x, i) => x === b[i]); }

export function dimName(d: Dim): string {
  for (const [k, n] of NAMES) if (exact(k, d)) return n;
  for (const [k, n] of NAMES) if (sameDim(k, d)) return n;
  const base = ['m', 'kg', 's', 'A', 'rad'];
  const up: string[] = [], down: string[] = [];
  d.forEach((e, i) => {
    if (e > 0) up.push(e === 1 ? base[i] : `${base[i]}^${e}`);
    if (e < 0) down.push(e === -1 ? base[i] : `${base[i]}^${-e}`);
  });
  return `a value in ${up.join('*') || '1'}${down.length ? '/' + down.join('/') : ''}`;
}
export function dimExample(d: Dim): string | undefined {
  for (const [k, n] of EXAMPLES) if (sameDim(k, d)) return n;
  return undefined;
}

function trim(x: number, digits = 3): string {
  if (x === 0) return '0';
  const a = Math.abs(x);
  const s = a >= 1000 ? x.toFixed(0) : a >= 100 ? x.toFixed(digits > 3 ? 1 : 0) : x.toPrecision(digits);
  return s.includes('.') && !s.includes('e') ? s.replace(/\.?0+$/, '') : s;
}

/** Format an SI value the way a person building a small robot would say it. */
export function show(x: number, d: Dim, digits = 3): string {
  if (x === undefined || x !== x) return '?';
  if (x === Infinity) return 'infinity';
  const a = Math.abs(x);
  if (a < 1e-9 && x !== 0) return show(0, d, digits);
  if (exact(d, D.none)) return trim(x, digits);
  if (sameDim(d, D.length)) return a >= 1 || a === 0 ? `${trim(x, digits)}m` : a >= 0.01 ? `${trim(x * 100, digits)}cm` : `${trim(x * 1000, digits)}mm`;
  if (sameDim(d, D.mass)) return a >= 1 ? `${trim(x, digits)}kg` : `${trim(x * 1000, digits)}g`;
  if (sameDim(d, D.time)) return a >= 120 ? `${trim(x / 60, digits)}min` : a >= 0.1 || a === 0 ? `${trim(x, digits)}s` : `${trim(x * 1000, digits)}ms`;
  if (sameDim(d, D.angle)) return `${trim(x / DEG, digits)}deg`;
  if (sameDim(d, D.spin)) return `${trim(x / DEG, digits)}deg/s`;
  if (sameDim(d, D.current)) return a >= 1 || a === 0 ? `${trim(x, digits)}A` : `${trim(x * 1000, digits)}mA`;
  if (sameDim(d, D.charge)) return `${trim(x / 3.6, digits)}mAh`;
  if (sameDim(d, D.pressure)) return `${trim(x / 1e6, digits)}MPa`;
  const direct: [Dim, string][] = [[D.speed, 'm/s'], [D.accel, 'm/s^2'], [D.force, 'N'], [D.torque, 'Nm'], [D.power, 'W'], [D.voltage, 'V'], [D.frequency, 'Hz'], [D.density, 'kg/m^3'], [D.resistance, 'ohm']];
  for (const [k, n] of direct) if (sameDim(d, k)) return `${trim(x, digits)}${n}`;
  return trim(x, digits);
}
export const percent = (x: number) => `${Math.round(x * 100)}%`;
