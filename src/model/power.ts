/** Decides which supply feeds which part. */
import type { Diagnostics } from '../lang/diagnostics';
import { D, show } from '../lang/units';
import type { El, RobotModel } from './build';

export const isSupply = (e: El) => e.kind === 'Battery' || e.kind === 'WallSupply' || e.kind === 'Regulator';
export const supplyVolts = (e: El) => (e.kind === 'Regulator' ? e.props.output : e.props.voltage)?.v as number;
export const volts = (e: El) => e.props.voltage?.v as { lo: number; hi: number } | undefined;
/** The voltage at which the datasheet numbers hold. */
export const ratedVolts = (e: El) => (e.props.at_voltage?.v as number) ?? volts(e)?.hi ?? 0;
export const isConsumer = (e: El) => ['Servo', 'Motor', 'Slider', 'Gripper', 'Board'].includes(e.kind);

export function wire(m: RobotModel, dg?: Diagnostics) {
  const supplies = m.order.filter(isSupply), users = m.order.filter(isConsumer);
  const powered = users.filter((u) => u.kind !== 'Board');
  if (!supplies.length) {
    if (powered.length) dg?.error('B303', m.decl.nameSpan, `${m.type} has ${powered.length === 1 ? 'a motor' : `${powered.length} motors`} but nothing to power ${powered.length === 1 ? 'it' : 'them'}.`, 'Add a supply inside the robot, for example: Bench12V supply   or   LiPo3S battery');
    return;
  }
  const fitting = (u: El) => {
    const r = volts(u); if (!r) return supplies[0];
    // batteries are a little above nominal when full; that is within what 'fits' means for a pack
    const ok = supplies.filter((s) => { const v = supplyVolts(s); return v >= r.lo * 0.999 && v <= r.hi * 1.001; });
    const want = ratedVolts(u);
    return ok.sort((a, b) => Math.abs(supplyVolts(a) - want) - Math.abs(supplyVolts(b) - want))[0];
  };
  for (const u of users) {
    const p = u.props.power, r = volts(u);
    if (p) {
      const s = supplies.find((x) => x.name === p.v);
      if (!s) { dg?.error('T103', p.span, `${m.type} has no supply called "${p.v}".`, `It has: ${supplies.map((x) => x.name).join(', ')}.`); continue; }
      const v = supplyVolts(s);
      if (r && (v < r.lo * 0.999 || v > r.hi * 1.001)) dg?.error('B304', p.span, `"${u.name}" accepts ${show(r.lo, D.voltage)} to ${show(r.hi, D.voltage)}, but "${s.name}" gives ${show(v, D.voltage)}.`, v > r.hi ? 'That would destroy it. Choose another supply or add a Regulator.' : 'That is too little for it to start.');
      u.supply = s.name; continue;
    }
    const s = fitting(u);
    if (!s && r) {
      const have = supplies.map((x) => `${x.name} (${show(supplyVolts(x), D.voltage)})`).join(', ');
      const target = Math.min(r.hi, Math.max(r.lo, ratedVolts(u)));
      dg?.error('B304', u.span, `"${u.name}" (${u.type}) accepts ${show(r.lo, D.voltage)} to ${show(r.hi, D.voltage)}, and no supply here gives that. There is ${have}.`, `Add a regulator: Regulator power6 { output: ${show(target, D.voltage)}; max_current: 8A }`);
    } else u.supply = s?.name;
  }
  for (const g of supplies.filter((x) => x.kind === 'Regulator')) {
    const src = g.props.power ? supplies.find((x) => x.name === g.props.power.v) : supplies.find((x) => x.kind !== 'Regulator');
    if (!src || src === g) { dg?.error('B303', g.span, `Regulator "${g.name}" has nothing to draw from.`, 'Add a Battery or a WallSupply.'); continue; }
    g.supply = src.name;
    if (supplyVolts(src) < supplyVolts(g) * 1.02) dg?.warn('B304', g.span, `"${g.name}" should give ${show(supplyVolts(g), D.voltage)} but its source only has ${show(supplyVolts(src), D.voltage)}.`, 'A step-down regulator needs a source with a higher voltage.');
  }
}
