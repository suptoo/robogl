// Plants 18 beginner mistakes, one at a time, and records what the RoboGL compiler says.
// For each one that URDF can express, the same wrong robot is written as URDF for load.py.
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { Project, toUrdf } from '../../dist/index.js';
const here = dirname(fileURLToPath(import.meta.url)), data = join(here, 'data'); mkdirSync(data, { recursive: true });

const ARM = `robot Bot {
  payload: 100g
  Block base { size: (14cm, 14cm, 5cm); mass: 1.6kg; anchored: yes
    ST3215 waist { axis: up; range: -170deg..170deg
      XM430 shoulder { axis: side; range: -20deg..115deg
        Tube upper { length: 15cm; diameter: 25mm
          ST3215 elbow { axis: side; range: -5deg..150deg; home: 60deg
            Tube fore { length: 13cm; diameter: 20mm
              ST3215 wrist { axis: side; range: -110deg..110deg; home: 60deg
                RobotHand hand } } } } } } }
  Bench12V supply
}
scene Table { Bot bot  Box cube { size: 3cm; mass: 60g; at: (24cm, 0, 0) } }
behavior work { move bot.hand to cube.at + (0, 0, 8cm) facing down }
verify "it works" { run work  finally distance(bot.hand, cube) < 10cm }
`;
const CAR = `robot Bot {
  Block chassis { size: (26cm, 20cm, 6cm); mass: 1.4kg
    Gear37D left { at: (0, 6cm, -1cm); BigWheel tyre_l }
    Gear37D right { at: (0, -6cm, -1cm); BigWheel tyre_r }
    Caster front { at: (11cm, 0, -4.3cm) }
    Caster rear { at: (-11cm, 0, -4.3cm) }
    LiPo3S battery { at: (-6cm, 0, -1.5cm) } } }
scene Hall { Bot bot  Box cube { size: 10cm; mass: 100g; at: (1m, 1m, 0) } }
behavior work { drive bot forward 50cm }
verify "it works" { run work  finally distance(bot, (50cm, 0, 0)) < 10cm }
`;
const re = (a, b) => (x) => { const y = x.replace(a, b); if (y === x) throw new Error(`no match for ${a}`); return y; };
// Mass mistakes sit on a moving link: a loader merges a bolted-down base into the world and drops its mass.
// [what went wrong, program, change, how the same mistake looks in URDF: 'export' | text change | null (URDF has no place for it)]
const LIST = [
  ['Mass typed in grams without a unit', ARM, ['length: 13cm;', 'length: 13cm; mass: 40;'], re(/(<link name="elbow">\s*<inertial>.*?<mass value=")[^"]*/, (_, x) => x + '40')],
  ['Joint limits typed in degrees without a unit', ARM, ['-20deg..115deg', '-20..115'], re(/lower="-0\.349[0-9]*" upper="2\.00[0-9]*"/, 'lower="-20" upper="115"')],
  ['Length typed in millimetres without a unit', ARM, ['length: 15cm', 'length: 150'], re('xyz="0 0 0.1675"', 'xyz="0 0 150.0175"')],
  ['Driving speed given to a motor that wants turning speed', CAR, ['drive bot forward 50cm', 'bot.left.speed = 0.3m/s'], null],
  ['Shoulder servo far too weak', ARM, ['XM430 shoulder', 'MG90S shoulder'], 'export', ['Bench12V supply', 'Bench12V supply  Buck6V reg on base']],
  ['No battery', CAR, ['LiPo3S battery { at: (-6cm, 0, -1.5cm) }', ''], null],
  ['6 V servo wired to 12 V', ARM, ['ST3215 wrist', 'MG996R wrist'], null],
  ['Battery cannot deliver the current', CAR, ['LiPo3S battery', 'Battery battery { voltage: 11.1V; capacity: 500mAh; max_current: 1A; at: (0,0,0) } Block b'], null],
  ['Arm on a base so light and narrow that it falls over', ARM, ['size: (14cm, 14cm, 5cm); mass: 1.6kg; anchored: yes', 'size: (5cm, 5cm, 5cm); mass: 100g'], 'export', ['home: 60deg\n              ', 'home: 90deg\n              ']],
  ['Link too thin for the load', ARM, ['length: 15cm; diameter: 25mm', 'length: 15cm; diameter: 7mm; wall: 0.6mm; material: pla'], 'export'],
  ['Two wheels and no caster', CAR, [/Caster front.*\n.*Caster rear.*\n/, '\n'], 'export'],
  ['Casters as low as the wheels', CAR, [/-4\.3cm/g, '-4.5cm'], 'export'],
  ['Target farther away than the arm can reach', ARM, ['move bot.hand to cube.at + (0, 0, 8cm)', 'move bot.hand to (70cm, 0, 5cm)'], null],
  ['Behaviour reads a position no sensor measures', ARM, ['cube.at + (0, 0, 8cm) facing', 'cube.position + (0, 0, 8cm) facing'], null],
  ['Driving a distance with motors that cannot measure it', CAR, [/Gear37D (left|right)/g, 'Gear25D $1'], null],
  ['Joint limits written backwards', ARM, ['-20deg..115deg', '115deg..-20deg'], re(/lower="(-0\.349[0-9]*)" upper="(2\.00[0-9]*)"/, 'lower="$2" upper="$1"')],
  ['Two parts with the same name', ARM, ['Tube fore', 'Tube upper'], re(/name="shoulder"/g, 'name="waist"')],
  ['Negative mass', ARM, ['length: 13cm;', 'length: 13cm; mass: -40g;'], re(/(<link name="elbow">\s*<inertial>.*?<mass value=")/, '$1-')],
];
const rows = [];
for (const [i, [title, src, [a, b], urdf, extra]] of LIST.entries()) {
  const good = new Project(src); if (!good.ok || good.diagnostics.length) throw new Error('baseline is not clean: ' + JSON.stringify(good.diagnostics));
  let bad = re(a, b)(src); if (extra) bad = re(...extra)(bad);
  const p = new Project(bad); let d = p.diagnostics[0], when = 'compile';
  if (!d) { const { verify } = await import('../../dist/index.js'); const r = verify(p, p.verifies[0]); if (r.error) { d = { code: 'B309', severity: 'error', message: r.error.message, span: r.error.span }; when = 'run'; } }
  const id = String(i + 1).padStart(2, '0'); let file = null;
  if (urdf) { const m = (urdf === 'export' ? p : good).robotModel('Bot'); let x = toUrdf(m); if (urdf !== 'export') x = urdf(x); file = `${id}.urdf`; writeFileSync(join(data, file), x); }
  rows.push({ id, title, robogl: d ? { code: d.code, severity: d.severity, when, message: d.message, fix: d.fix, line: d.span?.line } : null, urdf: file });
}
writeFileSync(join(data, 'baseline.urdf'), toUrdf(new Project(ARM).robotModel('Bot')));
writeFileSync(join(data, 'rows.json'), JSON.stringify(rows, null, 1));
for (const r of rows) console.log(r.id, (r.robogl ? `${r.robogl.severity} ${r.robogl.code} (${r.robogl.when})` : 'MISSED').padEnd(26), r.title, '\n     ', r.robogl?.message);
