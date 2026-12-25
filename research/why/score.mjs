// Compares ways to order the suspects. Formulas were chosen on the development programs only.
// usage: node score.mjs [grid] [--test]
import { readFileSync, readdirSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
const here = dirname(fileURLToPath(import.meta.url)), DEV = ['02', '04', '06', '08'], kind = process.argv.includes('grid') ? 'grid' : 'random';
const all = readdirSync(join(here, 'data')).filter((f) => f.startsWith(kind)).flatMap((f) => readFileSync(join(here, 'data', f), 'utf8').trim().split('\n').filter(Boolean).map(JSON.parse)).sort((a, b) => a.id - b.id);
const ln = (x) => Math.abs(Math.log(x)), ok = (e) => e.tried.filter((t) => t[1]);
const min = (e) => Math.min(...ok(e).map((t) => ln(t[0])));
/** Share of the tried changes that repair the run, counted over the longest unbroken stretch. */
const width = (e) => { let b = 0, c = 0; for (const t of e.tried) { c = t[1] ? c + 1 : 0; b = Math.max(b, c); } return b; };
const relief = (e) => Math.max(...ok(e).map((t) => t[2]));
export const FORMULAS = {
  'smallest change': (e) => min(e),
  'widest repair': (e) => -width(e) + min(e) * 0.01,
  'relief, then smallest change': (e) => -relief(e) * 10 + min(e),
  'smallest change / width': (e) => min(e) / width(e),
  'relief, then widest': (e) => -relief(e) * 100 - width(e) + min(e) * 0.01,
  'change - width': (e) => min(e) - 0.25 * width(e) - relief(e),
};
function table(set, name) {
  const n = set.length, row = (label, r1, r3, note = '') => console.log(`  ${label.padEnd(34)} top-1 ${String(Math.round((100 * r1) / n)).padStart(3)}%   top-3 ${String(Math.round((100 * r3) / n)).padStart(3)}%  ${note}`), res = {};
  console.log(`\n${name}: ${n} faults, median ${set.map((f) => f.runs).sort((a, b) => a - b)[n >> 1]} runs and ${set.map((f) => f.seconds).sort((a, b) => a - b)[n >> 1].toFixed(0)} s per fault`);
  let r1 = 0, r3 = 0; for (const f of set) { const L = [...new Set(f.evidence.map((e) => e.line))].length; r1 += 1 / L; r3 += Math.min(1, 3 / L); } row('a random line', r1, r3); res.random = [r1 / n, r3 / n];
  row('the line that was running', set.filter((f) => f.active === f.line).length, set.filter((f) => f.active === f.line).length); res.active = [set.filter((f) => f.active === f.line).length / n];
  for (const [k, F] of Object.entries(FORMULAS)) {
    let a = 0, b = 0; for (const f of set) { const o = f.evidence.filter((e) => ok(e).length).map((e) => [F(e), e.line]).sort((x, y) => x[0] - y[0]).map((x) => x[1]), u = [...new Set(o)]; if (u[0] === f.line) a++; if (u.slice(0, 3).includes(f.line)) b++; } row(k, a, b); res[k] = [a / n, b / n];
  }
  const rep = set.filter((f) => f.evidence.some((e) => ok(e).length)).length, inn = set.filter((f) => f.evidence.some((e) => e.line === f.line && ok(e).length)).length, clr = set.reduce((a, f) => a + f.evidence.filter((e) => !e.influence).length / f.evidence.length, 0) / n, wrong = set.filter((f) => f.evidence.filter((e) => e.line === f.line).every((e) => !e.influence)).length;
  console.log(`  a tested repair was found for ${Math.round((100 * rep) / n)}%; the planted line can repair ${Math.round((100 * inn) / n)}%; ${Math.round(100 * clr)}% of suspects cleared as without influence, the guilty one wrongly cleared ${wrong} times`);
  return { faults: n, repair: rep / n, guiltyCanRepair: inn / n, cleared: clr, wronglyCleared: wrong, results: res };
}
const dev = all.filter((f) => DEV.includes(f.file.slice(0, 2))), test = all.filter((f) => !DEV.includes(f.file.slice(0, 2))), out = {};
if (dev.length) out.development = table(dev, 'Development programs (02, 04, 06, 08)');
if (process.argv.includes('--test') && test.length) { out.heldOut = table(test, 'Held-out programs (01, 03, 05, 07, 09)'); writeFileSync(join(here, `result-${kind}.json`), JSON.stringify(out, null, 1) + '\n'); }
