// Plants faults in the example programs and records what every experiment on every suspect gave.
// usage: node bench.mjs SHARD SHARDS PER_EXAMPLE [grid]      (score.mjs turns the records into a table)
// Numbers are made 2 to 6 times too small or too large at random. With "grid" they are off by exactly 2.5 or 5 times,
// which is easier: the search tries those very factors, so it is bound to come across the original number.
import { appendFileSync, mkdirSync, readFileSync, readdirSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { examine, Project, scaled, suspects, trial } from '../../dist/index.js';
const here = dirname(fileURLToPath(import.meta.url)), [shard, shards, per] = process.argv.slice(2, 5).map(Number), grid = process.argv[5] === 'grid'; mkdirSync(join(here, 'data'), { recursive: true });
const out = join(here, 'data', `${grid ? 'grid' : 'random'}-${shard}.jsonl`); writeFileSync(out, '');
let s = grid ? 20261226 : 27122026; const rnd = () => { s = (Math.imul(s ^ (s >>> 15), 2246822519) + 3266489917) >>> 0; return s / 4294967296; };
const files = readdirSync(join(here, '../../examples')).filter((f) => f.endsWith('.rgl')); let id = 0;
for (const f of files) {
  const src = readFileSync(join(here, '../../examples', f), 'utf8'), p = new Project(src, f), v = p.verifies[0], all = [];
  for (const q of suspects(p)) if (q.kind === 'number' && !/^\d+$/.test(q.text)) for (const k of grid ? [0.2, 0.4, 2.5, 5] : [1, 2].flatMap(() => { const f = 2 * 3 ** rnd(); return [1 / f, f]; })) all.push({ q, k, to: scaled(q.text, k) }); else if (q.kind === 'part') for (const n of p.parts.keys()) if (n !== q.text && p.kindOf(n) === p.kindOf(q.text) && p.partNumber(n, 'stall') < p.partNumber(q.text, 'stall') * 0.7) all.push({ q, k: 0, to: n });
  for (let i = all.length - 1; i > 0; i--) { const j = Math.floor(rnd() * (i + 1)); [all[i], all[j]] = [all[j], all[i]]; }
  const used = new Set(); let n = 0;
  for (const m of all) {
    if (n >= per) break; if (used.has(m.q.id)) continue; const bad = src.slice(0, m.q.start) + m.to + src.slice(m.q.end), mine = id % shards === shard;
    const b = trial(bad, f, v.title, 1, 0); if (!b || b.result.ok) continue; // caught by the compiler, or harmless
    used.add(m.q.id); n++; id++; if (!mine) continue;
    const t0 = performance.now(); let runs = 1; const bp = new Project(bad, f), bv = bp.verifies[0], ev = suspects(bp).map((q) => examine(bp, bv, q, b, 1, 2, (x) => { runs += x; }));
    appendFileSync(out, JSON.stringify({ id: id - 1, file: f, line: m.q.line, owner: m.q.owner, setting: m.q.setting, good: m.q.text, bad: m.to, failed: b.result.error?.message ?? b.result.claims.find((c) => !c.ok)?.text, active: b.activeLine, events: b.events, runs, seconds: (performance.now() - t0) / 1000, evidence: ev.map((e) => ({ line: e.suspect.line, kind: e.suspect.kind, owner: e.suspect.owner, setting: e.suspect.setting, text: e.suspect.text, influence: e.influence, tried: e.tried.map((t) => [t.f, t.solid ? 1 : 0, t.relief, t.to]) })) }) + '\n');
  }
  console.log(f, n, 'faults');
}
