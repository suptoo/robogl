// Time and memory of one physics step for each ready-made robot standing on the floor. Then: python3 speed.py
// usage: node --expose-gc speed.mjs
import { writeFileSync, mkdirSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { Project, toMjcf } from '../../dist/index.js';
const here = dirname(fileURLToPath(import.meta.url)), out = join(here, 'data'), res = {}; mkdirSync(out, { recursive: true });
const used = () => { gc(); const m = process.memoryUsage(); return m.heapUsed + m.arrayBuffers; };
for (const robot of ['Arm1', 'Amr2', 'Rover4', 'Mate6', 'Quad8']) {
  const p = new Project(`scene S { ${robot} r }`); writeFileSync(join(out, `${robot}.xml`), toMjcf(p.scene()));
  const keep = []; const before = used(); for (let i = 0; i < 20; i++) { const { sim } = p.simulate(); for (let k = 0; k < 40; k++) sim.tick(); keep.push(sim); } const kb = (used() - before) / 20 / 1024;
  const w = keep[0].world, times = []; for (let r = 0; r < 7; r++) { const t = performance.now(); for (let i = 0; i < 5000; i++) w.step(); times.push((performance.now() - t) / 5); }
  res[robot] = { us: times.sort((a, b) => a - b)[3], kb }; keep.length = 0;
}
writeFileSync(join(out, 'robogl.json'), JSON.stringify(res));
