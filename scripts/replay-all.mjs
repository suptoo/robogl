// Runs every example again and compares it with its stored receipt, bit for bit.
import { spawnSync } from 'node:child_process';
import { readdirSync } from 'node:fs';
let bad = 0;
for (const f of readdirSync('examples/receipts')) { const n = f.replace('.json', ''), r = spawnSync(process.execPath, ['dist/cli.js', 'replay', `examples/${n}.rgl`, `examples/receipts/${f}`], { encoding: 'utf8' }); console.log(n.padEnd(22), r.status === 0 ? 'identical' : `DIFFERENT\n${r.stdout}${r.stderr}`); if (r.status) bad++; }
console.log(`\n${process.platform} ${process.arch}, Node ${process.version}, V8 ${process.versions.v8}: ${bad ? `${bad} differ` : 'all identical'}`);
process.exit(bad ? 1 : 0);
