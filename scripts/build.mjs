// Builds the library, the command line tool and the Studio (one self-contained HTML file).
import * as esbuild from 'esbuild';
import { execFileSync } from 'node:child_process';
import { chmodSync, existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
const root = join(dirname(fileURLToPath(import.meta.url)), '..'); process.chdir(root);
execFileSync(process.execPath, ['scripts/gen-stdlib.mjs']);
const base = { bundle: true, format: 'esm', target: 'es2022', logLevel: 'warning', legalComments: 'none' };
await esbuild.build({ ...base, entryPoints: ['src/index.ts'], outfile: 'dist/index.js', platform: 'neutral' });
await esbuild.build({ ...base, entryPoints: ['src/cli/main.ts'], outfile: 'dist/cli.js', platform: 'node', banner: { js: '#!/usr/bin/env node' } });
chmodSync('dist/cli.js', 0o755);
if (existsSync('node_modules/typescript')) execFileSync(process.execPath, ['node_modules/typescript/bin/tsc', '--emitDeclarationOnly'], { stdio: 'inherit' });

async function studio() {
  const w = await esbuild.build({ ...base, entryPoints: ['src/studio/worker.ts'], write: false, minify: true, format: 'iife' });
  const r = await esbuild.build({ ...base, entryPoints: ['src/studio/main.ts'], write: false, minify: true, format: 'iife', define: { __WORKER__: JSON.stringify(w.outputFiles[0].text) } });
  const js = r.outputFiles[0].text.replace(/<\/script/g, '<\\/script');
  const html = readFileSync('src/studio/index.html', 'utf8').replace('<!--CSS-->', () => `<style>${readFileSync('src/studio/style.css', 'utf8')}</style>`).replace('<!--JS-->', () => `<script>${js}</script>`);
  mkdirSync('dist/studio', { recursive: true }); writeFileSync('dist/studio/index.html', html); return html;
}
if (!process.argv.includes('--no-studio') && existsSync('src/studio/main.ts')) {
  await studio();
  if (process.argv.includes('--serve')) createServer(async (q, s) => { try { s.setHeader('content-type', 'text/html; charset=utf-8'); s.end(await studio()); } catch (e) { s.end(`<pre>${e}</pre>`); } }).listen(5173, () => console.log('RoboGL Studio: http://localhost:5173'));
}
