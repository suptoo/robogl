import { existsSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { EXPLAIN, type Diagnostic } from '../lang/diagnostics';
import { D, percent, show } from '../lang/units';
import { KINDS, type KindName } from '../model/kinds';
import { Project, stdParts, stdRobots, VERSION } from '../project';
import { tell, whyNow } from '../verify/why';
import { converge, receipt, stress, verify, type Receipt, type VerifyResult } from '../verify/verify';
import { toMjcf } from '../export/mjcf';
import { toUrdf } from '../export/urdf';
import { EXAMPLES } from '../stdlib.gen';

const tty = process.stdout.isTTY && !process.env.NO_COLOR;
const c = (n: number) => (s: string) => (tty ? `\x1b[${n}m${s}\x1b[0m` : s);
const red = c(31), green = c(32), yellow = c(33), blue = c(36), dim = c(2), bold = c(1);
process.stdout.on('error', (e: NodeJS.ErrnoException) => { if (e.code === 'EPIPE') process.exit(0); throw e; }); // `robogl parts | head`
const out = (s = '') => process.stdout.write(s + '\n');

function load(file: string): Project {
  if (!existsSync(file)) { out(red(`There is no file "${file}".`)); process.exit(2); }
  return new Project(readFileSync(file, 'utf8'), file, (p, from) => readFileSync(resolve(dirname(from ?? file), p), 'utf8'));
}
function print(d: Diagnostic, src: string) {
  const tag = d.severity === 'error' ? red('error') : d.severity === 'warning' ? yellow('warning') : blue('note');
  out(`${tag} ${bold(d.code)} ${d.message}`);
  const line = src.split('\n')[d.span.line - 1];
  out(dim(`   --> ${d.span.file ?? ''}:${d.span.line}:${d.span.col}`));
  if (line !== undefined) { const n = String(d.span.line).padStart(4); out(`${dim(n + ' |')} ${line}`); out(`${dim('     |')} ${' '.repeat(Math.max(0, d.span.col - 1))}${tag === red('error') ? red('^'.repeat(caret(d, line))) : yellow('^'.repeat(caret(d, line)))}`); }
  if (d.fix) out(`     ${green('=')} ${d.fix}`);
  out();
}
const caret = (d: Diagnostic, line: string) => Math.max(1, Math.min(d.span.end - d.span.start, line.length - d.span.col + 1));
function report(p: Project): boolean {
  for (const d of p.diagnostics) print(d, p.source);
  const e = p.diagnostics.filter((d) => d.severity === 'error').length, w = p.diagnostics.filter((d) => d.severity === 'warning').length;
  if (e) out(red(`${e} error${e > 1 ? 's' : ''}`) + (w ? `, ${w} warning${w > 1 ? 's' : ''}` : ''));
  return !e;
}
function sheet(p: Project) {
  for (const [name, r] of p.reports) {
    out(bold(name) + dim(`  ${r.parts} parts, ${show(r.mass, D.mass)}`));
    if (r.reach) out(`  reach          ${show(r.reach, D.length)}`);
    if (r.topSpeed) out(`  top speed      ${show(r.topSpeed, D.speed)}, climbs up to ${show(r.slope ?? 0, D.angle)}`);
    if (r.tipMargin !== undefined) out(`  tip-over       centre of mass stays ${show(r.tipMargin, D.length)} inside its base`);
    for (const j of r.joints) out(`  ${j.name.padEnd(14)} ${show(j.need, D[j.unit]).padStart(8)} of ${show(j.have, D[j.unit]).padEnd(8)} ${bar(j.share)} ${percent(j.share)}  ${dim(j.type)}`);
    for (const s of r.supplies) out(`  ${s.name.padEnd(14)} ${show(s.volts, D.voltage)}, draws ${show(s.hold, D.current)} holding, ${show(s.peak, D.current)} if everything stalls, rated ${show(s.max, D.current)}`);
    if (r.idleHours) out(`  battery life   about ${r.idleHours < 1 ? show(r.idleHours * 3600, D.time, 2) : `${r.idleHours.toFixed(1)}h`} at that draw`);
    out();
  }
}
const bar = (x: number) => { const n = Math.round(Math.min(1, x) * 20); const f = x > 1 ? red : x > 0.33 ? yellow : green; return f('█'.repeat(n)) + dim('░'.repeat(20 - n)); };
function show1(r: VerifyResult) {
  out(`${r.ok ? green('PASS') : red('FAIL')} ${bold(r.title)} ${dim(`(${show(r.time, D.time)} simulated)`)}`);
  for (const k of r.claims) out(`  ${k.ok ? green('✓') : red('✗')} ${k.text}${k.margin ? dim(k.ok ? `   ${k.margin} to spare` : `   missed by ${k.margin}`) : ''}${!k.ok && k.at !== undefined ? dim(` at ${show(k.at, D.time)}`) : ''}${k.note ? dim(` (${k.note})`) : ''}`);
  if (r.error) { out(`  ${red('✗')} ${r.error.message} ${dim(`at ${show(r.error.at, D.time)}${r.error.span ? `, line ${r.error.span.line}` : ''}`)}`); if (r.error.fix) out(`    ${green('=')} ${r.error.fix}`); }
  if (r.solver > 0.02) out(`  ${yellow('!')} Some contacts were only solved to within ${show(r.solver, D.speed)}. Very heavy things on very light ones do this. A smaller "step" in the scene helps.`);
  for (const l of r.log.filter((x) => x.kind === 'say' || x.kind === 'warn').slice(0, 12)) out(`  ${l.kind === 'warn' ? yellow('!') : dim('>')} ${dim(show(l.t, D.time))} ${l.text}`);
}
const flag = (a: string[], n: string) => { const i = a.indexOf(n); return i >= 0 ? a.splice(i, 2)[1] : undefined; };

const HELP = `RoboGL ${VERSION}

  robogl new NAME [example]   start a program from an example
  robogl check FILE           check units, wiring, strength and balance without simulating
  robogl verify FILE          run every verify and stress block
        --receipt OUT.json    also write a receipt that others can replay
        --no-stress           skip stress blocks
        --converge            run again with 2 and 4 times finer physics, to see whether the time step decides anything
        --junit OUT.xml       also write results for a CI server
  robogl why FILE             find what made a check fail, by experiment (in Bangla; --en for English)
  robogl replay FILE OUT.json run again and compare every bit with a receipt
  robogl export FILE NAME     print URDF (for ROS) of a robot, or MJCF (for MuJoCo) with --mjcf of a scene
  robogl parts [NAME]         the parts shelf, or the settings of one part
  robogl explain CODE         what an error code means
  robogl --version`;

export function main(argv: string[]): number {
  const [cmd, ...a] = argv;
  switch (cmd) {
    case 'check': { const p = load(a[0]); const ok = report(p); if (ok) { sheet(p); const so = [...p.simOnly.keys()]; out(green('This program is sound.') + (so.length ? yellow(` But ${so.join(', ')} would only work in simulation.`) : '')); } return ok ? 0 : 1; }
    case 'verify': {
      const rc = flag(a, '--receipt'), ju = flag(a, '--junit'), skip = a.includes('--no-stress'), conv = a.includes('--converge'), p = load(a.filter((x) => !x.startsWith('--'))[0]);
      if (!report(p)) return 1;
      if (!p.verifies.length) { out(yellow('This program has no verify block, so there is nothing to test.')); return 1; }
      const rs = p.verifies.map((v) => { const r = verify(p, v); show1(r); out(); return r; });
      let ok = rs.every((r) => r.ok); const cases = rs.map((r) => ({ name: r.title, ok: r.ok, why: r.error?.message ?? r.claims.find((k) => !k.ok)?.text }));
      if (conv) for (const v of p.verifies) {
        const k = converge(p, v), tight = k.claims.filter((q) => q.tight); ok &&= k.same; cases.push({ name: `time step: ${v.title}`, ok: k.same, why: 'the verdict changes with the time step' });
        out(`${bold(`TIME STEP ${v.title}`)}`); out(`  ${k.same ? green('PASS') : red('FAIL')} ${k.same ? 'the verdict is the same with 2 and 4 times finer physics' : `the verdict changes: ${k.verdicts.map((x) => (x ? 'pass' : 'fail')).join(', ')}`}`);
        for (const q of k.claims) if (q.shown || q.tight) out(`  ${q.tight ? yellow('!') : dim('·')} ${q.text}${q.shown ? dim(`   ${q.shown}`) : ''}`); if (tight.length) out(`  ${yellow('Do not trust a claim marked with "!" without a smaller "step" in the scene.')}`); out();
      }
      if (!skip) for (const s of p.stresses) {
        out(bold(`STRESS ${s.title}`)); const g = stress(p, s); let x = g.next();
        while (!x.done) { process.stdout.write(x.value.ok ? green('•') : red('×')); x = g.next(); }
        const r = x.value; out(); out(`  ${r.ok ? green('PASS') : red('FAIL')} ${r.passed} of ${r.runs.length} runs passed ${dim(`(${percent(r.require)} required)`)}`);
        if (r.worst) out(dim(`  closest call: run ${r.worst.run}, ${r.worst.text}: ${r.worst.margin}`));
        if (r.blame) out(`  ${yellow(r.blame.text)}`);
        for (const [i, q] of r.runs.entries()) if (!q.ok) { out(`  ${red('×')} run ${i + 1}: ${q.failed} ${dim(Object.entries(q.shown).map(([k, v]) => `${k}=${v}`).join(' '))}`); if (r.runs.filter((z, j) => j < i && !z.ok).length > 4) break; }
        out(); ok &&= r.ok; cases.push({ name: `stress: ${s.title}`, ok: r.ok, why: `${r.passed}/${r.runs.length}` });
      }
      if (rc) { writeFileSync(rc, JSON.stringify(receipt(p, rs), null, 2) + '\n'); out(dim(`Receipt written to ${rc}`)); }
      if (ju) { const e = (t: string) => t.replace(/[&<>"]/g, (q) => `&#${q.charCodeAt(0)};`); writeFileSync(ju, `<testsuite name="robogl" tests="${cases.length}" failures="${cases.filter((q) => !q.ok).length}">\n${cases.map((q) => `  <testcase name="${e(q.name)}">${q.ok ? '' : `<failure message="${e(q.why ?? '')}"/>`}</testcase>`).join('\n')}\n</testsuite>\n`); }
      return ok ? 0 : 1;
    }
    case 'why': {
      const en = a.includes('--en'), p = load(a.filter((x) => !x.startsWith('--'))[0]); if (!report(p)) return 1; let any = false;
      for (const v of p.verifies) {
        const x = whyNow(p, v); if (!x) { out(`${green('PASS')} ${bold(v.title)}`); continue; } any = true; const t = tell(x, en ? 'en' : 'bn');
        out(`${red('FAIL')} ${bold(v.title)}`); out(`  ${bold(en ? 'What:' : 'কী হয়েছে:')} ${t.what}`); out(`  ${bold(en ? 'Cause:' : 'কারণ:')} ${yellow(t.cause)}`); if (t.fix) out(`  ${bold(en ? 'Fix:' : 'সমাধান:')} ${green(t.fix)}`); out(dim(`  ${t.proof}`)); if (t.others.length) out(dim(`  ${en ? 'Would also work:' : 'এগুলোতেও কাজ হয়:'} ${t.others.join('; ')}`)); out();
      }
      return any ? 1 : 0;
    }
    case 'replay': {
      const p = load(a[0]), r = JSON.parse(readFileSync(a[1], 'utf8')) as Receipt; if (!report(p)) return 1;
      const now = receipt(p, r.runs.map((x) => { const v = p.verifies.find((y) => y.title === x.verify); if (!v) { out(red(`This program has no verify block called "${x.verify}".`)); process.exit(1); } return verify(p, v, x.seed); }));
      if (now.source !== r.source) out(yellow('The program differs from the one the receipt was made with.'));
      if (now.robogl !== r.robogl) out(yellow(`The receipt was made with RoboGL ${r.robogl}, and this is ${now.robogl}.`));
      let ok = true; r.runs.forEach((x, i) => { const same = x.trace === now.runs[i].trace; ok &&= same; out(`${same ? green('IDENTICAL') : red('DIFFERENT')} ${x.verify} ${dim(now.runs[i].trace.slice(0, 16))}`); });
      return ok ? 0 : 1;
    }
    case 'export': {
      const mj = a.includes('--mjcf'), [file, name] = a.filter((x) => !x.startsWith('--')), p = load(file); if (!p.ok) { report(p); return 1; }
      if (mj) { const s = p.scene(name); if (!s) { out(red('There is no such scene.')); return 1; } process.stdout.write(toMjcf(s)); return 0; }
      const n = name ?? [...p.own].find((x) => x.startsWith('robot:'))?.slice(6) ?? p.scene()?.robots[0]?.model.type, m = n && p.robotModel(n); if (!m) { out(red(`There is no robot called "${n}".`)); return 1; }
      process.stdout.write(toUrdf(m)); return 0;
    }
    case 'parts': {
      const std = stdParts(), n = a[0];
      if (!n) { out(bold('Kinds')); for (const [k, v] of Object.entries(KINDS)) out(`  ${k.padEnd(12)} ${dim(v.doc)}`); out(); out(bold('Parts')); for (const d of std.values()) out(`  ${d.name.padEnd(12)} ${d.base.padEnd(12)} ${dim(d.doc ?? '')}`); out(); out(bold('Robots')); for (const d of stdRobots().values()) out(`  ${d.name.padEnd(12)} ${dim(d.doc ?? '')}`); return 0; }
      const d = std.get(n); const k = (d?.base ?? n) as KindName; if (!KINDS[k]) { out(red(`There is no part called "${n}".`)); return 1; }
      out(`${bold(n)}${d ? dim(`: ${d.base}`) : ''}  ${d?.doc ?? KINDS[k].doc}`); for (const [q, s] of Object.entries(KINDS[k].props)) { const set = d?.props.find((x) => x.name === q); out(`  ${q.padEnd(15)} ${dim((set ? stdText(set) : s.def ?? (s.required ? 'needed' : '-')).padEnd(24))} ${s.doc}`); } return 0;
    }
    case 'explain': { const e = EXPLAIN[(a[0] ?? '').toUpperCase()]; if (!e) { out(`Known codes: ${Object.keys(EXPLAIN).join(', ')}`); return 1; } out(bold(`${a[0].toUpperCase()}  ${e.title}`)); out(); out(e.body); return 0; }
    case 'new': { const n = (a[0] ?? 'robot').replace(/\.rgl$/, '') + '.rgl', ex = Object.keys(EXAMPLES).find((k) => k.includes(a[1] ?? 'hello')); if (!ex) { out(`Examples: ${Object.keys(EXAMPLES).join(', ')}`); return 1; } if (existsSync(n)) { out(red(`${n} already exists.`)); return 1; } writeFileSync(n, EXAMPLES[ex]); out(`Wrote ${n}. Next: robogl check ${n}`); return 0; }
    case '--version': case '-v': out(VERSION); return 0;
    default: out(HELP); return cmd && cmd !== 'help' && cmd !== '--help' ? 1 : 0;
  }
}
import { PARTS } from '../stdlib.gen';
const stdText = (p: { value: { span: { start: number; end: number } } }) => PARTS.slice(p.value.span.start, p.value.span.end);
process.exitCode = main(process.argv.slice(2));
