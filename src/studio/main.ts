import type { Expr, Stmt } from '../lang/ast';
import { EXPLAIN, RoboError } from '../lang/diagnostics';
import { evaluate } from '../lang/eval';
import { D, percent, show, type Dim } from '../lang/units';
import { toMjcf } from '../export/mjcf';
import { toUrdf } from '../export/urdf';
import type { El } from '../model/build';
import { KINDS, type KindName } from '../model/kinds';
import { Project, stdRobots } from '../project';
import type { Interp, Task } from '../runtime/interp';
import type { RobotRt, Sim } from '../runtime/sim';
import { EXAMPLES } from '../stdlib.gen';
import { Check, receipt, stress, type StressResult, type StressRun, type VerifyResult } from '../verify/verify';
import { tell, why, type Explanation } from '../verify/why';
import { Editor } from './editor';
import { fromLibrary, insertPart, removePart, setProp, swapPart, type Target } from './edits';
import { Viewport, type Pick } from './viewport';

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
type Kid = Node | string | null | undefined | false;
function h(tag: string, props: Record<string, any> = {}, ...kids: Kid[]): HTMLElement {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(props)) if (k.startsWith('on')) e.addEventListener(k.slice(2), v); else if (k === 'class') e.className = v; else if (k in e && k !== 'list' && k !== 'style') (e as any)[k] = v; else e.setAttribute(k, v);
  for (const k of kids) if (k) e.append(k); return e;
}
const icon = (d: string) => { const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg'); s.setAttribute('viewBox', '0 0 24 24'); s.setAttribute('aria-hidden', 'true'); const p = document.createElementNS(s.namespaceURI!, 'path') as SVGPathElement; p.setAttribute('d', d); s.append(p); return s; };
const ICON = { play: 'M7 4l13 8-13 8z', pause: 'M6 4h4v16H6zM14 4h4v16h-4z', again: 'M12 5V1L6 6l6 5V7a5 5 0 1 1-5 5H5a7 7 0 1 0 7-7z', yes: 'M4 12l5 6L20 6', no: 'M5 5l14 14M19 5L5 19', wait: 'M5 12h14' };
const store = { get: (k: string) => { try { return localStorage.getItem(k); } catch { return null; } }, set: (k: string, v: string) => { try { localStorage.setItem(k, v); } catch { /* private mode */ } } };

/** The bundled code of worker.ts, put in by the build script. */
declare const __WORKER__: string;
// ---- state ------------------------------------------------------------------
const FILE = 'program.rgl', NAMES: Record<string, string> = { '01_hello_arm': 'Hello arm', '02_pick_and_place': 'Pick and place', '03_patrol': 'Patrol', '04_avoid': 'Avoid walls', '05_balance': 'Balance', '06_walker': 'Walker', '07_fetch': 'Fetch a can', '08_my_robot': 'My own arm', '09_limits': 'Find the limit' };
let project: Project, good: Project, sim: Sim | null = null, interp: Interp | null = null, tasks: { name: string; task: Task }[] = [], playing = true, speed = 1, picked: Target | null = null, pickedObject: string | null = null;
let check: Check | null = null, queue: Check[] = [], results: VerifyResult[] = [], stressing: { gen: Generator<StressRun, StressResult, void>; runs: StressRun[]; title: string; total: number } | null = null, stressed: StressResult[] = [], openRun: StressRun | null = null;
let finder: { worker?: Worker; title: string; progress: number } | null = null, found: { title: string; x?: Explanation } | null = null;
let view: Viewport | null = null, editor: Editor, tab = 'control';
const simulable = (p: Project) => !p.diagnostics.some((d) => d.severity === 'error' && !d.code.startsWith('B')) && !!p.scene();

let toastTimer = 0; function toast(t: string) { const e = $('toast'); e.textContent = t; e.classList.add('on'); clearTimeout(toastTimer); toastTimer = window.setTimeout(() => e.classList.remove('on'), 2600); }
function banner(t: string | null, kind = '') { const b = $('banner'); b.hidden = !t; b.className = kind; b.textContent = t ?? ''; }

function compile(source: string, opt: { frame?: boolean } = {}) {
  project = new Project(source, FILE); editor?.problems(project.diagnostics, FILE);
  store.set('robogl.program', source); (window as any).claude?.hot?.snapshot?.(() => ({ program: source }));
  results = []; stressed = []; check = null; queue = []; stressing = null; openRun = null; forget();
  const e = project.diagnostics.filter((d) => d.severity === 'error');
  if (simulable(project)) { good = project; restart(opt.frame); } else banner(`Line ${e[0]?.span.line ?? 1}: ${e[0]?.message ?? 'Add a scene to see something.'}`, 'bad');
  if (simulable(project)) banner(e.length ? `${e[0].message} You can still watch what happens.` : null, 'bad');
  if (picked && !project.scene()?.robots.find((r) => r.name === picked!.robot)?.model.els.has(picked.el)) picked = null;
  drawSide(); drawTabs();
}
function restart(frame = false) {
  if (!good) return; check = null; queue = []; tasks = []; editor?.mark([]);
  try { ({ sim, interp } = good.simulate()); } catch (x) { banner((x as Error).message, 'bad'); return; }
  charts.clear(); view?.load(sim, frame); marked = '';
}
function runBehavior(name: string, args: Expr[] = [], named: { name: string; value: Expr }[] = []) {
  if (check) { restart(); drawSide(); } if (!sim || !interp) return; const env = interp.env([]);
  for (const r of sim.robots.values()) if (r.wheels.length) { sim.steer(r, 0, 0); }
  tasks = [{ name, task: interp.run(name, args.map((a) => evaluate(a, env)), Object.fromEntries(named.map((n) => [n.name, evaluate(n.value, env)]))) }]; play(true); banner(null);
}
function play(on: boolean) { playing = on; const b = $('play'); b.replaceChildren(icon(on ? ICON.pause : ICON.play)); b.setAttribute('aria-label', on ? 'Pause' : 'Play'); }

function forget() { finder?.worker?.terminate(); finder = null; found = null; }
/** Finds out, by experiment, which number or part made a check fail. */
function findWhy(title: string) {
  forget(); const me = finder = { title, progress: 0 } as NonNullable<typeof finder>;
  const progress = (x: number) => { me.progress = x; const b = document.getElementById('whybar'); if (b) b.style.width = `${Math.round(x * 100)}%`; };
  const done = (x?: Explanation) => { if (finder !== me) return; me.worker?.terminate(); finder = null; found = { title, x }; drawSide(); };
  // Some pages may not start workers. Then the search runs here, one experiment between two frames.
  const here = () => { const p = project, v = p.verifies.find((x) => x.title === title); if (!v) return done(); const g = why(p, v), go = () => { if (finder !== me) return; const x = g.next(); if (x.done) done(x.value); else { progress(x.value); setTimeout(go, 4); } }; go(); };
  drawSide();
  try {
    const url = URL.createObjectURL(new Blob([__WORKER__], { type: 'text/javascript' })), w = me.worker = new Worker(url); let alive = false;
    w.onmessage = (m) => { alive = true; if (finder !== me) return; if (m.data.done) { URL.revokeObjectURL(url); done(m.data.found); } else progress(m.data.progress); };
    w.onerror = (e) => { e.preventDefault(); w.terminate(); me.worker = undefined; if (finder !== me) return; if (alive) { forget(); toast('The search stopped with an error.'); drawSide(); } else here(); };
    w.postMessage({ source: project.source, file: FILE, title });
  } catch { me.worker = undefined; here(); }
}
function whyCard(title: string): HTMLElement {
  if (finder?.title === title) return h('div', { class: 'why-card' }, h('p', {}, 'কারণ খোঁজা হচ্ছে। একেকটা সংখ্যা বদলে রোবটকে আবার চালিয়ে দেখা হচ্ছে।'), h('div', { class: 'gauge' }, h('i', { id: 'whybar', style: `width:${Math.round(finder.progress * 100)}%` })));
  if (found?.title !== title) return h('button', { class: 'go', onclick: () => findWhy(title) }, 'কেন হলো? (Why?)');
  if (!found.x) return h('p', { class: 'soft' }, 'আবার চালালে আর ব্যর্থ হচ্ছে না।'); const x = found.x, t = tell(x, 'bn'), c = x.causes[0];
  return h('div', { class: 'why-card', lang: 'bn' }, h('p', {}, h('b', {}, 'কী হয়েছে: '), t.what), h('p', {}, h('b', {}, 'কারণ: '), t.cause), t.fix && h('p', {}, h('b', {}, 'সমাধান: '), t.fix), h('small', { class: 'soft' }, t.proof), c && h('div', { class: 'runs' }, h('button', { class: 'go', onclick: () => { rewrite(c.source, 'কোডে বসানো হয়েছে'); setTab('checks'); $('verify').click(); } }, 'সমাধান বসান'), h('button', { onclick: () => { setTab('code'); editor.goto(c.suspect.start, c.suspect.end, true); } }, 'লাইনটা দেখুন')), t.others.length ? h('small', { class: 'soft' }, `এগুলোতেও কাজ হয়: ${t.others.join('; ')}`) : null);
}

// ---- the loop ------------------------------------------------------------------
let last = 0, debt = 0, frames = 0, marked = '';
function tick(): boolean { // one control tick of whatever is running; false when there is nothing to do
  if (check) {
    if (!check.done) { check.step(); return true; }
    results.push(check.result()); const r = results[results.length - 1]; banner(r.ok ? `Passed: ${r.title}` : `Failed: ${r.title}`, r.ok ? 'good' : 'bad'); check = null; drawSide(); drawTabs(); next(); return !!check;
  }
  if (!sim) return false;
  for (const t of [...tasks]) { try { if (t.task.next().done) { tasks.splice(tasks.indexOf(t), 1); } } catch (x) { if (!(x instanceof RoboError)) throw x; tasks = []; sim.say('fail', x.message); banner(x.message + (x.fix ? ` ${x.fix}` : ''), 'bad'); for (const r of sim.robots.values()) if (r.wheels.length) sim.steer(r, 0, 0); } }
  sim.tick(); return true;
}
function next() { if (queue.length) { check = queue.shift()!; sim = check.sim; interp = check.interp; view?.load(sim, false); drawSide(); } }
function loop(now: number) {
  requestAnimationFrame(loop); const dt = Math.min(0.1, (now - last) / 1000); last = now;
  if (stressing) { const end = performance.now() + 24; do { const x = stressing.gen.next(); if (x.done) { stressed.push(x.value); banner(`${x.value.passed} of ${x.value.runs.length} runs passed`, x.value.ok ? 'good' : 'bad'); stressing = null; drawSide(); break; } stressing.runs.push(x.value); drawDots(); } while (performance.now() < end); }
  else if (playing && sim) { debt = Math.min(debt + dt * (check ? Math.max(speed, 1) * 2 : speed), 0.25); const end = performance.now() + 11; while (sim && debt >= sim.tickDt && performance.now() < end) { debt -= sim.tickDt; if (!tick()) break; } if (performance.now() >= end) debt = 0; }
  if (sim) { view?.draw(sim); $('clock').textContent = `${sim.time.toFixed(1)} s`; if (frames++ % 3 === 0) { live(); markLines(); } }
  view?.render();
}
function markLines() { if (!interp) return; const s = [...interp.current].filter((x: Stmt) => x.span.file === FILE && !['while', 'repeat', 'every', 'if', 'for', 'together'].includes(x.k)).map((x) => ({ from: x.span.start, to: x.span.end })), k = s.map((x) => x.from).join(); if (k !== marked && editor.text === good.source) { marked = k; editor.mark(s); } }

// ---- control panel ---------------------------------------------------------------
let updaters: (() => void)[] = []; const charts = new Map<HTMLCanvasElement, number[][]>(), INKS = ['#17896f', '#c98a00', '#3a76d0', '#c0342b'];
const live = () => { for (const u of updaters) u(); };
function dimText(v: number, d: Dim | undefined, pct: boolean) { return pct ? percent(v) : show(v, d ?? D.none); }
function slider(label: string, lo: number, hi: number, get: () => number, set: (v: number) => void, d: Dim) {
  const out = h('output') as HTMLOutputElement, inp = h('input', { type: 'range', min: lo, max: hi, step: (hi - lo) / 400, 'aria-label': label }) as HTMLInputElement; let held = 0;
  inp.addEventListener('input', () => { held = performance.now(); if (check) { restart(); drawSide(); return; } tasks = []; set(Number(inp.value)); });
  updaters.push(() => { const v = get(); if (performance.now() - held > 400) inp.value = String(v); inp.style.setProperty('--p', `${((Number(inp.value) - lo) / (hi - lo)) * 100}%`); out.textContent = show(v, d, 2); }); return h('div', { class: 'dial' }, h('span', {}, label), out, inp);
}
function drawControl(root: HTMLElement) {
  updaters = []; charts.clear(); const p = good; if (!p || !sim) { root.replaceChildren(h('p', { class: 'soft' }, 'Fix the program to get its controls back.')); return; }
  const kids: Kid[] = [], decl = p.panels[0], ev = (e: Expr) => (interp ? evaluate(e, interp.env([])) : 0), runs = h('div', { class: 'runs' }), scene = p.scene()!;
  const jointSlider = (label: string, robot: string, el: El, range?: { lo: number; hi: number }) => { const g = el.kind === 'Gripper', m = el.kind === 'Motor', sp = el.props.speed.v as number, r = range ?? (g ? { lo: 0, hi: el.props.opening.v as number } : m ? { lo: -sp, hi: sp } : (el.props.range.v as { lo: number; hi: number })), R = () => sim!.robots.get(robot)!, E = () => R().el(el.name); return slider(label, r.lo, r.hi, () => { const rt = R(), e = E(); if (g) return rt.art.q[rt.art.dof[e.fingers![0]]] * 2; const k = rt.dof(e); return m ? rt.art.v[k] : rt.art.drives[k].target; }, (v) => (g ? sim!.setWidth(R(), E(), v) : m ? sim!.setSpin(R(), E(), v) : sim!.setAngle(R(), E(), v)), g || el.kind === 'Slider' ? D.length : m ? D.spin : D.angle); };
  const stick = (label: string, robot: string) => {
    const nub = h('i'), pad = h('div', { class: 'stick', role: 'application', 'aria-label': `${label}: drag to drive` }, nub); let on = false, x = 0, y = 0;
    const put = () => { nub.style.transform = `translate(${x * 46}px,${-y * 46}px)`; const rt: RobotRt | undefined = sim?.robots.get(robot); if (rt && !check) { const top = Math.min(...rt.wheels.map((w) => (w.motor.props.speed.v as number) * w.radius)) * 0.8; sim!.steer(rt, y * top, -x * Math.min(3, (2 * top) / rt.track)); } };
    const move = (e: PointerEvent) => { if (!on) return; const b = pad.getBoundingClientRect(); x = ((e.clientX - b.left) / b.width) * 2 - 1; y = 1 - ((e.clientY - b.top) / b.height) * 2; const n = Math.hypot(x, y); if (n > 1) { x /= n; y /= n; } put(); };
    pad.addEventListener('pointerdown', (e) => { if (check) restart(); tasks = []; play(true); on = true; pad.setPointerCapture(e.pointerId); move(e); }); pad.addEventListener('pointermove', move); for (const k of ['pointerup', 'pointercancel']) pad.addEventListener(k, () => { on = false; x = y = 0; put(); }); return h('div', {}, h('span', {}, label), pad);
  };
  const chart = (label: string, shows: Expr[]) => { const c = h('canvas') as HTMLCanvasElement, dims = shows.map((e) => p.dimOf(e)), text = shows.map((e) => p.source.slice(e.span.start, e.span.end)), now = shows.map((_, i) => h('span', { style: `--k:${INKS[i % 4]}` })); charts.set(c, shows.map(() => [])); updaters.push(() => { const s = charts.get(c) ?? shows.map(() => []); charts.set(c, s); shows.forEach((e, i) => { let v = 0; try { v = ev(e) as number; } catch { /* not measured yet */ } if (playing) { s[i].push(v); if (s[i].length > 240) s[i].shift(); } now[i].textContent = `${shows.length > 1 ? text[i].split('.').slice(-2).join('.') + ' ' : ''}${dimText(v, dims[i], /load|battery/.test(text[i]))}`; }); plot(c, s); }); return h('div', { class: 'chart' }, h('span', {}, label), c, h('div', { class: 'keys' }, ...now)); };

  if (decl) for (const i of decl.items) {
    if (i.k === 'title') kids.push(h('h2', {}, i.label));
    else if (i.k === 'button') { runs.append(h('button', { class: runs.childElementCount ? '' : 'go', onclick: () => runBehavior(i.run, i.args, i.named) }, i.label)); if (!runs.parentNode) kids.push(runs); }
    else if (i.k === 'slider') { const t = i.target as Extract<Expr, { k: 'field' }>, o = t.obj as Extract<Expr, { k: 'field' }>, rn = (o.obj as { name: string }).name, el = scene.robots.find((r) => r.name === rn)?.model.els.get(o.name); if (el) kids.push(jointSlider(i.label, rn, el, i.range ? (ev(i.range) as { lo: number; hi: number }) : undefined)); }
    else if (i.k === 'joystick') kids.push(stick(i.label, (i.target as { name: string }).name));
    else if (i.k === 'chart') kids.push(chart(i.label, i.shows));
    else if (i.k === 'lamp') { const l = h('div', { class: 'lamp' }, h('i'), i.label); updaters.push(() => l.classList.toggle('on', !!ev(i.shows[0]))); kids.push(l); }
    else { const out = h('output'), bar = h('i'), r = i.range ? (ev(i.range) as { lo: number; hi: number }) : { lo: 0, hi: 1 }, d = p.dimOf(i.shows[0]); updaters.push(() => { const v = ev(i.shows[0]) as number; out.textContent = dimText(v, d, i.k === 'gauge' && !!d && d.every((q) => q === 0)); bar.style.width = `${Math.max(0, Math.min(100, ((v - r.lo) / (r.hi - r.lo)) * 100))}%`; }); kids.push(h('div', { class: 'dial' }, h('span', {}, i.label), out, i.k === 'gauge' && h('div', { class: 'gauge' }, bar))); }
  } else {
    kids.push(h('h2', {}, 'Controls'));
    for (const b of p.behaviors.values()) if (b.params.every((q) => q.def)) runs.append(h('button', { class: runs.childElementCount ? '' : 'go', onclick: () => runBehavior(b.name) }, b.name.replace(/_/g, ' '))); if (runs.childElementCount) kids.push(runs);
    for (const r of scene.robots) { if (r.model.order.some((e) => e.kind === 'Wheel')) kids.push(stick(r.name, r.name)); for (const e of r.model.order) if (['Servo', 'Slider', 'Gripper'].includes(e.kind)) kids.push(jointSlider(`${r.name}.${e.name}`, r.name, e)); }
    kids.push(h('p', { class: 'soft' }, 'Write a panel { ... } block to design your own controls.'));
  }
  const log = h('ul', { class: 'log' }), lh = h('h3', { hidden: true }, 'Messages'); let n = -1; updaters.push(() => { const L = sim?.log ?? []; if (L.length === n) return; n = L.length; lh.hidden = !n; log.replaceChildren(...L.slice(-8).reverse().map((x) => h('li', { class: x.kind === 'fail' ? 'bad' : x.kind === 'warn' ? 'warn' : '' }, `${x.t.toFixed(1)}s  ${x.text}`))); });
  root.replaceChildren(...(kids.filter(Boolean) as Node[]), lh, log); live();
}
function plot(c: HTMLCanvasElement, s: number[][]) {
  const w = c.clientWidth, H = 96, r = Math.min(devicePixelRatio, 2); if (!w) return; if (c.width !== w * r) { c.width = w * r; c.height = H * r; } const x = c.getContext('2d')!, st = getComputedStyle(c); x.setTransform(r, 0, 0, r, 0, 0); x.clearRect(0, 0, w, H);
  const all = s.flat(); if (!all.length) return; let lo = Math.min(0, ...all), hi = Math.max(0, ...all); if (hi - lo < 1e-6) hi = lo + 1; const pad = (hi - lo) * 0.08; hi += pad; lo -= lo < 0 ? pad : 0; const Y = (v: number) => H - 2 - ((v - lo) / (hi - lo)) * (H - 6);
  x.strokeStyle = st.getPropertyValue('--line'); x.lineWidth = 1; x.beginPath(); x.moveTo(0, Math.round(Y(0)) + 0.5); x.lineTo(w, Math.round(Y(0)) + 0.5); x.stroke(); x.lineWidth = 2; x.lineJoin = 'round';
  s.forEach((d, i) => { x.strokeStyle = INKS[i % 4]; x.beginPath(); d.forEach((v, k) => x[k ? 'lineTo' : 'moveTo']((k / 239) * w, Y(v))); x.stroke(); });
}

// ---- checks -------------------------------------------------------------------------
function drawChecks(root: HTMLElement) {
  const p = project, kids: Kid[] = [], ds = p.diagnostics;
  if (check || results.length || queue.length) {
    kids.push(h('h2', {}, 'Claims')); const all = [...results.map((r) => ({ t: r.title, r })), ...(check ? [{ t: check.v.title, c: check }] : []), ...queue.map((c) => ({ t: c.v.title, c }))] as { t: string; r?: VerifyResult; c?: Check }[];
    for (const a of all) { kids.push(h('h3', {}, a.t)); if (a.r) { for (const c of a.r.claims) kids.push(h('div', { class: `claim ${c.ok ? 'ok' : 'no'}` }, icon2(c.ok), h('code', {}, c.text), h('small', {}, [c.margin && (c.ok ? `${c.margin} to spare` : `missed by ${c.margin}`), c.note, !c.ok && c.at !== undefined && `at ${show(c.at, D.time)}`].filter(Boolean).join(', ') || (c.ok ? 'held' : 'did not hold')))); if (a.r.error) kids.push(h('div', { class: 'claim no' }, icon2(false), h('span', {}, `${a.r.error.message} (at ${show(a.r.error.at, D.time)})`), h('small', {}, a.r.error.fix ?? ''))); if (!a.r.ok) kids.push(whyCard(a.t)); } else for (const c of a.c!.v.claims) kids.push(h('div', { class: 'claim' }, icon(ICON.wait), h('code', {}, c.text), h('small', {}, a.c === check ? 'watching' : 'waiting'))); }
  }
  if (stressing || stressed.length) {
    const s = stressing ?? stressed[stressed.length - 1]; kids.push(h('h2', {}, 'Stress test'), h('p', {}, s.title), h('div', { class: 'dots', id: 'dots' }));
    if (!stressing) { const r = s as StressResult; kids.push(h('p', {}, h('b', {}, `${r.passed} of ${r.runs.length} runs passed`), `. ${percent(r.require)} required.`)); if (r.blame) kids.push(h('p', {}, r.blame.text)); if (r.worst) kids.push(h('p', { class: 'soft' }, `Closest call: run ${r.worst.run}, ${r.worst.text}, ${r.worst.margin}.`)); }
    kids.push(h('div', { id: 'runinfo' }));
  }
  kids.push(h('h2', {}, ds.length ? `${ds.length} thing${ds.length > 1 ? 's' : ''} to look at` : 'No problems found'));
  if (!ds.length) kids.push(h('p', { class: 'soft' }, 'Units fit, the wiring works and every joint is strong enough.'));
  for (const d of ds) { const why = h('p', { class: 'soft', hidden: true }, EXPLAIN[d.code]?.body ?? ''); kids.push(h('button', { class: `issue ${d.severity}`, onclick: () => { if (d.span.file === FILE) { setTab('code'); editor.goto(d.span.start, d.span.end, true); } } }, h('b', {}, `${d.severity === 'error' ? 'Error' : 'Warning'} ${d.code}, line ${d.span.line}. `), d.message, d.fix && h('em', {}, d.fix)), h('button', { class: 'why', onclick: () => (why.hidden = !why.hidden) }, 'Why does this matter?'), why); }
  for (const [name, r] of p.reports) {
    kids.push(h('h2', {}, `Will ${name} hold up?`)); const f: [string, string][] = [['Mass', show(r.mass, D.mass)]]; if (r.reach) f.push(['Reach', show(r.reach, D.length)]); if (r.topSpeed) f.push(['Top speed', show(r.topSpeed, D.speed)], ['Climbs', `up to ${show(r.slope ?? 0, D.angle)}`]); if (r.tipMargin !== undefined) f.push(['Tip-over margin', show(r.tipMargin, D.length)]);
    for (const s of r.supplies) f.push([s.name, `${show(s.volts, D.voltage)}, draws ${show(s.hold, D.current, 2)} of ${show(s.max, D.current, 2)}`]); if (r.idleHours) f.push(['Battery life', r.idleHours < 1 ? `${Math.round(r.idleHours * 60)} min` : `${r.idleHours.toFixed(1)} h`]); kids.push(h('dl', { class: 'facts' }, ...f.flatMap(([a, b]) => [h('dt', {}, a), h('dd', {}, b)])));
    if (r.joints.length) kids.push(h('p', { class: 'soft' }, 'Effort of each joint in its worst pose. The mark is the limit for long work.'), ...r.joints.map((j) => { const i = h('i'); i.style.width = `${Math.min(100, j.share * 100)}%`; return h('div', { class: `bar ${j.share > 1 ? 'over' : j.share > 0.33 ? 'mid' : ''}`, title: `${show(j.need, D[j.unit])} of ${show(j.have, D[j.unit])}` }, h('span', {}, j.name), h('u', {}, i), h('span', {}, percent(j.share))); }));
  }
  root.replaceChildren(...(kids.filter(Boolean) as Node[])); drawDots();
}
const icon2 = (ok: boolean) => icon(ok ? ICON.yes : ICON.no);
function drawDots() {
  const d = document.getElementById('dots'); if (!d) return; const s = stressing ?? stressed[stressed.length - 1]; if (!s) return; const runs = s.runs, total = stressing ? stressing.total : runs.length;
  d.replaceChildren(...Array.from({ length: total }, (_, i) => { const r = runs[i]; return h('button', { class: r ? (r.ok ? 'ok' : 'no') : '', 'aria-label': `Run ${i + 1}${r ? (r.ok ? ' passed' : ' failed') : ''}`, 'aria-pressed': String(!!r && r === openRun), disabled: !r, onclick: () => { openRun = r; drawDots(); } }); }));
  const info = document.getElementById('runinfo'); if (info) info.replaceChildren(...(openRun ? [h('h3', {}, `Run ${runs.indexOf(openRun) + 1} ${openRun.ok ? 'passed' : 'failed'}`), !openRun.ok && h('p', {}, openRun.failed ?? ''), h('dl', { class: 'facts' }, ...Object.entries(openRun.shown).flatMap(([k, v]) => [h('dt', {}, k), h('dd', {}, v)])), h('button', { onclick: () => replayRun(openRun!) }, 'Watch this run')].filter(Boolean) as Node[] : []));
}
function replayRun(r: StressRun) { const s = good.stresses[0], v = (s.of !== undefined ? good.verifies.find((x) => x.title === s.of) : good.verifies[0])!; const c = new Check(good, v, r.seed, new Map(Object.entries(r.values))); check = c; sim = c.sim; interp = c.interp; results = []; view?.load(sim, false); play(true); }

// ---- shelf and inspector ---------------------------------------------------------------
const where = (): Target | null => { if (picked) return picked; const r = project.scene()?.robots[0]; return r ? { robot: r.name, el: r.model.root.name } : null; };
function rewrite(src: string | undefined, msg?: string) { if (src === undefined) { toast('That cannot be changed here.'); return; } editor.set(src, true); compile(src); if (msg) toast(msg); }
let search = '';
function drawParts(root: HTMLElement) {
  const t = where(), list = h('div'), find = h('input', { class: 'find', type: 'search', placeholder: 'Search parts', value: search, 'aria-label': 'Search parts' }) as HTMLInputElement;
  const add = (type: string) => { const at = where(); if (!at) { toast('Put a robot in a scene first.'); return; } const r = insertPart(project, at, type); if (!r) { toast('That part does not fit here.'); return; } rewrite(r.source, `Added ${r.name}`); if (project.scene()?.robots.find((x) => x.name === at.robot)?.model.els.has(r.name)) choose({ robot: at.robot, el: r.name }, false); };
  const fill = () => {
    const q = search.toLowerCase(), rows: Node[] = [], groups = new Map<string, { n: string; d: string; f: string }[]>();
    const put = (n: string, kind: KindName, d: string, props: Record<string, string>) => { const g = KINDS[kind].group; if (g === 'Scene' || kind === 'WallSupply') return; const facts = ['stall', 'speed', 'force', 'opening', 'voltage', 'capacity', 'reach', 'diameter', 'mass'].filter((k) => props[k]).slice(0, 4).map((k) => `${k} ${props[k]}`).join(', '); if (!`${n} ${kind} ${d} ${g}`.toLowerCase().includes(q)) return; groups.set(g, [...(groups.get(g) ?? []), { n, d, f: facts }]); };
    for (const x of project.parts.values()) { const k = project.kindOf(x.name); if (k) put(x.name, k, x.doc ?? KINDS[k].doc, Object.fromEntries(x.props.map((y) => [y.name, (y.span.file === FILE ? project.source : partText).slice(y.value.span.start, y.value.span.end)]))); }
    for (const k of Object.keys(KINDS) as KindName[]) put(k, k, KINDS[k].doc, {});
    for (const [g, l] of [...groups].sort()) rows.push(h('h2', {}, g), ...l.map((x) => h('div', { class: 'shelf' }, h('b', {}, x.n), h('small', {}, x.d, x.f && h('br'), x.f), h('button', { onclick: () => add(x.n) }, 'Add'))));
    const rb = [...stdRobots().values()].filter((r) => `${r.name} ${r.doc} robot`.toLowerCase().includes(q)); if (rb.length) rows.push(h('h2', {}, 'Ready-made robots'), ...rb.map((r) => h('div', { class: 'shelf' }, h('b', {}, r.name), h('small', {}, r.doc ?? ''), h('button', { onclick: () => load(`scene Workshop {\n  ${r.name} ${r.name.toLowerCase().replace(/\d/g, '')}\n}\n`, true) }, 'Open'))));
    list.replaceChildren(...(rows.length ? rows : [h('p', { class: 'soft' }, 'No part matches. Any part can be described with the basic kinds: Servo, Motor, Block, Tube.')]));
  };
  find.addEventListener('input', () => { search = find.value; fill(); });
  root.replaceChildren(h('p', { class: 'soft' }, t ? `New parts go on "${t.el}". Tap another part in the 3D view to change that.` : 'Put a robot in a scene first.'), find, list); fill();
}
import { PARTS as partText } from '../stdlib.gen';
function choose(t: Target | null, jump = true, from3d = false) {
  picked = t; pickedObject = null; view?.select(t); if (t) { const el = project.scene()?.robots.find((r) => r.name === t.robot)?.model.els.get(t.el); if (el && jump && !fromLibrary(project, el)) editor.goto(el.node!.span.start, el.node!.nameSpan?.end ?? el.node!.typeSpan.end); if (from3d || tab !== 'code') setTab('part'); } if (tab === 'part' || tab === 'parts') drawSide();
}
function drawPart(root: HTMLElement) {
  if (pickedObject) { const o = project.scene()?.objects.find((x) => x.name === pickedObject); if (o) { root.replaceChildren(h('h2', {}, o.name), h('p', { class: 'soft' }, KINDS[o.kind].doc), ...rows(o.spec, o.props, new Set(o.node?.props.map((p) => p.name)), (k, v) => { const n = o.node!, q = n.props.find((x) => x.name === k); const s = project.source; rewrite(q ? s.slice(0, q.value.span.start) + v + s.slice(q.value.span.end) : n.bodyStart !== undefined ? `${s.slice(0, n.bodyStart)} ${k}: ${v};${s.slice(n.bodyStart)}` : `${s.slice(0, n.span.end)} { ${k}: ${v} }${s.slice(n.span.end)}`); })); return; } }
  const t = picked, r = t && project.scene()?.robots.find((x) => x.name === t.robot), el = r?.model.els.get(t!.el);
  if (!t || !el) { root.replaceChildren(h('h2', {}, 'Nothing selected'), h('p', { class: 'soft' }, 'Tap a part of the robot in the 3D view. Its settings appear here, and every change is written into the program.')); return; }
  const same = [...project.parts.values()].filter((p) => project.kindOf(p.name) === el.kind).map((p) => p.name), sel = h('select', { 'aria-label': 'Kind of part' }, ...[...new Set([el.type, ...same])].map((n) => h('option', { value: n, selected: n === el.type }, n))) as HTMLSelectElement;
  sel.addEventListener('change', () => rewrite(swapPart(project, t, sel.value), `${t.el} is now ${sel.value}`));
  const j = project.reports.get(r!.model.type)?.joints.find((x) => x.name === el.name), overridden = new Set([...(el.node && !fromLibrary(project, el) ? el.node.props.map((p) => p.name) : []), ...r!.model.decl.props.filter((p) => p.path[0] === el.name && p.path.length === 2 && p.nameSpan.file === FILE).map((p) => p.name)]);
  root.replaceChildren(h('h2', {}, `${t.robot}.${t.el}`), h('p', { class: 'soft' }, KINDS[el.kind].doc), h('div', { class: 'runs' }, sel, h('button', { onclick: () => setTab('parts') }, 'Add a part here'), el.parent && h('button', { onclick: () => { const s = removePart(project, t); picked = null; rewrite(s, `Removed ${t.el}`); } }, 'Remove')),
    ...(j ? [h('p', {}, `Worst case: ${show(j.need, D[j.unit])} of ${show(j.have, D[j.unit])}, ${percent(j.share)}.`)] : []), ...(fromLibrary(project, el) && r!.model.decl.nameSpan.file !== FILE ? [h('p', { class: 'soft' }, `This part comes from the ready-made ${r!.model.type}. Your first change makes your own version of it.`)] : []),
    ...rows(el.spec, el.props, overridden, (k, v) => rewrite(setProp(project, t, k, v))));
}
const SKIP = new Set(['source', 'rotor', 'friction', 'idle_current', 'droop', 'continuous', 'at_voltage', 'power', 'starts']);
function rows(spec: El['spec'], props: El['props'], mine: Set<string>, set: (k: string, v: string) => void): Node[] {
  const LAST = ['at', 'aim', 'turn', 'color', 'heading'], order = (k: string) => LAST.indexOf(k);
  return Object.entries(spec).filter(([k]) => !SKIP.has(k)).sort((a, b) => order(a[0]) - order(b[0])).map(([k, s]) => {
    const p = props[k], src = p?.from === 'default' ? s.def ?? '' : p ? (p.span.file === FILE ? project.source : p.span.file === 'parts.rgl' ? partText : robotText(p.span.file)).slice(p.expr.span.start, p.expr.span.end) : '', id = `set-${k}`;
    const inp = h('input', { type: 'text', id, value: src, placeholder: s.required ? 'needed' : 'worked out', autocapitalize: 'off', spellcheck: false }) as HTMLInputElement; inp.addEventListener('change', () => set(k, inp.value)); inp.addEventListener('keydown', (e) => { if (e.key === 'Enter') inp.blur(); });
    const m = /^(-?\d+(?:\.\d+)?)\s*([A-Za-z%/^\d*]+)$/.exec(src.trim()); let r: HTMLInputElement | undefined;
    if (m && Number(m[1]) !== 0) { const v = Number(m[1]), a = Math.abs(v), hi = a * 3, dec = a >= 20 ? 0 : a >= 2 ? 1 : 2, range = /^(home|aim)$/.test(k); r = h('input', { type: 'range', min: range ? -180 : a * 0.2, max: range ? 180 : hi, step: 10 ** -dec, value: String(v), 'aria-label': k }) as HTMLInputElement; const fill = () => r!.style.setProperty('--p', `${((Number(r!.value) - Number(r!.min)) / (Number(r!.max) - Number(r!.min))) * 100}%`); fill(); r.addEventListener('input', () => { inp.value = `${Number(Number(r!.value).toFixed(dec))}${m[2]}`; fill(); }); r.addEventListener('change', () => set(k, inp.value)); }
    return h('div', { class: 'set', title: s.doc }, h('label', { htmlFor: id, class: mine.has(k) ? 'mine' : '' }, k.replace(/_/g, ' ')), inp, r);
  });
}
import { ROBOTS } from '../stdlib.gen';
const robotText = (f?: string) => ROBOTS[(f ?? '').replace('.rgl', '')] ?? '';

// ---- tabs, menus, start -------------------------------------------------------------------
function drawSide() { const m: Record<string, (r: HTMLElement) => void> = { control: drawControl, checks: drawChecks, parts: drawParts, part: drawPart }; const wide = innerWidth > 720; const t = tab === 'code' && wide ? 'control' : tab; if (t !== 'control') updaters = []; m[t]?.($(t)); }
function drawTabs() { const n = project?.diagnostics.filter((d) => d.severity === 'error').length ?? 0, bad = results.filter((r) => !r.ok).length; for (const b of document.querySelectorAll<HTMLButtonElement>('#tabs button')) { b.setAttribute('aria-selected', String(b.dataset.to === tab)); if (b.dataset.to === 'checks') b.textContent = n + bad ? `Checks (${n + bad})` : 'Checks'; } for (const s of document.querySelectorAll<HTMLElement>('[data-tab]')) s.classList.toggle('on', s.dataset.tab === tab); }
function setTab(t: string) { if (t === 'code' && innerWidth > 720) return; const changed = tab !== t; tab = t; drawTabs(); if (changed) drawSide(); if (t === 'code') editor.view.requestMeasure(); }
function load(src: string, frame = true) { picked = null; pickedObject = null; editor.set(src, true); compile(src, { frame }); if (frame && tab === 'part') setTab('control'); }
async function copy(text: string, what: string) { try { await navigator.clipboard.writeText(text); toast(`${what} copied`); } catch { toast('The browser did not allow copying.'); } }

function start(saved?: string) {
  const first = saved ?? store.get('robogl.program') ?? EXAMPLES['02_pick_and_place'];
  try { view = new Viewport($('stage')); view.onPick = (p: Pick | null) => { if (p?.el) choose({ robot: p.robot!, el: p.el }, true, true); else if (p?.object) { picked = null; pickedObject = p.object; view!.select(p); setTab('part'); drawSide(); } else { choose(null); } }; } catch { $('nogl').hidden = false; }
  let timer = 0; editor = new Editor($('code'), first, () => project, (s) => { clearTimeout(timer); timer = window.setTimeout(() => compile(s), 280); }, (pos) => { for (const r of project.scene()?.robots ?? []) { let best: El | null = null; for (const e of r.model.order) if (!fromLibrary(project, e) && e.node!.span.start <= pos && pos <= e.node!.span.end && (!best || e.node!.span.start > best.node!.span.start)) best = e; if (best) { picked = { robot: r.name, el: best.name }; pickedObject = null; view?.select(picked); if (tab === 'part') drawSide(); return; } } });
  const ex = $<HTMLSelectElement>('example'); ex.append(h('option', { value: '' }, 'Open an example'), ...Object.keys(EXAMPLES).map((k) => h('option', { value: k }, NAMES[k] ?? k))); ex.value = Object.keys(EXAMPLES).find((k) => EXAMPLES[k] === first) ?? ''; ex.addEventListener('change', () => { if (ex.value) load(EXAMPLES[ex.value]); });
  $('play').addEventListener('click', () => play(!playing)); const rs = $('reset'); rs.append(icon(ICON.again)); rs.addEventListener('click', () => { results = []; restart(); banner(null); drawSide(); play(true); }); $<HTMLSelectElement>('speed').addEventListener('change', (e) => (speed = Number((e.target as HTMLSelectElement).value)));
  $('verify').addEventListener('click', () => { if (!project.ok) { toast('Fix the errors first.'); setTab('checks'); return; } if (!project.verifies.length) { toast('This program has no verify block yet.'); return; } forget(); stressing = null; stressed = []; results = []; tasks = []; queue = project.verifies.map((v) => new Check(project, v)); tab = 'checks'; next(); drawTabs(); play(true); banner(`Checking: ${check!.v.title}`); });
  $('stress').addEventListener('click', () => { const s = project.stresses[0]; if (!project.ok) { toast('Fix the errors first.'); setTab('checks'); return; } if (!s) { toast('This program has no stress block yet.'); return; } check = null; queue = []; results = []; stressed = []; openRun = null; const env = { get: (n: string) => project.lets.get(n), fn: (n: string) => project.fns.get(n) }; stressing = { gen: stress(project, s), runs: [], title: s.title, total: s.runs ? (evaluate(s.runs, env) as number) : 20 }; tab = 'checks'; drawTabs(); drawSide(); banner('Running the stress test'); });
  const menu = document.querySelector('.menu')!, item = (label: string, f: () => void) => menu.append(h('button', { onclick: () => { ($('export') as HTMLDetailsElement).open = false; f(); } }, label));
  item('Program', () => copy(editor.text, 'Program')); item('Robot as URDF, for ROS', () => { const m = good?.scene()?.robots[0]?.model; if (m) copy(toUrdf(m), 'URDF'); }); item('Scene as MJCF, for MuJoCo', () => { const s = good?.scene(); if (s) copy(toMjcf(s), 'MJCF'); }); item('Receipt of the last checks', () => { if (!results.length) { toast('Run the checks first.'); return; } copy(JSON.stringify(receipt(good, results), null, 2), 'Receipt'); }); if (innerWidth <= 720) item('Run the stress test', () => $('stress').click());
  document.addEventListener('click', (e) => { const d = $('export') as HTMLDetailsElement; if (d.open && !d.contains(e.target as Node)) d.open = false; });
  for (const b of document.querySelectorAll<HTMLButtonElement>('#tabs button')) b.addEventListener('click', () => setTab(b.dataset.to!));
  let wide = innerWidth > 720; addEventListener('resize', () => { if (innerWidth > 720 !== wide) { wide = !wide; if (wide && tab === 'code') tab = 'control'; drawTabs(); drawSide(); } });
  play(true); tab = 'control'; compile(first, { frame: true }); requestAnimationFrame((t) => { last = t; loop(t); });
  // for tests and for poking around in the console
  (window as any).robogl = { get project() { return project; }, get sim() { return sim; }, get results() { return results; }, get stressed() { return stressed; }, load, choose, setTab, step: (n: number) => { for (let i = 0; i < n; i++) tick(); if (sim) view?.draw(sim); live(); view?.render(); }, pause: () => play(false), text: () => editor.text, frame: () => { if (sim) view?.frame(sim); } };
}
const hot = (window as any).claude?.hot; if (hot?.ready) hot.ready((d: any) => start(d?.program)); else start(hot?.data?.program);
