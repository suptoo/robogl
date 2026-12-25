/** Looks for the cause of a failed check away from the page, so that the page stays smooth. */
import { Project } from '../project';
import { why } from '../verify/why';

self.onmessage = (m: MessageEvent<{ source: string; file: string; title: string }>) => {
  const p = new Project(m.data.source, m.data.file), v = p.verifies.find((x) => x.title === m.data.title); if (!v) { self.postMessage({ done: true }); return; }
  const g = why(p, v); let x = g.next(); while (!x.done) { self.postMessage({ progress: x.value }); x = g.next(); }
  self.postMessage({ done: true, found: x.value });
};
