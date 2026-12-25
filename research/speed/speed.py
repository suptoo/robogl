"""The same robots, standing still in MuJoCo. Median of 7 rounds of 5000 steps on one core."""
import json, statistics, time
from pathlib import Path
import mujoco

here = Path(__file__).parent; mine = json.loads((here / 'data/robogl.json').read_text()); out = {}
print(f'{"":8} {"RoboGL":>18} {"MuJoCo " + mujoco.__version__:>18}   (microseconds per step, kilobytes per simulation)')
for name, r in mine.items():
    m = mujoco.MjModel.from_xml_path(str(here / f'data/{name}.xml')); d = mujoco.MjData(m); mujoco.mj_step(m, d, 200); t = []
    for _ in range(7):
        a = time.perf_counter(); mujoco.mj_step(m, d, 5000); t.append((time.perf_counter() - a) / 5000 * 1e6)
    us = statistics.median(t); kb = (m.nbuffer + d.nbuffer + d.maxuse_arena) / 1024
    out[name] = dict(robogl_us=round(r['us'], 1), mujoco_us=round(us, 1), robogl_kb=round(r['kb']), mujoco_kb=round(kb))
    print(f'{name:8} {r["us"]:8.1f} {r["kb"]:9.0f} {us:8.1f} {kb:9.0f}')
(here / 'result.json').write_text(json.dumps(out, indent=1) + '\n')
