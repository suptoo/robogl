"""Loads the wrong URDF files with MuJoCo and writes the comparison table. Run run.mjs first."""
import json, os, mujoco
here = os.path.dirname(os.path.abspath(__file__)); data = os.path.join(here, "data")
def load(f):
    try: mujoco.MjModel.from_xml_path(os.path.join(data, f)); return "accepted"
    except Exception as e: return "rejected: " + str(e).strip().splitlines()[0][:90]
assert load("baseline.urdf") == "accepted", load("baseline.urdf")
rows = json.load(open(os.path.join(data, "rows.json")))
for r in rows: r["loader"] = load(r["urdf"]) if r["urdf"] else "no place for it"
json.dump({"mujoco": mujoco.__version__, "rows": rows}, open(os.path.join(here, "result.json"), "w"), indent=1)
out = ["| # | Planted mistake | RoboGL | Same robot as URDF, loaded by MuJoCo |", "|---|---|---|---|"]
for r in rows:
    g = r["robogl"]; a = f"{g['severity']} {g['code']}" + (" when run" if g["when"] == "run" else "") if g else "missed"
    out.append(f"| {int(r['id'])} | {r['title']} | {a} | {'**rejected**' if r['loader'].startswith('rejected') else r['loader']} |")
open(os.path.join(here, "table.md"), "w").write("\n".join(out) + "\n"); print("\n".join(out))
n = len(rows); c = sum(1 for r in rows if r["robogl"] and r["robogl"]["when"] == "compile"); u = [r for r in rows if r["urdf"]]
print(f"\nRoboGL: {c} of {n} before anything runs, {sum(1 for r in rows if r['robogl'])} of {n} in all.  URDF can express {len(u)}; the loader rejects {sum(1 for r in u if r['loader'].startswith('rejected'))} of those.")
