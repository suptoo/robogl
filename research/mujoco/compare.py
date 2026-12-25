"""Compares the RoboGL engine with MuJoCo. Run `node research/mujoco/dump.mjs` first."""
import json, os, sys
import numpy as np, mujoco

here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
load = lambda n: json.load(open(os.path.join(here, n + ".json")))
model = lambda n: mujoco.MjModel.from_xml_path(os.path.join(here, n + ".xml"))
report = {"mujoco": mujoco.__version__, "dynamics": {}, "trajectories": {}}

print(f"MuJoCo {mujoco.__version__}\n\nSame state, same equations? Largest relative difference over 100 random states")
for r in ["Arm1", "Amr2", "Rover4", "Balance2", "Mate6", "Quad8"]:
    d, m = load(r), model(r); data = mujoco.MjData(m); b = d["base"]; n = m.nv
    ids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, x) for x in d["names"]]
    dofs = list(range(b)) + [m.jnt_dofadr[i] for i in ids]
    eM = eC = 0
    for s in d["states"]:
        T = np.eye(n); v = np.array(s["v"])
        if b:
            R = np.zeros(9); mujoco.mju_quat2Mat(R, np.array(s["quat"])); T[3:6, 3:6] = R.reshape(3, 3)
            data.qpos[:3] = s["p"]; data.qpos[3:7] = s["quat"]
        for i, q in zip(ids, s["q"]): data.qpos[m.jnt_qposadr[i]] = q
        data.qvel[dofs] = T.T @ v
        mujoco.mj_forward(m, data)
        M = np.zeros((n, n)); mujoco.mj_fullM(m, data, M) if mujoco.mj_fullM.__doc__ and "MjData" in mujoco.mj_fullM.__doc__ else mujoco.mj_fullM(m, M, data.qM)
        M = M[np.ix_(dofs, dofs)]; C = data.qfrc_bias[dofs]
        mine = T.T @ np.array(s["M"]).reshape(n, n) @ T; bias = T.T @ np.array(s["C"])
        eM = max(eM, np.abs(M - mine).max() / np.abs(M).max()); eC = max(eC, np.abs(C - bias).max() / np.abs(C).max())
    report["dynamics"][r] = {"dof": n, "mass_matrix": float(eM), "bias_forces": float(eC)}
    print(f"  {r:9s} {n:2d} dof   mass matrix {eM:.1e}   gravity and Coriolis forces {eC:.1e}")

d, m = load("swing"), model("swing"); m.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST; data = mujoco.MjData(m)
m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
adr = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, x)] for x in d["names"]]
jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, x) for x in d["names"]]; lim = m.jnt_range[jid]; still = np.ptp(np.array(d["q"]), axis=0) < 1e-3
data.qpos[adr] = d["q"][0]; err = []; span = []; stop = None
for k, q in enumerate(d["q"]):
    if stop is None and any((abs(np.array(q) - lim[:, i]) < 0.02)[~still].any() for i in (0, 1)): stop = k
    err.append(np.abs(np.degrees(data.qpos[adr] - np.array(q))).max()); span.append(np.degrees(data.qpos[adr]).copy())
    for _ in range(d["every"]): mujoco.mj_step(m, data)
free = max(err[:stop]); t = stop * d["every"] * d["dt"]
report["trajectories"]["arm_swing_deg"] = {"before_stop": float(free), "stop_at_s": t, "after_stop": float(max(err)), "travel": float(np.ptp(np.array(span), axis=0).max())}
print(f"\nUnpowered Arm-1 falling: joints travel up to {np.ptp(np.array(span), axis=0).max():.0f} deg")
print(f"  until the shoulder hits its end stop at {t:.2f} s   largest difference {free:.4f} deg")
print(f"  after that (hard stop here, soft stop there)     largest difference {max(err):.1f} deg")

d, m = load("contact"), model("contact"); data = mujoco.MjData(m)
bid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) for n in ["slider", "ball", "drop"]}
data.qvel[m.jnt_dofadr[m.body_jntadr[bid["slider"]]]] = 2; e = {n: 0.0 for n in bid}; last = {}
for row in d["q"]:
    mujoco.mj_kinematics(m, data)
    for n, i in bid.items(): e[n] = max(e[n], float(np.linalg.norm(data.xpos[i] - np.array(row[n])))); last[n] = (data.xpos[i].copy(), row[n])
    for _ in range(d["every"]): mujoco.mj_step(m, data)
theory = 2**2 / (2 * 0.5 * 9.80665)
print(f"\nContacts over 1.5 s (largest distance between the two engines)")
print(f"  box sliding to rest   {e['slider']*1000:6.1f} mm   stops at {last['slider'][1][0]:.4f} m, MuJoCo {last['slider'][0][0]:.4f} m, theory {theory:.4f} m")
print(f"  ball rolling on ramp  {e['ball']*1000:6.1f} mm")
print(f"  box dropped 30 cm     {e['drop']*1000:6.1f} mm")
report["trajectories"]["contact_m"] = {**e, "slider_stop": {"robogl": last["slider"][1][0], "mujoco": float(last["slider"][0][0]), "theory": theory}}
json.dump(report, open(os.path.join(here, "..", "result.json"), "w"), indent=1)
bad = [k for k, v in report["dynamics"].items() if v["mass_matrix"] > 1e-8 or v["bias_forces"] > 1e-8]
sys.exit(1 if bad or free > 0.05 else 0)
