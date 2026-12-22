"""Diagnostic (calibrated, labelled as such): fit the 6 start-state values to the whole
reference arc and report what is left.

python -I fit_start.py <case.json> --sp3 <sp3> --exe <fts_validate_orbit> --work <dir> [--iterations 3]

Only the start position and velocity are estimated (least squares on the rigorous-frame
positions, numerical partials). The program, its force model and its constants are not
changed. What the fit cannot absorb is the force-model (and frame) mismatch over the arc;
what it absorbs mixes the start-state error with the part of the force error that looks
like a start-state error.
"""
import argparse
import copy
import json
import os
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frames  # noqa: E402


def run(exe, case, work, name):
    d = os.path.join(work, name)
    p = os.path.join(work, name + ".json")
    with open(p, "w") as f:
        json.dump(case, f)
    subprocess.run([exe, p, "--out", d], check=True)
    a = np.genfromtxt(os.path.join(d, "orbit.csv"), delimiter=",", names=True)
    return np.stack([a["x_m"], a["y_m"], a["z_m"]], 1)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("case")
    p.add_argument("--sp3", required=True)
    p.add_argument("--exe", required=True)
    p.add_argument("--work", required=True)
    p.add_argument("--iterations", type=int, default=3)
    p.add_argument("--out", required=True, help="result json")
    a = p.parse_args()
    os.makedirs(a.work, exist_ok=True)
    base = json.load(open(a.case))
    t, r, v = frames.read_sp3(a.sp3)
    t0 = t[0]
    rr, vr = frames.itrs_to_rigorous(t, r, v, t0)
    x = np.array(base["initial"]["r_m"] + base["initial"]["v_mps"])
    x_start = x.copy()
    steps = np.array([1.0, 1.0, 1.0, 1e-3, 1e-3, 1e-3])
    hist = []
    for it in range(a.iterations + 1):
        case = copy.deepcopy(base)
        case["initial"] = {"r_m": x[:3].tolist(), "v_mps": x[3:].tolist()}
        y0 = run(a.exe, case, a.work, f"it{it}")
        n = min(len(y0), len(rr))
        res = (y0[:n] - rr[:n]).ravel()
        rtn = frames.rtn(rr[:n], vr[:n], y0[:n] - rr[:n])
        hist.append({"iteration": it, "rms_m": float(np.sqrt(np.mean(np.sum(rtn ** 2, 1)))),
                     "max_m": float(np.max(np.linalg.norm(rtn, axis=1))),
                     "end_R_m": float(rtn[-1, 0]), "end_T_m": float(rtn[-1, 1]), "end_N_m": float(rtn[-1, 2]),
                     "rms_R_m": float(np.sqrt(np.mean(rtn[:, 0] ** 2))),
                     "rms_T_m": float(np.sqrt(np.mean(rtn[:, 1] ** 2))),
                     "rms_N_m": float(np.sqrt(np.mean(rtn[:, 2] ** 2)))})
        print(hist[-1])
        if it == a.iterations:
            np.savetxt(os.path.join(a.work, "fit_rtn.csv"), np.column_stack([np.arange(n) * 120.0, rtn]),
                       delimiter=",", header="t_s,R_m,T_m,N_m", comments="")
            break
        J = np.zeros((len(res), 6))
        for k in range(6):
            xp = x.copy()
            xp[k] += steps[k]
            case = copy.deepcopy(base)
            case["initial"] = {"r_m": xp[:3].tolist(), "v_mps": xp[3:].tolist()}
            yk = run(a.exe, case, a.work, f"it{it}_p{k}")
            J[:, k] = ((yk[:n] - y0[:n]).ravel()) / steps[k]
        dx, *_ = np.linalg.lstsq(J, -res, rcond=None)
        x = x + dx
    dx_total = x - x_start
    out = {"history": hist, "start_change_r_m": dx_total[:3].tolist(), "start_change_v_mps": dx_total[3:].tolist(),
           "start_change_r_norm_m": float(np.linalg.norm(dx_total[:3])),
           "start_change_v_norm_mps": float(np.linalg.norm(dx_total[3:]))}
    with open(a.out, "w") as f:
        json.dump(out, f, indent=2)
    print(json.dumps({k: v for k, v in out.items() if k != "history"}, indent=2))


if __name__ == "__main__":
    main()
