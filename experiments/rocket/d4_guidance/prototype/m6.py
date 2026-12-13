"""m6.py - M6 PEG behaviour: start of closed-loop guidance, convergence, steering jumps and rates, t_go history."""
import json
import os
from multiprocessing import Pool

import world as W
import sim as S
import opt as O
from cases import CASES, load_nominal

VARIANTS = [
    ("baseline (r_bias, alpha 1, cap 10)", {}),
    ("no r_bias", dict(peg_rbias=False)),
    ("alpha 0.5", dict(peg_alpha=0.5)),
    ("one pass per call", dict(peg_max_iter=1)),
    ("PEG knows fairing-drop time", "fairing"),
    ("no r_bias + knows fairing", "fairing_norbias"),
]


def conv_info(mh):
    def first_below(x):
        for i, m in enumerate(mh):
            if m < x:
                return i + 1
        return None
    ratio = (mh[-1] / mh[-4]) ** (1.0 / 3.0) if len(mh) >= 6 else float("nan")
    return first_below(1.0), first_below(0.1), first_below(0.01), ratio


def job(arg):
    name, mode, th, az = arg
    c = CASES[name]
    base_kw = dict(peg_start=mode)
    rows = []
    r0 = S.fly(c["veh"], c["payload"], c["lat"], az, th, c["target"], **base_kw)
    t_fd = r0["events"][0]["t"] if r0["events"] else None
    for label, kw in VARIANTS:
        kw2 = dict(base_kw)
        if kw == "fairing":
            kw2.update(peg_fairing_time=t_fd)
        elif kw == "fairing_norbias":
            # the drop time depends on the trajectory: take it from the same variant flown without the option, iterate twice
            kw2.update(peg_rbias=False)
            tf = t_fd
            for _ in range(3):
                rr = S.fly(c["veh"], c["payload"], c["lat"], az, th, c["target"], **dict(kw2, peg_fairing_time=tf))
                if rr["events"]:
                    tf = rr["events"][0]["t"] + 1e-3
            kw2.update(peg_fairing_time=tf)
        else:
            kw2.update(kw)
        r = S.fly(c["veh"], c["payload"], c["lat"], az, th, c["target"], **kw2)
        # long first-call history for the iteration counts
        rl = S.fly(c["veh"], c["payload"], c["lat"], az, th, c["target"], **dict(kw2, peg_max_first=1000, peg_tol=1e-3))
        i1, i01, i001, ratio = conv_info(rl["peg"][0]["miss_hist"])
        if r["fail"]:
            rows.append([name, mode, label, "FAIL " + r["fail"]])
            continue
        ps = S.peg_stats(r, "burn1")
        rows.append([name, mode, label, th, az, r["rem"], r["da"], r["de"], r["di"],
                     ps["alt0"], ps["q0"], ps["mach0"], ps["fpa0"], ps["tgo_first"],
                     i1, i01, i001, ratio, ps["iters_first"], ps["conv_first"],
                     ps["n_calls"], ps["n_nonconv"], ps["n_miss_gt_0p1"], ps["n_miss_gt_1"], ps["mean_iters_later"], ps["max_iters_later"],
                     ps["ang_prev"], ps["ang_vair"], ps["ang_vin"], r.get("ol_jump_deg", ""),
                     ps["max_rate"], ps["t_max_rate"], ps["max_jump"], ps["t_max_jump"],
                     ps["tgo_monotonic"], ps["tco_first"], ps["tco_last"], ps["tco_jump_fairing"], ps["tco_drift_excl_fairing"], ps["max_tco_step"],
                     r["plane_change_at_peg_start_deg"], t_fd])
    return rows


def opt_stage3(name):
    c = CASES[name]
    grid = [1.0 + 0.1 * i for i in range(26)]
    o = O.optimise(c["veh"], c["payload"], c["lat"], c["target"], cfg=dict(peg_start="stage3"), theta_grid=grid)
    # scan of the feasible range of theta_k with stage 2 open loop
    scan = []
    for th in [0.8 + 0.05 * i for i in range(60)]:
        r = S.fly(c["veh"], c["payload"], c["lat"], o["az"] if o["theta"] else o["az_guess"], th, c["target"], peg_start="stage3")
        scan.append([name, th, r["fail"] or "", r.get("rem", ""), r["stages"][1]["alt"] if len(r["stages"]) > 1 else "",
                     r["stages"][1]["fpa"] if len(r["stages"]) > 1 else ""])
    return name, o, scan


HEADER = ["case", "peg_start", "variant", "theta_k_deg", "azimuth_deg", "prop_left_kg", "da_m", "de", "di_deg",
          "alt_at_peg_start_m", "q_at_peg_start_Pa", "mach_at_peg_start", "fpa_at_peg_start_deg", "tgo_first_s",
          "iters_to_1mps", "iters_to_0p1mps", "iters_to_0p01mps", "conv_ratio", "iters_first_call_capped50", "first_call_converged",
          "n_calls", "n_calls_not_converged_tol0p01", "n_calls_miss_gt_0p1", "n_calls_miss_gt_1", "mean_iters_later", "max_iters_later",
          "angle_first_cmd_vs_last_thrust_dir_deg", "angle_first_cmd_vs_v_air_deg", "angle_first_cmd_vs_v_inertial_deg",
          "openloop_stage2_ignition_jump_deg", "max_turn_rate_dps", "t_max_turn_rate_s", "max_cmd_jump_deg", "t_max_cmd_jump_s",
          "tgo_monotonic", "t_cutoff_pred_first_s", "t_cutoff_pred_last_s", "t_cutoff_pred_jump_at_fairing_s",
          "t_cutoff_pred_drift_excl_fairing_s", "max_t_cutoff_pred_step_s", "plane_change_at_peg_start_deg", "fairing_drop_s"]


def main():
    nom = load_nominal()
    with Pool(2) as p:
        o3 = p.map(opt_stage3, ["B_LEO400", "B_GTO"])
    nom3 = {}
    scan_rows = []
    for name, o, scan in o3:
        nom3[name] = o
        scan_rows += scan
        print(name, "stage-3-only PEG optimum:", {k: (round(v, 4) if isinstance(v, float) else v) for k, v in o.items()})
    with open(os.path.join(O.OUT, "m6_stage3_nominal.json"), "w") as f:
        json.dump(nom3, f, indent=1)
    O.wcsv("m6_stage3_theta_scan.csv", ["case", "theta_k_deg", "fail", "prop_left_kg", "stage2_burnout_alt_m", "stage2_burnout_fpa_deg"], scan_rows)
    jobs = [("A_LEO500", "stage2", nom["A_LEO500"]["theta"], nom["A_LEO500"]["az"]),
            ("B_LEO400", "stage2", nom["B_LEO400"]["theta"], nom["B_LEO400"]["az"]),
            ("B_GTO", "stage2", nom["B_GTO"]["theta"], nom["B_GTO"]["az"])]
    for name in ("B_LEO400", "B_GTO"):
        if nom3[name]["theta"] is not None:
            jobs.append((name, "stage3", nom3[name]["theta"], nom3[name]["az"]))
    with Pool(4) as p:
        res = p.map(job, jobs)
    rows = [r for rr in res for r in rr]
    O.wcsv("m6_peg.csv", HEADER, rows)
    for r in rows:
        if len(r) < 10:
            print(r)
            continue
        d = dict(zip(HEADER, r))
        print("%-9s %-6s %-36s rem %8.2f | start alt %.1f km q %.0f Pa | 1st call: %s/%s/%s it to 1/0.1/0.01 m/s, ratio %.2f | nonconv %d of %d (miss>0.1: %d, >1: %d) | ang prev %.2f vair %.2f | max rate %.3f @%.0f s, max jump %.3f @%.0f s | tco jump fairing %s drift %.2f"
              % (d["case"], d["peg_start"], d["variant"], d["prop_left_kg"], d["alt_at_peg_start_m"] / 1e3, d["q_at_peg_start_Pa"],
                 d["iters_to_1mps"], d["iters_to_0p1mps"], d["iters_to_0p01mps"], d["conv_ratio"], d["n_calls_not_converged_tol0p01"], d["n_calls"],
                 d["n_calls_miss_gt_0p1"], d["n_calls_miss_gt_1"], d["angle_first_cmd_vs_last_thrust_dir_deg"], d["angle_first_cmd_vs_v_air_deg"],
                 d["max_turn_rate_dps"], d["t_max_turn_rate_s"] or 0, d["max_cmd_jump_deg"], d["t_max_cmd_jump_s"] or 0,
                 ("%.2f" % d["t_cutoff_pred_jump_at_fairing_s"]) if d["t_cutoff_pred_jump_at_fairing_s"] is not None else "-",
                 d["t_cutoff_pred_drift_excl_fairing_s"]))


if __name__ == "__main__":
    main()
