"""m8.py - M8 second burn: ignition rule t_apo - t_b2/2 against other ignition times, burn-2 guidance mode for short
burns, compensation of the J2 apogee offset by biasing the burn-1 apogee target, burn-2 acceleration/duration,
and the inclination error from a constant 0.5 deg out-of-plane thrust direction error."""
from math import asin, sin, cos, sqrt, log
from multiprocessing import Pool

import world as W
import sim as S
import opt as O
import design as D

DEG = W.DEG
OFFS = [-120, -90, -60, -45, -30, -20, -15, -10, -5, -2, -1, 0, 1, 2, 5, 10, 15, 20, 30, 45, 60, 90, 120]


def flyd(d, **kw):
    return S.fly(d["veh"], d["payload"], d["lat"], d["az"], d["theta"], d["target"], **kw)


def b2row(r):
    st = {s.get("name"): s for s in r["stages"]}
    ps = S.peg_stats(r, "burn2")
    b = r["burn2"]; a = r["apo"]; ig = r["ig2"]
    return [r["rem"], r["da"], r["de"], r["di"], r["hp"] / 1e3, r["ha"] / 1e3, a["dr"], a["dv2_plan"], a["tb2_plan"], b["dv"], b["dur"],
            ig["acc0"], b["acc1"], r["burn2_mode"], ps.get("n_calls"), ps.get("iters_first"), ps.get("n_nonconv"), ps.get("max_rate"),
            ig["lat"], st["cutoff2"]["lat"], ig["t"], a["t"]]


B2 = ["prop_left_kg", "final_da_m", "final_de", "final_di_deg", "final_hp_km", "final_ha_km", "apogee_r_minus_rc_m",
      "burn2_dv_plan_mps", "burn2_dur_plan_s", "burn2_dv_mps", "burn2_dur_s", "burn2_acc_start_mps2", "burn2_acc_end_mps2",
      "burn2_mode", "peg_calls", "peg_first_iters", "peg_nonconv", "peg_max_rate_dps", "ignition_lat_deg", "cutoff2_lat_deg",
      "t_ignition_s", "t_apogee_s"]


def part(item):
    name, d = item
    out = {"A": [], "B": [], "C": [], "D": [], "E": []}
    base = flyd(d)
    out["A"].append([name] + b2row(base))
    # ---- B: ignition time offsets (baseline mode)
    for off in OFFS:
        r = flyd(d, ig_offset=float(off))
        out["B"].append([name, off] + (b2row(r) if not r["fail"] else ["FAIL " + r["fail"]]))
    # ---- C: burn-2 guidance mode
    for mode in ("vel_a", "vel_c", "std"):
        for plane in ("retarget", "current"):
            r = flyd(d, burn2_mode=mode, burn2_plane=plane)
            out["C"].append([name, mode, plane] + (b2row(r) if not r["fail"] else ["FAIL " + r["fail"]]))
    # ---- D: bias of the burn-1 apogee target that removes the J2 apogee offset (two fixed-point passes)
    bias = 0.0
    r = base
    out["D"].append([name, 0, bias] + b2row(r))
    for it in (1, 2, 3):
        bias -= r["apo"]["dr"]
        r = flyd(d, r1_bias=bias)
        out["D"].append([name, it, bias] + b2row(r))
    # same, with the energy cutoff on both burns
    r = flyd(d, r1_bias=bias, cut_mode="energy")
    out["D"].append([name, "3 + energy cutoff", bias] + b2row(r))
    # ---- E: 0.5 deg out-of-plane thrust direction error during the whole second burn
    inc = d["target"]["inc"] * DEG
    for mode in ("vel_a", "std"):
        r0 = flyd(d, burn2_mode=mode)
        if r0["fail"]:
            out["E"].append([name, mode, "FAIL " + r0["fail"]])
            continue
        for sgn in (1.0, -1.0):
            r1 = flyd(d, burn2_mode=mode, oop_bias2=sgn * 0.5 * DEG)
            if r1["fail"]:
                out["E"].append([name, mode, "FAIL (with error) " + r1["fail"]])
                continue
            lat = r0["ig2"]["lat"] * DEG
            su = max(-1.0, min(1.0, sin(lat) / sin(inc)))
            cu = sqrt(1.0 - su * su)
            vc = sqrt(W.MU / (W.R_ALT_REF + d["target"]["h"]))
            dvp = r0["burn2"]["dv"] * sin(0.5 * DEG)
            out["E"].append([name, mode, sgn * 0.5, r0["burn2"]["dur"], r0["ig2"]["acc0"], r0["burn2"]["acc1"], r0["burn2"]["dv"],
                             r1["di"] - r0["di"], r1["da"] - r0["da"], r1["de"] - r0["de"], r1["rem"] - r0["rem"],
                             dvp, dvp / vc / DEG, dvp / vc * cu / DEG, r0["ig2"]["lat"], cu,
                             S.peg_stats(r1, "burn2").get("n_calls")])
    return out


if __name__ == "__main__":
    des = D.load()
    items = [(k, v) for k, v in des.items() if v["target"]["kind"] == "circ"]
    with Pool(4) as p:
        res = p.map(part, items, chunksize=1)
    A = [x for r in res for x in r["A"]]
    Bq = [x for r in res for x in r["B"]]
    C = [x for r in res for x in r["C"]]
    Dq = [x for r in res for x in r["D"]]
    E = [x for r in res for x in r["E"]]
    O.wcsv("m8_burn2_baseline.csv", ["case"] + B2, A)
    O.wcsv("m8_ignition_time.csv", ["case", "ignition_offset_s"] + B2, Bq)
    O.wcsv("m8_burn2_mode.csv", ["case", "burn2_mode_requested", "burn2_plane"] + B2, C)
    O.wcsv("m8_apogee_bias.csv", ["case", "pass", "burn1_apogee_bias_m"] + B2, Dq)
    O.wcsv("m8_out_of_plane.csv", ["case", "burn2_mode", "out_of_plane_error_deg", "burn2_dur_s", "burn2_acc_start_mps2",
                                   "burn2_acc_end_mps2", "burn2_dv_mps", "delta_i_deg", "delta_a_m", "delta_e", "delta_prop_kg",
                                   "dv_out_of_plane_mps", "delta_i_bound_deg", "delta_i_analytic_deg", "ignition_lat_deg",
                                   "cos_arg_lat", "peg_calls_burn2"], E)
    print("== A baseline burn 2")
    for r in A:
        print("%-12s rem %7.2f | da %+7.2f m de %+.3e di %+.6f | hp %.2f ha %.2f km | apo dr %+7.0f m | plan dv %.2f tb %.3f | burn dv %.2f dur %.3f s acc %.2f-%.2f [%s] | peg calls %s it1 %s nonconv %s rate %.3f | lat ig %.2f"
              % (r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11], r[12], r[13], r[14], r[15], r[16], r[17], r[18] or 0, r[19]))
    print("== B ignition time offset (relative to t_apo - t_b2/2)")
    for name, _ in items:
        rr = [r for r in Bq if r[0] == name and len(r) > 5]
        r0 = [r for r in rr if r[1] == 0][0]
        best = max(rr, key=lambda r: r[2])
        bestde = min(rr, key=lambda r: abs(r[4]))
        print("%-12s rule: rem %.3f de %.3e | best rem at offset %+d s: %.3f (%+.3f kg) | smallest |de| at offset %+d s: %.3e" % (name, r0[2], r0[4], best[1], best[2], best[2] - r0[2], bestde[1], bestde[4]))
        print("     " + " | ".join("%+d: %+.3f kg, da %+.1f, de %.2e, di %+.4f" % (r[1], r[2] - r0[2], r[3], r[4], r[5]) for r in rr if r[1] in (-60, -30, -10, -5, 5, 10, 30, 60)))
    print("== C burn-2 mode")
    for r in C:
        if len(r) < 6:
            print(r); continue
        print("%-12s %-6s %-8s rem %7.2f | da %+9.2f m de %+.3e di %+.6f | burn dv %.2f dur %.3f s [%s] | peg calls %s it1 %s nonconv %s rate %s"
              % (r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[12], r[13], r[16], r[17], r[18], r[19], ("%.3f" % r[20]) if r[20] is not None else "-"))
    print("== D burn-1 apogee bias")
    for r in Dq:
        print("%-12s pass %-18s bias %+9.1f m | rem %7.2f | apo dr %+8.1f m | da %+7.2f de %+.3e di %+.6f | hp %.3f ha %.3f | burn2 dv %.2f dur %.3f"
              % (r[0], r[1], r[2], r[3], r[9], r[4], r[5], r[6], r[7], r[8], r[12], r[13]))
    print("== E 0.5 deg out-of-plane thrust error in burn 2")
    for r in E:
        if len(r) < 6:
            print(r); continue
        print("%-12s %-6s %+.1f deg | burn %.3f s acc %.2f-%.2f dv %.2f | di %+.5f deg (bound %.5f, with cos u %.5f; lat %.1f cos u %.3f) | da %+.2f m de %+.2e rem %+.3f kg | calls %s"
              % (r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[12], r[13], r[14], r[15], r[8], r[9], r[10], r[16]))
