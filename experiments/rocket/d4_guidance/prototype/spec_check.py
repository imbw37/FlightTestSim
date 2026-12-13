"""spec_check.py - supplementary measurements that bear directly on tentative items of the draft experiment
specification (experiments/rocket/d4_guidance/SPEC.md, read only, not used as model input):
  part 1  PEG convergence counted with the draft's criterion (|dv_go| <= max(0.01 m/s, 1e-5 |v_go|), cutoff-time change
          <= 0.01 s, at most 10 passes per call)
  part 2  launch azimuth by "plane matching" (zero out-of-plane velocity at PEG start) against the first guess and
          the propellant-optimal azimuth
  part 3  direct (single-burn) insertion into 200 / 250 / 300 km against two burns
  part 4  burn-2 out-of-plane thrust-direction error of 0.3 and 0.40 deg (the draft's numbers)
"""
import sys
from math import sqrt, sin
from multiprocessing import Pool

from scipy.optimize import brentq

import world as W
import sim as S
import opt as O
import design as D

DEG = W.DEG


# ---------------------------------------------------------------------------------------------- part 1
def conv_stats(r):
    log = [p for p in r["peg"] if p["tag"] == "burn1"]
    later = [p for p in log[1:] if not p["frozen"]]
    bad = [p for p in later if not p["conv"]]
    return {"first_iters": log[0]["iters"], "first_conv": log[0]["conv"], "n_later": len(later), "n_bad": len(bad),
            "max_miss_bad": max([p["miss"] for p in bad], default=0.0),
            "max_iters": max([p["iters"] for p in later], default=0),
            "mean_iters": sum(p["iters"] for p in later) / max(len(later), 1),
            "t_bad_first": bad[0]["t"] if bad else "", "t_bad_last": bad[-1]["t"] if bad else ""}


def fairing_time(r):
    for e in r["events"]:
        if e["name"] == "fairing_drop":
            return e["t"]
    return None


def part1(item):
    name, d = item
    rows = []
    base = dict(veh=d["veh"], payload=d["payload"], lat=d["lat"], az=d["az"], theta_k=d["theta"], target=d["target"])
    variants = [
        ("prototype criterion (0.01 m/s), cap 10", dict()),
        ("draft criterion, cap 10", dict(peg_crit="rel")),
        ("draft criterion, cap 10, first call cap 200", dict(peg_crit="rel", peg_max_first=200)),
        ("draft criterion, cap 20", dict(peg_crit="rel", peg_max_iter=20)),
        ("draft criterion, cap 100", dict(peg_crit="rel", peg_max_iter=100, peg_max_first=200)),
        ("draft criterion, cap 10, no r_bias", dict(peg_crit="rel", peg_rbias=False)),
        ("draft criterion, cap 10, Kepler prediction", dict(peg_crit="rel", peg_grav="kepler")),
        ("draft criterion, cap 10, guidance period 0.5 s", dict(peg_crit="rel", Tg=0.5)),
        ("draft criterion, cap 10, guidance period 2 s", dict(peg_crit="rel", Tg=2.0)),
    ]
    for lab, kw in variants:
        r = S.fly(base["veh"], base["payload"], base["lat"], base["az"], base["theta_k"], base["target"], **kw)
        if r["fail"]:
            rows.append([name, lab, "FAIL " + r["fail"]]); continue
        c = conv_stats(r)
        rows.append([name, lab, "ok", r["rem"], c["first_iters"], c["first_conv"], c["n_later"], c["n_bad"], c["max_miss_bad"],
                     c["mean_iters"], c["max_iters"], c["t_bad_first"], c["t_bad_last"], r["err1"]["da"], r["da"], r["de"], r["di"]])
    # fairing-drop time known to PEG (the draft models it as a mass step at the planned time): iterate the time
    tf = fairing_time(S.fly(base["veh"], base["payload"], base["lat"], base["az"], base["theta_k"], base["target"]))
    for _ in range(3):
        r = S.fly(base["veh"], base["payload"], base["lat"], base["az"], base["theta_k"], base["target"],
                  peg_crit="rel", peg_fairing_time=tf)
        tf = fairing_time(r)
    c = conv_stats(r)
    rows.append([name, "draft criterion, cap 10, fairing-drop time known to PEG", "ok", r["rem"], c["first_iters"], c["first_conv"],
                 c["n_later"], c["n_bad"], c["max_miss_bad"], c["mean_iters"], c["max_iters"], c["t_bad_first"], c["t_bad_last"],
                 r["err1"]["da"], r["da"], r["de"], r["di"]])
    return rows


# ---------------------------------------------------------------------------------------------- part 2
def oop_speed(c, az, th):
    """signed out-of-plane speed at PEG start relative to the target-inclination plane through the position [m/s]"""
    r = S.fly(c["veh"], c["payload"], c["lat"], az, th, c["target"])
    if "peg_start_state" not in r:
        return None, r
    rv, vv, m, t = r["peg_start_state"]
    hn, cl = W.target_plane_normal(rv, vv, c["target"]["inc"] * DEG)
    return W.dot(vv, hn), r


def match_az(c, azg, th, cnt):
    """azimuth nearest to the first guess at which the out-of-plane speed at PEG start is zero.
    Scans outwards from the guess in 0.5 deg steps (up to +-6 deg) for a sign change, refines with Brent, and
    accepts the root only if the function is really zero there (|f| < 1 m/s): the choice of "the plane closest to
    the current one" flips branch in the degenerate geometry and produces sign changes that are jumps, not roots."""
    memo = {}

    def f(az):
        key = round(az, 7)
        if key not in memo:
            cnt[0] += 1
            memo[key] = oop_speed(c, az, th)[0]
        return memo[key]
    f0 = f(azg)
    if f0 is None:
        return None
    prev = {1: (azg, f0), -1: (azg, f0)}
    for k in range(1, 13):
        for sg in (1, -1):
            a = azg + sg * 0.5 * k
            fa = f(a)
            pa, pf = prev[sg]
            prev[sg] = (a, fa)
            if fa is None or pf is None or pf * fa > 0.0:
                continue
            root = brentq(f, min(pa, a), max(pa, a), xtol=1e-4)
            if abs(f(root)) < 1.0:
                return root
    return None


def part2(job):
    name, c, south = job
    o = O.optimise(c["veh"], c["payload"], c["lat"], c["target"], southerly=south)
    azg, th0 = o["az_guess"], o["theta"]
    cnt = [0]
    azm0 = match_az(c, azg, th0, cnt)
    n_root = cnt[0]
    if azm0 is None:
        return [name, "south" if south else "north", azg, o["az"], "", o["rem_at_guess"], o["rem"], "", "", "", "", "",
                "no zero of the out-of-plane speed within guess +-6 deg", n_root]
    r_fix = S.fly(c["veh"], c["payload"], c["lat"], azm0, th0, c["target"])
    # theta_k re-optimised with the plane matching solved inside (objective is a function of theta_k only)
    cache = {}

    def J(th):
        azm = match_az(c, azg, th, cnt)
        if azm is None:
            return O.BAD
        cache[round(th, 9)] = azm
        return O.rem(c["veh"], c["payload"], c["lat"], azm, th, c["target"], {})
    thm, fm, cc = O.search_max(J, [th0 - 0.3, th0 - 0.1, th0, th0 + 0.1, th0 + 0.3], 0.002)
    azm = cache.get(round(thm, 9), azm0)
    rg = S.fly(c["veh"], c["payload"], c["lat"], azg, o["theta_at_guess"], c["target"])
    ro = S.fly(c["veh"], c["payload"], c["lat"], o["az"], o["theta"], c["target"])
    rm = S.fly(c["veh"], c["payload"], c["lat"], azm, thm, c["target"])
    return [name, "south" if south else "north", azg, o["az"], azm, o["rem_at_guess"], o["rem"], fm, r_fix["rem"], thm, th0,
            rm["plane_change_at_peg_start_deg"], "guess %.2f / optimum %.2f deg plane offset at PEG start"
            % (rg["plane_change_at_peg_start_deg"], ro["plane_change_at_peg_start_deg"]), cnt[0]]


# ---------------------------------------------------------------------------------------------- part 3
def part3(job):
    veh, payload, h, h1 = job
    tgt = dict(kind="circ", h=h * 1e3, inc=51.6, h1=(h1 * 1e3 if h1 else None))
    o = O.optimise(veh, payload, 35.0, tgt)
    if o["theta"] is None:
        return [veh, payload, h, h1 or "direct", "no feasible theta_k on the grid"]
    r = S.fly(veh, payload, 35.0, o["az"], o["theta"], tgt)
    ps = S.peg_stats(r, "burn1")
    tf = fairing_time(r)
    return [veh, payload, h, h1 or "direct", "ok", o["theta"], o["az"], r["rem"], r["rem_pct"], r["maxq"]["q"], r["t_co1"],
            tf if tf is not None else "", (tf < r["t_co1"]) if tf is not None else False, ps["iters_first"], ps["n_nonconv"],
            ps["max_rate"], ps["tgo_monotonic"], r["da"], r["de"], r["di"],
            r["burn2"]["dur"] if "burn2" in r else "", r["burn2"]["dv"] if "burn2" in r else "",
            r["stages"][0]["q"], r["peg_start"]["q"]]


# ---------------------------------------------------------------------------------------------- part 4
def part4(item):
    name, d = item
    rows = []
    r0 = S.fly(d["veh"], d["payload"], d["lat"], d["az"], d["theta"], d["target"])
    vc = sqrt(W.MU / (W.R_ALT_REF + d["target"]["h"]))
    lat = r0["ig2"]["lat"] * DEG
    su = max(-1.0, min(1.0, sin(lat) / sin(d["target"]["inc"] * DEG)))
    cu = sqrt(1.0 - su * su)
    for err in (0.3, 0.4, 0.5):
        di = []
        da = []
        for sgn in (1.0, -1.0):
            r1 = S.fly(d["veh"], d["payload"], d["lat"], d["az"], d["theta"], d["target"], oop_bias2=sgn * err * DEG)
            di.append(r1["di"] - r0["di"]); da.append(r1["da"] - r0["da"])
        bound = r0["burn2"]["dv"] * sin(err * DEG) / vc / DEG
        rows.append([name, err, r0["burn2"]["dur"], r0["burn2"]["dv"], r0["ig2"]["acc0"], r0["burn2"]["acc1"], di[0], di[1],
                     max(abs(x) for x in di), bound, bound * cu, cu, max(abs(x) for x in di) / 0.01, da[0], da[1]])
    return rows


if __name__ == "__main__":
    des = D.load()
    parts = sys.argv[1:] or ["1", "2", "3", "4"]
    if "1" in parts:
        items = [(k, des[k]) for k in ("A_500_51.6", "A_1200_97.6", "B_400_51.6", "B_GTO")]
        with Pool(4) as p:
            res = p.map(part1, items, chunksize=1)
        rows = [x for r in res for x in r]
        O.wcsv("spec_peg_convergence.csv", ["case", "variant", "status", "prop_left_kg", "first_call_iters", "first_call_converged",
                                            "calls_before_freeze", "non_converged_before_freeze", "largest_residual_of_those_mps",
                                            "mean_iters", "max_iters", "t_first_nonconv_s", "t_last_nonconv_s", "cut1_da_m",
                                            "final_da_m", "final_de", "final_di_deg"], rows)
        for r in rows:
            if len(r) < 5:
                print(r); continue
            print("%-12s %-58s | first %3d (%s) | non-converged %3d of %3d (max resid %.3f m/s) | iters mean %.1f max %d | rem %.2f"
                  % (r[0], r[1], r[4], "conv" if r[5] else "cap", r[7], r[6], r[8], r[9], r[10], r[3]))
    if "2" in parts:
        A5 = dict(veh="A", payload=300.0, lat=35.0, target=dict(kind="circ", h=500e3, inc=51.6, h1=200e3))
        A9 = dict(veh="A", payload=300.0, lat=35.0, target=dict(kind="circ", h=500e3, inc=97.6, h1=200e3))
        A35 = dict(veh="A", payload=300.0, lat=35.0, target=dict(kind="circ", h=500e3, inc=35.0, h1=200e3))
        B4 = dict(veh="B", payload=5000.0, lat=35.0, target=dict(kind="circ", h=400e3, inc=51.6, h1=200e3))
        BG = dict(veh="B", payload=1500.0, lat=5.0, target=dict(kind="ellipse", hp=250e3, ha=35786e3, inc=6.0))
        jobs = [("A 500 km 51.6", A5, False), ("A 500 km 51.6", A5, True), ("A 500 km 97.6", A9, False), ("A 500 km 97.6", A9, True),
                ("B 400 km 51.6", B4, False), ("B 400 km 51.6", B4, True), ("B GTO", BG, False), ("B GTO", BG, True),
                ("A 500 km 35.0", A35, False), ("A 500 km 35.0", A35, True)]
        with Pool(4) as p:
            rows = p.map(part2, jobs, chunksize=1)
        O.wcsv("spec_azimuth_plane_match.csv", ["case", "branch", "az_first_guess_deg", "az_optimum_deg", "az_plane_match_deg",
                                                "prop_left_first_guess_kg", "prop_left_optimum_kg", "prop_left_plane_match_kg",
                                                "prop_left_plane_match_theta_of_optimum_kg", "theta_k_plane_match_deg",
                                                "theta_k_optimum_deg", "plane_offset_at_peg_start_plane_match_deg", "note",
                                                "flights_used_for_plane_match"], rows)
        for r in rows:
            if r[4] == "":
                print("%-14s %-5s guess %.3f opt %.3f | %s" % (r[0], r[1], r[2], r[3], r[12])); continue
            print("%-14s %-5s az guess %8.3f opt %8.3f match %8.3f | rem guess %8.2f opt %8.2f match %8.2f (loss %.2f kg; guess loss %.2f) | theta %.3f vs %.3f | %s | %d flights"
                  % (r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[6] - r[7], r[6] - r[5], r[9], r[10], r[12], r[13]))
    if "3" in parts:
        jobs = []
        for veh, pl in (("A", 300.0), ("B", 5000.0)):
            for h in (200, 250, 300):
                jobs.append((veh, pl, h, None))
            for h in (250, 300):
                for h1 in (150, 200):
                    jobs.append((veh, pl, h, h1))
        with Pool(4) as p:
            rows = p.map(part3, jobs, chunksize=1)
        O.wcsv("spec_direct_insertion.csv", ["veh", "payload_kg", "target_alt_km", "h1_km", "status", "theta_k_deg", "azimuth_deg",
                                             "prop_left_kg", "prop_left_pct", "max_q_Pa", "t_cutoff1_s", "t_fairing_drop_s",
                                             "fairing_dropped_before_cutoff1", "peg_first_iters", "peg_nonconverged",
                                             "peg_max_rate_dps", "tgo_monotonic", "final_da_m", "final_de", "final_di_deg",
                                             "burn2_dur_s", "burn2_dv_mps", "q_at_stage1_burnout_Pa", "q_at_peg_start_Pa"], rows)
        for r in rows:
            if len(r) < 6:
                print(r); continue
            print("%s %5.0f kg -> %3d km, h1 %-6s | rem %8.2f kg (%.2f%%) | theta %.3f | maxq %.1f kPa | fairing %s s (cut1 %.1f) | PEG first %d nonconv %d rate %.2f mono %s | da %+.2f de %.2e | burn2 %s s"
                  % (r[0], r[1], r[2], r[3], r[7], r[8], r[5], r[9] / 1e3, ("%.1f" % r[11]) if r[11] != "" else "none", r[10], r[13], r[14], r[15], r[16],
                     r[17], r[18], ("%.2f" % r[20]) if r[20] != "" else "-"))
    if "4" in parts:
        items = [(k, v) for k, v in des.items() if v["target"]["kind"] == "circ"]
        with Pool(4) as p:
            res = p.map(part4, items, chunksize=1)
        rows = [x for r in res for x in r]
        O.wcsv("spec_burn2_out_of_plane.csv", ["case", "error_deg", "burn2_dur_s", "burn2_dv_mps", "acc_start_mps2", "acc_end_mps2",
                                               "delta_i_plus_deg", "delta_i_minus_deg", "abs_delta_i_deg", "bound_dv_sin_over_vc_deg",
                                               "bound_times_cos_u_deg", "cos_u", "fraction_of_0p01deg", "delta_a_plus_m",
                                               "delta_a_minus_m"], rows)
        for r in rows:
            print("%-12s err %.2f deg | burn2 %.2f s dv %.1f m/s acc %.1f-%.1f | |di| %.5f deg (%.0f%% of 0.01) | bound %.5f, x cos u %.5f (cos u %.3f) | da %+.0f/%+.0f m"
                  % (r[0], r[1], r[2], r[3], r[4], r[5], r[8], 100 * r[12], r[9], r[10], r[11], r[13], r[14]))
