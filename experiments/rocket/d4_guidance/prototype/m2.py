"""m2.py - M2 pitch-over search: remaining propellant as a function of theta_k on a fine grid,
what happens outside the feasible band, flatness of the optimum, small-scale noise, and the
Ares-I form (pitch rate held until q = 150 psf)."""
from multiprocessing import Pool

import world as W
import sim as S
import opt as O
from cases import CASES, load_nominal


def one(job):
    name, x, kw, az = job
    c = CASES[name]
    if kw.get("kick_mode") == "rate_q":
        r = S.fly(c["veh"], c["payload"], c["lat"], az, 0.0, c["target"], kick_rate=x, **{k: v for k, v in kw.items()})
    else:
        r = S.fly(c["veh"], c["payload"], c["lat"], az, x, c["target"], **kw)
    st = {s.get("name"): s for s in r["stages"]}
    bo = st.get("burnout_stage1", {})
    ps = S.peg_stats(r, "burn1") if r["peg"] else {}
    if r["fail"]:
        status = r["fail"]
    elif r["rem"] < 0:
        status = "short"
    else:
        status = "ok"
    last = r["stages"][-1] if r["stages"] else {}
    return [name, x, status, r.get("rem", ""), bo.get("alt", ""), bo.get("v", ""), bo.get("fpa", ""), bo.get("q", ""),
            r["maxq"]["q"], r.get("t_co1", ""), ps.get("iters_first", ""), ps.get("n_nonconv", ""), ps.get("max_rate", ""),
            ps.get("ang_vair", ""), r.get("da", ""), r.get("de", ""), r.get("di", ""),
            last.get("name", ""), last.get("t", ""), last.get("alt", ""), r.get("kick_angle_end", ""), r.get("aoa_at_switch", ""),
            r.get("t_gt", ""), ps.get("t_max_rate", ""), ps.get("n_miss_gt_1", ""), ps.get("tgo_monotonic", "")]


HDR = ["case", "theta_k_deg_or_rate_dps", "status", "prop_left_kg", "s1_burnout_alt_m", "s1_burnout_v_mps", "s1_burnout_fpa_deg",
       "s1_burnout_q_Pa", "max_q_Pa", "t_cutoff1_s", "peg_first_call_iters", "peg_nonconverged_calls", "peg_max_rate_dps",
       "first_cmd_angle_to_vair_deg", "final_da_m", "final_de", "final_di_deg", "last_recorded_event", "last_event_t_s",
       "last_event_alt_m", "ares_kick_angle_end_deg", "ares_aoa_at_switch_deg", "t_gravity_turn_start_s",
       "t_of_peg_max_rate_s", "peg_calls_with_miss_gt_1mps", "tgo_monotonic"]


def analyse(rows, tol_kg):
    """rows of one case sorted by x.  returns summary dict"""
    ok = [(r[1], r[3]) for r in rows if r[2] == "ok"]
    alln = [(r[1], r[3]) for r in rows if r[2] in ("ok", "short")]
    out = {}
    if not ok:
        return {"n_ok": 0}
    xb, fb = max(ok, key=lambda p: p[1])
    out.update(n_ok=len(ok), x_lo=min(p[0] for p in ok), x_hi=max(p[0] for p in ok), x_best=xb, f_best=fb)
    near = [p[0] for p in ok if p[1] >= fb - tol_kg]
    out.update(near_lo=min(near), near_hi=max(near))
    # local maxima among the orbit-reaching points (including the "short" ones, which are a smooth continuation)
    f = [p[1] for p in alln]
    nmax = sum(1 for i in range(1, len(f) - 1) if f[i] > f[i - 1] and f[i] >= f[i + 1])
    out["n_local_max"] = nmax
    # roughness: largest second difference relative to a 3-point smooth (kg)
    d2 = [abs(f[i + 1] - 2 * f[i] + f[i - 1]) for i in range(1, len(f) - 1)]
    out["max_second_diff"] = max(d2) if d2 else 0.0
    out["contiguous"] = all(abs((alln[i + 1][0] - alln[i][0]) - (alln[1][0] - alln[0][0])) < 1e-9 for i in range(len(alln) - 1))
    return out


def main():
    nom = load_nominal()
    grid = [round(0.2 + 0.05 * i, 4) for i in range(157)]      # 0.20 .. 8.00 deg
    jobs = []
    for name in CASES:
        az = nom[name]["az"]
        for th in grid:
            jobs.append((name, th, {}, az))
    with Pool(4) as p:
        rows = p.map(one, jobs, chunksize=8)
    O.wcsv("m2_theta_scan.csv", HDR, rows)
    print("== theta_k scan, baseline, step 0.05 deg")
    summ = []
    for name in CASES:
        rr = [r for r in rows if r[0] == name]
        tol = 1.0 if name.startswith("A") else 10.0
        a = analyse(rr, tol)
        print(name, a)
        # status bands
        bands = []
        cur = None
        for r in rr:
            if cur is None or r[2] != cur[0]:
                cur = [r[2], r[1], r[1]]
                bands.append(cur)
            else:
                cur[2] = r[1]
        print("   bands:", "; ".join("%s %.2f-%.2f" % (b[0], b[1], b[2]) for b in bands))
        for r in rr[::5]:
            print("   th %.2f %-22s rem %9s | s1 bo alt %7.1f km fpa %6.2f v %7.1f q %8.1f | maxq %7.0f | it1 %3s nonconv %4s rate %6s at t %6s, miss>1: %3s, tgo mono %s | last %s t %s alt %s"
                  % (r[1], r[2], ("%.2f" % r[3]) if r[3] != "" else "-", (r[4] or 0) / 1e3, r[6] or 0, r[5] or 0, r[7] or 0, r[8],
                     r[10], r[11], ("%.3f" % r[12]) if r[12] != "" else "-", ("%.0f" % r[23]) if r[23] not in ("", None) else "-", r[24], r[25], r[17], ("%.1f" % r[18]) if r[18] != "" else "-",
                     ("%.1f km" % (r[19] / 1e3)) if r[19] != "" else "-"))
        summ.append([name, "baseline step 0.05", a.get("n_ok"), a.get("x_lo"), a.get("x_hi"), a.get("x_best"), a.get("f_best"),
                     a.get("near_lo"), a.get("near_hi"), a.get("n_local_max"), a.get("max_second_diff"),
                     "; ".join("%s %.2f-%.2f" % (b[0], b[1], b[2]) for b in bands)])
    # ---- very fine scan around the optimum: small-scale noise
    jobs = []
    for name in CASES:
        az = nom[name]["az"]; th0 = nom[name]["theta"]
        for i in range(-100, 101):
            jobs.append((name, th0 + 0.002 * i, {}, az))
    with Pool(4) as p:
        rows2 = p.map(one, jobs, chunksize=8)
    O.wcsv("m2_theta_fine.csv", HDR, rows2)
    print("== fine scan, step 0.002 deg, +-0.2 deg around the optimum")
    for name in CASES:
        rr = [r for r in rows2 if r[0] == name and r[2] in ("ok", "short")]
        f = [r[3] for r in rr]; x = [r[1] for r in rr]
        nmax = sum(1 for i in range(1, len(f) - 1) if f[i] > f[i - 1] and f[i] >= f[i + 1])
        # residual about a local quadratic fit (numpy)
        import numpy as np
        co = np.polyfit(np.array(x) - x[len(x) // 2], np.array(f), 4)
        res = np.array(f) - np.polyval(co, np.array(x) - x[len(x) // 2])
        d1 = [f[i + 1] - f[i] for i in range(len(f) - 1)]
        ib = max(range(len(f)), key=lambda i: f[i])
        th0 = nom[name]["theta"]
        def at(dx):
            j = min(range(len(x)), key=lambda i: abs(x[i] - (th0 + dx)))
            return f[j] - f[ib]
        print("  %s: n %d, local maxima %d, best %.3f kg at %.4f deg, residual about quartic fit rms %.4f kg max %.4f kg, largest step between neighbours %.4f kg"
              % (name, len(f), nmax, f[ib], x[ib], float(np.sqrt(np.mean(res ** 2))), float(np.max(np.abs(res))), max(abs(d) for d in d1)))
        print("     loss at -0.2 %.3f, -0.1 %.3f, -0.05 %.3f, +0.05 %.3f, +0.1 %.3f, +0.2 %.3f kg | curvature %.1f kg/deg^2"
              % (at(-0.2), at(-0.1), at(-0.05), at(0.05), at(0.1), at(0.2), 2 * co[2]))
        summ.append([name, "fine step 0.002", len(f), x[0], x[-1], x[ib], f[ib], "", "", nmax, float(np.max(np.abs(res))),
                     "loss at -0.2/-0.1/+0.1/+0.2 deg: %.3f/%.3f/%.3f/%.3f kg; curvature %.1f kg/deg^2" % (at(-0.2), at(-0.1), at(0.1), at(0.2), 2 * co[2])])
    # ---- variants: no r_bias ; kick rate 0.5 and 2 deg/s ; v_vert 30/60
    variants = [("no r_bias", dict(peg_rbias=False)), ("kick rate 0.5 deg/s", dict(kick_rate=0.5)), ("kick rate 2 deg/s", dict(kick_rate=2.0)),
                ("v_vert 20 m/s", dict(v_vert=20.0)), ("v_vert 80 m/s", dict(v_vert=80.0))]
    g2 = [round(0.2 + 0.1 * i, 4) for i in range(279)]   # to 28 deg (needed for the slow kick rate / high v_vert)
    jobs = []
    for name in CASES:
        az = nom[name]["az"]
        for lab, kw in variants:
            for th in g2:
                jobs.append((name, th, kw, az))
    with Pool(4) as p:
        rows3 = p.map(one, jobs, chunksize=8)
    out3 = []
    k = 0
    print("== variants (step 0.1 deg)")
    for name in CASES:
        tol = 1.0 if name.startswith("A") else 10.0
        for lab, kw in variants:
            rr = rows3[k:k + len(g2)]; k += len(g2)
            for r in rr:
                out3.append([lab] + r)
            a = analyse(rr, tol)
            print("  %-10s %-22s feasible %.2f-%.2f best %.2f kg at %.2f deg, within tol %.2f-%.2f, local maxima %s"
                  % (name, lab, a.get("x_lo", 0), a.get("x_hi", 0), a.get("f_best", 0), a.get("x_best", 0), a.get("near_lo", 0), a.get("near_hi", 0), a.get("n_local_max")))
            summ.append([name, lab + " (step 0.1)", a.get("n_ok"), a.get("x_lo"), a.get("x_hi"), a.get("x_best"), a.get("f_best"),
                         a.get("near_lo"), a.get("near_hi"), a.get("n_local_max"), a.get("max_second_diff"), ""])
    O.wcsv("m2_variants.csv", ["variant"] + HDR, out3)
    # ---- Ares I form: pitch rate held until q = 150 psf, then gravity turn
    rates = [round(0.01 + 0.005 * i, 4) for i in range(399)]    # 0.01 .. 2.00 deg/s
    jobs = []
    for name in CASES:
        az = nom[name]["az"]
        for rt in rates:
            jobs.append((name, rt, dict(kick_mode="rate_q"), az))
    with Pool(4) as p:
        rows4 = p.map(one, jobs, chunksize=8)
    O.wcsv("m2_ares_form.csv", HDR, rows4)
    print("== Ares I form: scan of the pitch rate [deg/s]")
    for name in CASES:
        rr = [r for r in rows4 if r[0] == name]
        tol = 1.0 if name.startswith("A") else 10.0
        a = analyse(rr, tol)
        print(name, a)
        bands = []
        cur = None
        for r in rr:
            if cur is None or r[2] != cur[0]:
                cur = [r[2], r[1], r[1]]
                bands.append(cur)
            else:
                cur[2] = r[1]
        print("   bands:", "; ".join("%s %.3f-%.3f" % (b[0], b[1], b[2]) for b in bands))
        best = max([r for r in rr if r[2] == "ok"], key=lambda r: r[3], default=None)
        if best:
            print("   best: rate %.3f deg/s rem %.2f kg, kick angle at switch %.2f deg, aoa at switch %.2f deg, t switch %.1f s, maxq %.0f Pa"
                  % (best[1], best[3], best[20], best[21], best[22], best[8]))
        summ.append([name, "Ares form (rate scan 0.005 deg/s)", a.get("n_ok"), a.get("x_lo"), a.get("x_hi"), a.get("x_best"), a.get("f_best"),
                     a.get("near_lo"), a.get("near_hi"), a.get("n_local_max"), a.get("max_second_diff"),
                     "; ".join("%s %.3f-%.3f" % (b[0], b[1], b[2]) for b in bands)])
    O.wcsv("m2_summary.csv", ["case", "scan", "n_ok", "feasible_lo", "feasible_hi", "x_best", "prop_left_best_kg",
                              "within_tol_lo", "within_tol_hi", "n_local_maxima", "max_second_difference_kg", "bands_or_notes"], summ)


if __name__ == "__main__":
    main()
