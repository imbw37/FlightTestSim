"""m7.py - M7 accuracy: terminal errors for all design cases with Kepler / J2-aware PEG prediction,
effect of the guidance period and of the freeze threshold, and what limits da for GTO."""
from multiprocessing import Pool

import world as W
import sim as S
import opt as O
import design as D


def flyd(d, **kw):
    return S.fly(d["veh"], d["payload"], d["lat"], d["az"], d["theta"], d["target"], **kw)


def last_rate(r, tag, window=20.0):
    log = [p for p in r["peg"] if p["tag"] == tag]
    return max([p["rate"] for p in log if p["tgo"] < window and not p["frozen"]], default=0.0), \
        max([p["jump"] for p in log if p["tgo"] < window and not p["frozen"]], default=0.0)


def row_basic(r):
    e1 = r["err1"]
    apo = r.get("apo", {})
    return [r["rem"], e1["da"], e1["de"], e1["di"], e1["dr"], e1["dv"], e1["dfpa"], apo.get("dr", ""), r.get("burn2_mode", ""),
            r["da"], r["de"], r["di"]]


BASIC = ["prop_left_kg", "cut1_da_m", "cut1_de", "cut1_di_deg", "cut1_dr_m", "cut1_dv_mps", "cut1_dfpa_deg",
         "apogee_radius_minus_rc_m", "burn2_mode", "final_da_m", "final_de", "final_di_deg"]


def part_a(item):
    name, d = item
    rows = []
    for g in ("kepler", "j2"):
        r = flyd(d, peg_grav=g)
        rows.append([name, g] + (row_basic(r) if not r["fail"] else ["FAIL " + r["fail"]]))
    # vehicle without J2 and Kepler prediction (model-consistent reference)
    r = flyd(d, peg_grav="kepler", j2=False)
    rows.append([name, "kepler, vehicle without J2"] + (row_basic(r) if not r["fail"] else ["FAIL " + r["fail"]]))
    for g in ("kepler", "j2"):
        r = flyd(d, peg_grav=g, cut_mode="energy")
        rows.append([name, g + " + energy cutoff"] + (row_basic(r) if not r["fail"] else ["FAIL " + r["fail"]]))
    return rows


def part_b(item):
    name, d = item
    rows = []
    for tg in (0.1, 0.5, 1.0, 2.0):
        for g in ("kepler", "j2"):
            r = flyd(d, Tg=tg, h_vac=min(0.5, tg), peg_grav=g)
            rt, jp = last_rate(r, "burn1")
            rows.append([name, tg, g] + row_basic(r) + [rt, jp])
        for g in ("kepler", "j2"):
            r = flyd(d, Tg=tg, h_vac=min(0.5, tg), peg_grav=g, peg_term_hold=False)
            rt, jp = last_rate(r, "burn1")
            rows.append([name, tg, g + " (no terminal hold)"] + row_basic(r) + [rt, jp])
        r = flyd(d, Tg=tg, h_vac=min(0.5, tg), peg_grav="kepler", cut_mode="energy")
        rt, jp = last_rate(r, "burn1")
        rows.append([name, tg, "kepler + energy cutoff"] + row_basic(r) + [rt, jp])
    return rows


def part_c(item):
    name, d = item
    rows = []
    for es in (1.0, 2.0, 3.0, 5.0, 10.0, 20.0, 40.0):
        r = flyd(d, eps_steer=es)
        rt, jp = last_rate(r, "burn1")
        rows.append([name, "steer_freeze", es, 1.0] + row_basic(r) + [rt, jp])
    for ec in (1.0, 2.0, 5.0, 10.0, 20.0):
        for g in ("j2", "kepler"):
            r = flyd(d, eps_steer=max(5.0, ec), eps_cut=ec, peg_grav=g)
            rt, jp = last_rate(r, "burn1")
            rows.append([name, "cutoff_time_fixed_at(%s)" % g, max(5.0, ec), ec] + row_basic(r) + [rt, jp])
    return rows


def part_d(d):
    """GTO: what limits da"""
    rows = []
    tgt = d["target"]
    rp = W.R_ALT_REF + tgt["hp"]; ra = W.R_ALT_REF + tgt["ha"]
    a_t = 0.5 * (rp + ra)
    vp = (2 * W.MU * ra / (rp * (rp + ra))) ** 0.5
    dadv = 2 * a_t * a_t * vp / W.MU
    dadr = 2 * (a_t / rp) ** 2
    for label, kw in [("baseline", {}), ("kepler prediction", dict(peg_grav="kepler")),
                      ("cutoff +1 ms", dict(cut_dt=1e-3)), ("cutoff -1 ms", dict(cut_dt=-1e-3)),
                      ("cutoff +10 ms", dict(cut_dt=1e-2)), ("cutoff -10 ms", dict(cut_dt=-1e-2)),
                      ("cutoff +0.25 s (half of a 0.5 s step)", dict(cut_dt=0.25)),
                      ("cutoff +0.05 s (half of a 0.1 s step)", dict(cut_dt=0.05)),
                      ("Tg 0.1 s", dict(Tg=0.1, h_vac=0.1)), ("Tg 2 s", dict(Tg=2.0)),
                      ("steer never frozen (eps 1 s)", dict(eps_steer=1.0)),
                      ("steer frozen at 20 s", dict(eps_steer=20.0)),
                      ("cutoff time fixed at t_go 5 s", dict(eps_cut=5.0)),
                      ("cutoff time fixed at t_go 20 s", dict(eps_cut=20.0, eps_steer=20.0)),
                      ("no r_bias", dict(peg_rbias=False)),
                      ("PEG tol 1 m/s", dict(peg_tol=1.0)), ("one pass per call", dict(peg_max_iter=1)),
                      ("no terminal hold", dict(peg_term_hold=False)),
                      ("no terminal hold, kepler", dict(peg_term_hold=False, peg_grav="kepler")),
                      ("no terminal hold, kepler, Tg 0.1 s", dict(peg_term_hold=False, peg_grav="kepler", Tg=0.1, h_vac=0.1)),
                      ("kepler, steer frozen at 2 s", dict(peg_grav="kepler", eps_steer=2.0)),
                      ("kepler, steer frozen at 10 s", dict(peg_grav="kepler", eps_steer=10.0)),
                      ("energy cutoff", dict(cut_mode="energy")),
                      ("energy cutoff, kepler", dict(cut_mode="energy", peg_grav="kepler")),
                      ("thrust pitch error +0.1 deg", dict(att_bias1=("pitch", 0.1 * W.DEG))),
                      ("thrust pitch error +0.5 deg", dict(att_bias1=("pitch", 0.5 * W.DEG))),
                      ("thrust yaw error +0.5 deg", dict(att_bias1=("yaw", 0.5 * W.DEG))),
                      ("thrust pitch error +0.5 deg, energy cutoff", dict(att_bias1=("pitch", 0.5 * W.DEG), cut_mode="energy")),
                      ("thrust yaw error +0.5 deg, energy cutoff", dict(att_bias1=("yaw", 0.5 * W.DEG), cut_mode="energy"))]:
        r = flyd(d, **kw)
        e1 = r["err1"]
        acc = r["stages"][-1]["thr_acc"]
        rows.append(["B_GTO", label, r["rem"], r["da"], r["de"], r["di"], e1["dr"], e1["dv"], e1["dfpa"],
                     dadr * e1["dr"], dadv * e1["dv"], acc, dadv, dadr, r["cut1_thrust_vel_angle_deg"], r["t_co1"]])
    return rows


def main():
    des = D.load()
    items = list(des.items())
    with Pool(4) as p:
        ra = p.map(part_a, items)
        m1 = [(k, des[k]) for k in ("A_500_51.6", "B_400_51.6", "B_GTO")]
        rb = p.map(part_b, m1)
        rc = p.map(part_c, m1)
    rows = [x for rr in ra for x in rr]
    O.wcsv("m7_cases.csv", ["case", "peg_gravity_prediction"] + BASIC, rows)
    print("== part A: all cases, Kepler vs J2-aware prediction (vehicle in J2 gravity)")
    for r in rows:
        if len(r) < 6:
            print(r); continue
        print("%-12s %-27s rem %8.2f | cut1: da %+9.2f m de %+.2e di %+.5f deg (dr %+7.2f m dv %+.4f m/s dfpa %+.5f) | apo dr %8s | final: da %+9.2f m de %+.3e di %+.5f deg  [%s]"
              % (r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], ("%.0f" % r[9]) if r[9] != "" else "-", r[11], r[12], r[13], r[10]))
    rows = [x for rr in rb for x in rr]
    O.wcsv("m7_period.csv", ["case", "Tg_s", "peg_gravity_prediction"] + BASIC + ["max_rate_last20s_dps", "max_jump_last20s_deg"], rows)
    print("== part B: guidance period")
    for r in rows:
        print("%-12s Tg %.1f %-26s rem %8.2f | cut1: da %+9.3f m de %+.2e di %+.6f (dr %+7.3f dv %+.5f) | final: da %+9.3f de %+.3e di %+.6f | last-20s rate %.3f jump %.4f"
              % (r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[12], r[13], r[14], r[15], r[16]))
    rows = [x for rr in rc for x in rr]
    O.wcsv("m7_freeze.csv", ["case", "what", "eps_steer_s", "eps_cut_s"] + BASIC + ["max_rate_last20s_dps", "max_jump_last20s_deg"], rows)
    print("== part C: freeze thresholds")
    for r in rows:
        print("%-12s %-28s eps_steer %5.1f eps_cut %5.1f rem %8.2f | cut1: da %+9.3f m de %+.2e di %+.6f (dr %+8.3f dv %+.5f dfpa %+.5f) | final: da %+9.3f de %+.3e di %+.6f | last-20s rate %.3f jump %.4f"
              % (r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[13], r[14], r[15], r[16], r[17]))
    rows = part_d(des["B_GTO"])
    O.wcsv("m7_gto_limits.csv", ["case", "variant", "prop_left_kg", "da_m", "de", "di_deg", "dr_m", "dv_mps", "dfpa_deg",
                                 "da_from_dr_m", "da_from_dv_m", "thrust_acc_at_cutoff_mps2", "da_per_mps_m", "da_per_m_radius",
                                 "angle_thrust_to_velocity_at_cutoff_deg", "t_cutoff_s"], rows)
    print("== part D: GTO limits  (da/dv = %.1f m per m/s, da/dr = %.2f)" % (rows[0][12], rows[0][13]))
    for r in rows:
        print("  %-44s rem %8.2f da %+11.2f m de %+.3e di %+.6f | dr %+8.3f m dv %+.5f m/s dfpa %+.6f | da from dr %+9.2f, from dv %+9.2f | acc %.2f | thrust-vel angle %.2f deg | t_co %.4f"
              % (r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11], r[14], r[15]))


if __name__ == "__main__":
    main()
