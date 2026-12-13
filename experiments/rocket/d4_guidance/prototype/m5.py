"""m5.py - M5 largest payload: bisection on the payload mass with (theta_k, azimuth) re-optimised at every step.
A: 300/500/800/1200 km x 51.6/97.6 deg, nearest 5 kg; B: LEO 400 km 51.6 deg and GTO, nearest 50 kg."""
import sys
from multiprocessing import Pool

import world as W
import sim as S
import opt as O


def rem_opt(veh, payload, lat, tgt, cache, south=False):
    key = round(payload, 6)
    if key not in cache:
        o = O.optimise(veh, payload, lat, tgt, southerly=south)
        cache[key] = o
    return cache[key]


def run(job):
    name, veh, lat, tgt, step, p_lo, p_hi, south = job
    cache = {}
    n_eval = 0

    def f(p):
        o = rem_opt(veh, p, lat, tgt, cache, south)
        return o["rem"] if o["theta"] is not None else -1e6
    # bracket on the step grid
    lo, hi = p_lo, p_hi
    flo, fhi = f(lo), f(hi)
    while fhi >= 0:
        lo, flo = hi, fhi
        hi = hi + 10 * step
        fhi = f(hi)
    while flo < 0:
        hi, fhi = lo, flo
        lo = max(lo - 10 * step, 0.0)
        flo = f(lo)
        if lo == 0.0 and flo < 0:
            return [name, veh, tgt.get("h", tgt.get("ha")) / 1e3, tgt["inc"], tgt.get("h1", ""), "not reachable even with zero payload"]
    # bisection on multiples of step
    while hi - lo > step + 1e-9:
        mid = round(((lo + hi) / 2) / step) * step
        if mid <= lo or mid >= hi:
            mid = lo + step
        fm = f(mid)
        if fm >= 0:
            lo, flo = mid, fm
        else:
            hi, fhi = mid, fm
    n_eval = sum(c["n_eval"] for c in cache.values())
    # continuous zero by linear interpolation between the two neighbouring grid points
    p0 = lo + (hi - lo) * flo / (flo - fhi)
    o = cache[round(lo, 6)]
    r = S.fly(veh, lo, lat, o["az"], o["theta"], tgt)
    ps = S.peg_stats(r, "burn1")
    o300 = None
    return [name, veh, tgt.get("h", tgt.get("ha")) / 1e3, tgt["inc"], (tgt.get("h1") or 0) / 1e3, "ok", lo, flo, hi, fhi, p0,
            (flo - fhi) / (hi - lo), o["theta"], o["az"], r["maxq"]["q"], r["rem_dv"], ps["iters_first"], ps["n_nonconv"], ps["max_rate"],
            r["da"], r["de"], r["di"], r["t_final"], len(cache), n_eval,
            r["burn2"]["dur"] if "burn2" in r else "", r["burn2"]["dv"] if "burn2" in r else ""]


HDR = ["case", "vehicle", "target_alt_km", "inclination_deg", "h1_km", "status", "max_payload_kg", "prop_left_at_max_kg",
       "next_payload_kg", "prop_left_at_next_kg", "payload_at_zero_margin_kg", "kg_propellant_per_kg_payload",
       "theta_k_deg", "azimuth_deg", "max_q_Pa", "prop_left_dv_mps", "peg_first_iters", "peg_nonconv", "peg_max_rate_dps",
       "final_da_m", "final_de", "final_di_deg", "t_final_s", "n_payload_points", "n_trajectory_evaluations",
       "burn2_dur_s", "burn2_dv_mps"]

if __name__ == "__main__":
    jobs = []
    for h1 in (200e3, 150e3):
        for h in (300e3, 500e3, 800e3, 1200e3):
            for inc in (51.6, 97.6):
                jobs.append(("A %d km %.1f deg h1 %d" % (h / 1e3, inc, h1 / 1e3), "A", 35.0, dict(kind="circ", h=h, inc=inc, h1=h1), 5.0, 300.0, 500.0, False))
        jobs.append(("B 400 km 51.6 deg h1 %d" % (h1 / 1e3), "B", 35.0, dict(kind="circ", h=400e3, inc=51.6, h1=h1), 50.0, 5000.0, 7000.0, False))
    jobs.append(("B GTO 250x35786 km 6 deg", "B", 5.0, dict(kind="ellipse", hp=250e3, ha=35786e3, inc=6.0), 50.0, 1500.0, 2500.0, False))
    jobs.append(("A 500 km 97.6 deg h1 200 south", "A", 35.0, dict(kind="circ", h=500e3, inc=97.6, h1=200e3), 5.0, 300.0, 500.0, True))
    jobs.append(("A 500 km 51.6 deg h1 200 south", "A", 35.0, dict(kind="circ", h=500e3, inc=51.6, h1=200e3), 5.0, 300.0, 500.0, True))
    with Pool(4) as p:
        rows = p.map(run, jobs, chunksize=1)
    O.wcsv("m5_max_payload.csv", HDR, rows)
    for r in rows:
        if len(r) < 10:
            print(r); continue
        d = dict(zip(HDR, r))
        print("%-32s max payload %6.0f kg (left %7.2f kg) | next %6.0f kg (left %8.2f kg) | zero margin at %7.1f kg | %.3f kg prop per kg payload | theta %.3f az %.3f maxq %.0f | peg it %s nonconv %s rate %.3f | de %.2e di %+.5f | payload points %d, evaluations %d"
              % (d["case"], d["max_payload_kg"], d["prop_left_at_max_kg"], d["next_payload_kg"], d["prop_left_at_next_kg"], d["payload_at_zero_margin_kg"],
                 d["kg_propellant_per_kg_payload"], d["theta_k_deg"], d["azimuth_deg"], d["max_q_Pa"], d["peg_first_iters"], d["peg_nonconv"], d["peg_max_rate_dps"],
                 d["final_de"], d["final_di_deg"], d["n_payload_points"], d["n_trajectory_evaluations"]))
