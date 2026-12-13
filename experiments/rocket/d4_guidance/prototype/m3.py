"""m3.py - M3 launch azimuth: first guess (REFERENCES 5.2) against the optimum, northerly / southerly branches,
and the degenerate case inclination = latitude."""
from math import asin, cos, sin, log, sqrt, atan2, pi
from multiprocessing import Pool

import world as W
import sim as S
import opt as O

H1 = 200e3
CASES = [
    ("A 500km i51.6 north", "A", 300.0, 35.0, dict(kind="circ", h=500e3, inc=51.6, h1=H1), False),
    ("A 500km i51.6 south", "A", 300.0, 35.0, dict(kind="circ", h=500e3, inc=51.6, h1=H1), True),
    ("A 500km i97.6 north", "A", 300.0, 35.0, dict(kind="circ", h=500e3, inc=97.6, h1=H1), False),
    ("A 500km i97.6 south", "A", 300.0, 35.0, dict(kind="circ", h=500e3, inc=97.6, h1=H1), True),
    ("A 500km i35.0 north branch", "A", 300.0, 35.0, dict(kind="circ", h=500e3, inc=35.0, h1=H1), False),
    ("A 500km i35.0 south branch", "A", 300.0, 35.0, dict(kind="circ", h=500e3, inc=35.0, h1=H1), True),
    ("A 500km i=geocentric lat (34.819)", "A", 300.0, 35.0, dict(kind="circ", h=500e3, inc=None, h1=H1), False),
    ("A 500km i34.0 (below latitude)", "A", 300.0, 35.0, dict(kind="circ", h=500e3, inc=34.0, h1=H1), False),
    ("B 400km i51.6 north", "B", 5000.0, 35.0, dict(kind="circ", h=400e3, inc=51.6, h1=H1), False),
    ("B 400km i51.6 south", "B", 5000.0, 35.0, dict(kind="circ", h=400e3, inc=51.6, h1=H1), True),
    ("B GTO i6 lat5 north branch", "B", 1500.0, 5.0, dict(kind="ellipse", hp=250e3, ha=35786e3, inc=6.0), False),
    ("B GTO i6 lat5 south branch", "B", 1500.0, 5.0, dict(kind="ellipse", hp=250e3, ha=35786e3, inc=6.0), True),
]


def lat_gc(lat):
    r, up, e, n = W.site_frame(lat)
    return asin(r[2] / W.norm(r)) / W.DEG


def info(r, veh):
    if r["fail"]:
        return [r["fail"]] + [""] * 9
    ps = S.peg_stats(r, "burn1")
    return ["ok" if r["rem"] >= 0 else "short", r["rem"], r["plane_change_at_peg_start_deg"], r["losses1"]["steer_rel"],
            ps["max_rate"], ps["n_nonconv"], r["di"], r["da"], r["de"], r.get("plane_clamped")]


def run(c):
    name, veh, payload, lat, tgt, south = c
    tgt = dict(tgt)
    if tgt["inc"] is None:
        tgt["inc"] = lat_gc(lat)
    g = O.first_azimuth(lat, tgt, south)
    notes = ""
    if g is None:
        az0 = 90.0
        az_in = float("nan")
        notes = "no azimuth solution (inclination below the geocentric latitude): first guess set to due east"
    else:
        az_in, az0 = g
    # variant first guesses
    if tgt["kind"] == "circ":
        rc = W.R_ALT_REF + tgt["h"]; r1 = W.R_ALT_REF + tgt["h1"]
        vt = sqrt(2 * W.MU * rc / (r1 * (r1 + rc)))
    else:
        rp = W.R_ALT_REF + tgt["hp"]; ra = W.R_ALT_REF + tgt["ha"]
        vt = sqrt(2 * W.MU * ra / (rp * (rp + ra)))
    sgd = cos(tgt["inc"] * W.DEG) / cos(lat * W.DEG)
    if abs(sgd) <= 1:
        ai = asin(sgd)
        if south:
            ai = pi - ai
        ve = W.OMEGA * W.norm(W.site_frame(lat)[0][:2] + (0.0,))
        az_gd = (atan2(vt * sin(ai) - ve, vt * cos(ai)) / W.DEG) % 360.0
    else:
        az_gd = float("nan")
    vehobj = W.vehicle_A(payload) if veh == "A" else W.vehicle_B(payload)
    last = vehobj.stages[-1]
    mf = last.dry + payload
    n_eval = 0
    # 1. theta_k at the first-guess azimuth
    th0, f0, c0 = O.search_max(lambda x: O.rem(veh, payload, lat, az0, x, tgt, {}), O.THETA_GRID, 0.002)
    n_eval += len(c0.hist)
    if th0 is None:
        return [name, veh, tgt["inc"], az_in, az0, az_gd, "no feasible theta_k at the first guess", notes], []
    # 2. alternate azimuth / theta_k searches
    th, az, f = th0, az0, f0
    spans = [(-8.0, -4.0, -2.0, 0.0, 2.0, 4.0, 8.0), (-1.0, -0.5, 0.0, 0.5, 1.0), (-0.2, -0.1, 0.0, 0.1, 0.2)]
    hist = []
    for sp in spans:
        a2, f2, c2 = O.search_max(lambda a: O.rem(veh, payload, lat, a, th, tgt, {}), [az + d for d in sp], 0.005)
        n_eval += len(c2.hist)
        if f2 > f:
            az, f = a2, f2
        t2, f3, c3 = O.search_max(lambda x: O.rem(veh, payload, lat, az, x, tgt, {}), [th + d for d in (-0.3, -0.1, 0.0, 0.1, 0.3)], 0.002)
        n_eval += len(c3.hist)
        if f3 > f:
            th, f = t2, f3
        hist.append((az, th, f))
    r0 = S.fly(veh, payload, lat, az0, th0, tgt)
    r1 = S.fly(veh, payload, lat, az, th, tgt)
    dv = last.vex * log((mf + f) / (mf + f0))
    row = [name, veh, tgt["inc"], az_in, az0, az_gd, "ok", notes, th0, f0, az, th, f, f - f0, dv, az - az0, n_eval,
           hist[0][2] - f0, hist[1][2] - hist[0][2], hist[2][2] - hist[1][2]] + info(r0, veh) + info(r1, veh)
    # 3. azimuth scan at theta_k fixed (the joint optimum), +-12 deg step 0.5
    scan = []
    for i in range(-24, 25):
        a = az + 0.5 * i
        r = S.fly(veh, payload, lat, a, th, tgt)
        scan.append([name, a, a - az0, "ok" if (not r["fail"] and r["rem"] >= 0) else (r["fail"] or "short"), r.get("rem", ""),
                     r.get("plane_change_at_peg_start_deg", ""), r["losses1"]["steer_rel"] if "losses1" in r else "", r.get("di", ""),
                     S.peg_stats(r, "burn1").get("max_rate", "") if r["peg"] else ""])
    return row, scan


HDR = ["case", "vehicle", "inclination_deg", "azimuth_inertial_deg", "azimuth_first_guess_deg", "azimuth_first_guess_geodetic_lat_deg",
       "status", "notes", "theta_k_at_guess_deg", "prop_left_at_guess_kg", "azimuth_opt_deg", "theta_k_opt_deg", "prop_left_opt_kg",
       "gain_kg", "gain_dv_mps", "azimuth_opt_minus_guess_deg", "n_eval", "gain_round1_kg", "gain_round2_kg", "gain_round3_kg",
       "g_status", "g_prop_left", "g_plane_change_at_peg_start_deg", "g_steering_loss_mps", "g_peg_max_rate_dps", "g_peg_nonconv",
       "g_final_di_deg", "g_final_da_m", "g_final_de", "g_plane_clamped",
       "o_status", "o_prop_left", "o_plane_change_at_peg_start_deg", "o_steering_loss_mps", "o_peg_max_rate_dps", "o_peg_nonconv",
       "o_final_di_deg", "o_final_da_m", "o_final_de", "o_plane_clamped"]

if __name__ == "__main__":
    with Pool(4) as p:
        out = p.map(run, CASES, chunksize=1)
    rows = [o[0] for o in out]
    O.wcsv("m3_azimuth.csv", HDR, rows)
    O.wcsv("m3_azimuth_scan.csv", ["case", "azimuth_deg", "azimuth_minus_guess_deg", "status", "prop_left_kg",
                                   "plane_change_at_peg_start_deg", "steering_loss_mps", "final_di_deg", "peg_max_rate_dps"],
           [s for o in out for s in o[1]])
    for o in out:
        r = o[0]
        if len(r) < 12:
            print(r); continue
        d = dict(zip(HDR, r))
        print("%-34s i %.3f | az inertial %.3f, first guess %.3f (with geodetic lat %.3f) | at guess: theta %.3f rem %.2f | optimum: az %.3f (%+.3f) theta %.3f rem %.2f | gain %.2f kg = %.2f m/s | rounds %+.3f %+.3f %+.3f | evals %d"
              % (d["case"], d["inclination_deg"], d["azimuth_inertial_deg"], d["azimuth_first_guess_deg"], d["azimuth_first_guess_geodetic_lat_deg"],
                 d["theta_k_at_guess_deg"], d["prop_left_at_guess_kg"], d["azimuth_opt_deg"], d["azimuth_opt_minus_guess_deg"], d["theta_k_opt_deg"],
                 d["prop_left_opt_kg"], d["gain_kg"], d["gain_dv_mps"], d["gain_round1_kg"], d["gain_round2_kg"], d["gain_round3_kg"], d["n_eval"]))
        print("      at guess  : plane change at PEG start %.3f deg, steering loss %.1f m/s, max rate %.3f, nonconv %s, final di %+.5f deg, clamped %s"
              % (d["g_plane_change_at_peg_start_deg"], d["g_steering_loss_mps"], d["g_peg_max_rate_dps"], d["g_peg_nonconv"], d["g_final_di_deg"], d["g_plane_clamped"]))
        print("      at optimum: plane change at PEG start %.3f deg, steering loss %.1f m/s, max rate %.3f, nonconv %s, final di %+.5f deg, clamped %s  %s"
              % (d["o_plane_change_at_peg_start_deg"], d["o_steering_loss_mps"], d["o_peg_max_rate_dps"], d["o_peg_nonconv"], d["o_final_di_deg"], d["o_plane_clamped"], d["notes"]))
        sc = [s for s in o[1] if s[3] in ("ok", "short")]
        f = [s[4] for s in sc]
        nmax = sum(1 for i in range(1, len(f) - 1) if f[i] > f[i - 1] and f[i] >= f[i + 1])
        okr = [s[1] for s in o[1] if s[3] == "ok"]
        print("      scan +-12 deg: local maxima %d, propellant left for azimuth %.1f..%.1f; loss at -4/-2/-1/+1/+2/+4 deg: %s"
              % (nmax, min(okr) if okr else float("nan"), max(okr) if okr else float("nan"),
                 " ".join(("%.1f" % (o[1][24 + k][4] - o[1][24][4])) if o[1][24 + k][4] != "" else "fail" for k in (-8, -4, -2, 2, 4, 8))))
