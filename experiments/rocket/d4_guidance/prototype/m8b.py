"""m8b.py - M8 supplement: (F) burn-2 'std' mode (full PEG with radius constraint) once the J2 apogee offset is removed
by the burn-1 apogee bias; (G) 0.5 deg out-of-plane error with the energy cutoff; (H) cutoff-time sensitivity of burn 2."""
import csv
import os
from math import sqrt
from multiprocessing import Pool

import world as W
import sim as S
import opt as O
import design as D
from m8 import flyd, b2row, B2

DEG = W.DEG


def part(item):
    name, d, bias = item
    F, G, H = [], [], []
    for mode in ("vel_a", "std"):
        for es in (5.0, 1.0):
            r = flyd(d, r1_bias=bias, burn2_mode=mode, eps_steer=es)
            F.append([name, mode, es, bias] + (b2row(r) if not r["fail"] else ["FAIL " + r["fail"]]))
    r0 = flyd(d, cut_mode="energy")
    for sgn in (1.0, -1.0):
        r1 = flyd(d, cut_mode="energy", oop_bias2=sgn * 0.5 * DEG)
        G.append([name, sgn * 0.5, r1["di"] - r0["di"], r1["da"] - r0["da"], r1["de"] - r0["de"], r1["rem"] - r0["rem"]])
    rb = flyd(d)
    for dt in (-0.01, -0.001, 0.001, 0.01):
        r1 = flyd(d, cut_dt=dt, cut_dt_tag="burn2")
        H.append([name, dt, r1["da"] - rb["da"], r1["de"] - rb["de"], rb["burn2"]["acc1"],
                  2.0 * (W.R_ALT_REF + d["target"]["h"]) / sqrt(W.MU / (W.R_ALT_REF + d["target"]["h"])) * rb["burn2"]["acc1"] * dt])
    return F, G, H


if __name__ == "__main__":
    des = D.load()
    bias = {}
    with open(os.path.join(O.OUT, "m8_apogee_bias.csv")) as f:
        for r in csv.DictReader(f):
            if r["pass"] == "3":
                bias[r["case"]] = float(r["burn1_apogee_bias_m"])
    items = [(k, v, bias[k]) for k, v in des.items() if v["target"]["kind"] == "circ"]
    with Pool(4) as p:
        res = p.map(part, items, chunksize=1)
    F = [x for r in res for x in r[0]]; G = [x for r in res for x in r[1]]; H = [x for r in res for x in r[2]]
    O.wcsv("m8_std_with_bias.csv", ["case", "burn2_mode_requested", "eps_steer_s", "burn1_apogee_bias_m"] + B2, F)
    O.wcsv("m8_out_of_plane_energy_cutoff.csv", ["case", "out_of_plane_error_deg", "delta_i_deg", "delta_a_m", "delta_e", "delta_prop_kg"], G)
    O.wcsv("m8_burn2_cutoff_time.csv", ["case", "cutoff_time_error_s", "delta_a_m", "delta_e", "burn2_acc_end_mps2", "delta_a_analytic_m"], H)
    print("== F burn 2 with the apogee bias: vel_a vs std")
    for r in F:
        if len(r) < 8:
            print(r); continue
        print("%-12s %-6s eps_steer %.0f | rem %7.2f | da %+8.2f m de %+.3e di %+.6f | burn dv %.2f dur %.3f | calls %s it1 %s nonconv %s rate %s"
              % (r[0], r[1], r[2], r[4], r[5], r[6], r[7], r[13], r[14], r[18], r[19], r[20], ("%.3f" % r[21]) if r[21] is not None else "-"))
    print("== G 0.5 deg out of plane with energy cutoff")
    for r in G:
        print("%-12s %+.1f | di %+.5f deg da %+.2f m de %+.2e rem %+.3f kg" % tuple(r))
    print("== H burn-2 cutoff time error")
    for r in H:
        print("%-12s dt %+.3f s | da %+9.2f m (analytic %+9.2f) de %+.2e | acc %.2f" % (r[0], r[1], r[2], r[5], r[3], r[4]))
