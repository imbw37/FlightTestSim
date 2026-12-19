"""selfcheck4.py - self-check 4: effect of halving the integration steps and the guidance period
on the headline numbers of the three M1 cases (theta_k and azimuth fixed at the M1 optimum)."""
import opt as O
from cases import CASES, load_nominal, fly_case

VARIANTS = [
    ("baseline (h_atm 0.1, h_vac 0.5, h_coast 5, Tg 1)", {}),
    ("h_atm 0.05", dict(h_atm=0.05)),
    ("h_vac 0.25", dict(h_vac=0.25)),
    ("h_coast 2.5", dict(h_coast=2.5)),
    ("Tg 0.5", dict(Tg=0.5)),
    ("all halved", dict(h_atm=0.05, h_vac=0.25, h_coast=2.5, Tg=0.5)),
    ("all quartered", dict(h_atm=0.025, h_vac=0.125, h_coast=1.25, Tg=0.25)),
    ("all doubled", dict(h_atm=0.2, h_vac=1.0, h_coast=10.0, Tg=2.0)),
]


def main():
    nom = load_nominal()
    rows = []
    for name in CASES:
        base = None
        for label, kw in VARIANTS:
            r = fly_case(name, nom, **kw)
            s1 = r["stages"][0]
            vals = [r["rem"], r["da"], r["de"], r["di"], s1["alt"], s1["v"], s1["fpa"], r["maxq"]["q"], r["t_co1"], r["t_final"]]
            if base is None:
                base = vals
            d = [v - b for v, b in zip(vals, base)]
            rows.append([name, label] + vals + d)
            print("%-9s %-48s rem %9.3f kg (%+.4f) | da %+8.3f m de %+.3e di %+.6f deg | s1 burnout alt %+8.2f m v %+7.3f m/s fpa %+.5f deg | maxq %+7.2f Pa | t_co1 %+.4f s"
                  % (name, label, vals[0], d[0], vals[1], vals[2], vals[3], d[4], d[5], d[6], d[7], d[8]))
    O.wcsv("selfcheck4_steps.csv",
           ["case", "variant", "prop_left_kg", "da_m", "de", "di_deg", "s1_burnout_alt_m", "s1_burnout_v_mps", "s1_burnout_fpa_deg",
            "maxq_Pa", "t_cutoff1_s", "t_final_s",
            "d_prop_left_kg", "d_da_m", "d_de", "d_di_deg", "d_s1_alt_m", "d_s1_v_mps", "d_s1_fpa_deg", "d_maxq_Pa", "d_t_cutoff1_s", "d_t_final_s"], rows)


if __name__ == "__main__":
    main()
