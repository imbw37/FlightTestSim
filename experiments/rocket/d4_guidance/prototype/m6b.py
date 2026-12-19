"""m6b.py - M6 supplement: Jaggers inclination-only plane control (REFERENCES 1.2(d)) against the baseline
(plane of the target inclination fixed at the first PEG call)."""
import sim as S
import opt as O
import design as D

if __name__ == "__main__":
    des = D.load()
    rows = []
    for k in ("A_500_51.6", "A_500_97.6", "B_400_51.6", "B_GTO"):
        d = des[k]
        for daz in (0.0, 2.0, -2.0):
            az = (d["az"] if daz == 0.0 else d["az_guess"] + daz)
            r0 = S.fly(d["veh"], d["payload"], d["lat"], az, d["theta"], d["target"])
            for a1 in (0.5, 1.0, 2.0):
                r = S.fly(d["veh"], d["payload"], d["lat"], az, d["theta"], d["target"], plane_mode="inc", inc_a1=a1)
                if r["fail"]:
                    rows.append([k, az, a1, "FAIL " + r["fail"]]); continue
                ps = S.peg_stats(r, "burn1"); p0 = S.peg_stats(r0, "burn1")
                rows.append([k, az, a1, "ok", r0["rem"], r["rem"], r["rem"] - r0["rem"], r0["err1"]["di"], r["err1"]["di"], r0["di"], r["di"],
                             r["da"], r["de"], p0["iters_first"], ps["iters_first"], p0["n_nonconv"], ps["n_nonconv"], p0["max_rate"], ps["max_rate"],
                             ps["tgo_monotonic"], r0["plane_change_at_peg_start_deg"]])
    O.wcsv("m6_inclination_only.csv", ["case", "azimuth_deg", "a1", "status", "prop_left_fixed_plane_kg", "prop_left_inc_only_kg",
                                       "inc_only_minus_fixed_kg", "cut1_di_fixed_deg", "cut1_di_inc_only_deg", "final_di_fixed_deg",
                                       "final_di_inc_only_deg", "final_da_inc_only_m", "final_de_inc_only", "first_iters_fixed",
                                       "first_iters_inc_only", "nonconv_fixed", "nonconv_inc_only", "max_rate_fixed_dps",
                                       "max_rate_inc_only_dps", "tgo_monotonic_inc_only", "plane_change_at_peg_start_deg"], rows)
    for r in rows:
        if len(r) < 6:
            print(r); continue
        print("%-11s az %8.3f a1 %.1f | fixed %8.2f kg, inc-only %8.2f kg (%+.2f) | cut1 di fixed %+.6f inc %+.6f | final di %+.6f | it1 %s/%s nonconv %s/%s rate %.3f/%.3f | plane off at start %.2f deg"
              % (r[0], r[1], r[2], r[4], r[5], r[6], r[7], r[8], r[10], r[13], r[14], r[15], r[16], r[17], r[18], r[20]))
