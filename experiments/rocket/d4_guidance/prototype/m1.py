"""m1.py - M1 nominal capability: optimise (theta_k, azimuth) for the three cases, fly, tabulate."""
import json
import sys
from multiprocessing import Pool

import world as W
import sim as S
import opt as O
from cases import CASES, NOMINAL


def run(name):
    c = CASES[name]
    o = O.optimise(c["veh"], c["payload"], c["lat"], c["target"])
    r = S.fly(c["veh"], c["payload"], c["lat"], o["az"], o["theta"], c["target"])
    return name, o, r


def main():
    with Pool(3) as p:
        out = p.map(run, list(CASES))
    nom = {}
    summ, stg, loss = [], [], []
    for name, o, r in out:
        c = CASES[name]
        nom[name] = {"theta": o["theta"], "az": o["az"], "az_guess": o["az_guess"], "rem": o["rem"],
                     "theta_at_guess": o["theta_at_guess"], "rem_at_guess": o["rem_at_guess"], "n_eval": o["n_eval"]}
        veh = W.vehicle_A() if c["veh"] == "A" else W.vehicle_B()
        last = veh.stages[-1]
        ps = S.peg_stats(r, "burn1")
        fd = r["events"][0] if r["events"] else None
        mq = r["maxq"]
        print("=" * 100)
        print(name, "theta_k = %.3f deg, azimuth = %.3f deg (first guess %.3f)" % (o["theta"], o["az"], o["az_guess"]), "| search evaluations:", o["n_eval"])
        if r["fail"]:
            print("  FAILED:", r["fail"])
            summ.append([name, "FAIL " + r["fail"]])
            continue
        print("  reached: a err %.2f m, e err %.3e, i err %.5f deg | hp %.3f km, ha %.3f km" % (r["da"], r["de"], r["di"], r["hp"] / 1e3, r["ha"] / 1e3))
        print("  propellant left %.1f kg = %.2f %% of %.0f kg, equivalent dv %.1f m/s | final mass %.1f kg" % (r["rem"], r["rem_pct"], last.prop, r["rem_dv"], r["m_final"]))
        print("  max q %.0f Pa at t=%.1f s, alt %.2f km, Mach %.2f" % (mq["q"], mq["t"], mq["alt"] / 1e3, mq["mach"]))
        print("  fairing drop t=%.1f s alt %.1f km" % (fd["t"], fd["alt"] / 1e3) if fd else "  fairing not dropped")
        print("  liftoff accel %.2f m/s2 (thrust+drag, i.e. excluding gravity)" % r["liftoff_acc"])
        for s in r["stages"]:
            print("   %-16s t %8.2f s  alt %8.2f km  v_in %8.1f  v_air %8.1f m/s  fpa_in %7.3f  fpa_air %7.3f deg  q %9.2f Pa  M %5.2f  m %9.1f kg  thrust acc %6.2f m/s2"
                  % (s["name"], s["t"], s["alt"] / 1e3, s["v"], s["va"], s["fpa"], s["fpa_air"], s["q"], s["mach"], s["m"], s["thr_acc"]))
            stg.append([name, s["name"], s["t"], s["alt"], s["v"], s["va"], s["fpa"], s["fpa_air"], s["q"], s["mach"], s["m"], s["thr_acc"]])
        if fd:
            stg.append([name, "fairing_drop", fd["t"], fd["alt"], fd["v"], fd["va"], fd["fpa"], fd["fpa_air"], fd["q"], fd["mach"], fd["m"], fd["thr_acc"]])
        ps0 = r["peg_start"]
        print("  PEG start: t %.2f alt %.2f km q %.1f Pa Mach %.2f | first call %d iters, conv %s | first cmd vs v_air %.2f deg, vs last thrust dir %.2f deg | max rate %.3f deg/s | nonconv calls %d of %d"
              % (ps0["t"], ps0["alt"] / 1e3, ps0["q"], ps0["mach"], ps["iters_first"], ps["conv_first"], ps["ang_vair"], ps["ang_prev"], ps["max_rate"], ps["n_nonconv"], ps["n_calls"]))
        for tag, L in (("to cutoff 1", r["losses1"]), ("to final cutoff", r["losses_total"])):
            cl_rel = L["ideal"] - L["press"] - L["drag"] - L["grav_rel"] - L["steer_rel"] - L["v_rel"]
            cl_in = L["ideal"] - L["press"] - L["drag_proj_in"] - L["grav_in"] - L["steer_in"] - (L["v_in"] - r_v0(c["lat"]))
            print("  losses %-15s ideal %.1f | pressure %.1f | drag %.1f | gravity(rel) %.1f | steering(rel) %.1f | v_rel %.1f (closure %.2e) || inertial: gravity %.1f steering %.1f drag_proj %.1f v_in %.1f (closure %.2e)"
                  % (tag, L["ideal"], L["press"], L["drag"], L["grav_rel"], L["steer_rel"], L["v_rel"], cl_rel, L["grav_in"], L["steer_in"], L["drag_proj_in"], L["v_in"], cl_in))
            loss.append([name, tag, L["ideal"], L["press"], L["drag"], L["grav_rel"], L["steer_rel"], L["v_rel"], cl_rel,
                         L["grav_in"], L["steer_in"], L["drag_proj_in"], L["v_in"], cl_in])
        row = [name, c["veh"], c["payload"], c["lat"], o["theta"], o["az"], o["az_guess"], "yes", r["da"], r["de"], r["di"],
               r["hp"], r["ha"], r["rem"], r["rem_pct"], r["rem_dv"], r["m_final"], mq["q"], mq["t"], mq["alt"], mq["mach"],
               fd["t"] if fd else "", fd["alt"] if fd else "", r["t_co1"], r["t_final"], r["liftoff_acc"]]
        if "apo" in r:
            print("  coast: %.1f s, min alt %.2f km, apogee radius error %.1f m | burn 2: %.3f s, dv %.2f m/s, mode %s"
                  % (r["coast"]["dur"], r["coast"]["min_alt"] / 1e3, r["apo"]["dr"], r["burn2"]["dur"], r["burn2"]["dv"], r["burn2_mode"]))
            row += [r["coast"]["dur"], r["burn2"]["dur"], r["burn2"]["dv"], r["burn2_mode"]]
        else:
            row += ["", "", "", ""]
        summ.append(row)
    O.wcsv("m1_summary.csv",
           ["case", "veh", "payload_kg", "lat_deg", "theta_k_deg", "azimuth_deg", "azimuth_first_guess_deg", "reached",
            "da_m", "de", "di_deg", "hp_m", "ha_m", "prop_left_kg", "prop_left_pct", "prop_left_dv_mps", "final_mass_kg",
            "maxq_Pa", "maxq_t_s", "maxq_alt_m", "maxq_mach", "fairing_t_s", "fairing_alt_m", "t_cutoff1_s", "t_final_s",
            "liftoff_acc_mps2", "coast_s", "burn2_s", "burn2_dv_mps", "burn2_mode"], summ)
    O.wcsv("m1_staging.csv", ["case", "event", "t_s", "alt_m", "v_inertial_mps", "v_air_mps", "fpa_inertial_deg", "fpa_air_deg",
                              "q_Pa", "mach", "mass_kg", "thrust_acc_mps2"], stg)
    O.wcsv("m1_losses.csv", ["case", "span", "ideal_dv", "pressure", "drag", "gravity_rel", "steering_rel", "v_rel_end",
                             "closure_rel", "gravity_inertial", "steering_inertial", "drag_proj_inertial", "v_inertial_end",
                             "closure_inertial"], loss)
    with open(NOMINAL, "w") as f:
        json.dump(nom, f, indent=1)


def r_v0(lat):
    r0, up, e, n = W.site_frame(lat)
    return W.OMEGA * (r0[0] ** 2 + r0[1] ** 2) ** 0.5


if __name__ == "__main__":
    main()
