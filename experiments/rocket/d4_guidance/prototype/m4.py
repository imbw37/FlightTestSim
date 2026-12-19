"""m4.py - M4 transfer perigee altitude: A (300 kg, 51.6 deg) to 300/500/800/1200 km with h1 = 120/150/180/200/250 km
and direct single-burn insertion; B LEO 400 as an extra.  theta_k and azimuth re-optimised for every row."""
from multiprocessing import Pool

import world as W
import sim as S
import opt as O

H1 = [120e3, 150e3, 180e3, 200e3, 250e3, None]


def run(job):
    veh, payload, h, h1 = job
    tgt = dict(kind="circ", h=h, inc=51.6, h1=h1)
    if h1 is not None and h1 >= h:
        return None
    o = O.optimise(veh, payload, 35.0, tgt)
    if o["theta"] is None:
        return [veh, h / 1e3, "direct" if h1 is None else h1 / 1e3, "no feasible theta_k"]
    r = S.fly(veh, payload, 35.0, o["az"], o["theta"], tgt)
    ps = S.peg_stats(r, "burn1")
    fd = r["events"][0] if r["events"] else {}
    st = {s.get("name"): s for s in r["stages"]}
    co1 = st["cutoff1"]
    row = [veh, h / 1e3, "direct" if h1 is None else h1 / 1e3, "ok" if r["rem"] >= 0 else "short", o["theta"], o["az"], r["rem"], r["rem_dv"],
           r["t_co1"], co1["alt"], co1["h_sph"], co1["v"], co1["thr_acc"], fd.get("t", ""), fd.get("alt", ""),
           r["maxq"]["q"], ps["iters_first"], ps["n_nonconv"], ps["max_rate"], r["losses1"]["grav_rel"], r["losses1"]["steer_rel"],
           r["losses1"]["drag"]]
    if "coast" in r:
        c = r["coast"]; b = r["burn2"]; a = r["apo"]
        row += [c["fairing_on_at_cutoff1"], c["dur"], c["min_alt"], c["min_h_sph"], c["drag_dv_applied"], c["drag_dv_not_applied"],
                a["dr"], a["dv2_plan"], b["dv"], b["dur"], r["ig2"]["acc0"], b["acc1"], r["burn2_mode"]]
    else:
        row += ["", "", "", "", "", "", "", "", "", "", "", "", ""]
    row += [r["da"], r["de"], r["di"], r["t_final"], o["n_eval"]]
    return row


HDR = ["vehicle", "target_alt_km", "h1_km", "status", "theta_k_deg", "azimuth_deg", "prop_left_kg", "prop_left_dv_mps",
       "t_cutoff1_s", "cutoff1_alt_ellipsoid_m", "cutoff1_r_minus_6378137_m", "cutoff1_v_mps", "cutoff1_thrust_acc_mps2",
       "fairing_drop_t_s", "fairing_drop_alt_m", "max_q_Pa", "peg_first_iters", "peg_nonconv", "peg_max_rate_dps",
       "gravity_loss_mps", "steering_loss_mps", "drag_loss_mps",
       "fairing_on_at_cutoff1", "coast_dur_s", "coast_min_alt_ellipsoid_m", "coast_min_r_minus_6378137_m",
       "coast_drag_dv_applied_mps", "coast_drag_dv_not_applied_mps", "apogee_r_minus_rc_m", "burn2_dv_impulsive_plan_mps",
       "burn2_dv_mps", "burn2_dur_s", "burn2_acc_start_mps2", "burn2_acc_end_mps2", "burn2_mode",
       "final_da_m", "final_de", "final_di_deg", "t_final_s", "n_eval"]


if __name__ == "__main__":
    jobs = [("A", 300.0, h, h1) for h in (300e3, 500e3, 800e3, 1200e3) for h1 in H1]
    jobs += [("B", 5000.0, 400e3, h1) for h1 in H1]
    with Pool(4) as p:
        rows = [r for r in p.map(run, jobs, chunksize=1) if r is not None]
    O.wcsv("m4_transfer_perigee.csv", HDR, rows)
    for r in rows:
        if len(r) < 10:
            print(r); continue
        d = dict(zip(HDR, r))
        print("%s %5.0f km h1 %-6s %-5s th %.3f az %.3f rem %8.2f kg (%7.1f m/s) | co1 t %.1f alt %.1f km (r-Re %.1f) | fairing %s s at %s km, on at co1: %s | coast %s s min alt %s km (r-Re %s) drag applied %s not applied %s m/s | apo dr %s m | burn2 dv %s m/s %s s acc %s-%s [%s] | de %.2e | peg it %s nonconv %s rate %.3f | losses g %.1f s %.1f d %.1f"
              % (d["vehicle"], d["target_alt_km"], d["h1_km"], d["status"], d["theta_k_deg"], d["azimuth_deg"], d["prop_left_kg"], d["prop_left_dv_mps"],
                 d["t_cutoff1_s"], d["cutoff1_alt_ellipsoid_m"] / 1e3, d["cutoff1_r_minus_6378137_m"] / 1e3,
                 ("%.1f" % d["fairing_drop_t_s"]) if d["fairing_drop_t_s"] != "" else "-", ("%.1f" % (d["fairing_drop_alt_m"] / 1e3)) if d["fairing_drop_alt_m"] != "" else "-",
                 d["fairing_on_at_cutoff1"],
                 ("%.0f" % d["coast_dur_s"]) if d["coast_dur_s"] != "" else "-", ("%.2f" % (d["coast_min_alt_ellipsoid_m"] / 1e3)) if d["coast_dur_s"] != "" else "-",
                 ("%.2f" % (d["coast_min_r_minus_6378137_m"] / 1e3)) if d["coast_dur_s"] != "" else "-",
                 ("%.4f" % d["coast_drag_dv_applied_mps"]) if d["coast_dur_s"] != "" else "-", ("%.4f" % d["coast_drag_dv_not_applied_mps"]) if d["coast_dur_s"] != "" else "-",
                 ("%.0f" % d["apogee_r_minus_rc_m"]) if d["coast_dur_s"] != "" else "-",
                 ("%.2f" % d["burn2_dv_mps"]) if d["coast_dur_s"] != "" else "-", ("%.2f" % d["burn2_dur_s"]) if d["coast_dur_s"] != "" else "-",
                 ("%.2f" % d["burn2_acc_start_mps2"]) if d["coast_dur_s"] != "" else "-", ("%.2f" % d["burn2_acc_end_mps2"]) if d["coast_dur_s"] != "" else "-",
                 d["burn2_mode"], d["final_de"], d["peg_first_iters"], d["peg_nonconv"], d["peg_max_rate_dps"],
                 d["gravity_loss_mps"], d["steering_loss_mps"], d["drag_loss_mps"]))
