"""m7b.py - M7 supplement: trace of the last PEG calls before cutoff 1, with and without the terminal hold
(peg_term_hold), to document the terminal singularity (lambda_dot grows without bound as t_go -> 0)."""
import sim as S
import opt as O
import design as D

if __name__ == "__main__":
    des = D.load()
    rows = []
    for k in ("A_500_51.6", "B_GTO"):
        d = des[k]
        for grav in ("kepler", "j2"):
            for Tg in (0.1, 0.5, 1.0):
                for hold in (False, True):
                    r = S.fly(d["veh"], d["payload"], d["lat"], d["az"], d["theta"], d["target"],
                              peg_grav=grav, Tg=Tg, peg_term_hold=hold)
                    log = [p for p in r["peg"] if p["tag"] == "burn1"]
                    tail = [p for p in log if p["tgo"] < 1.05]
                    tco = [p["t"] + p["tgo"] for p in log]
                    # predicted cutoff time at the moment the steering was frozen (first frozen call)
                    i_f = next(i for i, p in enumerate(log) if p["frozen"])
                    for p in tail:
                        rows.append([k, grav, Tg, "hold" if hold else "no hold", p["t"], p["tgo"], p["t"] + p["tgo"],
                                     (p["t"] + p["tgo"] - tco[i_f - 1]) * 1e3, p["iters"], p["miss"], p["lamdot"],
                                     r["err1"]["da"]])
                    last = log[-1]
                    print("%-11s %-6s Tg %.1f %-7s | last call t_go %.4f s lamdot %.4g 1/s iters %d | t_co shift since freeze %+.2f ms | cut1 da %+.2f m"
                          % (k, grav, Tg, "hold" if hold else "no hold", last["tgo"], last["lamdot"], last["iters"],
                             (last["t"] + last["tgo"] - tco[i_f - 1]) * 1e3, r["err1"]["da"]))
    O.wcsv("m7_terminal_trace.csv", ["case", "peg_gravity", "Tg_s", "terminal_hold", "t_s", "tgo_s", "predicted_cutoff_s",
                                     "cutoff_shift_since_freeze_ms", "iters", "miss_mps", "lamdot_mag_per_s", "cut1_da_m"], rows)
