"""m2b.py - M2 supplement: true optimum of theta_k for other kick parameters (kick rate, end-of-vertical-rise speed),
found with the bracketed search on a grid matched to each variant."""
from multiprocessing import Pool

import sim as S
import opt as O
from cases import CASES, load_nominal

VAR = [("baseline (1 deg/s, 40 m/s)", {}, [0.5 + 0.5 * i for i in range(12)]),
       ("kick rate 2 deg/s", dict(kick_rate=2.0), [0.5 + 0.25 * i for i in range(20)]),
       ("kick rate 4 deg/s", dict(kick_rate=4.0), [0.5 + 0.25 * i for i in range(20)]),
       ("kick rate 0.5 deg/s", dict(kick_rate=0.5), [1.0 + 1.0 * i for i in range(20)]),
       ("v_vert 20 m/s", dict(v_vert=20.0), [0.1 + 0.05 * i for i in range(30)]),
       ("v_vert 30 m/s", dict(v_vert=30.0), [0.2 + 0.1 * i for i in range(30)]),
       ("v_vert 60 m/s", dict(v_vert=60.0), [1.0 + 0.5 * i for i in range(30)]),
       ("v_vert 80 m/s", dict(v_vert=80.0), [2.0 + 1.0 * i for i in range(27)])]


def run(job):
    name, lab, kw, grid = job
    c = CASES[name]
    nom = load_nominal()[name]
    th, f, cnt = O.search_max(lambda x: O.rem(c["veh"], c["payload"], c["lat"], nom["az"], x, c["target"], kw), grid, 0.002)
    r = S.fly(c["veh"], c["payload"], c["lat"], nom["az"], th, c["target"], **kw)
    st = {s.get("name"): s for s in r["stages"]}
    bo = st["burnout_stage1"]
    return [name, lab, th, f, f - nom["rem"], r["maxq"]["q"], bo["alt"], bo["fpa"], bo["q"], r.get("t_kick"), r.get("t_gt"), len(cnt.hist)]


if __name__ == "__main__":
    jobs = [(n, lab, kw, g) for n in CASES for lab, kw, g in VAR]
    with Pool(4) as p:
        rows = p.map(run, jobs)
    O.wcsv("m2_kick_parameters.csv", ["case", "variant", "theta_k_opt_deg", "prop_left_kg", "minus_baseline_kg", "max_q_Pa",
                                      "s1_burnout_alt_m", "s1_burnout_fpa_deg", "s1_burnout_q_Pa", "t_kick_start_s",
                                      "t_gravity_turn_start_s", "n_eval"], rows)
    for r in rows:
        print("%-9s %-28s theta_k %7.3f deg rem %9.2f kg (%+7.2f) maxq %6.0f Pa | s1 burnout alt %6.1f km fpa %5.2f q %6.0f | kick at %.2f s, gravity turn from %.2f s | evals %d"
              % (r[0], r[1], r[2], r[3], r[4], r[5], r[6] / 1e3, r[7], r[8], r[9], r[10], r[11]))
