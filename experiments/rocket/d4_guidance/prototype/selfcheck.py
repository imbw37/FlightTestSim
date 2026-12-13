"""selfcheck.py - self-checks 1-3 (+ thrust-integral quadrature test).  Check 4 is in selfcheck4.py.
Writes results/selfcheck_*.csv and prints a summary."""
import csv
import os
from math import sqrt, sin, cos, log, exp, pi, asin, acos

import world as W
import sim as S
from peg import Peg
from world import MU, DEG, dot, cross, norm, unit

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
os.makedirs(OUT, exist_ok=True)


def wcsv(name, header, rows):
    with open(os.path.join(OUT, name), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def bare_sim(veh, payload, r, v, m, t=0.0, target=None, **cfg):
    """a Sim object placed at an arbitrary state, no atmosphere, no fairing."""
    if target is None:
        target = dict(kind="circ", h=200e3, inc=51.6)
    s = S.Sim(veh, payload, 35.0, 90.0, 0.0, target, **cfg)
    s.t = t
    s.y = [r[0], r[1], r[2], v[0], v[1], v[2], m] + [0.0] * (S.NS - 7)
    s.aero_on = False
    s.fairing_on = False
    s.fair_armed = False
    s.last_thrust_dir = unit(v)
    return s


def state_from(lat_deg, lon_deg, alt, speed, fpa_deg, az_deg):
    lat, lon = lat_deg * DEG, lon_deg * DEG
    rh = (cos(lat) * cos(lon), cos(lat) * sin(lon), sin(lat))
    east = unit(cross((0.0, 0.0, 1.0), rh))
    north = cross(rh, east)
    rr = W.R_ALT_REF + alt
    g, az = fpa_deg * DEG, az_deg * DEG
    hdir = (cos(az) * north[0] + sin(az) * east[0], cos(az) * north[1] + sin(az) * east[1], cos(az) * north[2] + sin(az) * east[2])
    v = tuple(speed * (sin(g) * rh[i] + cos(g) * hdir[i]) for i in range(3))
    return tuple(rr * c for c in rh), v


# ---------------------------------------------------------------------------
def check1():
    print("== check 1: coast-only conservation")
    A = W.vehicle_A()
    rp, ra = W.R_ALT_REF + 200e3, W.R_ALT_REF + 500e3
    vp = sqrt(2 * MU * ra / (rp * (rp + ra)))
    r0, v0 = state_from(20.0, 10.0, 200e3, vp, 0.0, 49.0)
    rows = []
    for j2 in (False, True):
        for h in (10.0, 5.0, 2.5):
            s = bare_sim(A, 300.0, r0, v0, 800.0, j2=j2, h_coast=h)
            s.h = h
            e0 = 0.5 * dot(v0, v0) + W.potential_energy(*r0, j2=j2)
            h0 = cross(r0, v0)
            emax = hmax = hzmax = 0.0
            t_end = 6000.0
            while s.t < t_end - 1e-9:
                s._advance(min(s.t + 100.0, t_end))
                r = tuple(s.y[0:3]); v = tuple(s.y[3:6])
                e = 0.5 * dot(v, v) + W.potential_energy(*r, j2=j2)
                hh = cross(r, v)
                emax = max(emax, abs(e - e0) / abs(e0))
                hmax = max(hmax, norm(W.sub(hh, h0)) / norm(h0))
                hzmax = max(hzmax, abs(hh[2] - h0[2]) / abs(h0[2]))
            rows.append([int(j2), h, t_end, emax, hmax, hzmax])
            print("  J2=%d h=%4.1f s  6000 s:  max|dE/E| = %.2e   max|dh|/|h| = %.2e   max|dhz/hz| = %.2e" % (j2, h, emax, hmax, hzmax))
    wcsv("selfcheck1_coast.csv", ["j2", "step_s", "duration_s", "max_rel_energy_err", "max_rel_h_vector_err", "max_rel_hz_err"], rows)


# ---------------------------------------------------------------------------
def check2():
    print("== check 2: vacuum, no gravity, single stage -> rocket equation")
    A = W.vehicle_A()
    st = A.stages[1]
    m0 = st.dry + st.prop + 300.0
    rows = []
    for h in (1.0, 0.5, 0.25):
        s = bare_sim(A, 300.0, (7e6, 0.0, 0.0), (0.0, 100.0, 0.0), m0, h_vac=h)
        s.grav_off = True
        s.j2 = False
        s.h = h
        s._ignite(1)
        s.dmode = 5
        s.lam = unit((0.3, 0.9, 0.1)); s.lamdot = (0.0, 0.0, 0.0)
        s._advance(s.t_dep)
        dv = norm((s.y[3], s.y[4] - 100.0, s.y[5]))
        ideal = st.vex * log(m0 / (m0 - st.prop))
        rows.append([h, s.t, s.y[6], dv, ideal, dv - ideal, s.y[10] - ideal])
        print("  h=%.2f  burn %.3f s  m_end %.6f kg  dv %.6f  rocket eq %.6f  diff %.3e m/s (integral of F/m: %.3e)" % (h, s.t, s.y[6], dv, ideal, dv - ideal, s.y[10] - ideal))
    wcsv("selfcheck2_rocket_equation.csv", ["step_s", "burn_s", "m_end_kg", "dv_mps", "rocket_eq_mps", "diff_mps", "ideal_integral_diff_mps"], rows)


# ---------------------------------------------------------------------------
def check_integrals():
    print("== thrust integrals vs numerical quadrature (2 burns + coast + final burn)")
    phases = [("b", 3383.0, 300.0, 120.0), ("c", 2.0), ("b", 3300.0, 250.0, 80.0), ("c", 5.0), ("f", 3383.0, 180.0, 1e9)]
    vgo = 3383.0 * log(300.0 / 180.0) + 3300.0 * log(250.0 / 170.0) + 2500.0
    L, J, S_, Q, P, H, T, tbf, ins, nb = Peg.thrust_integrals(phases, vgo)
    # numerical: composite Simpson on a(t) and nested integrals
    n = 400000
    dt = T / n
    segs = []
    t0 = 0.0
    for ph in phases:
        if ph[0] == "c":
            segs.append((t0, t0 + ph[1], None)); t0 += ph[1]
        else:
            tb = ph[3] if ph[0] == "b" else tbf
            segs.append((t0, t0 + tb, (ph[1], ph[2]))); t0 += tb

    def acc(t):
        for a, b, p in segs:
            if a <= t <= b:
                return 0.0 if p is None else p[0] / (p[1] - (t - a))
        return 0.0
    Ln = Jn = Hn = Sn = Qn = Pn = 0.0
    # midpoint rule for the running integrals (discontinuities at phase boundaries -> first order there, n is large)
    for i in range(n):
        tm = (i + 0.5) * dt
        a = acc(tm)
        Sn += (Ln + 0.5 * a * dt) * dt
        Qn += (Jn + 0.5 * a * tm * dt) * dt
        Pn += (Hn + 0.5 * a * tm * tm * dt) * dt
        Ln += a * dt; Jn += a * tm * dt; Hn += a * tm * tm * dt
    rows = []
    for name, c, q in (("L", L, Ln), ("J", J, Jn), ("H", H, Hn), ("S", S_, Sn), ("Q", Q, Qn), ("P", P, Pn)):
        rows.append([name, c, q, (c - q) / q])
        print("  %s closed %.9e  quadrature %.9e  rel diff %.2e" % (name, c, q, (c - q) / q))
    print("  identity H = tgo*J - Q : rel diff %.2e" % ((H - (T * J - Q)) / H))
    rows.append(["H_minus_(T*J-Q)", H, T * J - Q, (H - (T * J - Q)) / H])
    wcsv("selfcheck_thrust_integrals.csv", ["integral", "closed_form", "quadrature", "rel_diff"], rows)


# ---------------------------------------------------------------------------
def check3():
    print("== check 3: PEG alone, vacuum, inverse-square gravity, single stage (A stage 2, m0 = 3160 kg)")
    A = W.vehicle_A()
    st = A.stages[1]
    m0 = st.dry + st.prop + 300.0
    cases = [
        # name, alt km, speed, fpa, az, target h km, vd (None = circular), gamma_d deg, inc
        ("c1 steep", 90.0, 3200.0, 30.0, 60.0, 200.0, None, 0.0, 51.6),
        ("c2 medium", 80.0, 3300.0, 18.0, 55.0, 200.0, None, 0.0, 51.6),
        ("c3 shallow", 100.0, 3600.0, 8.0, 50.0, 200.0, None, 0.0, 51.6),
        ("c4 ellipse", 90.0, 3400.0, 20.0, 50.0, 200.0, 7900.0, 0.0, 51.6),
        ("c5 gamma_d=1deg", 90.0, 3400.0, 20.0, 50.0, 250.0, 7850.0, 1.0, 51.6),
        ("c6 plane 3deg off", 90.0, 3400.0, 20.0, 45.0, 200.0, None, 0.0, 51.6),
        ("c7 high start", 150.0, 3000.0, 25.0, 52.0, 200.0, None, 0.0, 51.6),
    ]
    rows = []
    for name, alt, spd, fpa, az, ht, vd, gd, inc in cases:
        r0, v0 = state_from(25.0, 15.0, alt * 1e3, spd, fpa, az)
        rd = W.R_ALT_REF + ht * 1e3
        vdm = sqrt(MU / rd) if vd is None else vd
        for variant in ("closed-loop", "open-loop(first solution)", "closed-loop no r_bias"):
            kw = dict(j2=False, peg_grav="kepler", peg_max_first=500)
            if variant.startswith("open"):
                kw.update(eps_steer=1e9, eps_cut=1e9)
            if variant.endswith("no r_bias"):
                kw.update(peg_rbias=False)
            s = bare_sim(A, 300.0, r0, v0, m0, **kw)
            s._ignite(1)
            peg = s._make_peg("std")
            hn, cl = W.target_plane_normal(r0, v0, inc * DEG)
            off = W.angle_between(hn, cross(r0, v0)) / DEG
            peg.set_target(rd, vdm, gd * DEG, (-hn[0], -hn[1], -hn[2]))
            try:
                s._guided(1, peg, "burn1")
                fail = ""
            except (S.FlightFail, ValueError, ZeroDivisionError) as e:
                fail = repr(e)
            r = tuple(s.y[0:3]); v = tuple(s.y[3:6])
            hcur = unit(cross(r, v))
            ps = S.peg_stats(s.res, "burn1")
            mh = s.res["peg"][0]["miss_hist"]
            ratio = (mh[-1] / mh[-4]) ** (1.0 / 3.0) if len(mh) >= 6 else float("nan")
            it1 = next((i + 1 for i, m in enumerate(mh) if m < 1.0), None)
            row = [name, variant, fail, off, ps["iters_first"], it1, ratio, ps["n_nonconv"], ps["max_iters_later"],
                   ps["tgo_first"], s.t, norm(r) - rd, norm(v) - vdm, W.flight_path_angle(r, v) / DEG - gd,
                   W.angle_between(hcur, hn) / DEG, (acos(hcur[2]) - inc * DEG) / DEG,
                   s.y[6] - (st.dry + 300.0), ps["ang_vin"], ps["max_rate"]]
            rows.append(row)
            print("  %-18s %-26s plane off %.2f deg | first call: %3d it (%s to 1 m/s, ratio %.2f) tgo %.2f | burn %.2f s |"
                  " dr %+.3f m dv %+.5f m/s dgam %+.6f deg dplane %.6f deg | rem %.2f kg | nonconv %d %s"
                  % (name, variant, off, ps["iters_first"], it1, ratio, ps["tgo_first"], s.t, row[11], row[12], row[13], row[14], row[16], ps["n_nonconv"], fail))
    wcsv("selfcheck3_peg_vacuum.csv",
         ["case", "variant", "fail", "initial_plane_offset_deg", "iters_first_call(tol 0.01)", "iters_to_1mps", "conv_ratio",
          "n_calls_not_converged", "max_iters_later", "tgo_first_s", "burn_s", "dr_m", "dv_mps", "dgamma_deg",
          "plane_err_deg", "inc_err_deg", "prop_left_kg", "first_cmd_angle_to_velocity_deg", "max_turn_rate_dps"], rows)


if __name__ == "__main__":
    check1()
    check2()
    check_integrals()
    check3()
