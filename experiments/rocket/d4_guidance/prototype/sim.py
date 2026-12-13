"""sim.py - 3DOF ascent simulator (ECI point mass) with open-loop atmospheric steering,
UPFG-type PEG for the upper stage(s), coast and second burn.

One call of Sim(...).fly() = one trajectory evaluation.
"""
import math
from math import sqrt, sin, cos, exp, log, acos, asin, atan2, pi, ceil

import world as W
from world import (MU, OMEGA, WGS_A, WGS_EP2, DEG, R_ALT_REF, atmosphere, dot, cross, norm, unit,
                   elements, flight_path_angle, target_plane_normal)
from peg import Peg

_K_J2 = W._K_J2
NS = 18   # state size: r(3) v(3) m | sensed dv(3) | ideal, press, drag, drag_proj_in, grav_in, steer_in, grav_rel, steer_rel

DEFAULTS = dict(
    h_atm=0.1,            # RK4 step, stage 1 and the coast after it [s]
    h_vac=0.5,            # RK4 step, upper stages [s]
    h_coast=5.0,          # RK4 step, long coast [s]
    Tg=1.0,               # guidance period [s]
    v_vert=40.0,          # end of vertical rise: air-relative speed [m/s]
    kick_rate=1.0,        # pitch-over rate [deg/s]
    kick_mode="angle",    # 'angle' (theta_k) or 'rate_q' (Ares I form: rate held until q = kick_q)
    kick_q=7182.0,        # 150 psf [Pa]
    j2=True,              # vehicle gravity: point mass + J2
    peg_grav="j2",        # PEG gravity prediction: 'j2' (numerical) or 'kepler'
    peg_alpha=1.0,        # corrector damping
    peg_tol=0.01,         # convergence tolerance on |dv_go| [m/s]
    peg_max_first=50,
    peg_max_iter=10,
    eps_steer=5.0,        # freeze steering when t_go < eps_steer [s]
    eps_cut=None,         # fix the cutoff time when t_go <= eps_cut (None -> Tg)
    peg_term_hold=True,   # after the steering freeze PEG also holds lambda_dot internally (position constraint
                          # released) while it keeps refining t_go; False = PEG keeps solving the full problem
    peg_start="stage2",   # 3-stage vehicle: PEG from 'stage2' ignition or only on 'stage3'
    plane_mode="fixed",   # 'fixed' (plane frozen at first PEG call) or 'inc' (Jaggers inclination-only)
    inc_a1=1.0,
    burn2_plane="retarget",   # 'retarget' (plane of target inclination through current position) or 'current'
    burn2_mode="auto",    # 'std', 'vel_a', 'vel_c', or 'auto' (std if planned burn > burn2_short else vel_a)
    burn2_short=15.0,     # [s]
    burn2_apobias=False,  # (planning) not used by default
    ig_offset=0.0,        # shift of burn-2 ignition relative to t_apo - t_b2/2 [s]
    oop_bias2=0.0,        # constant out-of-plane thrust direction error in burn 2 [rad] (sensitivity only)
    fairing_flux=1135.0,  # W/m^2
    aero_after_fairing=False,  # coordinator: all aero force off after fairing drop
    allow_overburn=True,  # let the last stage burn past depletion (negative remaining propellant)
    coast_sep=2.0,        # coast between stages [s]
    r1_bias=0.0,          # added to the burn-1 target apogee radius [m] (J2 compensation study)
    peg_rbias=True,       # UPFG r_bias term (REFERENCES 1.6 step 4/6); False = variant without it
    peg_fairing_time=None,  # if set: PEG models the fairing drop at this time as a phase boundary (mass step)
    cut_mode="time",      # 'time': stop at the predicted time; 'energy': stop when the two-body energy reaches the
                          # target value (event located inside the step) once t_go <= eps_cut
    att_bias1=None,       # ('pitch'|'yaw', angle_rad): constant thrust-direction error during burn 1 (sensitivity)
    cut_dt=0.0,           # deliberate error added to the commanded cutoff time [s] (sensitivity study)
    cut_dt_tag="burn1",   # which burn the cut_dt applies to
    peg_crit="abs",       # PEG convergence test: 'abs' (|miss| < peg_tol) or 'rel' (draft-spec criterion, spec_check.py)
)


class FlightFail(Exception):
    pass


class Sim:
    def __init__(self, veh, payload, lat_deg, az_deg, theta_k_deg, target, **kw):
        self.cfg = dict(DEFAULTS)
        for k in kw:
            if k not in self.cfg:
                raise KeyError(k)
        self.cfg.update(kw)
        c = self.cfg
        if c["eps_cut"] is None:
            c["eps_cut"] = c["Tg"]
        self.veh = veh
        self.payload = payload
        self.target = target
        self.lat_deg = lat_deg
        self.az = az_deg * DEG
        self.theta_k = theta_k_deg * DEG
        self.rate = c["kick_rate"] * DEG
        r0, up, east, north = W.site_frame(lat_deg)
        self.up0 = up
        self.hz0 = (cos(self.az) * north[0] + sin(self.az) * east[0],
                    cos(self.az) * north[1] + sin(self.az) * east[1],
                    cos(self.az) * north[2] + sin(self.az) * east[2])
        v0 = (-OMEGA * r0[1], OMEGA * r0[0], 0.0)
        self.t = 0.0
        self.y = [r0[0], r0[1], r0[2], v0[0], v0[1], v0[2], veh.liftoff_mass(payload)] + [0.0] * (NS - 7)
        self.j2 = c["j2"]
        self.grav_off = False
        self.aero_on = True
        self.fairing_on = True
        self.fair_armed = False
        self.thr_on = False
        self.dmode = 0
        self.t_kick = 0.0
        self.kick_lim = self.theta_k
        self.lam = (1.0, 0.0, 0.0)
        self.lamdot = (0.0, 0.0, 0.0)
        self.t_lam = 0.0
        self.bias_n = None
        self.bias_kind = 0
        self.a_cut = None
        self.h = c["h_atm"]
        self.s_ref = veh.s_ref
        self.ca_dm, self.ca_n = veh.ca_dm, veh.ca_n
        self.ca_on, self.ca_off = veh.ca_on, veh.ca_off
        self._aux = (0.0, 0.0, 0.0, 0.0)
        self.maxq = (0.0, 0.0, 0.0, 0.0)
        self.step_hook = None
        self.nsteps = 0
        self.res = {"fail": None, "events": [], "peg": [], "stages": []}

    # ------------------------------------------------------------------
    def deriv(self, t, y):
        x = y[0]; yy = y[1]; z = y[2]; vx = y[3]; vy = y[4]; vz = y[5]; m = y[6]
        r2 = x * x + yy * yy + z * z
        r = sqrt(r2)
        mur3 = MU / (r2 * r)
        if self.j2:
            k = _K_J2 / r2
            zz = 5.0 * z * z / r2
            fxy = 1.0 + k * (1.0 - zz)
            gx = -mur3 * x * fxy; gy = -mur3 * yy * fxy; gz = -mur3 * z * (1.0 + k * (3.0 - zz))
        elif self.grav_off:
            gx = gy = gz = 0.0
        else:
            gx = -mur3 * x; gy = -mur3 * yy; gz = -mur3 * z
        wx = vx + OMEGA * yy; wy = vy - OMEGA * x; wz = vz
        va2 = wx * wx + wy * wy + wz * wz
        va = sqrt(va2)
        ax = ay = az = 0.0
        dmd = 0.0
        p = 0.0
        thr = self.thr_on
        if self.aero_on:
            alt = r - WGS_A / sqrt(1.0 + WGS_EP2 * z * z / r2)
            rho, p, a_s = atmosphere(alt)
            q = 0.5 * rho * va2
            mach = va / a_s
            u = mach / self.ca_dm
            i = int(u)
            tab = self.ca_on if thr else self.ca_off
            if i >= self.ca_n:
                ca = tab[self.ca_n]
            else:
                ca = tab[i] + (u - i) * (tab[i + 1] - tab[i])
            if va > 1e-9:
                dmd = q * self.s_ref * ca / m
                ax = -dmd * wx / va; ay = -dmd * wy / va; az = -dmd * wz / va
            self._aux = (alt, q, mach, va)
        dmass = 0.0
        fm = fvm = 0.0
        dx = dy = dz = 0.0
        if thr:
            fvm = self.fvac / m
            fm = (self.fvac - p * self.ae) / m
            mode = self.dmode
            if mode == 5:
                dt = t - self.t_lam
                l = self.lam; ld = self.lamdot
                dx = l[0] + ld[0] * dt; dy = l[1] + ld[1] * dt; dz = l[2] + ld[2] * dt
                dn = sqrt(dx * dx + dy * dy + dz * dz)
                dx /= dn; dy /= dn; dz /= dn
                if self.bias_kind:
                    cb, sb = self.bias_c, self.bias_s
                    if self.bias_kind == 1:
                        bn = self.bias_n
                    else:
                        bn = (x / r, yy / r, z / r)
                    dx = cb * dx + sb * bn[0]; dy = cb * dy + sb * bn[1]; dz = cb * dz + sb * bn[2]
                    dn = sqrt(dx * dx + dy * dy + dz * dz)
                    dx /= dn; dy /= dn; dz /= dn
            elif mode == 3:
                dx = wx / va; dy = wy / va; dz = wz / va
            elif mode <= 2:
                ang = OMEGA * t
                c = cos(ang); s = sin(ang)
                u0 = self.up0
                dx = c * u0[0] - s * u0[1]; dy = s * u0[0] + c * u0[1]; dz = u0[2]
                if mode >= 1:
                    a = self.rate * (t - self.t_kick)
                    if a > self.kick_lim:
                        a = self.kick_lim
                    h0 = self.hz0
                    ca_ = cos(a); sa_ = sin(a)
                    dx = ca_ * dx + sa_ * (c * h0[0] - s * h0[1])
                    dy = ca_ * dy + sa_ * (s * h0[0] + c * h0[1])
                    dz = ca_ * dz + sa_ * h0[2]
            else:  # mode 4: along inertial velocity
                vn = sqrt(vx * vx + vy * vy + vz * vz)
                dx = vx / vn; dy = vy / vn; dz = vz / vn
            ax += fm * dx; ay += fm * dy; az += fm * dz
            dmass = -self.mdot
        # ---- loss integrands
        vn = sqrt(vx * vx + vy * vy + vz * vz)
        g_in = -(gx * vx + gy * vy + gz * vz) / vn
        s_in = fm * (1.0 - (dx * vx + dy * vy + dz * vz) / vn)
        w2 = OMEGA * OMEGA
        if va > 1e-6:
            dp_in = dmd * (wx * vx + wy * vy + wz * vz) / (va * vn)
            g_rel = -((gx + w2 * x) * wx + (gy + w2 * yy) * wy + gz * wz) / va
            s_rel = fm * (1.0 - (dx * wx + dy * wy + dz * wz) / va)
        else:
            dp_in = 0.0
            g_rel = -((gx + w2 * x) * dx + (gy + w2 * yy) * dy + gz * dz)
            s_rel = 0.0
        return [vx, vy, vz, gx + ax, gy + ay, gz + az, dmass, ax, ay, az,
                fvm, fvm - fm, dmd, dp_in, g_in, s_in, g_rel, s_rel]

    def _rk4(self, t, y, h):
        f = self.deriv
        k1 = f(t, y)
        self._aux1 = self._aux
        h2 = 0.5 * h
        k2 = f(t + h2, [a + h2 * b for a, b in zip(y, k1)])
        k3 = f(t + h2, [a + h2 * b for a, b in zip(y, k2)])
        k4 = f(t + h, [a + h * b for a, b in zip(y, k3)])
        h6 = h / 6.0
        self.nsteps += 1
        return [a + h6 * (b + 2.0 * (c + d) + e) for a, b, c, d, e in zip(y, k1, k2, k3, k4)]

    # ------------------------------------------------------------------
    def air(self, y):
        """(alt, rho, p, a, va, q, mach) for a state (independent of aero_on)"""
        alt = W.altitude(y[0], y[1], y[2])
        rho, p, a_s = atmosphere(alt)
        wx = y[3] + OMEGA * y[1]; wy = y[4] - OMEGA * y[0]; wz = y[5]
        va = sqrt(wx * wx + wy * wy + wz * wz)
        return alt, rho, p, a_s, va, 0.5 * rho * va * va, va / a_s

    def _g_fair(self, t, y):
        alt, rho, p, a_s, va, q, mach = self.air(y)
        return self.cfg["fairing_flux"] - 0.5 * rho * va * va * va

    def _drop_fairing(self):
        self.y = list(self.y)
        self.y[6] -= self.veh.fairing
        self.fairing_on = False
        self.fair_armed = False
        if not self.cfg["aero_after_fairing"]:
            self.aero_on = False
        s = self.snapshot()
        s["name"] = "fairing_drop"
        self.res["events"].append(s)

    def _locate(self, t0, y0, h, g, g0, g1, tol):
        lo, glo, hi, ghi = 0.0, g0, 1.0, g1
        best = None
        for _ in range(12):
            s = lo + (hi - lo) * (-glo) / (ghi - glo)
            s = min(max(s, lo + 0.01 * (hi - lo)), hi - 0.01 * (hi - lo))
            ys = self._rk4(t0, y0, s * h)
            gs = g(t0 + s * h, ys)
            if gs >= 0.0:
                hi, ghi, best = s, gs, ys
                if gs < tol:
                    break
            else:
                lo, glo = s, gs
            if (hi - lo) * h < 1e-9:
                break
        if best is None:
            return None
        return t0 + hi * h, best

    def _advance(self, t_end, event=None, etol=1e-9):
        """integrate to t_end exactly. If event (callable g(t,y), fires when g crosses to >= 0)
        fires, stop there and return True."""
        g0 = event(self.t, self.y) if event else None
        if event and g0 >= 0.0:
            return True
        while self.t < t_end - 1e-10:
            n = max(1, int(ceil((t_end - self.t) / self.h - 1e-9)))
            h = (t_end - self.t) / n
            t0, y0 = self.t, self.y
            y1 = self._rk4(t0, y0, h)
            t1 = t_end if n == 1 else t0 + h
            if self.aero_on:
                a1 = self._aux1
                if a1[1] > self.maxq[0]:
                    self.maxq = (a1[1], t0, a1[0], a1[2])
            if self.fair_armed:
                gf1 = self._g_fair(t1, y1)
                if gf1 >= 0.0:
                    gf0 = self._g_fair(t0, y0)
                    if gf0 >= 0.0:
                        self._drop_fairing()
                        continue
                    loc = self._locate(t0, y0, h, self._g_fair, gf0, gf1, 1e-6 * self.cfg["fairing_flux"])
                    if loc is not None:
                        t1, y1 = loc
                    if self.step_hook:
                        self.step_hook(t0, y0, t1, y1)
                    self.t, self.y = t1, y1
                    self._drop_fairing()
                    if event:
                        g0 = event(self.t, self.y)
                    continue
            if event:
                g1 = event(t1, y1)
                if g1 >= 0.0:
                    loc = self._locate(t0, y0, h, event, g0, g1, etol)
                    if loc is not None:
                        t1, y1 = loc
                    if self.step_hook:
                        self.step_hook(t0, y0, t1, y1)
                    self.t, self.y = t1, y1
                    return True
                g0 = g1
            if self.step_hook:
                self.step_hook(t0, y0, t1, y1)
            self.t, self.y = t1, y1
            if t1 > 5.0 and W.altitude(y1[0], y1[1], y1[2]) < 0.0:
                raise FlightFail("crash")
        return False

    # ------------------------------------------------------------------
    def snapshot(self):
        y = self.y
        r = (y[0], y[1], y[2]); v = (y[3], y[4], y[5])
        alt, rho, p, a_s, va, q, mach = self.air(y)
        w = (y[3] + OMEGA * y[1], y[4] - OMEGA * y[0], y[5])
        d = self.deriv(self.t, y)
        return {"t": self.t, "alt": alt, "h_sph": norm(r) - R_ALT_REF, "lat": asin(r[2] / norm(r)) / DEG,
                "r": norm(r), "v": norm(v), "va": va,
                "fpa": flight_path_angle(r, v) / DEG,
                "fpa_air": (flight_path_angle(r, w) / DEG) if va > 1e-6 else 90.0,
                "q": q, "mach": mach, "m": y[6],
                "acc": sqrt(d[7] ** 2 + d[8] ** 2 + d[9] ** 2),
                "thr_acc": d[10] - d[11]}

    def thrust_dir(self):
        """current commanded thrust direction (unit vector)"""
        y = self.y
        d = self.deriv(self.t, y)
        fm = d[10] - d[11]
        # non-gravitational accel = thrust + drag; remove drag to get direction
        wx = y[3] + OMEGA * y[1]; wy = y[4] - OMEGA * y[0]; wz = y[5]
        va = sqrt(wx * wx + wy * wy + wz * wz)
        ax = d[7] + d[12] * wx / va; ay = d[8] + d[12] * wy / va; az = d[9] + d[12] * wz / va
        return unit((ax, ay, az))

    def _ignite(self, k, restart=False):
        s = self.veh.stages[k]
        self.fvac, self.ae, self.mdot = s.f_vac, s.ae, s.mdot
        self.thr_on = True
        self.k = k
        if not restart:
            self.t_dep = self.t + s.tb
        else:
            rem = self.y[6] - (s.dry + self.payload + (self.veh.fairing if self.fairing_on else 0.0))
            self.t_dep = self.t + rem / s.mdot
        self.t_ign = self.t

    def _burnout(self, k):
        s = self.snapshot()
        s["name"] = "burnout_stage%d" % (k + 1)
        self.res["stages"].append(s)
        self.last_thrust_dir = self.thrust_dir()
        self.thr_on = False
        y = list(self.y)
        y[6] = self.veh.mass_above(k, self.payload, self.fairing_on)
        self.y = y

    def _phases(self, k):
        st = self.veh.stages
        n = len(st)
        m = self.y[6]
        s = st[k]
        tb_rem = self.t_dep - self.t
        tfd = self.cfg["peg_fairing_time"]
        split = self.fairing_on and tfd is not None and self.t + 1e-6 < tfd < self.t_dep - 1e-6
        if split:
            tba = tfd - self.t
            m2 = m - s.mdot * tba - self.veh.fairing
            ph = [("b", s.vex, m / s.mdot, tba)]
            if k == n - 1:
                ph.append(("f", s.vex, m2 / s.mdot, max(tb_rem - tba, 0.0)))
                return ph
            ph.append(("b", s.vex, m2 / s.mdot, max(tb_rem - tba, 1e-9)))
        elif k == n - 1:
            return [("f", s.vex, m / s.mdot, max(tb_rem, 0.0))]
        else:
            ph = [("b", s.vex, m / s.mdot, max(tb_rem, 1e-9))]
        for j in range(k + 1, n):
            ph.append(("c", self.cfg["coast_sep"]))
            m0 = self.veh.mass_above(j - 1, self.payload, False)   # fairing assumed gone by then
            ph.append(("f" if j == n - 1 else "b", st[j].vex, m0 / st[j].mdot, st[j].tb))
        return ph

    # ------------------------------------------------------------------
    def _guided(self, k, peg, tag):
        """PEG-guided flight from the ignition of stage k (already ignited) to the final cutoff."""
        c = self.cfg
        st = self.veh.stages
        n = len(st)
        Tg, eps_s, eps_c = c["Tg"], c["eps_steer"], c["eps_cut"]
        self.h = c["h_vac"]
        s_last = st[n - 1]
        m_floor = 0.5 * (s_last.dry + self.payload)
        sv = self.y[7:10]
        frozen = False
        prev_iF = None
        prev_t = None
        first = True
        t_call = None
        log = self.res["peg"]
        while True:
            y = self.y
            r = (y[0], y[1], y[2]); v = (y[3], y[4], y[5])
            dvs = (y[7] - sv[0], y[8] - sv[1], y[9] - sv[2])
            sv = y[7:10]
            out = peg.call(r, v, dvs, self._phases(k), None if t_call is None else self.t - t_call)
            t_call = self.t
            if not (out["miss"] < 1e7):
                raise FlightFail("peg_diverged")
            is_last = (k == n - 1)
            rec = {"tag": tag, "t": self.t, "tgo": out["tgo"], "iters": out["iters"], "conv": out["converged"],
                   "miss": out["miss"], "lamdot": out["lamdot_mag"], "insuff": out["insufficient"],
                   "frozen": frozen, "stage": k + 1, "first": out["first"], "jump": 0.0, "rate": 0.0,
                   "fairing_on": self.fairing_on}
            if first:
                rec["miss_hist"] = out["miss_hist"]
                w = (y[3] + OMEGA * y[1], y[4] - OMEGA * y[0], y[5])
                rec["ang_vair"] = W.angle_between(out["iF"], w) / DEG
                rec["ang_vin"] = W.angle_between(out["iF"], v) / DEG
                rec["ang_prev_thrust"] = W.angle_between(out["iF"], self.last_thrust_dir) / DEG
                a = self.air(y)
                rec["q"] = a[5]; rec["alt"] = a[0]; rec["mach"] = a[6]
                rec["fpa"] = flight_path_angle(r, v) / DEG
            if not frozen:
                if prev_iF is not None:
                    # jump = discontinuity of the command at this call; rate = mean rate since the last call
                    dt = self.t - self.t_lam
                    old = unit((self.lam[0] + self.lamdot[0] * dt, self.lam[1] + self.lamdot[1] * dt,
                                self.lam[2] + self.lamdot[2] * dt))
                    rec["jump"] = W.angle_between(out["iF"], old) / DEG
                    rec["rate"] = W.angle_between(out["iF"], prev_iF) / DEG / (self.t - prev_t)
                self.lam, self.lamdot, self.t_lam = out["lam"], out["lamdot"], self.t + out["JL"]
                self.dmode = 5
                prev_iF, prev_t = out["iF"], self.t
            log.append(rec)
            first = False
            if is_last:
                tgo = out["tgo"]
                if tgo <= eps_c:
                    if c["cut_mode"] == "energy" and self.a_cut is not None:
                        e_t = -MU / (2.0 * self.a_cut)

                        def g_en(t, y):
                            return 0.5 * (y[3] * y[3] + y[4] * y[4] + y[5] * y[5]) - MU / sqrt(y[0] * y[0] + y[1] * y[1] + y[2] * y[2]) - e_t
                        self._advance(self.t + tgo + 2.0, g_en, etol=1e-6)
                    else:
                        self._advance(self.t + tgo + (c["cut_dt"] if tag == c["cut_dt_tag"] else 0.0))
                    return
                if tgo <= eps_s and not frozen:
                    frozen = True
                    if c["peg_term_hold"] and peg.mode != "vel":
                        peg.frozen_lamdot = self.lamdot
            t_next = self.t + Tg
            if (not is_last) and t_next >= self.t_dep - 1e-9:
                self._advance(self.t_dep)
                self._burnout(k)
                self._advance(self.t + c["coast_sep"])
                k += 1
                self._ignite(k)
                continue
            self._advance(t_next)
            if is_last and self.t > self.t_dep:
                if (not c["allow_overburn"]) or self.y[6] < m_floor:
                    raise FlightFail("propellant_exhausted")

    # ------------------------------------------------------------------
    def _targets(self):
        tg = self.target
        inc = tg["inc"] * DEG
        if tg["kind"] == "circ":
            rc = R_ALT_REF + tg["h"]
            h1 = tg.get("h1")
            if h1 is None or h1 >= tg["h"] - 1e-6:
                return {"two": False, "r1": rc, "v1": sqrt(MU / rc), "rc": rc, "inc": inc, "a_t": rc, "e_t": 0.0}
            r1 = R_ALT_REF + h1
            ra = rc + self.cfg["r1_bias"]
            v1 = sqrt(2.0 * MU * ra / (r1 * (r1 + ra)))
            return {"two": True, "r1": r1, "v1": v1, "rc": rc, "inc": inc, "a_t": rc, "e_t": 0.0}
        rp = R_ALT_REF + tg["hp"]
        ra = R_ALT_REF + tg["ha"]
        v1 = sqrt(2.0 * MU * ra / (rp * (rp + ra)))
        return {"two": False, "r1": rp, "v1": v1, "rc": None, "inc": inc,
                "a_t": 0.5 * (rp + ra), "e_t": (ra - rp) / (ra + rp)}

    def _make_peg(self, mode="std"):
        c = self.cfg
        p = Peg(grav=c["peg_grav"], alpha=c["peg_alpha"], tol=c["peg_tol"],
                max_first=c["peg_max_first"], max_iter=c["peg_max_iter"], mode=mode)
        p.use_rbias = c["peg_rbias"]
        p.crit = c["peg_crit"]
        return p

    def fly(self):
        try:
            self._fly()
        except FlightFail as e:
            self.res["fail"] = str(e)
        except (ValueError, ZeroDivisionError, OverflowError) as e:
            self.res["fail"] = "numerical:" + repr(e)
        self.res["nsteps"] = self.nsteps
        self.res["maxq"] = {"q": self.maxq[0], "t": self.maxq[1], "alt": self.maxq[2], "mach": self.maxq[3]}
        return self.res

    def _fly(self):
        c = self.cfg
        veh = self.veh
        st = veh.stages
        n = len(st)
        res = self.res
        tg = self._targets()
        res["tg"] = tg
        # ---------------- stage 1 (open loop)
        self.h = c["h_atm"]
        self._ignite(0)
        t_bo = self.t_dep
        self.dmode = 0
        res["liftoff_acc"] = self.snapshot()["acc"]
        if self._advance(t_bo, lambda t, y: sqrt((y[3] + OMEGA * y[1]) ** 2 + (y[4] - OMEGA * y[0]) ** 2 + y[5] ** 2) - c["v_vert"]):
            self.t_kick = self.t
            self.dmode = 1
            res["t_kick"] = self.t
            if c["kick_mode"] == "angle":
                self.kick_lim = self.theta_k
                self._advance(min(self.t + self.theta_k / self.rate, t_bo))
                th = self.theta_k

                def g_hold(t, y):
                    ang = OMEGA * t
                    cz, sz = cos(ang), sin(ang)
                    u0 = self.up0
                    ux = cz * u0[0] - sz * u0[1]; uy = sz * u0[0] + cz * u0[1]; uzz = u0[2]
                    wx = y[3] + OMEGA * y[1]; wy = y[4] - OMEGA * y[0]; wz = y[5]
                    va = sqrt(wx * wx + wy * wy + wz * wz)
                    return acos(max(-1.0, min(1.0, (wx * ux + wy * uy + wz * uzz) / va))) - th
                if self._advance(t_bo, g_hold):
                    self.dmode = 3
                    res["t_gt"] = self.t
                    self._advance(t_bo)
            else:  # Ares I form: constant pitch rate until q reaches kick_q, then gravity turn
                self.kick_lim = 1e9
                if self._advance(t_bo, lambda t, y: self.air(y)[5] - c["kick_q"]):
                    res["kick_angle_end"] = self.rate * (self.t - self.t_kick) / DEG
                    res["aoa_at_switch"] = W.angle_between(self.thrust_dir(), (self.y[3] + OMEGA * self.y[1], self.y[4] - OMEGA * self.y[0], self.y[5])) / DEG
                    self.dmode = 3
                    res["t_gt"] = self.t
                    self._advance(t_bo)
        self._burnout(0)
        self.fair_armed = True
        self._advance(self.t + c["coast_sep"])
        # ---------------- upper stages
        k = 1
        peg_from = 1 if (n == 2 or c["peg_start"] == "stage2") else n - 1
        while k < peg_from:
            self._ignite(k)
            self.dmode = 4
            self.h = c["h_vac"]
            res["ol_jump_deg"] = W.angle_between(self.thrust_dir(), self.last_thrust_dir) / DEG
            self._advance(self.t_dep)
            self._burnout(k)
            self._advance(self.t + c["coast_sep"])
            k += 1
        self._ignite(k)
        y = self.y
        r = (y[0], y[1], y[2]); v = (y[3], y[4], y[5])
        peg = self._make_peg("inc" if c["plane_mode"] == "inc" else "std")
        hn, clamped = target_plane_normal(r, v, tg["inc"])
        res["plane_clamped"] = clamped
        res["plane_change_at_peg_start_deg"] = W.angle_between(hn, cross(r, v)) / DEG
        peg.set_target(tg["r1"], tg["v1"], 0.0, (-hn[0], -hn[1], -hn[2]))
        if c["plane_mode"] == "inc":
            peg.inc_t = tg["inc"]
            peg.a1 = c["inc_a1"]
        res["peg_start"] = self.snapshot()
        res["peg_start_state"] = (r, v, y[6], self.t)
        if c["att_bias1"] is not None:
            kind, ang = c["att_bias1"]
            self.bias_kind = 2 if kind == "pitch" else 1
            self.bias_n = hn
            self.bias_c, self.bias_s = cos(ang), sin(ang)
        self.a_cut = 0.5 * (tg["r1"] + tg["rc"] + c["r1_bias"]) if tg["two"] else tg["a_t"]
        self._guided(k, peg, "burn1")
        self.bias_kind = 0
        res["cut1_thrust_vel_angle_deg"] = W.angle_between(self.thrust_dir(), (self.y[3], self.y[4], self.y[5])) / DEG
        co = self.snapshot()
        co["name"] = "cutoff1"
        res["stages"].append(co)
        self.thr_on = False
        res["losses1"] = self._losses()
        y = self.y
        res["el1"] = elements((y[0], y[1], y[2]), (y[3], y[4], y[5]))
        res["t_co1"] = self.t
        res["rem1"] = y[6] - (st[-1].dry + self.payload + (veh.fairing if self.fairing_on else 0.0))
        r1v = (y[0], y[1], y[2]); v1v = (y[3], y[4], y[5])
        a1t = 0.5 * (tg["r1"] + (tg["rc"] + self.cfg["r1_bias"])) if tg["two"] else tg["a_t"]
        e1t = ((tg["rc"] + self.cfg["r1_bias"] - tg["r1"]) / (tg["rc"] + self.cfg["r1_bias"] + tg["r1"])) if tg["two"] else tg["e_t"]
        res["err1"] = {"da": res["el1"][0] - a1t, "de": res["el1"][1] - e1t, "di": (res["el1"][2] - tg["inc"]) / DEG,
                       "dr": norm(r1v) - tg["r1"], "dv": norm(v1v) - tg["v1"], "dfpa": flight_path_angle(r1v, v1v) / DEG}
        if tg["two"]:
            self._coast_burn2(tg)
        self._final(tg)

    def _losses(self):
        y = self.y
        w = (y[3] + OMEGA * y[1], y[4] - OMEGA * y[0], y[5])
        return {"ideal": y[10], "press": y[11], "drag": y[12], "drag_proj_in": y[13], "grav_in": y[14],
                "steer_in": y[15], "grav_rel": y[16], "steer_rel": y[17],
                "v_in": sqrt(y[3] ** 2 + y[4] ** 2 + y[5] ** 2), "v_rel": norm(w)}

    # ------------------------------------------------------------------
    def _coast_burn2(self, tg):
        c = self.cfg
        st = self.veh.stages
        s = st[-1]
        res = self.res
        t_co = self.t
        saved = (self.t, list(self.y), self.fairing_on, self.fair_armed, self.aero_on, len(res["events"]))
        self.h = c["h_coast"]
        # ---- planning pass: find the apogee of the coast (same dynamics)
        gate = t_co + 300.0

        def g_apo(t, y):
            if t < gate:
                return -1.0
            return -(y[0] * y[3] + y[1] * y[4] + y[2] * y[5])
        if not self._advance(t_co + 20000.0, g_apo, etol=1e-3):
            raise FlightFail("no_apogee")
        t_apo = self.t
        ya = self.y
        r_apo = sqrt(ya[0] ** 2 + ya[1] ** 2 + ya[2] ** 2)
        v_apo = sqrt(ya[3] ** 2 + ya[4] ** 2 + ya[5] ** 2)
        m = ya[6]
        vc = sqrt(MU / tg["rc"])
        dv2 = abs(vc - v_apo)
        tau = m / s.mdot
        tb2 = tau * (1.0 - exp(-dv2 / s.vex))
        t_ig = t_apo - 0.5 * tb2 + c["ig_offset"]
        res["apo"] = {"t": t_apo, "r": r_apo, "v": v_apo, "dr": r_apo - tg["rc"], "dv2_plan": dv2, "tb2_plan": tb2,
                      "t_ig": t_ig, "lat": asin(ya[2] / r_apo) / DEG}
        # ---- flight pass: restore and coast to the ignition time
        self.t, self.y, self.fairing_on, self.fair_armed, self.aero_on = saved[0], list(saved[1]), saved[2], saved[3], saved[4]
        del res["events"][saved[5]:]
        track = {"min_alt": 1e12, "drag_dv": 0.0, "min_r": 1e12}

        def hook(t0, y0, t1, y1):
            a0 = self.air(y0); a1 = self.air(y1)
            if a1[0] < track["min_alt"]:
                track["min_alt"] = a1[0]
            if a0[0] < track["min_alt"]:
                track["min_alt"] = a0[0]
            r1 = sqrt(y1[0] ** 2 + y1[1] ** 2 + y1[2] ** 2)
            if r1 < track["min_r"]:
                track["min_r"] = r1
            if not self.aero_on:   # drag that the "no aero after fairing drop" rule leaves out (computed, not applied)
                d0 = a0[5] * self.s_ref * self._ca_off(a0[6]) / y0[6]
                d1 = a1[5] * self.s_ref * self._ca_off(a1[6]) / y1[6]
                track["drag_dv"] += 0.5 * (d0 + d1) * (t1 - t0)
        fair_on_at_co = self.fairing_on
        drag_before = self.y[12]
        track["min_r"] = sqrt(self.y[0] ** 2 + self.y[1] ** 2 + self.y[2] ** 2)
        self.step_hook = hook
        self._advance(t_ig)
        self.step_hook = None
        res["coast"] = {"dur": t_ig - t_co, "min_alt": track["min_alt"], "drag_dv_not_applied": track["drag_dv"],
                        "min_h_sph": track["min_r"] - R_ALT_REF, "drag_dv_applied": self.y[12] - drag_before,
                        "fairing_on_at_cutoff1": fair_on_at_co, "fairing_on_at_end": self.fairing_on}
        # ---- burn 2
        self._ignite(len(st) - 1, restart=True)
        y = self.y
        r = (y[0], y[1], y[2]); v = (y[3], y[4], y[5])
        mode = c["burn2_mode"]
        if mode == "auto":
            mode = "std" if tb2 > c["burn2_short"] else "vel_a"
        res["burn2_mode"] = mode
        peg = self._make_peg("std" if mode == "std" else "vel")
        if mode == "vel_a":
            peg.a_t = tg["rc"]
        if c["burn2_plane"] == "retarget":
            hn, clamped = target_plane_normal(r, v, tg["inc"])
        else:
            hn, clamped = unit(cross(r, v)), False
        res["plane2_clamped"] = clamped
        peg.set_target(tg["rc"], vc, 0.0, (-hn[0], -hn[1], -hn[2]))
        if c["oop_bias2"] != 0.0:
            self.bias_n = hn
            self.bias_kind = 1
            self.bias_c, self.bias_s = cos(c["oop_bias2"]), sin(c["oop_bias2"])
        self.a_cut = tg["rc"]
        ig = self.snapshot()
        ig["name"] = "ignition2"
        res["stages"].append(ig)
        res["ig2"] = {"t": self.t, "m": y[6], "acc0": s.f_vac / y[6], "el": elements(r, v),
                      "lat": asin(y[2] / norm(r)) / DEG}
        dv_before = y[10]
        self.last_thrust_dir = unit(v)
        self._guided(len(st) - 1, peg, "burn2")
        self.bias_kind = 0
        self.thr_on = False
        y = self.y
        res["burn2"] = {"dur": self.t - res["ig2"]["t"], "dv": y[10] - dv_before, "acc1": s.f_vac / y[6]}
        co = self.snapshot()
        co["name"] = "cutoff2"
        res["stages"].append(co)

    def _ca_off(self, mach):
        u = mach / self.ca_dm
        i = int(u)
        if i >= self.ca_n:
            return self.ca_off[self.ca_n]
        return self.ca_off[i] + (u - i) * (self.ca_off[i + 1] - self.ca_off[i])

    def _final(self, tg):
        res = self.res
        st = self.veh.stages
        y = self.y
        r = (y[0], y[1], y[2]); v = (y[3], y[4], y[5])
        a, e, inc, rp, ra = elements(r, v)
        s = st[-1]
        rem = y[6] - (s.dry + self.payload + (self.veh.fairing if self.fairing_on else 0.0))
        res["t_final"] = self.t
        res["a"] = a; res["e"] = e; res["inc"] = inc / DEG
        res["da"] = a - tg["a_t"]; res["de"] = e - tg["e_t"]; res["di"] = (inc - tg["inc"]) / DEG
        res["hp"] = rp - R_ALT_REF; res["ha"] = ra - R_ALT_REF
        res["rem"] = rem
        res["rem_pct"] = 100.0 * rem / s.prop
        mdry = y[6] - rem
        res["rem_dv"] = s.vex * log(y[6] / mdry) if rem > 0 else -s.vex * log(mdry / y[6])
        res["m_final"] = y[6]
        res["fairing_on_final"] = self.fairing_on
        res["r_final"] = norm(r); res["v_final"] = norm(v); res["fpa_final"] = flight_path_angle(r, v) / DEG
        res["losses_total"] = self._losses()


# ----------------------------------------------------------------------------
def fly(veh_name, payload, lat, az, theta_k, target, **kw):
    veh = W.vehicle_A(payload) if veh_name == "A" else W.vehicle_B(payload)
    return Sim(veh, payload, lat, az, theta_k, target, **kw).fly()


def rem_or_fail(res, bad=-1e6):
    """objective for searches: remaining propellant [kg]; `bad` if the flight failed."""
    if res["fail"] is not None or "rem" not in res:
        return bad
    return res["rem"]


def peg_stats(res, tag=None):
    """summary of the PEG log of one flight"""
    log = [p for p in res["peg"] if tag is None or p["tag"] == tag]
    if not log:
        return {}
    first = log[0]
    later = log[1:]
    act = [p for p in later if not p["frozen"]]
    tco = [p["t"] + p["tgo"] for p in log]
    mono = all(log[i + 1]["tgo"] < log[i]["tgo"] for i in range(len(log) - 1))
    tmr = max(act, key=lambda p: p["rate"])["t"] if act else None
    tmj = max(act, key=lambda p: p["jump"])["t"] if act else None
    jf = None
    for i in range(1, len(log)):
        if log[i - 1]["fairing_on"] and not log[i]["fairing_on"]:
            jf = tco[i] - tco[i - 1]
    # drift of the predicted cutoff time, excluding the step at the fairing drop
    drift = 0.0
    for i in range(1, len(log)):
        if not (log[i - 1]["fairing_on"] and not log[i]["fairing_on"]):
            drift += tco[i] - tco[i - 1]
    return {"t_max_rate": tmr, "t_max_jump": tmj, "tco_jump_fairing": jf, "tco_drift_excl_fairing": drift,
            "max_tco_step": max([abs(tco[i] - tco[i - 1]) for i in range(1, len(log))
                                 if not (log[i - 1]["fairing_on"] and not log[i]["fairing_on"])], default=0.0),
            "n_miss_gt_0p1": sum(1 for p in log if p["miss"] > 0.1), "n_miss_gt_1": sum(1 for p in log if p["miss"] > 1.0),
            "n_calls": len(log), "iters_first": first["iters"], "conv_first": first["conv"],
            "n_nonconv": sum(1 for p in log if not p["conv"]),
            "max_iters_later": max([p["iters"] for p in later], default=0),
            "mean_iters_later": (sum(p["iters"] for p in later) / len(later)) if later else 0.0,
            "ang_vair": first.get("ang_vair"), "ang_vin": first.get("ang_vin"),
            "ang_prev": first.get("ang_prev_thrust"),
            "q0": first.get("q"), "alt0": first.get("alt"), "mach0": first.get("mach"), "fpa0": first.get("fpa"),
            "max_rate": max([p["rate"] for p in act], default=0.0),
            "max_jump": max([p["jump"] for p in act], default=0.0),
            "tgo_first": first["tgo"], "tgo_monotonic": mono,
            "tco_first": tco[0], "tco_last": tco[-1], "tco_min": min(tco), "tco_max": max(tco),
            "any_insuff": any(p["insuff"] for p in log)}
