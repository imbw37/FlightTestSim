"""peg.py - UPFG-type Powered Explicit Guidance, one cycle as in REFERENCES.md 1.6.

Phases seen by the guidance (current phase first):
    ('b', vex, tau, tb)       burn of fixed remaining duration tb (stage burns to depletion)
    ('c', tc)                 unpowered coast of fixed duration
    ('f', vex, tau, tb_max)   final burn, duration solved from |v_go| (tb_max only used for a flag)
tau = (mass at the start of that phase) / mdot,  vex = F/mdot.

Terminal-constraint modes:
    'std'   radius r_d, speed v_d, flight-path angle gamma_d, plane i_y fixed (UPFG standard ascent)
    'vel'   no position constraint (lambda_dot = 0); speed defined at the predicted cutoff radius:
            v = sqrt(mu(2/r_p - 1/a_t)) if a_t is given, else the fixed v_d.   (for very short burns)
    'inc'   Jaggers 1974 inclination-only form (REFERENCES 1.2(d)): plane normal from the predicted
            cutoff state, S_eps = a1 (cos i_D - cos i_pred) drives the inclination error to zero.
"""
from math import sqrt, sin, cos, exp, log, acos, atan
from world import MU, dot, cross, norm, unit, kepler, propagate_grav


class Peg:
    def __init__(self, grav="j2", alpha=1.0, tol=0.01, max_first=50, max_iter=10, mode="std"):
        self.grav = grav            # 'kepler' or 'j2' (numerical propagation of the coast trajectory)
        self.alpha = alpha          # corrector damping (1.0 = Shuttle ascent, 0.5 = SLS)
        self.tol = tol              # convergence: |v_go' - v_go| < tol  [m/s]
        self.max_first = max_first  # iteration cap at the first call
        self.max_iter = max_iter    # iteration cap at later calls (SLS: 10)
        self.mode = mode
        self.inited = False
        self.a_t = None             # for 'vel' mode: target semi-major axis (energy), or None
        self.inc_t = None           # for 'inc' mode
        self.a1 = 1.0
        self.j2_hmax = 30.0         # step of the numerical coast propagation [s]
        self.lamdot_max = None      # optional limit on |lambda_dot| (not used by default)
        self.use_rbias = True       # UPFG r_bias feedback (False: r_bias = 0, a variant studied in M6)
        self.frozen_lamdot = None   # terminal mode: lambda_dot held (position constraint released)
        self.crit = "abs"           # convergence test: 'abs' (|miss| < tol) or 'rel' (see call())

    def set_target(self, rd_mag, vd_mag, gamma, iy):
        self.rd_mag = rd_mag
        self.vd_mag = vd_mag
        self.sg = sin(gamma)
        self.cg = cos(gamma)
        self.iy = iy                # = -(unit angular momentum of the target plane)
        self.inited = False
        self.frozen_lamdot = None

    # ------------------------------------------------------------------
    def _init(self, r, v):
        iy = self.iy
        d = dot(r, iy)
        rp = (r[0] - d * iy[0], r[1] - d * iy[1], r[2] - d * iy[2])
        ix = unit(rp)
        iz = cross(ix, iy)
        self.rd = (self.rd_mag * ix[0], self.rd_mag * ix[1], self.rd_mag * ix[2])
        vd = self._vd(ix, iz, iy, norm(r))
        # first estimate (REFERENCES 1.6 step 0): v_go = v_d - v
        self.vgo = (vd[0] - v[0], vd[1] - v[1], vd[2] - v[2])
        rn = norm(r)
        k = -0.5 * MU / (rn * rn * rn)
        self.rgrav = (k * r[0], k * r[1], k * r[2])     # "1 s manoeuvre", scaled by (tgo/1)^2
        self.tgo_prev = 1.0
        self.rbias = (0.0, 0.0, 0.0)
        self.inited = True

    def _vd(self, ix, iz, iy, rmag, s_eps=0.0):
        if self.mode == "vel" and self.a_t is not None:
            vm = sqrt(MU * (2.0 / rmag - 1.0 / self.a_t))
        else:
            vm = self.vd_mag
        if s_eps != 0.0:
            c = sqrt(max(0.0, 1.0 - s_eps * s_eps))
            a, b, d = vm * self.sg * c, vm * s_eps, vm * self.cg * c
            return (a * ix[0] + b * iy[0] + d * iz[0], a * ix[1] + b * iy[1] + d * iz[1],
                    a * ix[2] + b * iy[2] + d * iz[2])
        a, d = vm * self.sg, vm * self.cg
        return (a * ix[0] + d * iz[0], a * ix[1] + d * iz[1], a * ix[2] + d * iz[2])

    # ------------------------------------------------------------------
    @staticmethod
    def thrust_integrals(phases, vgo_mag):
        """returns (L, J, S, Q, P, H, tgo, tb_final, insufficient, n_burns_used).
        Closed forms of REFERENCES 1.1(d) written for an arbitrary list of burns and coasts
        (derivation in REPORT.md; verified against numerical quadrature in selfcheck.py)."""
        phs = list(phases)
        while True:
            lfix = 0.0
            nb = 0
            for ph in phs:
                if ph[0] == "b":
                    lfix += ph[1] * log(ph[2] / (ph[2] - ph[3]))
                    nb += 1
                elif ph[0] == "f":
                    nb += 1
            if phs[-1][0] == "f":
                l_last = vgo_mag - lfix
                if l_last > 0.0 or nb == 1:
                    break
                # cutoff would come before the last stage ignites: drop it (and the coast before it)
                phs.pop()
                while phs and phs[-1][0] == "c":
                    phs.pop()
                last = phs.pop()
                phs.append(("f", last[1], last[2], last[3]))
            else:
                raise ValueError("last phase must be the final burn")
        L = J = S = Q = P = H = 0.0
        T = 0.0
        tb_f = 0.0
        insufficient = False
        for ph in phs:
            kind = ph[0]
            if kind == "c":
                tc = ph[1]
                S += L * tc
                Q += J * tc
                P += H * tc
                T += tc
                continue
            vex, tau = ph[1], ph[2]
            if kind == "b":
                tb = ph[3]
                li = vex * log(tau / (tau - tb))
            else:
                li = max(l_last, 0.0)
                tb = tau * (1.0 - exp(-li / vex))
                tb_f = tb
                insufficient = tb > ph[3]
            jl = tau * li - vex * tb
            sl = -jl + tb * li
            ql = sl * tau - 0.5 * vex * tb * tb
            pl = ql * tau - vex * tb * tb * tb / 6.0
            hl = tau * jl - 0.5 * vex * tb * tb
            S += L * tb + sl
            Q += J * tb + T * sl + ql
            P += H * tb + T * T * sl + 2.0 * T * ql + pl
            J += T * li + jl
            H += T * T * li + 2.0 * T * jl + hl
            L += li
            T += tb
        return L, J, S, Q, P, H, T, tb_f, insufficient, nb

    # ------------------------------------------------------------------
    def _pass(self, r, v, phases):
        vgo = self.vgo
        vgo_mag = norm(vgo)
        L, J, S, Q, P, H, tgo, tb_f, insufficient, nb = self.thrust_integrals(phases, vgo_mag)
        lam = (vgo[0] / vgo_mag, vgo[1] / vgo_mag, vgo[2] / vgo_mag)
        iy = self.iy
        # --- turning rate (step 4)
        sc = (tgo / self.tgo_prev) ** 2
        rgrav = (self.rgrav[0] * sc, self.rgrav[1] * sc, self.rgrav[2] * sc)
        rd = self.rd
        rgo = (rd[0] - (r[0] + v[0] * tgo + rgrav[0]),
               rd[1] - (r[1] + v[1] * tgo + rgrav[1]),
               rd[2] - (r[2] + v[2] * tgo + rgrav[2]))
        JL = J / L
        if self.mode == "vel":
            lamdot = (0.0, 0.0, 0.0)
            lamdot_mag = 0.0
            iF = lam
            vthrust = (L * lam[0], L * lam[1], L * lam[2])
            rthrust = (S * lam[0], S * lam[1], S * lam[2])
            self.rbias = (0.0, 0.0, 0.0)
        else:
            if self.frozen_lamdot is not None:
                # terminal mode: the steering rate is held, the position constraint is no longer enforced
                lamdot = self.frozen_lamdot
                lamdot_mag = norm(lamdot)
            else:
                iz = unit(cross(rd, iy))
                d = dot(iz, rgo)
                rgoxy = (rgo[0] - d * iz[0], rgo[1] - d * iz[1], rgo[2] - d * iz[2])
                rgoz = (S - dot(lam, rgoxy)) / dot(lam, iz)
                rb = self.rbias
                rgo = (rgoxy[0] + rgoz * iz[0] + rb[0], rgoxy[1] + rgoz * iz[1] + rb[1],
                       rgoxy[2] + rgoz * iz[2] + rb[2])
                den = Q - S * JL
                lamdot = ((rgo[0] - S * lam[0]) / den, (rgo[1] - S * lam[1]) / den, (rgo[2] - S * lam[2]) / den)
                lamdot_mag = norm(lamdot)
                if self.lamdot_max is not None and lamdot_mag > self.lamdot_max:
                    k = self.lamdot_max / lamdot_mag
                    lamdot = (lamdot[0] * k, lamdot[1] * k, lamdot[2] * k)
                    lamdot_mag = self.lamdot_max
            # --- steering (step 5) and turning-thrust correction (step 6)
            iF = unit((lam[0] - JL * lamdot[0], lam[1] - JL * lamdot[1], lam[2] - JL * lamdot[2]))
            phi = acos(max(-1.0, min(1.0, dot(iF, lam))))
            phidot = -phi * L / J
            kv = L - 0.5 * L * phi * phi - J * phi * phidot - 0.5 * H * phidot * phidot
            kr = S - 0.5 * S * phi * phi - Q * phi * phidot - 0.5 * P * phidot * phidot
            kn = S * phi + Q * phidot
            if lamdot_mag > 1e-300:
                u = (lamdot[0] / lamdot_mag, lamdot[1] / lamdot_mag, lamdot[2] / lamdot_mag)
            else:
                u = (0.0, 0.0, 0.0)
            vthrust = (kv * lam[0], kv * lam[1], kv * lam[2])
            rthrust = (kr * lam[0] - kn * u[0], kr * lam[1] - kn * u[1], kr * lam[2] - kn * u[2])
            if self.use_rbias and self.frozen_lamdot is None:
                self.rbias = (rgo[0] - rthrust[0], rgo[1] - rthrust[1], rgo[2] - rthrust[2])
        vbias = (vgo[0] - vthrust[0], vgo[1] - vthrust[1], vgo[2] - vthrust[2])
        # --- gravity by the equivalent coast trajectory (step 7)
        rc1 = (r[0] - 0.1 * rthrust[0] - tgo / 30.0 * vthrust[0],
               r[1] - 0.1 * rthrust[1] - tgo / 30.0 * vthrust[1],
               r[2] - 0.1 * rthrust[2] - tgo / 30.0 * vthrust[2])
        vc1 = (v[0] + 1.2 * rthrust[0] / tgo - 0.1 * vthrust[0],
               v[1] + 1.2 * rthrust[1] / tgo - 0.1 * vthrust[1],
               v[2] + 1.2 * rthrust[2] / tgo - 0.1 * vthrust[2])
        if self.grav == "kepler":
            rc2, vc2 = kepler(rc1, vc1, tgo)
        elif self.grav == "j2":
            rc2, vc2 = propagate_grav(rc1, vc1, tgo, True, 4, self.j2_hmax)
        else:  # 'mu_num' : numerical, inverse-square only (for checks)
            rc2, vc2 = propagate_grav(rc1, vc1, tgo, False, 4, self.j2_hmax)
        vgrav = (vc2[0] - vc1[0], vc2[1] - vc1[1], vc2[2] - vc1[2])
        rgrav = (rc2[0] - rc1[0] - vc1[0] * tgo, rc2[1] - rc1[1] - vc1[1] * tgo, rc2[2] - rc1[2] - vc1[2] * tgo)
        # --- predicted cutoff position, desired velocity (step 8)
        rp = (r[0] + v[0] * tgo + rgrav[0] + rthrust[0],
              r[1] + v[1] * tgo + rgrav[1] + rthrust[1],
              r[2] + v[2] * tgo + rgrav[2] + rthrust[2])
        s_eps = 0.0
        if self.mode == "inc":
            vp = (v[0] + vgrav[0] + vthrust[0], v[1] + vgrav[1] + vthrust[1], v[2] + vgrav[2] + vthrust[2])
            iy = unit(cross(vp, rp))                      # = -h_pred
            s_eps = self.a1 * (cos(self.inc_t) + iy[2])   # cos i_D - cos i_pred
            s_eps = max(-0.2, min(0.2, s_eps))
            rp = (rp[0] + S * s_eps * iy[0], rp[1] + S * s_eps * iy[1], rp[2] + S * s_eps * iy[2])
            self.iy = iy
            rpn = norm(rp)
            rdm = self.rd_mag
        else:
            d = dot(rp, iy)
            rp = (rp[0] - d * iy[0], rp[1] - d * iy[1], rp[2] - d * iy[2])
            rpn = norm(rp)
            rdm = rpn if self.mode == "vel" else self.rd_mag
        ix = (rp[0] / rpn, rp[1] / rpn, rp[2] / rpn)
        rd = (rdm * ix[0], rdm * ix[1], rdm * ix[2])
        iz = cross(ix, iy)
        vd = self._vd(ix, iz, iy, rdm, s_eps)
        # --- corrector (step 9)
        vgop = (vd[0] - v[0] - vgrav[0] + vbias[0], vd[1] - v[1] - vgrav[1] + vbias[1],
                vd[2] - v[2] - vgrav[2] + vbias[2])
        miss = (vgop[0] - vgo[0], vgop[1] - vgo[1], vgop[2] - vgo[2])
        a = self.alpha
        self.vgo = (vgo[0] + a * miss[0], vgo[1] + a * miss[1], vgo[2] + a * miss[2])
        self.rgrav = rgrav
        self.rd = rd
        self.tgo_prev = tgo
        return {"lam": lam, "lamdot": lamdot, "JL": JL, "tgo": tgo, "iF": iF, "miss": norm(miss),
                "lamdot_mag": lamdot_mag, "tb_f": tb_f, "insufficient": insufficient, "nb": nb,
                "rd": rd, "vd": vd, "vgo_mag": vgo_mag, "L": L}

    # ------------------------------------------------------------------
    def call(self, r, v, dv_sensed, phases, dt_since_last=None):
        """one guidance call.  Iterates the predictor-corrector until converged
        (at most max_first passes at the first call, max_iter afterwards).
        crit 'abs' (default): |miss| < tol.
        crit 'rel' (the criterion of the draft experiment specification, used only by spec_check.py):
            |miss| <= max(tol, 1e-5 |v_go|)  and  the predicted cutoff time moved by <= 0.01 s since the previous pass
            (for the first pass of a later call: since the previous call, which needs dt_since_last)."""
        first = not self.inited
        if first:
            self._init(r, v)
            tgo_ref = None
        else:
            vg = self.vgo
            self.vgo = (vg[0] - dv_sensed[0], vg[1] - dv_sensed[1], vg[2] - dv_sensed[2])
            tgo_ref = (self.tgo_prev - dt_since_last) if dt_since_last is not None else None
        cap = self.max_first if first else self.max_iter
        it = 0
        hist = []
        while True:
            out = self._pass(r, v, phases)
            it += 1
            hist.append(out["miss"])
            if self.crit == "rel":
                ok = (out["miss"] <= max(self.tol, 1e-5 * out["vgo_mag"])
                      and tgo_ref is not None and abs(out["tgo"] - tgo_ref) <= 0.01)
            else:
                ok = out["miss"] < self.tol
            tgo_ref = out["tgo"]
            if ok or it >= cap:
                break
            if not (out["miss"] < 1e7 and out["tgo"] < 1e5):   # diverged
                break
        out["iters"] = it
        out["converged"] = ok
        out["first"] = first
        out["miss_hist"] = hist
        return out
