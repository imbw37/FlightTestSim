"""opt.py - 1-D bracketed searches on the pitch-over angle and the launch azimuth, with evaluation counting."""
import csv
import os
from math import sqrt

from scipy.optimize import minimize_scalar

import world as W
import sim as S

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
os.makedirs(OUT, exist_ok=True)
BAD = -1e6


def wcsv(name, header, rows):
    with open(os.path.join(OUT, name), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


class Counter:
    """wraps the objective; remembers every evaluation (x, f) in order."""

    def __init__(self, f):
        self.f = f
        self.hist = []
        self.cache = {}

    def __call__(self, x):
        key = round(float(x), 9)
        if key in self.cache:
            return self.cache[key]
        v = self.f(float(x))
        self.cache[key] = v
        self.hist.append((float(x), v))
        return v

    def best(self):
        return max(self.hist, key=lambda p: p[1])


def search_max(f, grid, xatol):
    """coarse grid -> bracket around the best grid point -> bounded Brent (scipy 'bounded').
    returns (x_best, f_best, counter)."""
    c = f if isinstance(f, Counter) else Counter(f)
    vals = [c(x) for x in grid]
    i = max(range(len(grid)), key=lambda j: vals[j])
    if vals[i] <= BAD:
        return None, BAD, c
    lo = grid[max(i - 1, 0)]
    hi = grid[min(i + 1, len(grid) - 1)]
    minimize_scalar(lambda x: -c(x), bounds=(lo, hi), method="bounded", options={"xatol": xatol, "maxiter": 60})
    xb, fb = c.best()
    return xb, fb, c


def first_azimuth(lat, target, southerly=False):
    """REFERENCES 5.2 first guess; V_T = horizontal inertial speed at the first cutoff."""
    if target["kind"] == "circ":
        rc = W.R_ALT_REF + target["h"]
        h1 = target.get("h1")
        if h1 is None or h1 >= target["h"]:
            vt = sqrt(W.MU / rc)
        else:
            r1 = W.R_ALT_REF + h1
            vt = sqrt(2 * W.MU * rc / (r1 * (r1 + rc)))
    else:
        rp = W.R_ALT_REF + target["hp"]; ra = W.R_ALT_REF + target["ha"]
        vt = sqrt(2 * W.MU * ra / (rp * (rp + ra)))
    return W.azimuth_guess(lat, target["inc"], vt, southerly)


def rem(veh, payload, lat, az, th, target, cfg):
    return S.rem_or_fail(S.fly(veh, payload, lat, az, th, target, **cfg), BAD)


THETA_GRID = [0.5 + 0.5 * i for i in range(12)]     # 0.5 .. 6.0 deg


def optimise(veh, payload, lat, target, cfg=None, az0=None, southerly=False, do_az=True,
             theta_grid=None, az_span=(-6.0, -3.0, 0.0, 3.0, 6.0), th_tol=0.002, az_tol=0.01):
    """theta_k search -> azimuth search -> theta_k search again.
    returns dict(theta, az, rem, n_eval, az_guess, rem_at_guess, theta_at_guess)."""
    cfg = cfg or {}
    if az0 is None:
        g = first_azimuth(lat, target, southerly)
        az0 = g[1]
    grid = theta_grid or THETA_GRID
    n = 0
    th, f, c = search_max(lambda x: rem(veh, payload, lat, az0, x, target, cfg), grid, th_tol)
    n += len(c.hist)
    out = {"az_guess": az0, "theta_at_guess": th, "rem_at_guess": f, "theta": th, "az": az0, "rem": f}
    if th is None:
        out["n_eval"] = n
        return out
    if do_az:
        az, f2, c2 = search_max(lambda a: rem(veh, payload, lat, a, th, target, cfg), [az0 + d for d in az_span], az_tol)
        n += len(c2.hist)
        th2, f3, c3 = search_max(lambda x: rem(veh, payload, lat, az, x, target, cfg),
                                 [th - 0.3, th - 0.1, th, th + 0.1, th + 0.3], th_tol)
        n += len(c3.hist)
        if f3 >= f2:
            out.update(theta=th2, az=az, rem=f3)
        else:
            out.update(theta=th, az=az, rem=f2)
    out["n_eval"] = n
    return out
