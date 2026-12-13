"""m9.py - M9: how many trajectory evaluations a robust 1-D search needs to get within 1 kg (A) / 10 kg (B)
of the optimum, for the pitch-over angle and for the launch azimuth."""
from math import sqrt
from multiprocessing import Pool

from scipy.optimize import minimize_scalar

import world as W
import sim as S
import opt as O
import design as D

GR = (sqrt(5.0) - 1.0) / 2.0


def golden(f, a, b, xtol, maxit=60):
    c = b - GR * (b - a); d = a + GR * (b - a)
    fc, fd = f(c), f(d)
    while abs(b - a) > xtol and maxit > 0:
        maxit -= 1
        if fc > fd:
            b, d, fd = d, c, fc
            c = b - GR * (b - a); fc = f(c)
        else:
            a, c, fc = c, d, fd
            d = a + GR * (b - a); fd = f(d)
    return (a + b) / 2


def brent(f, a, b, xtol):
    minimize_scalar(lambda x: -f(x), bounds=(a, b), method="bounded", options={"xatol": xtol, "maxiter": 80})


def grid_brent(f, grid, xtol):
    vals = [f(x) for x in grid]
    i = max(range(len(grid)), key=lambda j: vals[j])
    # expand if the best point is at an edge of the grid
    step = grid[1] - grid[0]
    g = list(grid)
    while i == 0 and len(g) < 40:
        g.insert(0, g[0] - step); vals.insert(0, f(g[0])); i = max(range(len(g)), key=lambda j: vals[j])
    while i == len(g) - 1 and len(g) < 40:
        g.append(g[-1] + step); vals.append(f(g[-1])); i = max(range(len(g)), key=lambda j: vals[j])
    brent(f, g[max(i - 1, 0)], g[min(i + 1, len(g) - 1)], xtol)


def measure(run, fobj, fstar, tol):
    c = O.Counter(fobj)
    run(c)
    best = -1e30
    n_hit = None
    for k, (x, v) in enumerate(c.hist):
        if v > best:
            best = v
        if n_hit is None and best >= fstar - tol:
            n_hit = k + 1
    xb, fb = c.best()
    return n_hit, len(c.hist), fstar - fb, xb


def case(item):
    name, d, tol = item
    veh, payload, lat, tgt = d["veh"], d["payload"], d["lat"], d["target"]
    th_s, az_s, azg = d["theta"], d["az"], d["az_guess"]
    rows = []
    # truth: polish the optimum locally
    c = O.Counter(lambda x: O.rem(veh, payload, lat, az_s, x, tgt, {}))
    brent(c, th_s - 0.05, th_s + 0.05, 1e-4)
    th_s, fstar = c.best()
    for over in (True, False):
        cfg = {} if over else {"allow_overburn": False}
        lab = "" if over else " | no over-burn (failures flat)"
        fth = lambda x: O.rem(veh, payload, lat, az_s, x, tgt, cfg)
        if not over:
            fth0 = fth
            fth = lambda x: (lambda v: v if v >= 0 else O.BAD)(fth0(x))
        meth = [("golden section on [0.5, 6.0], xtol 0.05", lambda f: golden(f, 0.5, 6.0, 0.05)),
                ("golden section on [0.2, 8.0], xtol 0.05", lambda f: golden(f, 0.2, 8.0, 0.05)),
                ("Brent on [0.5, 6.0], xtol 0.05", lambda f: brent(f, 0.5, 6.0, 0.05)),
                ("Brent on [0.2, 8.0], xtol 0.05", lambda f: brent(f, 0.2, 8.0, 0.05)),
                ("grid 1.0 deg (1..6) + Brent, xtol 0.05", lambda f: grid_brent(f, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0], 0.05)),
                ("grid 0.5 deg (0.5..6) + Brent, xtol 0.05", lambda f: grid_brent(f, [0.5 + 0.5 * i for i in range(12)], 0.05)),
                ("grid 0.5 deg (0.5..6) + Brent, xtol 0.002", lambda f: grid_brent(f, [0.5 + 0.5 * i for i in range(12)], 0.002)),
                ("3 points 2.0/2.5/3.0 (expanding) + Brent, xtol 0.05", lambda f: grid_brent(f, [2.0, 2.5, 3.0], 0.05))]
        for mlab, run in meth:
            n_hit, n_tot, loss, xb = measure(run, fth, fstar, tol)
            rows.append([name, "theta_k", mlab + lab, tol, n_hit if n_hit is not None else "", n_tot, loss, xb, th_s])
    # ---- azimuth at theta_k = optimum
    faz = lambda a: O.rem(veh, payload, lat, a, th_s, tgt, {})
    meth = [("first guess only", lambda f: f(azg)),
            ("guess -2/0/+2 (expanding) + Brent, xtol 0.1", lambda f: grid_brent(f, [azg - 2.0, azg, azg + 2.0], 0.1)),
            ("guess -4/0/+4 (expanding) + Brent, xtol 0.1", lambda f: grid_brent(f, [azg - 4.0, azg, azg + 4.0], 0.1)),
            ("golden section on guess +-8, xtol 0.1", lambda f: golden(f, azg - 8.0, azg + 8.0, 0.1)),
            ("Brent on guess +-8, xtol 0.1", lambda f: brent(f, azg - 8.0, azg + 8.0, 0.1))]
    for mlab, run in meth:
        n_hit, n_tot, loss, xb = measure(run, faz, fstar, tol)
        rows.append([name, "azimuth", mlab, tol, n_hit if n_hit is not None else "", n_tot, loss, xb, az_s])
    # ---- joint: theta_k at the azimuth guess -> azimuth -> theta_k
    hist = []

    def f2(th, az):
        v = O.rem(veh, payload, lat, az, th, tgt, {})
        hist.append(v)
        return v
    c1 = O.Counter(lambda x: f2(x, azg))
    grid_brent(c1, [0.5 + 0.5 * i for i in range(12)], 0.05)
    th1, f1 = c1.best(); n1 = len(hist)
    c2 = O.Counter(lambda a: f2(th1, a))
    grid_brent(c2, [azg - 2.0, azg, azg + 2.0], 0.1)
    az2, f2v = c2.best(); n2 = len(hist)
    c3 = O.Counter(lambda x: f2(x, az2))
    grid_brent(c3, [th1 - 0.2, th1, th1 + 0.2], 0.05)
    th3, f3 = c3.best(); n3 = len(hist)
    best = -1e30; n_hit = None
    for k, v in enumerate(hist):
        best = max(best, v)
        if n_hit is None and best >= fstar - tol:
            n_hit = k + 1
    rows.append([name, "joint", "theta_k (grid 0.5 + Brent) at azimuth guess: %d evals, loss %.3f kg -> azimuth (+-2 + Brent): %d, loss %.3f -> theta_k (+-0.2 + Brent): %d, loss %.3f"
                 % (n1, fstar - f1, n2 - n1, fstar - max(f1, f2v), n3 - n2, fstar - max(f1, f2v, f3)), tol, n_hit if n_hit else "", n3, fstar - max(f1, f2v, f3), th3, az2])
    return rows


if __name__ == "__main__":
    des = D.load()
    items = [("A 300 kg, 500 km, 51.6 deg", des["A_500_51.6"], 1.0), ("A 300 kg, 1200 km, 97.6 deg", des["A_1200_97.6"], 1.0),
             ("B 5000 kg, 400 km, 51.6 deg", des["B_400_51.6"], 10.0), ("B 1500 kg, GTO", des["B_GTO"], 10.0)]
    # a case with almost no margin: A at its largest payload for 500 km
    dmax = dict(des["A_500_51.6"]); dmax["payload"] = 510.0
    o = O.optimise("A", 510.0, 35.0, dmax["target"])
    dmax.update(theta=o["theta"], az=o["az"], az_guess=o["az_guess"])
    items.append(("A 510 kg (largest payload), 500 km, 51.6 deg", dmax, 1.0))
    with Pool(4) as p:
        res = p.map(case, items, chunksize=1)
    rows = [x for r in res for x in r]
    O.wcsv("m9_search_cost.csv", ["case", "variable", "method", "tolerance_kg", "evaluations_until_within_tolerance",
                                  "evaluations_total", "final_loss_kg", "x_found", "x_optimum"], rows)
    for r in rows:
        print("%-44s %-8s tol %4.0f kg | hit after %3s | total %3d | final loss %10.3f kg | x %.3f (opt %.3f) | %s"
              % (r[0], r[1], r[3], r[4] if r[4] != "" else "never", r[5], r[6], r[7], r[8], r[2]))
