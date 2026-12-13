"""design.py - optimise (theta_k, azimuth) for the set of cases shared by M4/M5/M7/M8.
A: 300/500/800/1200 km x 51.6/97.6 deg (payload 300 kg, h1 = 200 km); B: LEO 400 and GTO.
Writes results/design.json."""
import json
import os
from multiprocessing import Pool

import opt as O
from cases import H1_BASE

DESIGN = os.path.join(O.OUT, "design.json")


def spec_list():
    out = []
    for h in (300, 500, 800, 1200):
        for inc in (51.6, 97.6):
            out.append(("A_%d_%s" % (h, inc), dict(veh="A", payload=300.0, lat=35.0,
                        target=dict(kind="circ", h=h * 1e3, inc=inc, h1=H1_BASE))))
    out.append(("B_400_51.6", dict(veh="B", payload=5000.0, lat=35.0, target=dict(kind="circ", h=400e3, inc=51.6, h1=H1_BASE))))
    out.append(("B_GTO", dict(veh="B", payload=1500.0, lat=5.0, target=dict(kind="ellipse", hp=250e3, ha=35786e3, inc=6.0))))
    return out


def run(item):
    name, c = item
    o = O.optimise(c["veh"], c["payload"], c["lat"], c["target"])
    return name, dict(c, **o)


def load():
    with open(DESIGN) as f:
        return json.load(f)


if __name__ == "__main__":
    with Pool(4) as p:
        res = dict(p.map(run, spec_list()))
    with open(DESIGN, "w") as f:
        json.dump(res, f, indent=1)
    for k, v in res.items():
        print("%-12s theta %.3f az %.3f (guess %.3f) rem %.2f kg (at az guess %.2f) evals %d" % (k, v["theta"], v["az"], v["az_guess"], v["rem"], v["rem_at_guess"], v["n_eval"]))
