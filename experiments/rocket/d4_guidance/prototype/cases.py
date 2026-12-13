"""cases.py - the three M1 cases and helpers shared by the drivers."""
import json
import os

import opt as O
import sim as S

HERE = os.path.dirname(os.path.abspath(__file__))
NOMINAL = os.path.join(O.OUT, "nominal.json")

H1_BASE = 200e3     # baseline transfer-perigee altitude for the two-burn LEO cases [m] (see M4)

CASES = {
    "A_LEO500": dict(veh="A", payload=300.0, lat=35.0, target=dict(kind="circ", h=500e3, inc=51.6, h1=H1_BASE)),
    "B_LEO400": dict(veh="B", payload=5000.0, lat=35.0, target=dict(kind="circ", h=400e3, inc=51.6, h1=H1_BASE)),
    "B_GTO": dict(veh="B", payload=1500.0, lat=5.0, target=dict(kind="ellipse", hp=250e3, ha=35786e3, inc=6.0)),
}


def load_nominal():
    with open(NOMINAL) as f:
        return json.load(f)


def fly_case(name, nom=None, **over):
    """fly an M1 case with its optimised (theta_k, azimuth); `over` overrides config or payload/target keys."""
    nom = nom or load_nominal()
    c = CASES[name]
    n = nom[name]
    payload = over.pop("payload", c["payload"])
    target = over.pop("target", c["target"])
    th = over.pop("theta", n["theta"])
    az = over.pop("az", n["az"])
    return S.fly(c["veh"], payload, c["lat"], az, th, target, **over)
