"""Writes the fts_validate_orbit case for LAGEOS-1 from the first SP3 epoch.

python -I make_case.py <sp3> --out case.json --srp-bc X [--third-body 0|1] [--srp 0|1] [--degree N] [--days D]
The start state is the rigorous conversion (real Earth orientation) of the first epoch; the
epoch values put the program's Earth angle, Sun and Moon at the real ones at that time.
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frames  # noqa: E402


def main():
    p = argparse.ArgumentParser()
    p.add_argument("sp3")
    p.add_argument("--out", required=True)
    p.add_argument("--srp-bc", type=float, required=True)
    p.add_argument("--third-body", type=int, default=1)
    p.add_argument("--srp", type=int, default=1)
    p.add_argument("--degree", type=int, default=36)
    p.add_argument("--days", type=float, default=7.0)
    p.add_argument("--start-index", type=int, default=0, help="start at this SP3 epoch (diagnostic runs)")
    p.add_argument("--velocity-from-positions", action="store_true",
                   help="start velocity from the SP3 positions (12th-order Lagrange derivative) instead of the SP3 velocity")
    a = p.parse_args()
    t, r, v = frames.read_sp3(a.sp3)
    k = a.start_index
    if a.velocity_from_positions:
        if k < 6:
            raise SystemExit("--velocity-from-positions needs --start-index >= 6")
        v = v.copy()
        v[k] = frames.lagrange_velocity(r, k)
    t, r, v = t[k:], r[k:], v[k:]
    t0 = t[0]
    ri, vi = frames.itrs_to_rigorous(t[:1], r[:1], v[:1], t0)
    case = {
        "t0_utc": t0.isot,
        "initial": {"r_m": ri[0].tolist(), "v_mps": vi[0].tolist()},
        "epoch": frames.program_epoch(t0),
        "sat": {"drag_bc": 0.0, "srp_bc": a.srp_bc},
        "gravity_degree": a.degree,
        "days": a.days,
        "interval_s": 120.0,
        "forces": {"third_body": bool(a.third_body), "srp": bool(a.srp)},
    }
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(case, f, indent=2)
        f.write("\n")


if __name__ == "__main__":
    main()
