#!/usr/bin/env python3
"""Compare the flights with the coast attitude rule (ca60.csv, coastalign=60) with the same
flights recorded before the rule (the second burn's direction all through the coast).

Usage (from this folder):  python3 compare.py
Old values: ../amended/all.csv, and the METRICS line of ../coordinator_range/<name>.txt for
the labels that start with C_.
Keys with "cpu" in the name are calculation times and are left out.
"""
import csv
import os
import sys

here = os.path.dirname(os.path.abspath(__file__))


def load_csv(path):
    out = {}
    with open(path, encoding="utf-8") as f:
        for row in csv.reader(f):
            if len(row) == 3 and row[0] != "label":
                out.setdefault(row[0], {})[row[1]] = row[2]
    return out


def load_metrics(path):
    with open(path, encoding="utf-8") as f:
        for line in f:
            if line.startswith("METRICS "):
                return dict(kv.split("=", 1) for kv in line.split()[1:])
    raise SystemExit("no METRICS line in " + path)


new = load_csv(os.path.join(here, "ca60.csv"))
old = load_csv(os.path.join(here, "..", "amended", "all.csv"))
for label in new:
    if label.startswith("C_"):
        old[label] = load_metrics(os.path.join(here, "..", "coordinator_range", label[2:] + ".txt"))

# Keys left out of the comparison: calculation times, and p_flights (the number of planner
# flights; ../amended/all.csv was flown before the adaptive scan of the planner, which changed
# this count and nothing else: ../adaptive_scan_check).
# Attitude keys: the attitude-error statistics (the rule changes the coast's by design) and the
# attitude quaternion at the re-ignition. Every other key counts as the trajectory.


def skipped(k):
    return "cpu" in k or k == "p_flights"


def attitude(k):
    return k.startswith("f_err") or k.startswith("f_t_err") or k in ("f_qw_ig", "f_qx_ig", "f_qy_ig", "f_qz_ig")


missing = [l for l in new if l not in old]
if missing:
    raise SystemExit("no old values for " + ", ".join(missing))

worst = {}
quat = [0.0, set()]
changed_labels = []
identical = 0
for label in sorted(new):
    n, o = new[label], old[label]
    diff = []
    for k in sorted(n):
        if skipped(k) or k not in o or n[k] == o[k]:
            continue
        try:
            d = abs(float(n[k]) - float(o[k]))
        except ValueError:
            d = float("nan")
        diff.append((k, o[k], n[k], d))
    only_new = sorted(k for k in n if k not in o and not skipped(k))
    traj = [x for x in diff if not attitude(x[0])]
    for k, _, _, d in diff:
        if k.endswith("_ig") and attitude(k):
            quat[0] = max(quat[0], d)
            quat[1].add(label)
    if traj:
        changed_labels.append(label)
        for k, _, _, d in traj:
            if d == d and d > worst.get(k, (0, ""))[0]:
                worst[k] = (d, label)
    else:
        identical += 1
    if "-v" in sys.argv:
        for k, a, b, d in diff:
            print(f"{label},{k},{a},{b},{d:.3e}")
        if only_new:
            print(f"{label},keys only in the new file," + " ".join(only_new))

print(f"flights: {len(new)}; trajectory keys identical in {identical}; differing in {len(changed_labels)}:")
print("  " + ", ".join(changed_labels))
print("largest |new - old| of each differing trajectory key:")
for k in sorted(worst):
    print(f"  {k}: {worst[k][0]:.3e} ({worst[k][1]})")


def col(d, k):
    return [float(d[l][k]) for l in sorted(new) if k in d[l]]


# the state at the re-ignition: position, velocity, time and the number of coast frames
IGN = ("f_rx_ig", "f_ry_ig", "f_rz_ig", "f_vx_ig", "f_vy_ig", "f_vz_ig", "f_t_reign", "f_frames_coast")
coast = [l for l in sorted(new) if float(new[l].get("fg_t_ig", "-1")) > 0]
same = [l for l in coast if all(new[l][k] == old[l][k] for k in IGN)]
lengths = [float(new[l]["fg_t_ig"]) - float(new[l]["fg_t_cut1"]) for l in coast]
print(f"flights with a coast: {len(coast)} (first cutoff to re-ignition {min(lengths):.0f} .. {max(lengths):.0f} s); "
      f"position, velocity, time and coast frame count at the re-ignition identical in {len(same)} of them")
print(f"attitude quaternion at the re-ignition: differs in {len(quat[1])} flights, largest |new - old| of a component {quat[0]:.3e}")
print("attitude statistics, max over the flights (old -> new):")
for k in ("f_err_coast_deg", "f_err_out_deg", "f_err_win_deg", "f_err_ign_deg", "f_sat_max", "f_rcs_sat"):
    if all(k in old[l] for l in new):
        print(f"  {k}: {max(col(old, k)):.4f} -> {max(col(new, k)):.4f}")
for k in ("f_reached", "f_pass_alpha", "f_pass_att", "f_pass_margins", "f_pass_sat", "fg_failures"):
    if all(k in new[l] for l in new):
        s_new = sum(float(new[l][k]) for l in new)
        s_old = sum(float(old[l][k]) for l in new if k in old[l])
        print(f"  sum of {k}: {s_old:g} -> {s_new:g}")
