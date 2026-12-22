"""Compares fts_validate_orbit runs with the LAGEOS-1 precise orbit.

python -I compare.py --sp3 <sp3> --runs <dir> [<dir> ...] --out <results dir>
Each run directory holds orbit.csv; its name is the run label (R0, R1, ...).
Two references: (b) rigorous = real Earth orientation, (a) program = the program's uniform
Earth rotation. Writes rtn_<run>.csv, summary.csv, ephemeris.csv and figures.
"""
import argparse
import csv
import os
import sys

import numpy as np
from astropy import units as u

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frames  # noqa: E402

DAY = 86400.0
CHECK_DAYS = (1.0, 3.0, 7.0)


def load_run(path):
    d = np.genfromtxt(os.path.join(path, "orbit.csv"), delimiter=",", names=True)
    r = np.stack([d["x_m"], d["y_m"], d["z_m"]], 1)
    v = np.stack([d["vx_mps"], d["vy_mps"], d["vz_mps"]], 1)
    sun = np.stack([d["sun_x_m"], d["sun_y_m"], d["sun_z_m"]], 1)
    moon = np.stack([d["moon_x_m"], d["moon_y_m"], d["moon_z_m"]], 1)
    return d["t_s"], r, v, sun, moon


def at_day(ts, x, day):
    """Row at the given day, or the last row if the reference ends earlier."""
    k = min(int(round(day * DAY / 120.0)), len(ts) - 1)
    return ts[k] / DAY, x[k]


def angle_deg(a, b):
    c = np.sum(a * b, 1) / (np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1))
    return np.degrees(np.arccos(np.clip(c, -1, 1)))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--sp3", required=True)
    p.add_argument("--runs", nargs="+", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--no-plots", action="store_true")
    p.add_argument("--start-index", type=int, default=0, help="the runs start at this SP3 epoch")
    a = p.parse_args()
    os.makedirs(a.out, exist_ok=True)

    t, r_itrs, v_itrs, = frames.read_sp3(a.sp3)
    k0 = a.start_index
    t, r_itrs, v_itrs = t[k0:], r_itrs[k0:], v_itrs[k0:]
    t0 = t[0]
    ep = frames.program_epoch(t0)
    ts_ref = (t - t0).to_value(u.s)
    ref = {
        "b_rigorous": frames.itrs_to_rigorous(t, r_itrs, v_itrs, t0),
        "a_program": frames.itrs_to_program(t, r_itrs, v_itrs, t0, ep["theta0_rad"]),
    }
    n = len(t)

    rows = []
    curves = {}
    first_eph = None
    for run in a.runs:
        label = os.path.basename(os.path.normpath(run))
        ts, r, v, sun, moon = load_run(run)
        if len(ts) < n:  # a shorter run: compare over its span only
            n = len(ts)
            ts_ref = ts_ref[:n]
            t, r_itrs, v_itrs = t[:n], r_itrs[:n], v_itrs[:n]
            ref = {k: (x[0][:n], x[1][:n]) for k, x in ref.items()}
        if not np.allclose(ts[:n], ts_ref, atol=1e-6):
            raise SystemExit(f"{label}: time grid differs from the reference")
        if first_eph is None:
            first_eph = (ts[:n], sun[:n], moon[:n])
        out_cols = {"t_day": ts[:n] / DAY}
        for name, (rr, vr) in ref.items():
            d = rtn(rr, vr, r[:n] - rr)
            out_cols.update({f"{name}_R_m": d[:, 0], f"{name}_T_m": d[:, 1], f"{name}_N_m": d[:, 2]})
            curves[(label, name)] = d
            row = {"run": label, "reference": name}
            for day in CHECK_DAYS:
                dd, x = at_day(ts[:n], d, day)
                row[f"day{int(day)}_actual_day"] = round(dd, 4)
                row[f"day{int(day)}_R_m"] = x[0]
                row[f"day{int(day)}_T_m"] = x[1]
                row[f"day{int(day)}_N_m"] = x[2]
                row[f"day{int(day)}_pos_m"] = float(np.linalg.norm(x))
            row["max_pos_m"] = float(np.max(np.linalg.norm(d, axis=1)))
            row["rms_pos_m"] = float(np.sqrt(np.mean(np.sum(d * d, 1))))
            rows.append(row)
        with open(os.path.join(a.out, f"rtn_{label}.csv"), "w", newline="") as f:
            w = csv.writer(f)
            keys = list(out_cols)
            w.writerow(keys)
            for k in range(n):
                w.writerow([f"{out_cols[c][k]:.10g}" for c in keys])

    # frame-simplification share: (a) reference minus (b) reference
    dframe = rtn(ref["b_rigorous"][0], ref["b_rigorous"][1], ref["a_program"][0] - ref["b_rigorous"][0])
    row = {"run": "frame_only", "reference": "a_minus_b"}
    for day in CHECK_DAYS:
        dd, x = at_day(ts_ref, dframe, day)
        row[f"day{int(day)}_actual_day"] = round(dd, 4)
        row[f"day{int(day)}_R_m"], row[f"day{int(day)}_T_m"], row[f"day{int(day)}_N_m"] = x
        row[f"day{int(day)}_pos_m"] = float(np.linalg.norm(x))
    row["max_pos_m"] = float(np.max(np.linalg.norm(dframe, axis=1)))
    row["rms_pos_m"] = float(np.sqrt(np.mean(np.sum(dframe * dframe, 1))))
    rows.append(row)

    # sensitivity shares: each run minus the first run (R0), same RTN axes as the reference
    base_label = os.path.basename(os.path.normpath(a.runs[0]))
    rb, vb = ref["b_rigorous"]
    r_base = load_run(a.runs[0])[1][:n]
    for run in a.runs[1:]:
        label = os.path.basename(os.path.normpath(run))
        d = rtn(rb, vb, load_run(run)[1][:n] - r_base)
        row = {"run": f"{label}-{base_label}", "reference": "run_difference"}
        for day in CHECK_DAYS:
            dd, x = at_day(ts_ref, d, day)
            row[f"day{int(day)}_actual_day"] = round(dd, 4)
            row[f"day{int(day)}_R_m"], row[f"day{int(day)}_T_m"], row[f"day{int(day)}_N_m"] = x
            row[f"day{int(day)}_pos_m"] = float(np.linalg.norm(x))
        row["max_pos_m"] = float(np.max(np.linalg.norm(d, axis=1)))
        row["rms_pos_m"] = float(np.sqrt(np.mean(np.sum(d * d, 1))))
        rows.append(row)

    with open(os.path.join(a.out, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        for row in rows:
            w.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in row.items()})

    # program Sun and Moon against the real ones (in the t0 true-equator axes)
    ts_e, sun_p, moon_p = first_eph
    sub = slice(None, None, 30)  # every hour
    sun_r, moon_r = frames.sun_moon_rigorous(t[sub], t0)
    with open(os.path.join(a.out, "ephemeris.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["body", "max_angle_deg", "mean_angle_deg", "max_distance_err_pct", "angle_at_t0_deg"])
        for body, pp, rr in (("sun", sun_p[sub], sun_r), ("moon", moon_p[sub], moon_r)):
            ang = angle_deg(pp, rr)
            dist = 100 * (np.linalg.norm(pp, axis=1) / np.linalg.norm(rr, axis=1) - 1)
            w.writerow([body, f"{ang.max():.4f}", f"{ang.mean():.4f}", f"{np.abs(dist).max():.3f}", f"{ang[0]:.4f}"])

    if not a.no_plots:
        plot(curves, dframe, ts_ref, a.out)


def rtn(rr, vr, dr):
    return frames.rtn(rr, vr, dr)


def plot(curves, dframe, ts, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for fam in ("Noto Sans CJK KR", "Noto Sans CJK JP", "Noto Serif CJK KR", "Noto Serif CJK JP"):
        if any(f.name == fam for f in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = fam
            break
    plt.rcParams["axes.unicode_minus"] = False
    days = ts / DAY
    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for k, comp in enumerate(("반지름 R", "진행 T", "궤도면 수직 N")):
        ax = axes[k]
        ax.plot(days, curves[("R0", "b_rigorous")][:, k], label="R0, (나) 엄밀 기준")
        ax.plot(days, curves[("R0", "a_program")][:, k], label="R0, (가) 프로그램 방식 기준", alpha=0.7)
        ax.plot(days, dframe[:, k], label="좌표 단순화 몫 (가)−(나)", color="0.5", lw=1)
        ax.set_ylabel(f"{comp} [m]")
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=8)
    axes[-1].set_xlabel("시작부터 날 수")
    fig.suptitle("LAGEOS-1 7일: 프로그램 − 정밀 궤도 (2020-11-22 시작)")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "rtn_R0.png"), dpi=120)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 4.5))
    for (label, name), d in sorted(curves.items()):
        if name != "b_rigorous":
            continue
        ax.semilogy(days[1:], np.linalg.norm(d[1:], axis=1), label=label)
    ax.set_xlabel("시작부터 날 수")
    ax.set_ylabel("위치 차이 크기 [m]")
    ax.grid(alpha=0.3, which="both")
    ax.legend(fontsize=8)
    ax.set_title("계산별 위치 차이 ((나) 엄밀 기준)")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "runs_pos.png"), dpi=120)
    plt.close(fig)


if __name__ == "__main__":
    main()
