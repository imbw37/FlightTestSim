"""Compares the fts_validate_ascent run with the AS-512 reference (Boeing Table B-III, FER).

python -I compare.py --data <data dir> --run <run dir> --inputs <saturn_v.json> --out <results dir>

Program time 0 = first motion = range time 0.24 s. The program state is the vehicle centre of
mass; Boeing's is the instrument unit (tens of m apart along the body, see RESULTS.md).
Altitude is above the Fischer 1960 ellipsoid, as in Boeing; angles are geocentric (Boeing
geographic polar coordinates); surface range is the great-circle distance from the launch site
on the sphere of the site's geocentric radius.
"""
import argparse
import csv
import json
import math
import os

import numpy as np

FISCHER_A, FISCHER_F = 6378166.0, 1.0 / 298.3
OMEGA = 7.292115e-5


def range_time(t_prog, offset):
    return t_prog + offset


def program_time(t_range, offset):
    return t_range - offset


def geodetic_to_ecef(lat, lon, h, a, f):
    e2 = f * (2 - f)
    n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    return [(n + h) * math.cos(lat) * math.cos(lon), (n + h) * math.cos(lat) * math.sin(lon),
            (n * (1 - e2) + h) * math.sin(lat)]


def ecef_to_geodetic(r, a, f):
    e2 = f * (2 - f)
    x, y, z = r[:, 0], r[:, 1], r[:, 2]
    p = np.hypot(x, y)
    lon = np.arctan2(y, x)
    lat = np.arctan2(z, p * (1 - e2))
    for _ in range(10):
        n = a / np.sqrt(1 - e2 * np.sin(lat) ** 2)
        h = p / np.cos(lat) - n
        lat = np.arctan2(z, p * (1 - e2 * n / (n + h)))
    n = a / np.sqrt(1 - e2 * np.sin(lat) ** 2)
    h = p / np.cos(lat) - n
    return lat, lon, h


def fpa(r, v):
    return np.arcsin(np.sum(r * v, 1) / (np.linalg.norm(r, axis=1) * np.linalg.norm(v, axis=1)))


def heading_deg(r, v):
    up = r / np.linalg.norm(r, axis=1)[:, None]
    east = np.cross(np.array([0.0, 0.0, 1.0]), up)
    east /= np.linalg.norm(east, axis=1)[:, None]
    north = np.cross(up, east)
    return np.degrees(np.arctan2(np.sum(v * east, 1), np.sum(v * north, 1))) % 360.0


def rot_z(angle, vec):
    c, s = np.cos(angle), np.sin(angle)
    return np.stack([c * vec[:, 0] - s * vec[:, 1], s * vec[:, 0] + c * vec[:, 1], vec[:, 2]], 1)


def load_states(run):
    d = np.genfromtxt(os.path.join(run, "states.csv"), delimiter=",", names=True)
    return d


def quantities(d):
    """Boeing-style quantities of program states (arrays)."""
    r = np.stack([d["x_m"], d["y_m"], d["z_m"]], 1)
    v = np.stack([d["vx_mps"], d["vy_mps"], d["vz_mps"]], 1)
    th = d["earth_angle_rad"]
    wxr = np.stack([-OMEGA * r[:, 1], OMEGA * r[:, 0], np.zeros(len(r))], 1)
    r_e = rot_z(-th, r)
    v_e = rot_z(-th, v - wxr)
    _, _, h = ecef_to_geodetic(r_e, FISCHER_A, FISCHER_F)
    rs = r_e[0] / np.linalg.norm(r_e[0])
    ang = np.arccos(np.clip(r_e @ rs / np.linalg.norm(r_e, axis=1), -1, 1))
    return {
        "gc_dist_km": np.linalg.norm(r, axis=1) / 1e3,
        "altitude_m": h,
        "earth_fixed_speed_mps": np.linalg.norm(v_e, axis=1),
        "earth_fixed_fpa_deg": np.degrees(fpa(r_e, v_e)),
        "space_fixed_speed_mps": np.linalg.norm(v, axis=1),
        "space_fixed_fpa_deg": np.degrees(fpa(r, v)),
        "sf_heading_deg": heading_deg(r, v),
        "surface_range_m": ang * np.linalg.norm(r_e[0]) - 0.0,
        "mass_kg": d["mass_kg"],
        "mach": d["mach"],
        "q_pa": d["q_pa"],
    }


def at(t_query, t, x):
    return np.interp(t_query, t, x)


def orbit_hp_ha(r, v, a_eq):
    mu = 3.986004418e14
    rn, vn = np.linalg.norm(r), np.linalg.norm(v)
    sma = 1.0 / (2.0 / rn - vn * vn / mu)
    h = np.cross(r, v)
    e = np.linalg.norm(np.cross(v, h) / mu - r / rn)
    inc = math.degrees(math.acos(h[2] / np.linalg.norm(h)))
    return (sma * (1 - e) - a_eq) / 1e3, (sma * (1 + e) - a_eq) / 1e3, inc, e


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--data", required=True)
    p.add_argument("--run", required=True)
    p.add_argument("--inputs", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--no-plots", action="store_true")
    a = p.parse_args()
    os.makedirs(a.out, exist_ok=True)
    inp = json.load(open(a.inputs))
    off = inp["range_time_offset_s"]
    plan = json.load(open(os.path.join(a.run, "plan.json")))
    d = load_states(a.run)
    t_prog = d["t_s"]
    t_rng = range_time(t_prog, off)
    q = quantities(d)
    cols = ["gc_dist_km", "altitude_m", "earth_fixed_speed_mps", "earth_fixed_fpa_deg", "sf_heading_deg",
            "space_fixed_fpa_deg", "space_fixed_speed_mps", "surface_range_m"]

    # 20 s grid
    ref = list(csv.DictReader(open(os.path.join(a.data, "b3_20s.csv"))))
    rows = []
    for r in ref:
        tr = float(r["range_time_s"])
        if tr > t_rng[-1]:
            continue
        row = {"range_time_s": tr}
        for c in cols:
            pv = float(at(tr, t_rng, q[c]))
            rv = float(r[c])
            row[f"{c}_real"] = rv
            row[f"{c}_prog"] = pv
            row[f"{c}_diff"] = pv - rv
        rows.append(row)
    with open(os.path.join(a.out, "series.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        for row in rows:
            w.writerow({k: f"{v:.6g}" for k, v in row.items()})

    # segment summary
    seg = []
    for name, lo, hi in (("1단 (0~160 s)", 0, 160), ("2단 (180~560 s)", 180, 560), ("3단 (580~700 s)", 580, 700)):
        sel = [r for r in rows if lo <= r["range_time_s"] <= hi]
        row = {"segment": name}
        for c in ("altitude_m", "space_fixed_speed_mps", "space_fixed_fpa_deg", "surface_range_m", "sf_heading_deg"):
            dv = np.array([r[f"{c}_diff"] for r in sel])
            row[f"{c}_maxabs"] = float(np.max(np.abs(dv)))
            row[f"{c}_rms"] = float(np.sqrt(np.mean(dv ** 2)))
        seg.append(row)
    with open(os.path.join(a.out, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(seg[0]))
        w.writeheader()
        for row in seg:
            w.writerow({k: (f"{v:.4g}" if isinstance(v, float) else v) for k, v in row.items()})

    # events
    ev = plan["best"]["events"]
    mach_cross = float(np.interp(1.0, q["mach"][: np.argmax(q["mach"] > 1.0) + 1], t_prog[: np.argmax(q["mach"] > 1.0) + 1]))
    b3e = {r["event"]: r for r in csv.DictReader(open(os.path.join(a.data, "b3_events.csv")))}
    fer = {r["event"]: r for r in csv.DictReader(open(os.path.join(a.data, "events_fer.csv")))}
    pairs = [
        ("마하 1", "mach_1", mach_cross),
        ("최대 동압", "max_dynamic_pressure", ev["t_q_max"]),
        ("1단 정지(외곽)", "sic_oeco", ev["t_sep1"]),
        ("2단 정지(외곽)", "sii_oeco", ev["t_sep2"]),
        ("3단 1차 정지", "sivb_first_cutoff", ev["t_cut1"]),
    ]
    evrows = []
    for label, key, tp in pairs:
        br = b3e[key]
        row = {"event": label, "time_real_s": float(br["range_time_s"]), "time_prog_s": range_time(tp, off)}
        row["time_diff_s"] = row["time_prog_s"] - row["time_real_s"]
        for c in ("altitude_m", "space_fixed_speed_mps", "space_fixed_fpa_deg", "surface_range_m"):
            pv = float(at(tp, t_prog, q[c]))
            row[f"{c}_real"] = float(br[c])
            row[f"{c}_prog"] = pv
            row[f"{c}_diff"] = pv - float(br[c])
        evrows.append(row)
    # timing-only events
    timing = [("2단 주 연소 시작", 166.4, ev["t_ign2"]), ("3단 주 연소 시작", 566.2, ev["t_ign3"]),
              ("페어링(실제: 단간부 192.9 s, 탈출탑 시각 자료 없음)", 192.9, ev["t_fairing"])]
    for label, tr, tp in timing:
        evrows.append({"event": label, "time_real_s": tr, "time_prog_s": range_time(tp, off),
                       "time_diff_s": range_time(tp, off) - tr})
    with open(os.path.join(a.out, "events.csv"), "w", newline="") as f:
        keys = list(evrows[0])
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for row in evrows:
            w.writerow({k: (f"{row[k]:.6g}" if isinstance(row.get(k), float) else row.get(k, "")) for k in keys})

    # insertion
    r_end = np.array(plan["best"]["r_end"])
    v_end = np.array(plan["best"]["v_end"])
    hp, ha, inc, e = orbit_hp_ha(r_end, v_end, FISCHER_A)
    q_end = {c: float(q[c][-1]) for c in cols}
    ins = {
        "cutoff_range_time_s": {"prog": range_time(ev["t_cut1"], off), "real": 702.65},
        "perigee_km_above_fischer_a": {"prog": hp, "real": 166.6},
        "apogee_km_above_fischer_a": {"prog": ha, "real": 167.2},
        "inclination_deg": {"prog": inc, "real": 28.526},
        "eccentricity": {"prog": e, "real": 0.0000},
        "space_fixed_speed_mps": {"prog": q_end["space_fixed_speed_mps"], "real": 7802.3},
        "altitude_m": {"prog": q_end["altitude_m"], "real": 170536},
        "surface_range_m": {"prog": q_end["surface_range_m"], "real": 2625166},
        "sf_heading_deg": {"prog": q_end["sf_heading_deg"], "real": 104.72},
        "mass_at_cutoff_kg": {"prog": plan["best"]["mass_end_kg"], "real": 140930.0},
        "max_q_pa": {"prog": ev["q_max_pa"], "real": 33600.0},
        "launch_azimuth_deg": {"prog_earth_fixed": plan["psi_deg"], "real_flight_azimuth": 91.503},
        "kick_angle_deg": {"prog": plan["theta_k_deg"]},
    }
    json.dump(ins, open(os.path.join(a.out, "insertion.json"), "w"), indent=2)
    json.dump(stage_split(d, q, plan, inp, a.data, off), open(os.path.join(a.out, "stage_split.json"), "w"), indent=2)
    if not a.no_plots:
        plot(rows, t_rng, q, ref, a.out)


def stage_split(d, q, plan, inp, data_dir, off):
    """Splits each stage's space-fixed speed gain: gain = (thrust along velocity) - (gravity loss).
    Gravity loss = integral of g sin(gamma). The rocket-equation ideal minus (gain + gravity loss)
    is the steering loss (thrust not along the velocity) plus, for the real flight, the error of
    the effective Isp used. Real values use the Boeing 20 s grid and event rows (trapezoid)."""
    mu, g0 = 3.986004418e14, 9.80665
    t = d["t_s"] + off
    r = np.stack([d["x_m"], d["y_m"], d["z_m"]], 1)
    g = mu / np.sum(r * r, 1)
    gam = np.radians(q["space_fixed_fpa_deg"])
    ev = plan["best"]["events"]
    st = inp["vehicle"]["stages"]
    out = {}

    def prog(name, t0, t1, k):
        s = (t >= t0 - 1e-9) & (t <= t1 + 1e-9)
        gain = float(q["space_fixed_speed_mps"][s][-1] - q["space_fixed_speed_mps"][s][0])
        gl = float(np.trapezoid(g[s] * np.sin(gam[s]), t[s]))
        sk = s & (d["stage"] == k)  # the separation row already carries the next stage's mass
        m0, m1 = float(q["mass_kg"][sk][0]), float(q["mass_kg"][sk][-1])
        drop = inp["vehicle"]["fairing_mass_kg"] if (k == 1 and t0 < ev["t_fairing"] + off < t1) else 0.0
        # ideal with the fairing drop at its time
        if drop:
            mf = float(np.interp(ev["t_fairing"] + off, t, q["mass_kg"]))
            ideal = st[k]["isp_vac_s"] * g0 * (math.log(m0 / (mf + drop)) + math.log(mf / m1))
        else:
            ideal = st[k]["isp_vac_s"] * g0 * math.log(m0 / m1) if k > 0 else float("nan")
        out[f"prog_{name}"] = {"from_s": t0, "to_s": t1, "speed_gain_mps": gain, "gravity_loss_mps": gl,
                               "thrust_along_velocity_mps": gain + gl, "ideal_mps": ideal,
                               "steering_and_other_mps": ideal - gain - gl if k > 0 else None}

    prog("S-II", ev["t_ign2"] + off, ev["t_sep2"] + off, 1)
    prog("S-IVB", ev["t_ign3"] + off, ev["t_cut1"] + off, 2)
    rows = list(csv.DictReader(open(os.path.join(data_dir, "b3_20s.csv"))))
    evr = {r["event"]: r for r in csv.DictReader(open(os.path.join(data_dir, "b3_events.csv")))}

    def real(name, e0, e1, ideal):
        p0, p1 = evr[e0], evr[e1]
        t0, t1 = float(p0["range_time_s"]), float(p1["range_time_s"])
        pts = [p0] + [r for r in rows if t0 < float(r["range_time_s"]) < t1] + [p1]
        tt = np.array([float(p["range_time_s"]) for p in pts])
        gg = np.array([mu / (float(p["gc_dist_km"]) * 1e3) ** 2 for p in pts])
        ga = np.radians([float(p["space_fixed_fpa_deg"]) for p in pts])
        sp = [float(p["space_fixed_speed_mps"]) for p in pts]
        gl = float(np.trapezoid(gg * np.sin(ga), tt))
        out[f"real_{name}"] = {"from_s": t0, "to_s": t1, "speed_gain_mps": sp[-1] - sp[0], "gravity_loss_mps": gl,
                               "thrust_along_velocity_mps": sp[-1] - sp[0] + gl, "ideal_mps": ideal,
                               "steering_and_other_mps": ideal - (sp[-1] - sp[0]) - gl}

    # real ideal with the same Isp as the program and the real drop times (interstage 192.9 s;
    # LES time not in the report, taken 5.5 s later [assumption]); FER Table 16-9 masses
    md2 = st[1]["prop_mass_kg"] / (559.66 - 166.4)
    m_ms = 674657.0
    m_is = m_ms - md2 * (192.9 - 166.4)
    m_les = m_is - 3908.0 - md2 * 5.5
    ideal2 = st[1]["isp_vac_s"] * g0 * (math.log(m_ms / m_is) + math.log((m_is - 3908.0) / m_les)
                                         + math.log((m_les - 4129.0) / 216778.0))
    real("S-II", "sic_sii_separation", "sii_sivb_separation", ideal2)
    ideal3 = st[2]["isp_vac_s"] * g0 * math.log(171000.0 / 140930.0)
    real("S-IVB", "sii_sivb_separation", "sivb_first_cutoff", ideal3)
    return out


def plot(rows, t_rng, q, ref, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for fam in ("Noto Sans CJK KR", "Noto Sans CJK JP"):
        if any(f.name == fam for f in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = fam
            break
    plt.rcParams["axes.unicode_minus"] = False
    tr = np.array([float(r["range_time_s"]) for r in ref])
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.5), sharex=True)
    spec = [("altitude_m", "고도 [km]", 1e-3), ("space_fixed_speed_mps", "공간 고정 속력 [m/s]", 1),
            ("space_fixed_fpa_deg", "공간 고정 비행경로각 [deg]", 1), ("surface_range_m", "지표 거리 [km]", 1e-3)]
    for ax, (c, lab, sc) in zip(axes.ravel(), spec):
        ax.plot(t_rng, q[c] * sc, label="프로그램 (3자유도 계획)")
        ax.plot(tr, np.array([float(r[c]) for r in ref]) * sc, "o", ms=3.5, label="아폴로 17호 실제 (Boeing B-III)")
        ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
    axes[0, 0].legend(fontsize=8)
    for ax in axes[1]:
        ax.set_xlabel("range time [s]")
    fig.suptitle("새턴 V AS-512 상승: 프로그램 대 실제")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "ascent_compare.png"), dpi=120)
    plt.close(fig)


if __name__ == "__main__":
    main()
