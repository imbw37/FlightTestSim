"""Checks the hand transcription of Boeing Table B-III (20 s grid and event rows).

python -I check_b3.py <b3 csv> [--ocr-dir <dir with r-<page>.txt>]

1. Radial speed is the same in both frames: v_ef sin(g_ef) = v_sf sin(g_sf)  (|diff| < 2 m/s
   or 2 %), a check of four columns per row.
2. Geocentric distance change over each 20 s step against the trapezoid of the radial speed
   (|diff| < 5 % or 0.3 km).
3. Altitude change against the geocentric distance change (the local Earth radius moves
   slowly: |diff| < 0.3 km per step).
4. Surface range change against the trapezoid of the Earth-fixed horizontal speed scaled to the
   surface (R_surface / r) (|diff| < 5 % or 0.5 km).
5. Heading: second difference over the grid below 1.0 deg (smoothness, catches digit slips).
6. Optional OCR cross-check (--ocr-dir): reports values whose digits do not appear in the OCR
   text of the page. Tesseract read these scans poorly, so this is advisory only.
Prints each failure and 'OK' when there is none.
"""
import argparse
import csv
import math
import os
import re


def num(x):
    return float(x) if x not in ("", None) else None


def main():
    p = argparse.ArgumentParser()
    p.add_argument("csv")
    p.add_argument("--ocr-dir")
    a = p.parse_args()
    rows = list(csv.DictReader(open(a.csv)))
    bad = []
    cols = ["gc_dist_km", "earth_fixed_speed_mps", "earth_fixed_fpa_deg", "sf_heading_deg",
            "space_fixed_fpa_deg", "space_fixed_speed_mps", "surface_range_m", "altitude_m"]
    for r in rows:
        t = r["range_time_s"]
        vef, gef = num(r["earth_fixed_speed_mps"]), num(r["earth_fixed_fpa_deg"])
        vsf, gsf = num(r["space_fixed_speed_mps"]), num(r["space_fixed_fpa_deg"])
        if vef > 1.0:
            a1 = vef * math.sin(math.radians(gef))
            a2 = vsf * math.sin(math.radians(gsf))
            if abs(a1 - a2) > max(2.0, 0.02 * abs(a1)):
                bad.append(f"t={t}: radial speed EF {a1:.1f} vs SF {a2:.1f} m/s")
    if "range_time_s" in rows[0] and all(r.get("event") is None for r in rows):
        for r0, r1 in zip(rows, rows[1:]):
            t0, t1 = num(r0["range_time_s"]), num(r1["range_time_s"])
            rad0 = num(r0["space_fixed_speed_mps"]) * math.sin(math.radians(num(r0["space_fixed_fpa_deg"])))
            rad1 = num(r1["space_fixed_speed_mps"]) * math.sin(math.radians(num(r1["space_fixed_fpa_deg"])))
            dr_trap = 0.5 * (rad0 + rad1) * (t1 - t0) / 1e3
            dr = num(r1["gc_dist_km"]) - num(r0["gc_dist_km"])
            if abs(dr - dr_trap) > max(0.3, 0.05 * abs(dr)):
                bad.append(f"t={t0}->{t1}: gc distance change {dr:.3f} km vs radial-speed trapezoid {dr_trap:.3f} km")
            rs0 = num(r0["gc_dist_km"]) - num(r0["altitude_m"]) / 1e3
            h0 = num(r0["earth_fixed_speed_mps"]) * math.cos(math.radians(num(r0["earth_fixed_fpa_deg"]))) * rs0 / num(r0["gc_dist_km"])
            h1 = num(r1["earth_fixed_speed_mps"]) * math.cos(math.radians(num(r1["earth_fixed_fpa_deg"]))) * rs0 / num(r1["gc_dist_km"])
            ds_trap = 0.5 * (h0 + h1) * (t1 - t0) / 1e3
            ds = (num(r1["surface_range_m"]) - num(r0["surface_range_m"])) / 1e3
            if abs(ds - ds_trap) > max(0.5, 0.05 * abs(ds)):
                bad.append(f"t={t0}->{t1}: surface range change {ds:.3f} km vs horizontal-speed trapezoid {ds_trap:.3f} km")
            dh = (num(r1["altitude_m"]) - num(r0["altitude_m"])) / 1e3
            if abs(dh - dr) > 0.3:
                bad.append(f"t={t0}->{t1}: altitude change {dh:.3f} km vs gc distance change {dr:.3f} km")
        for r0, r1, r2 in zip(rows, rows[1:], rows[2:]):
            d2 = num(r2["sf_heading_deg"]) - 2 * num(r1["sf_heading_deg"]) + num(r0["sf_heading_deg"])
            if num(r0["range_time_s"]) >= 20 and abs(d2) > 1.0:
                bad.append(f"t={r1['range_time_s']}: heading second difference {d2:.2f} deg")
    if a.ocr_dir:
        for r in rows:
            path = os.path.join(a.ocr_dir, f"r-{int(r['pdf_page'])}.txt")
            text = open(path).read()
            digits = re.sub(r"[^0-9]", "", text)
            for c in cols:
                v = r[c].lstrip("-")
                d = re.sub(r"[^0-9]", "", v)
                if len(d) >= 3 and d not in digits:
                    bad.append(f"t={r['range_time_s']} {c}={r[c]}: digits not in the OCR text of PDF p.{r['pdf_page']} (look again)")
    for b in bad:
        print(b)
    print("OK" if not bad else f"{len(bad)} findings")


if __name__ == "__main__":
    main()
