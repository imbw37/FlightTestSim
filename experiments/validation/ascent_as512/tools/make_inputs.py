"""Builds saturn_v.json (inputs of fts_validate_ascent) from the source values of inputs.md and
checks them. python -I make_inputs.py --out ../saturn_v.json

Every source value below is quoted in inputs.md with its document and page. Derived values follow
the input rules of the design (apollo17 draft 5.2): propellant = mainstage use, flow = propellant /
mainstage time, vacuum thrust = flow x g0 x Isp. Nothing here is adjusted to the trajectory.
"""
import argparse
import json
import math

G0 = 9.80665
FT = 0.3048

# --- source values (inputs.md) ---
M_HDAR = 2917843.0            # FER Table 16-9, 1st flight stage at hold-down arm release
P1 = 2076017.0                # FER Table 16-9, S-IC mainstage
T_FIRST_MOTION = 0.24         # FER Table 4-1
T_SIC_OECO = 161.20           # FER Table 2-2 item 22
M_STACK2 = 675251.0           # FER Table 16-9, 2nd flight stage at SSC
LES = 4129.0                  # FER Table 16-9
IS_LARGE = 3908.0             # FER Table 16-9, S-IC/S-II large interstage
P2 = 449797.0                 # FER Table 16-9, S-II mainstage
T_SII_MS = 166.4              # FER Table 2-2 item 30
T_SII_OECO = 559.66           # FER Table 2-2 item 41
M_STACK3 = 171214.0           # FER Table 16-9, 3rd flight stage at SSC
P3_LOADED = 88572.0 + 166.0 + 19819.0 + 23.0  # FER Table 16-5 at S-IVB ignition: LOX in/below tank, fuel in/below tank
P3_BURN1 = 30006.0            # FER Table 16-9, S-IVB first-burn mainstage
T_SIVB_MS = 566.2             # FER Table 2-2 item 48
T_SIVB_ECO = 702.65           # FER Table 2-2 item 55
PAYLOAD = 48609.0             # FER Table 16-5, total spacecraft (LES gone)
ISP_SIC_SL = 2610.0 / G0      # FER Figure 5-3 (read from the plot, +-10 N s/kg), at lift-off
ISP_SIC_VAC = 2990.0 / G0     # FER Figure 5-3, end of burn (near vacuum)
ISP_SII = 421.6               # FER 6.3, stage Isp at ESC+61 s incl. pressurization flow
ISP_SIVB = 427.7              # FER Table 7-1, first burn reconstruction
DIAM = 33.0 * FT              # Flight Manual SA-503 Fig. 1-3
L_SIC, L_SII, L_SIVB, L_IU, L_ALL = 138.0 * FT, 81.5 * FT, 59.3 * FT, 3.0 * FT, 363.0 * FT  # same figure
SITE = {"lat_deg": 28.608422, "lon_deg": -80.604133}  # Boeing D5-15560-12 (geodetic, Fischer 1960)
IU_HEIGHT = 111.65            # Boeing D5-15560-12, IU height above the ellipsoid at the pad
UT_LAUNCH_H = 5.55            # range zero 05:33:00 UT, FER 2.1
F107_81, AP = 105.5, 10.0     # spaceweather 0.4.2: f107_81ctr_obs and Apavg of 1972-12-07
TARGET_HP_FISCHER, TARGET_HA_FISCHER = 166.6, 167.2  # FER Table 4-4 (above the Fischer equatorial radius)
A_FISCHER, A_WGS84 = 6378166.0, 6378137.0
INC = 28.526                  # FER Table 4-4
AZ = 91.503                   # Boeing D5-15560-12 flight azimuth


def build():
    fairing = LES + IS_LARGE
    t1 = T_SIC_OECO - T_FIRST_MOTION
    t2 = T_SII_OECO - T_SII_MS
    t3 = T_SIVB_ECO - T_SIVB_MS
    mdot1, mdot2, mdot3 = P1 / t1, P2 / t2, P3_BURN1 / t3
    d1 = M_HDAR - P1 - M_STACK2
    d2 = M_STACK2 - fairing - P2 - M_STACK3
    d3 = M_STACK3 - PAYLOAD - P3_LOADED
    coast = 0.5 * ((T_SII_MS - T_SIC_OECO) + (T_SIVB_MS - T_SII_OECO))
    stages = [
        {"name": "S-IC", "length_m": L_SIC, "dry_mass_kg": d1, "prop_mass_kg": P1,
         "thrust_vac_N": mdot1 * G0 * ISP_SIC_VAC, "isp_vac_s": ISP_SIC_VAC, "isp_sl_s": ISP_SIC_SL,
         "engine_section_m": 5.8},
        {"name": "S-II", "length_m": L_SII, "dry_mass_kg": d2, "prop_mass_kg": P2,
         "thrust_vac_N": mdot2 * G0 * ISP_SII, "isp_vac_s": ISP_SII, "isp_sl_s": 0.0, "engine_section_m": 3.4},
        {"name": "S-IVB+IU", "length_m": L_SIVB + L_IU, "dry_mass_kg": d3, "prop_mass_kg": P3_LOADED,
         "thrust_vac_N": mdot3 * G0 * ISP_SIVB, "isp_vac_s": ISP_SIVB, "isp_sl_s": 0.0, "engine_section_m": 3.4},
    ]
    stack_top = L_SIC + L_SII + L_SIVB + L_IU
    hp = TARGET_HP_FISCHER + (A_FISCHER - A_WGS84) / 1e3
    ha = TARGET_HA_FISCHER + (A_FISCHER - A_WGS84) / 1e3
    out = {
        "vehicle": {"name": "Saturn V AS-512", "diameter_m": DIAM, "fairing_length_m": L_ALL - stack_top,
                    "fairing_mass_kg": fairing, "payload_mass_kg": PAYLOAD, "stages": stages},
        "site": {**SITE, "height_m": IU_HEIGHT - (stack_top - 0.5 * L_IU)},
        "date": {"month": 12, "day": 7, "local_solar_hour": UT_LAUNCH_H + SITE["lon_deg"] / 15.0},
        "solar": {"f107": F107_81, "ap": AP},
        "target": {"h_p_km": hp, "h_a_km": ha, "inc_deg": INC},
        "stage_coast_s": coast,
        "azimuth_ref_deg": AZ,
        "range_time_offset_s": T_FIRST_MOTION,
    }
    checks = {
        "mass_sum_kg": d1 + P1 + d2 + P2 + d3 + P3_LOADED + fairing + PAYLOAD - M_HDAR,
        "burn1_s": P1 / mdot1 - t1, "burn2_s": P2 / mdot2 - t2,
        "coast_each_s": [T_SII_MS - T_SIC_OECO, T_SIVB_MS - T_SII_OECO],
        "flows_kg_s": [mdot1, mdot2, mdot3],
        "sic_sea_level_thrust_N": mdot1 * G0 * ISP_SIC_SL,
        "sic_exit_area_m2_implied": mdot1 * G0 * (ISP_SIC_VAC - ISP_SIC_SL) / 101325.0,
    }
    return out, checks


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    a = p.parse_args()
    out, ck = build()
    assert abs(ck["mass_sum_kg"]) < 1.0, ck
    assert abs(ck["burn1_s"]) < 0.1 and abs(ck["burn2_s"]) < 0.1, ck
    for s in out["vehicle"]["stages"]:
        assert s["dry_mass_kg"] > 0 and s["prop_mass_kg"] > 0, s
    with open(a.out, "w") as f:
        json.dump(out, f, indent=2)
        f.write("\n")
    print(json.dumps(ck, indent=2))
    print("OK")


if __name__ == "__main__":
    main()
