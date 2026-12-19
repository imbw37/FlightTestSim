# counts trajectories used by one plane-match solve (spec_check.match_az) at the optimum theta_k of each case
import sys, csv, os
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import spec_check as SC
A5 = dict(veh="A", payload=300.0, lat=35.0, target=dict(kind="circ", h=500e3, inc=51.6, h1=200e3))
A9 = dict(veh="A", payload=300.0, lat=35.0, target=dict(kind="circ", h=500e3, inc=97.6, h1=200e3))
A35 = dict(veh="A", payload=300.0, lat=35.0, target=dict(kind="circ", h=500e3, inc=35.0, h1=200e3))
B4 = dict(veh="B", payload=5000.0, lat=35.0, target=dict(kind="circ", h=400e3, inc=51.6, h1=200e3))
BG = dict(veh="B", payload=1500.0, lat=5.0, target=dict(kind="ellipse", hp=250e3, ha=35786e3, inc=6.0))
cs = {"A 500 km 51.6": A5, "A 500 km 97.6": A9, "A 500 km 35.0": A35, "B 400 km 51.6": B4, "B GTO": BG}
for r in csv.DictReader(open(os.path.join(HERE, "results", "spec_azimuth_plane_match.csv"))):
    cnt = [0]
    az = SC.match_az(cs[r["case"]], float(r["az_first_guess_deg"]), float(r["theta_k_optimum_deg"]), cnt)
    print("%-14s %-5s root %.4f (csv %.4f) flights for one solve %d, total in theta_k search %s, offset at match %s"
          % (r["case"], r["branch"], az, float(r["az_plane_match_deg"]), cnt[0], r["flights_used_for_plane_match"],
             r["plane_offset_at_peg_start_plane_match_deg"]))
