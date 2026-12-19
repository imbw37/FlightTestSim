#include "flights.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <fstream>
#include <numbers>
#include <sstream>

#include "report.hpp"
#include "rules.hpp"

namespace fts::d3 {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;
const char* const kRockets[] = {"A", "B"};

double get(const MetricMap& m, const char* k) {
  auto it = m.find(k);
  return it == m.end() ? std::nan("") : it->second;
}

std::string fmt(const char* f, double x) {
  char b[64];
  std::snprintf(b, sizeof b, f, x);
  return b;
}

void add(std::vector<std::string>& v, const std::vector<std::string>& w) { v.insert(v.end(), w.begin(), w.end()); }

std::string kappa_setting(double k) { return "kappa=" + fmt("%.9g", k); }

std::string where_label(int bits) {
  if (bits == 0) return "other";
  std::string s;
  auto app = [&](const char* x) { s += (s.empty() ? "" : "+") + std::string(x); };
  if (bits & 1) app("pitch-over");
  if (bits & 2) app("gust");
  if (bits & 4) app("after separation");
  return s;
}

// Which criterion a flight failed (empty when it passed).
std::string why_fail(const MetricMap& m) {
  std::string s;
  auto app = [&](const std::string& x) { s += (s.empty() ? "" : "; ") + x; };
  if (m.empty()) return "no result (child process failed)";
  if (get(m, "finite") != 1.0) app("state not finite");
  if (get(m, "events_ok") != 1.0) app("events incomplete");
  if (get(m, "p3_ok") != 1.0) app("design pole p3 <= 0 (min " + fmt("%.3g", get(m, "p3_min")) + ")");
  if (!(get(m, "err_out") <= rules::kMaxAttitudeErrorDeg))
    app("err " + fmt("%.3f", get(m, "err_out")) + " deg at " + fmt("%.1f", get(m, "t_err_out")) + " s");
  if (!(get(m, "err_win") <= rules::kWindowAttitudeErrorDeg))
    app("window err " + fmt("%.3f", get(m, "err_win")) + " deg at " + fmt("%.1f", get(m, "t_err_win")) + " s");
  if (!(get(m, "alpha_maxq") <= rules::kMaxAlphaDeg)) app("alpha " + fmt("%.2f", get(m, "alpha_maxq")) + " deg");
  if (!(get(m, "sat_max") <= rules::kMaxSaturationS))
    app("saturation " + fmt("%.3f", get(m, "sat_max")) + " s from " + fmt("%.1f", get(m, "t_sat_max")) + " s");
  return s;
}

bool passed(const MetricMap& m) { return get(m, "pass") == 1.0; }

// Margin criteria of SPEC 9.2 for one flight.
bool margins_ok(const MetricMap& m, bool reference_case) {
  const double gm = reference_case ? rules::kGainMarginRefDb : rules::kGainMarginSensDb;
  const double pm = reference_case ? rules::kPhaseMarginRefDeg : rules::kPhaseMarginSensDeg;
  return get(m, "unstable_updates") == 0.0 && get(m, "margin_updates") > 0 && get(m, "pm_min") >= pm &&
         get(m, "gr_min") >= gm && get(m, "gi_min") >= gm;
}

std::string db(double x) { return x >= 1e299 ? std::string("none") : fmt("%.2f", x); }

std::string brief(const MetricMap& m) {
  return "err " + fmt("%.3f", get(m, "err_out")) + "@" + fmt("%.1f", get(m, "t_err_out")) + " s, win " +
         fmt("%.3f", get(m, "err_win")) + ", alpha " + fmt("%.2f", get(m, "alpha_maxq")) + ", sat " +
         fmt("%.3f", get(m, "sat_max")) + "@" + fmt("%.1f", get(m, "t_sat_max")) + " s";
}

bool close(double a, double b, double rel) { return std::fabs(a - b) <= rel * std::fabs(b); }

std::vector<std::vector<double>> read_csv_rows(const std::string& file) {
  std::ifstream in(file);
  std::string line;
  std::getline(in, line);
  std::vector<std::vector<double>> out;
  while (std::getline(in, line)) {
    std::vector<double> v;
    std::stringstream ss(line);
    std::string x;
    while (std::getline(ss, x, ',')) v.push_back(std::strtod(x.c_str(), nullptr));
    out.push_back(v);
  }
  return out;
}

double round_up(double x, double step) { return std::ceil(x / step - 1e-9) * step; }
}  // namespace

std::vector<CaseDef> flight_cases() {
  return {{"reference", {}},
          {"cdn_fig1_only", {"reff=0"}},
          {"cdn_band_lower", {"band=-1"}},
          {"cdn_band_upper", {"band=1"}},
          {"cdn_fade_0.4-0.5", {"fade_end=0.5"}},
          {"cp_forward_1D", {"cp=-1"}},
          {"cp_aft_1D", {"cp=1"}},
          {"cna_plus20", {"cna=1.2"}},
          {"cna_minus20", {"cna=0.8"}},
          {"aero_damping_off", {"rot=0"}},
          {"jet_damping_off", {"jet=0"}},
          {"aero_damping_x2", {"rot=2"}},
          {"actuator_slow", {"tau=" + fmt("%.9g", rules::kActuatorSlowTauS)}}};
}

// ------------------------------------------------------------------ assumptions added to the SPEC
void print_assumptions() {
  const FlightConfig c = base_config(rocket_a());
  const FollowerParams& fp = c.cmd.follow;
  say("== Assumptions this experiment adds to the SPEC (each [가정]; effects in RESULTS.md) ==");
  say("- [가정] gains (and the margins of step M) are updated every %g s and at events, held in between", c.schedule_dt);
  say("- [가정] the gimbal integrator is reset to 0 at every engine shutdown (stage coast, restart coast); anti-windup "
      "holds it only while the actual angle is at the stop and the command and the increment push outward");
  say("- [가정] the gimbal of a new engine starts at 0 at separation, and the gimbal command is 0 while no engine burns");
  say("- [가정] thruster PD law torque = sat(I (wn^2 e + 2 zeta wn e')), wn %g rad/s, zeta %g, every stage and axis",
      c.ctl.rcs_wn, c.ctl.rcs_zeta);
  say("- [가정] command 'hold' phase: after the pitch-over the attitude theta_k is held (Earth-fixed) until the "
      "air-relative velocity has turned by theta_k, then the command follows that velocity");
  say("- [가정] restart test: the 90 deg rotation (about body y) starts %g s after the first shutdown", c.cmd.maneuver_delay);
  say("- [가정] command follower: closing gain %g 1/s, braking %g x the acceleration limit, a target faster than %g x "
      "the rate limit is a jump (the last feed-forward is kept)",
      fp.gain, fp.brake_fraction, fp.jump_factor);
  say("- [가정] the gain schedule evaluates M_alpha and the damping at the airspeed including the gust (only the "
      "guidance is gust-blind, SPEC 6)");
  say("- [가정] the damping c of the gain design and of the margins is -dM/dq at alpha = 0 (+ Idot_t + jet term); the "
      "alpha-dot / added-mass part is left out (C1 compares with the numerically linearised plant)");
  say("- [가정] the case setting 'rot' (aero damping off / x2) also scales the added-mass (alpha-dot) term, including "
      "the gust's dW/dt");
  say("- [가정] searches (R): %d geometric bisections of [%g, %g] N m, about 3.7 %% resolution; decided = %g x the "
      "passing end, i.e. up to %g x 1.037 of the true smallest passing value",
      rules::kSearchIterations, rules::kRcsPitchYawBracket[1], rules::kRcsPitchYawBracket[0], rules::kThrusterMargin,
      rules::kThrusterMargin);
  say("- [가정] R: the thrusters not being searched are unlimited during each search");
  say("- [가정] U: window lengths pitch-over = kick start .. air-relative following + %g s, after separation = %g s "
      "from each ignition and the re-ignition",
      rules::kKickWindowAfterS, rules::kIgnitionWindowS);
  say("- [가정] K: theta_k makes the pure gravity turn (no disturbances, every stage burned out, no restart test, "
      "kappa %g, no limits) end at the target altitude",
      rules::kWFirstKappa);
  say("- [가정] control 1 kHz zero-order hold; margins with a delay of half a control period; phase margin = the "
      "shortest phase distance to -1 of either sign; crossings found on a 300-per-decade sweep of 1e-3..1e5 rad/s; "
      "closed-loop stability by Routh-Hurwitz with a first-order Pade delay");
  say("- [가정] the gust acts at the CG altitude on the whole body (SPEC 4.1 v_C,rel); its time derivative leaves out "
      "the turning of the local frame along the path");
  say("- [가정] ties in the W selections go to the first in scan order; 1997-model V_m outside the table: end row");
  say("");
}

// ------------------------------------------------------------------ K: pitch-over angle
bool step_kick(const std::filesystem::path& dir) {
  say("== K: pitch-over angle theta_k (SPEC 6, 9.1) ==");
  say("Rule: the pure gravity turn of SPEC 6 (no disturbances, every stage burned to depletion, no "
      "restart test) ends at the target altitude (A 500 km, B 400 km). Parallel section search on "
      "theta_k (final altitude falls as theta_k grows), then linear interpolation. Gain rule kappa %g, "
      "gimbal and thrusters unlimited [가정: K does not depend on the later steps].",
      rules::kWFirstKappa);
  Csv csv(dir / "k_kick_search.csv", "rocket,kick_deg,final_alt_km,final_speed_mps,apogee_km,perigee_km");
  bool ok = true;
  auto settings = [](double k) {
    std::vector<std::string> s = {"kick=" + fmt("%.9g", k), "restart=0", kappa_setting(rules::kWFirstKappa)};
    add(s, unlimited_settings());
    return s;
  };
  for (const std::string rk : kRockets) {
    const VehicleSpec v = rocket_by_name(rk);
    const double target = v.target_altitude;
    double lo = rk == "A" ? 1.2 : 0.8, hi = rk == "A" ? 2.4 : 2.2;
    std::vector<std::pair<double, double>> pts;  // (kick, final_alt)
    for (int it = 0; it < 3; ++it) {
      const int n = it == 0 ? 8 : 4;
      std::vector<Job> jobs;
      std::vector<double> ks;
      for (int j = 0; j <= n + 1; ++j) {
        const double k = lo + (hi - lo) * j / (n + 1);
        if ((j == 0 || j == n + 1) && it > 0) continue;  // ends known from the last round
        ks.push_back(k);
        jobs.push_back({rk, settings(k), ""});
      }
      const auto res = run_parallel(jobs);
      for (std::size_t j = 0; j < jobs.size(); ++j) {
        pts.push_back({ks[j], get(res[j], "final_alt")});
        csv.row({ks[j], get(res[j], "final_alt") / 1e3, get(res[j], "final_speed"), get(res[j], "apogee") / 1e3,
                 get(res[j], "perigee") / 1e3},
                rk);
      }
      std::sort(pts.begin(), pts.end());
      bool bracketed = false;
      for (std::size_t j = 0; j + 1 < pts.size(); ++j) {
        if (pts[j].second >= target && pts[j + 1].second < target) {
          lo = pts[j].first;
          hi = pts[j + 1].first;
          bracketed = true;
        }
      }
      if (!bracketed) {  // never extrapolate: the search interval must contain the target
        say("Rocket %s: K FAILED: the final altitudes over theta_k %.4f-%.4f deg (%.1f-%.1f km) do not cross the "
            "target %.1f km; widen the first interval",
            rk.c_str(), pts.front().first, pts.back().first, pts.front().second / 1e3, pts.back().second / 1e3,
            target / 1e3);
        say("K FAIL");
        say("");
        return false;
      }
    }
    double flo = 0, fhi = 0;
    for (const auto& p : pts) {
      if (p.first == lo) flo = p.second;
      if (p.first == hi) fhi = p.second;
    }
    const double k = lo + (hi - lo) * (flo - target) / (flo - fhi);
    const auto chk = run_parallel({{rk, settings(k), ""}})[0];
    csv.row({k, get(chk, "final_alt") / 1e3, get(chk, "final_speed"), get(chk, "apogee") / 1e3,
             get(chk, "perigee") / 1e3},
            rk + std::string("_result"));
    const double used = decided(rk).kick_deg;
    const auto chu = run_parallel({{rk, settings(used), ""}})[0];
    csv.row({used, get(chu, "final_alt") / 1e3, get(chu, "final_speed"), get(chu, "apogee") / 1e3,
             get(chu, "perigee") / 1e3},
            rk + std::string("_constant"));
    std::vector<std::string> sk = settings(used);
    sk.push_back(kappa_setting(decided(rk).kappa));  // the decided gain rule instead of kappa 3
    const auto chk2 = run_parallel({{rk, sk, ""}})[0];
    csv.row({used, get(chk2, "final_alt") / 1e3, get(chk2, "final_speed"), get(chk2, "apogee") / 1e3,
             get(chk2, "perigee") / 1e3},
            rk + std::string("_constant_decided_kappa"));
    say("Rocket %s: theta_k = %.4f deg (bracket %.4f-%.4f deg); check run: final altitude %.2f km, speed "
        "%.0f m/s, apogee %.0f km, perigee %.0f km. Constant used by base_config: %.4f deg -> final altitude "
        "%.2f km (with the decided kappa %g: %.2f km).",
        rk.c_str(), k, lo, hi, get(chk, "final_alt") / 1e3, get(chk, "final_speed"), get(chk, "apogee") / 1e3,
        get(chk, "perigee") / 1e3, used, get(chu, "final_alt") / 1e3, decided(rk).kappa,
        get(chk2, "final_alt") / 1e3);
    ok = ok && std::fabs(used - k) < 0.001;
  }
  say("K %s (decided constant within 0.001 deg of the search result)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ Q: nominal flights
namespace {
std::vector<std::string> nominal_settings(const std::string& rk) {
  std::vector<std::string> s = unlimited_settings();
  s.push_back(kappa_setting(decided(rk).kappa));
  return s;
}
}  // namespace

bool step_nominal(const std::filesystem::path& dir) {
  say("== Q: nominal flights without disturbances (decided kappa and theta_k, gimbal and thrusters unlimited) ==");
  bool ok = true;
  std::vector<Job> jobs;
  for (const std::string rk : kRockets) {
    Job j{rk, nominal_settings(rk), (dir / ("q_nominal_" + rk + ".csv")).string()};
    jobs.push_back(j);
  }
  const auto res = run_parallel(jobs, 2);  // one flight per core, nothing else running
  Csv csv(dir / "q_summary.csv",
          "rocket,t_q_max_s,q_max_pa,alt_q_max_km,t_sep1_s,err_out_deg,t_err_out_s,err_win_deg,alpha_maxq_deg,"
          "gimbal_max_deg,gimbal_rate_max_dps,t_gimbal_rate_max_s,t_kick_s,t_air_s,pm_min_deg,gr_min_db,gi_min_db,"
          "final_alt_km,t_end_s,cpu_s");
  for (std::size_t i = 0; i < jobs.size(); ++i) {
    const std::string rk = jobs[i].rocket;
    const auto& m = res[i];
    const double used = decided(rk).t_max_q;
    say("Rocket %s: q_max %.2f kPa at t %.2f s, altitude %.2f km (constant t_max_q %.2f s); max attitude error %.3f "
        "deg (t %.1f s), alpha at max q %.3f deg, gimbal max %.3f deg, rate %.2f deg/s (t %.1f s, %s); "
        "pitch-over from %.2f s, velocity following from %.2f s; margins min: phase %.1f deg, gain reduction %s dB, "
        "gain increase %s dB; stage-1 separation %.2f s; one ascent %.1f s CPU (t_end %.1f s, %s)",
        rk.c_str(), get(m, "q_max") / 1e3, get(m, "t_q_max"), get(m, "alt_q_max") / 1e3, used, get(m, "err_out"),
        get(m, "t_err_out"), get(m, "alpha_maxq"), get(m, "gimbal_max"), get(m, "gimbal_rate_max"),
        get(m, "t_gimbal_rate_max"), where_label(static_cast<int>(get(m, "where_rate"))).c_str(), get(m, "t_kick"),
        get(m, "t_air"), get(m, "pm_min"), db(get(m, "gr_min")).c_str(), db(get(m, "gi_min")).c_str(),
        get(m, "t_sep1"), get(m, "cpu"), get(m, "t_end"), passed(m) ? "PASS" : "FAIL");
    csv.row({get(m, "t_q_max"), get(m, "q_max"), get(m, "alt_q_max") / 1e3, get(m, "t_sep1"), get(m, "err_out"),
             get(m, "t_err_out"), get(m, "err_win"), get(m, "alpha_maxq"), get(m, "gimbal_max"),
             get(m, "gimbal_rate_max"), get(m, "t_gimbal_rate_max"), get(m, "t_kick"), get(m, "t_air"),
             get(m, "pm_min"), get(m, "gr_min"), get(m, "gi_min"), get(m, "final_alt") / 1e3, get(m, "t_end"),
             get(m, "cpu")},
            rk);
    ok = ok && std::fabs(used - get(m, "t_q_max")) < 0.05 && passed(m);
  }
  say("Q %s (nominal flights pass; constant t_max_q equals the max-q time within 0.05 s)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ W: disturbance scan
namespace {
struct ScanResult {
  int nonfinite = 0;  // flights whose gust-window values are not finite (the W step fails)
  int angle_shape = 0, rate_shape = 0;
  double angle_km = 0, rate_km = 0;
  GustCombo angle_combo, rate_combo;
  std::vector<GustSite> sites;
};

std::vector<std::string> scan_settings(double kappa, const GustCombo& c) {
  std::vector<std::string> s = disturbance_settings();
  add(s, unlimited_settings());
  s.push_back(kappa_setting(kappa));
  add(s, combo_settings(c));
  return s;
}

std::vector<GustCombo> w1_combos() {
  std::vector<GustCombo> v;
  for (std::size_t sh = 0; sh < rules::kGustShapes.size(); ++sh)
    for (double km : rules::kGustBaseAltitudesKm)
      v.push_back({static_cast<int>(sh), km, rules::kW1GustAzDeg, rules::kW1MisalignAzDeg});
  return v;
}

std::vector<GustCombo> w2_combos(const std::vector<GustSite>& sites) {
  std::vector<GustCombo> v;
  for (const GustSite& s : sites)
    for (double g : rules::kGustDirectionsDeg)
      for (double m : rules::kMisalignAzimuthsDeg) v.push_back({s.shape, s.base_km, g, m});
  return v;
}

const char* kScanHeader =
    "rocket,kappa,step,shape,base_km,gust_az_deg,misalign_az_deg,gw_gimbal_deg,t_gw_gimbal_s,gw_rate_dps,t_gw_rate_s,"
    "gw_err_deg,gw_alpha_deg,t_gust_in_s,t_gust_out_s,alt_q_max_km,gimbal_max_deg,gimbal_rate_max_dps,err_out_deg,"
    "alpha_maxq_deg,pm_min_deg,gr_min_db,pass";

void scan_row(Csv& csv, const std::string& rk, double kappa, const char* step, const GustCombo& c,
              const MetricMap& m) {
  csv.row({static_cast<double>(c.shape), c.base_km, c.gust_az_deg, c.mis_az_deg, get(m, "gw_gimbal"),
           get(m, "t_gw_gimbal"), get(m, "gw_rate"), get(m, "t_gw_rate"), get(m, "gw_err"), get(m, "gw_alpha"),
           get(m, "t_gust_in"), get(m, "t_gust_out"), get(m, "alt_q_max") / 1e3, get(m, "gimbal_max"),
           get(m, "gimbal_rate_max"), get(m, "err_out"), get(m, "alpha_maxq"), get(m, "pm_min"), get(m, "gr_min"),
           get(m, "pass")},
          rk + "," + fmt("%g", kappa) + "," + step);
}

// W1 + W2 for both rockets at one kappa. Prints the tables, writes w_scan_kappa<k>.csv.
std::map<std::string, ScanResult> run_scan(const std::filesystem::path& dir, double kappa) {
  std::map<std::string, ScanResult> out;
  Csv csv(dir / ("w_scan_kappa" + fmt("%g", kappa) + ".csv"), kScanHeader);
  const auto c1 = w1_combos();
  std::vector<Job> jobs;
  for (const std::string rk : kRockets)
    for (const GustCombo& c : c1) jobs.push_back({rk, scan_settings(kappa, c), ""});
  const auto r1 = run_parallel(jobs);
  say("-- W1 (kappa %g): gust direction %g, misalignment azimuth %g; cell = gust-window gimbal angle [deg] / rate "
      "[deg/s] --",
      kappa, rules::kW1GustAzDeg, rules::kW1MisalignAzDeg);
  std::size_t i = 0;
  for (const std::string rk : kRockets) {
    ScanResult& sr = out[rk];
    double ba = -1, br = -1;
    std::string head = "| " + rk + " | ", sep = "|---|";
    for (double km : rules::kGustBaseAltitudesKm) head += fmt("%g km | ", km), sep += "---|";
    say("%s", head.c_str());
    say("%s", sep.c_str());
    double alt_qmax = 0;
    for (std::size_t sh = 0; sh < rules::kGustShapes.size(); ++sh) {
      std::string line = std::string("| ") + rules::kGustShapes[sh].name + " | ";
      for (std::size_t h = 0; h < rules::kGustBaseAltitudesKm.size(); ++h, ++i) {
        const auto& m = r1[i];
        scan_row(csv, rk, kappa, "W1", c1[i % c1.size()], m);
        const double a = get(m, "gw_gimbal"), r = get(m, "gw_rate");
        if (!std::isfinite(a + r)) ++sr.nonfinite;
        line += fmt("%.3f", a) + " / " + fmt("%.2f", r) + (passed(m) ? "" : " F") + " | ";
        if (a > ba) ba = a, sr.angle_shape = static_cast<int>(sh), sr.angle_km = rules::kGustBaseAltitudesKm[h];
        if (r > br) br = r, sr.rate_shape = static_cast<int>(sh), sr.rate_km = rules::kGustBaseAltitudesKm[h];
        alt_qmax = get(m, "alt_q_max");
      }
      say("%s", line.c_str());
    }
    say("Rocket %s W1: largest gust-window gimbal angle %.3f deg at %s; largest rate %.2f deg/s at %s (max-q "
        "altitude of these flights about %.1f km; F = flight fails a criterion)",
        rk.c_str(), ba, site_label(sr.angle_shape, sr.angle_km).c_str(), br,
        site_label(sr.rate_shape, sr.rate_km).c_str(), alt_qmax / 1e3);
    sr.sites.push_back({sr.angle_shape, sr.angle_km, {}});
    if (sr.rate_shape != sr.angle_shape || sr.rate_km != sr.angle_km)
      sr.sites.push_back({sr.rate_shape, sr.rate_km, {}});
  }
  // W2
  jobs.clear();
  std::vector<std::pair<std::string, GustCombo>> lab;
  for (const std::string rk : kRockets)
    for (const GustCombo& c : w2_combos(out[rk].sites)) {
      jobs.push_back({rk, scan_settings(kappa, c), ""});
      lab.push_back({rk, c});
    }
  const auto r2 = run_parallel(jobs);
  say("-- W2 (kappa %g): gust direction (rows; 0 = tailwind, 180 = headwind) x misalignment azimuth (columns) --",
      kappa);
  for (const std::string rk : kRockets) {
    ScanResult& sr = out[rk];
    double ba = -1, br = -1;
    for (GustSite& site : sr.sites) {
      say("Rocket %s, %s: cell = gust-window gimbal angle [deg] / rate [deg/s]", rk.c_str(),
          site_label(site.shape, site.base_km).c_str());
      std::string head = "| gust \\ misalignment | ", sep = "|---|";
      for (double m : rules::kMisalignAzimuthsDeg) head += fmt("%g | ", m), sep += "---|";
      say("%s", head.c_str());
      say("%s", sep.c_str());
      for (std::size_t gi = 0; gi < rules::kGustDirectionsDeg.size(); ++gi) {
        std::string line = "| " + fmt("%g", rules::kGustDirectionsDeg[gi]) + " | ";
        double bg = -1;
        for (double maz : rules::kMisalignAzimuthsDeg) {
          for (std::size_t k = 0; k < jobs.size(); ++k) {
            const GustCombo& c = lab[k].second;
            if (lab[k].first != rk || c.shape != site.shape || c.base_km != site.base_km ||
                c.gust_az_deg != rules::kGustDirectionsDeg[gi] || c.mis_az_deg != maz)
              continue;
            const auto& m = r2[k];
            scan_row(csv, rk, kappa, "W2", c, m);
            const double a = get(m, "gw_gimbal"), r = get(m, "gw_rate");
            if (!std::isfinite(a + r)) ++sr.nonfinite;
            line += fmt("%.3f", a) + " / " + fmt("%.2f", r) + (passed(m) ? "" : " F") + " | ";
            if (a > ba) ba = a, sr.angle_combo = c;
            if (r > br) br = r, sr.rate_combo = c;
            if (a > bg) bg = a, site.worst_mis[gi] = maz;
          }
        }
        say("%s", line.c_str());
      }
      say("  worst misalignment azimuth per gust direction (0, 90, 180, 270): %g, %g, %g, %g", site.worst_mis[0],
          site.worst_mis[1], site.worst_mis[2], site.worst_mis[3]);
    }
    say("Rocket %s design combinations (kappa %g): angle %s (%.3f deg), rate %s (%.2f deg/s)", rk.c_str(), kappa,
        combo_label(sr.angle_combo).c_str(), ba, combo_label(sr.rate_combo).c_str(), br);
  }
  return out;
}
}  // namespace

bool step_scan(const std::filesystem::path& dir) {
  say("== W: disturbance scan (SPEC 7.4): reference aero, gimbal and thrusters unlimited; gust window = entry - "
      "%g s .. exit + %g s ==",
      rules::kGustWindowBeforeS, rules::kGustWindowAfterS);
  const double kd = decided("A").kappa;
  if (decided("B").kappa != kd) say("note: the rockets have different decided kappa; W uses each rocket's own");
  std::vector<double> kappas = {rules::kWFirstKappa};
  if (decided("A").kappa != rules::kWFirstKappa || decided("B").kappa != rules::kWFirstKappa) kappas.push_back(-1);
  std::map<std::string, ScanResult> first, final_scan;
  for (double k : kappas) {
    if (k > 0) {
      first = run_scan(dir, k);
      final_scan = first;
    } else {
      // decided kappa (per rocket: the scan runs both rockets with A's kappa if they agree)
      final_scan = run_scan(dir, kd);
    }
  }
  bool ok = true;
  for (const std::string rk : kRockets) {
    const Decided& d = decided(rk);
    const ScanResult& s = final_scan[rk];
    if (kappas.size() > 1) {
      const ScanResult& f = first[rk];
      const bool same = f.angle_combo == s.angle_combo && f.rate_combo == s.rate_combo;
      say("Rocket %s: design combinations with kappa %g: angle %s, rate %s; with the decided kappa %g: angle %s, "
          "rate %s -> %s (SPEC 7.4 item 4)",
          rk.c_str(), rules::kWFirstKappa, combo_label(f.angle_combo).c_str(), combo_label(f.rate_combo).c_str(),
          d.kappa, combo_label(s.angle_combo).c_str(), combo_label(s.rate_combo).c_str(),
          same ? "same" : "DIFFERENT: D must use the combinations of the decided kappa (the constants below)");
    }
    bool same = d.angle_combo == s.angle_combo && d.rate_combo == s.rate_combo && d.sites.size() == s.sites.size();
    for (std::size_t i = 0; same && i < s.sites.size(); ++i) same = d.sites[i] == s.sites[i];
    std::string sites;
    for (const GustSite& g : s.sites)
      sites += site_label(g.shape, g.base_km) + " (" + fmt("%g", g.worst_mis[0]) + "/" + fmt("%g", g.worst_mis[1]) +
               "/" + fmt("%g", g.worst_mis[2]) + "/" + fmt("%g", g.worst_mis[3]) + ") ";
    say("Rocket %s: scan with kappa %g -> angle %s, rate %s, sites %s; constants -> %s%s", rk.c_str(), d.kappa,
        combo_label(s.angle_combo).c_str(), combo_label(s.rate_combo).c_str(), sites.c_str(),
        same ? "same" : "DIFFERENT",
        s.nonfinite ? (" | " + std::to_string(s.nonfinite) + " FLIGHTS WITH NON-FINITE VALUES").c_str() : "");
    ok = ok && same && s.nonfinite == 0;
  }
  say("W %s (constants equal the scan at the decided kappa)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ D: gain rule + margins M
namespace {
std::vector<std::string> design_settings(const std::string& rk, double kappa, const CaseDef& c,
                                         const GustCombo& g) {
  (void)rk;
  std::vector<std::string> s = disturbance_settings();
  add(s, unlimited_settings());
  s.push_back(kappa_setting(kappa));
  add(s, combo_settings(g));
  add(s, c.settings);
  return s;
}

struct DFlight {
  std::string rocket, case_name, combo;
  bool reference = false;
  double kappa = 0;
  MetricMap m;
};

std::vector<DFlight> design_flights(const std::vector<double>& kappas, const std::vector<std::string>& extra = {},
                                    bool angle_combo_only = false) {
  std::vector<Job> jobs;
  std::vector<DFlight> out;
  for (double k : kappas)
    for (const std::string rk : kRockets)
      for (const CaseDef& c : flight_cases())
        for (const GustCombo& g : decided(rk).combos()) {
          if (angle_combo_only && !(g == decided(rk).angle_combo)) continue;
          Job j{rk, design_settings(rk, k, c, g), ""};
          add(j.settings, extra);
          jobs.push_back(j);
          out.push_back({rk, c.name, combo_label(g), c.reference(), k, {}});
        }
  const auto res = run_parallel(jobs);
  for (std::size_t i = 0; i < out.size(); ++i) out[i].m = res[i];
  return out;
}

struct MarginMin {
  double v = 1e300, t = 0;
  std::string where;
  void take(double x, double tt, const std::string& w) {
    if (x < v) v = x, t = tt, where = w;
  }
  std::string str(int prec = 1) const {
    if (v >= 1e299) return "none";
    return fmt(prec == 1 ? "%.1f" : "%.2f", v) + " (" + where + ", t " + fmt("%.1f", t) + " s)";
  }
};

struct KappaVerdict {
  bool margins = true, flights = true, stage1 = true;
  int n = 0, n_pass = 0, unstable = 0;
  MarginMin pm_ref, gr_ref, gi_ref, pm_sens, gr_sens, gi_sens;
  double worst_err = 0, worst_stage1 = 0, worst_alpha = 0, use_angle = 0, use_rate = 0;
  std::string worst_err_where, worst_stage1_where, fails;
  // flights whose trajectory diverges (state not finite or attitude error >= 30 deg): their
  // numbers are artefacts of the tumbling vehicle and are kept out of the statistics above
  int diverged = 0;
  double t_first_unstable = -1;
  std::string first_unstable_where, diverged_where;
};

bool diverged_flight(const MetricMap& m) {
  return get(m, "finite") != 1.0 || !(get(m, "err_out") < 30.0) || !(get(m, "err_win") < 30.0);
}

KappaVerdict judge_kappa(const std::vector<DFlight>& fl, const std::string& rk, double kappa) {
  KappaVerdict v;
  for (const DFlight& f : fl) {
    if (f.rocket != rk || f.kappa != kappa) continue;
    const auto& m = f.m;
    const std::string w = f.case_name + "@" + f.combo;
    ++v.n;
    if (passed(m)) ++v.n_pass;
    else {
      v.flights = false;
      v.fails += w + ": " + why_fail(m) + "; ";
    }
    if (!margins_ok(m, f.reference)) v.margins = false;
    v.unstable += static_cast<int>(get(m, "unstable_updates"));
    if (get(m, "t_first_unstable") >= 0 &&
        (v.t_first_unstable < 0 || get(m, "t_first_unstable") < v.t_first_unstable))
      v.t_first_unstable = get(m, "t_first_unstable"), v.first_unstable_where = w;
    if (diverged_flight(m)) {
      ++v.diverged;
      if (v.diverged_where.empty()) v.diverged_where = w;
      v.stage1 = false;
      continue;
    }
    (f.reference ? v.pm_ref : v.pm_sens).take(get(m, "pm_min"), get(m, "t_pm_min"), w);
    (f.reference ? v.gr_ref : v.gr_sens).take(get(m, "gr_min"), get(m, "t_gr_min"), w);
    (f.reference ? v.gi_ref : v.gi_sens).take(get(m, "gi_min"), get(m, "t_gi_min"), w);
    if (!(get(m, "err_stage1") <= rules::kMaxAttitudeErrorDeg / rules::kStage1ErrorMarginFactor)) v.stage1 = false;
    if (get(m, "err_out") > v.worst_err) v.worst_err = get(m, "err_out"), v.worst_err_where = w;
    if (get(m, "err_stage1") > v.worst_stage1) v.worst_stage1 = get(m, "err_stage1"), v.worst_stage1_where = w;
    v.worst_alpha = std::max(v.worst_alpha, get(m, "alpha_maxq"));
    v.use_angle = std::max({v.use_angle, get(m, "gimbal_p"), get(m, "gimbal_y")});
    v.use_rate = std::max({v.use_rate, get(m, "rate_p"), get(m, "rate_y")});
    if (!std::isfinite(get(m, "err_stage1")) || m.empty()) v.stage1 = false, v.flights = false;
  }
  return v;
}

const char* kDHeader =
    "rocket,case,combo,kappa,pass,err_out_deg,t_err_out_s,err_win_deg,err_stage1_deg,alpha_maxq_deg,gimbal_max_deg,"
    "gimbal_rate_max_dps,gw_gimbal_deg,gw_rate_dps,sat_max_s,pm_min_deg,t_pm_min_s,gr_min_db,t_gr_min_s,gi_min_db,"
    "t_gi_min_s,unstable_updates,margin_updates,margins_ok,p3_min";

void d_row(Csv& csv, const DFlight& f, const std::string& variant = "") {
  const auto& m = f.m;
  csv.row({f.kappa, get(m, "pass"), get(m, "err_out"), get(m, "t_err_out"), get(m, "err_win"), get(m, "err_stage1"),
           get(m, "alpha_maxq"), get(m, "gimbal_max"), get(m, "gimbal_rate_max"), get(m, "gw_gimbal"),
           get(m, "gw_rate"), get(m, "sat_max"), get(m, "pm_min"), get(m, "t_pm_min"), get(m, "gr_min"),
           get(m, "t_gr_min"), get(m, "gi_min"), get(m, "t_gi_min"), get(m, "unstable_updates"),
           get(m, "margin_updates"), margins_ok(m, f.reference) ? 1.0 : 0.0, get(m, "p3_min")},
          (variant.empty() ? "" : "\"" + variant + "\",") + f.rocket + "," + f.case_name + ",\"" + f.combo + "\"");
}
}  // namespace

bool step_design(const std::filesystem::path& dir) {
  say("== D: gain rule kappa (SPEC 9.4) with the stability margins M (SPEC 9.3) ==");
  say("Flights: all cases x design combinations, reference disturbances, gimbal and thrusters unlimited. Margins at "
      "every gain update while an engine burns: plant side (M_alpha, damping, actual actuator) of the case, gains of "
      "the design (reference aero model, design actuator %.3f s), delay half a control period. Criteria: reference "
      "%g dB / %g deg, sensitivity cases %g dB / %g deg (gain reduction and increase); flights per SPEC 9.2; "
      "stage-1 burn attitude error <= %.4f deg [가정: 1 deg / %g].",
      rules::kActuatorTauS, rules::kGainMarginRefDb, rules::kPhaseMarginRefDeg, rules::kGainMarginSensDb,
      rules::kPhaseMarginSensDeg, rules::kMaxAttitudeErrorDeg / rules::kStage1ErrorMarginFactor,
      rules::kStage1ErrorMarginFactor);
  for (const std::string rk : kRockets) {
    std::string c;
    for (const GustCombo& g : decided(rk).combos()) c += combo_label(g) + "; ";
    say("  %s design combinations: %s", rk.c_str(), c.c_str());
  }
  const std::vector<double> cands(rules::kKappaCandidates.begin(), rules::kKappaCandidates.end());
  const auto fl = design_flights(cands);
  {
    Csv csv(dir / "d_kappa_flights.csv", kDHeader);
    for (const DFlight& f : fl) d_row(csv, f);
  }
  Csv sum(dir / "d_kappa_summary.csv",
          "rocket,kappa,margins_ok,flights_ok,stage1_ok,flights_pass,flights,unstable_updates,pm_ref_deg,gr_ref_db,"
          "gi_ref_db,pm_sens_deg,gr_sens_db,gi_sens_db,worst_err_deg,worst_stage1_deg,worst_alpha_deg,use_angle_deg,"
          "use_rate_dps");
  double chosen = -1, fallback = -1;
  bool ok = true;
  for (double k : cands) {
    bool all = true, m_and_f = true;
    for (const std::string rk : kRockets) {
      const KappaVerdict v = judge_kappa(fl, rk, k);
      all = all && v.margins && v.flights && v.stage1;
      m_and_f = m_and_f && v.margins && v.flights;
      say("kappa %g, %s: margins %s, flights %s (%d of %d pass), stage-1 error %s (worst %.3f deg, %s)%s", k,
          rk.c_str(), v.margins ? "ok" : "NOT MET", v.flights ? "ok" : "NOT MET", v.n_pass, v.n,
          v.stage1 ? "ok" : "NOT MET", v.worst_stage1, v.worst_stage1_where.c_str(),
          v.diverged ? (", trajectory diverges in " + std::to_string(v.diverged) + " flights").c_str() : "");
      say("    reference: phase %s deg, gain reduction %s dB, gain increase %s dB", v.pm_ref.str().c_str(),
          v.gr_ref.str(2).c_str(), v.gi_ref.str().c_str());
      say("    sensitivity: phase %s deg, gain reduction %s dB, gain increase %s dB; unstable frozen loops %d",
          v.pm_sens.str().c_str(), v.gr_sens.str(2).c_str(), v.gi_sens.str().c_str(), v.unstable);
      say("    worst attitude error %.3f deg (%s), alpha at max q %.2f deg, gimbal use %.3f deg, %.2f deg/s%s%s",
          v.worst_err, v.worst_err_where.c_str(), v.worst_alpha, v.use_angle, v.use_rate,
          v.flights ? "" : "; failing: ", v.fails.c_str());
      sum.row({k, v.margins ? 1.0 : 0.0, v.flights ? 1.0 : 0.0, v.stage1 ? 1.0 : 0.0, static_cast<double>(v.n_pass),
               static_cast<double>(v.n), static_cast<double>(v.unstable), v.pm_ref.v, v.gr_ref.v, v.gi_ref.v,
               v.pm_sens.v, v.gr_sens.v, v.gi_sens.v, v.worst_err, v.worst_stage1, v.worst_alpha, v.use_angle,
               v.use_rate},
              rk);
    }
    if (all && chosen < 0) chosen = k;
    if (m_and_f && fallback < 0) fallback = k;
  }
  // per case table at each kappa (worst over the design combinations)
  say("Per case, worst over the design combinations: attitude error [deg] / alpha at max q [deg] / min phase margin "
      "[deg] / min gain-reduction margin [dB]");
  for (const std::string rk : kRockets) {
    std::string head = "| " + rk + " case | ", sep = "|---|";
    for (double k : cands) head += "kappa " + fmt("%g", k) + " | ", sep += "---|";
    say("%s", head.c_str());
    say("%s", sep.c_str());
    for (const CaseDef& c : flight_cases()) {
      std::string line = "| " + c.name + " | ";
      for (double k : cands) {
        double e = 0, a = 0, pm = 1e300, gr = 1e300;
        bool p = true, mg = true;
        for (const DFlight& f : fl) {
          if (f.rocket != rk || f.kappa != k || f.case_name != c.name) continue;
          e = std::max(e, get(f.m, "err_out"));
          a = std::max(a, get(f.m, "alpha_maxq"));
          pm = std::min(pm, get(f.m, "pm_min"));
          gr = std::min(gr, get(f.m, "gr_min"));
          p = p && passed(f.m);
          mg = mg && margins_ok(f.m, f.reference);
        }
        line += fmt("%.3f", e) + " / " + fmt("%.2f", a) + " / " + fmt("%.1f", pm) + " / " + db(gr) +
                (p ? "" : " F") + (mg ? "" : " M") + " | ";
      }
      say("%s", line.c_str());
    }
  }
  say("  (F = a flight fails a criterion of SPEC 9.2, M = margins below the criterion)");
  if (chosen > 0) {
    say("Chosen kappa = %g (smallest candidate meeting items 1-3 of SPEC 9.4)", chosen);
  } else if (fallback > 0) {
    chosen = fallback;
    say("No candidate meets item 3 (stage-1 error <= %.4f deg); chosen kappa = %g, the smallest meeting items 1 and 2 "
        "(SPEC 9.4)",
        rules::kMaxAttitudeErrorDeg / rules::kStage1ErrorMarginFactor, chosen);
  } else {
    say("NO CANDIDATE meets items 1 and 2 of SPEC 9.4: step D fails, kappa not decided");
    ok = false;
  }
  for (const std::string rk : kRockets) {
    say("Rocket %s: constant kappa %g -> %s", rk.c_str(), decided(rk).kappa,
        decided(rk).kappa == chosen ? "same" : "DIFFERENT");
    ok = ok && decided(rk).kappa == chosen;
  }
  // reported variants at the chosen kappa (SPEC 9.4)
  if (chosen > 0) {
    struct Var {
      const char* name;
      std::vector<std::string> s;
    };
    const std::vector<Var> vars = {{"zeta 0.5", {"zeta=0.5"}},     {"zeta 1.0", {"zeta=1.0"}},
                                   {"wn_min 1", {"wn_min=1"}},     {"wn_min 1.5", {"wn_min=1.5"}},
                                   {"wn_min 2.5", {"wn_min=2.5"}}, {"no integral", {"iratio=0"}},
                                   {"integral pole 0.3 wn", {"iratio=0.3"}}};
    Csv vcsv(dir / "d_variants.csv", std::string("variant,") + kDHeader);
    say("Reported variants at kappa %g (all cases x the angle combination [가정: one combination to save run time; "
        "the margins depend on the trajectory, not on the gust]; not judged):",
        chosen);
    say("| rocket | variant | flights pass | margins met | worst err [deg] | stage-1 err | alpha max-q | ref phase / "
        "gain red. / gain inc. | sens. phase / gain red. / gain inc. | gimbal use [deg, deg/s] | trajectory |");
    say("  (statistics over the flights that do not diverge; diverged = state not finite or attitude error >= 30 deg)");
    say("|---|---|---|---|---|---|---|---|---|---|---|");
    for (const Var& v : vars) {
      const auto vf = design_flights({chosen}, v.s, true);
      for (const DFlight& f : vf) d_row(vcsv, f, v.name);
      for (const std::string rk : kRockets) {
        const KappaVerdict kv = judge_kappa(vf, rk, chosen);
        std::string traj = "ok";
        if (kv.diverged > 0)
          traj = "diverges in " + std::to_string(kv.diverged) + " of " + std::to_string(kv.n) + " flights (e.g. " +
                 kv.diverged_where + ")";
        if (kv.t_first_unstable >= 0)
          traj += "; first unstable frozen loop at t " + fmt("%.1f", kv.t_first_unstable) + " s (" +
                  kv.first_unstable_where + ")";
        if (kv.diverged == kv.n) {
          say("| %s | %s | %d of %d | %s | - | - | - | - | - | - | %s |", rk.c_str(), v.name, kv.n_pass, kv.n,
              kv.margins ? "yes" : "no", traj.c_str());
        } else {
          say("| %s | %s | %d of %d | %s | %.3f (%s) | %.3f | %.2f | %.1f / %s / %.1f | %.1f / %s / %.1f | %.3f, %.2f | "
              "%s |",
              rk.c_str(), v.name, kv.n_pass, kv.n, kv.margins ? "yes" : "no", kv.worst_err,
              kv.worst_err_where.c_str(), kv.worst_stage1, kv.worst_alpha, kv.pm_ref.v, db(kv.gr_ref.v).c_str(),
              kv.gi_ref.v, kv.pm_sens.v, db(kv.gr_sens.v).c_str(), kv.gi_sens.v, kv.use_angle, kv.use_rate,
              traj.c_str());
        }
      }
    }
  }
  say("D %s (kappa chosen by SPEC 9.4 and equal to the constant)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ U: gimbal use
bool step_use(const std::filesystem::path& dir) {
  say("== U: gimbal use and decided limits (SPEC 9.5): flights without gimbal or thruster limits at the decided "
      "kappa: all cases x design combinations (the D flights) and every W1/W2 flight; use = largest actual |delta| and "
      "|delta'| of either axis while an engine burns; decided = %g x use, rounded up to %g deg and %g deg/s ==",
      rules::kGimbalMargin, rules::kGimbalAngleStepDeg, rules::kGimbalRateStepDps);
  say("Where each maximum came from (SPEC 9.5 segments) [가정: window lengths]: pitch-over = kick start .. start of "
      "air-relative velocity following + %g s; gust = gust window; after separation = %g s from each upper-stage "
      "ignition and the re-ignition (the gimbal is idle in the coast before); other = outside all three.",
      rules::kKickWindowAfterS, rules::kIgnitionWindowS);
  struct UF {
    std::string rocket, label;
    MetricMap m;
  };
  std::vector<Job> jobs;
  std::vector<UF> fl;
  for (const std::string rk : kRockets) {
    const Decided& d = decided(rk);
    for (const CaseDef& c : flight_cases())
      for (const GustCombo& g : d.combos()) {
        jobs.push_back({rk, design_settings(rk, d.kappa, c, g), ""});
        fl.push_back({rk, "D " + c.name + "@" + combo_label(g), {}});
      }
    for (const GustCombo& g : w1_combos()) {
      jobs.push_back({rk, scan_settings(d.kappa, g), ""});
      fl.push_back({rk, "W1 " + combo_label(g), {}});
    }
    for (const GustCombo& g : w2_combos(d.sites)) {
      jobs.push_back({rk, scan_settings(d.kappa, g), ""});
      fl.push_back({rk, "W2 " + combo_label(g), {}});
    }
  }
  const auto res = run_parallel(jobs);
  for (std::size_t i = 0; i < fl.size(); ++i) fl[i].m = res[i];
  Csv csv(dir / "u_gimbal_use.csv",
          "rocket,flight,gimbal_p_deg,gimbal_y_deg,rate_p_dps,rate_y_dps,t_gimbal_max_s,where_gimbal,t_rate_max_s,"
          "where_rate,seg_gimbal_kick,seg_gimbal_gust,seg_gimbal_ign,seg_gimbal_other,seg_rate_kick,seg_rate_gust,"
          "seg_rate_ign,seg_rate_other");
  for (const UF& f : fl)
    csv.row({get(f.m, "gimbal_p"), get(f.m, "gimbal_y"), get(f.m, "rate_p"), get(f.m, "rate_y"),
             get(f.m, "t_gimbal_max"), get(f.m, "where_gimbal"), get(f.m, "t_gimbal_rate_max"), get(f.m, "where_rate"),
             get(f.m, "seg_gimbal_kick"), get(f.m, "seg_gimbal_gust"), get(f.m, "seg_gimbal_ign"),
             get(f.m, "seg_gimbal_other"), get(f.m, "seg_rate_kick"), get(f.m, "seg_rate_gust"),
             get(f.m, "seg_rate_ign"), get(f.m, "seg_rate_other")},
            f.rocket + ",\"" + f.label + "\"");
  bool ok = true;
  Csv dec(dir / "u_decided.csv",
          "rocket,use_angle_deg,use_rate_dps,decided_angle_deg,decided_rate_dps,constant_angle_deg,constant_rate_dps");
  for (const std::string rk : kRockets) {
    double ua = -1, ur = -1, pa = 0, ya = 0, pr = 0, yr = 0;
    const UF* fa = nullptr;
    const UF* fr = nullptr;
    const char* segs[] = {"kick", "gust", "ign", "other"};
    const char* seg_names[] = {"pitch-over", "gust", "after separation", "other"};
    double sg[4] = {0, 0, 0, 0}, sr[4] = {0, 0, 0, 0};
    std::string sgw[4], srw[4];
    int n = 0, missing = 0;
    for (const UF& f : fl) {
      if (f.rocket != rk) continue;
      ++n;
      if (f.m.empty() || !std::isfinite(get(f.m, "gimbal_p") + get(f.m, "gimbal_y") + get(f.m, "rate_p") +
                                         get(f.m, "rate_y"))) {
        ++missing;  // no result or a non-finite use value: the step fails
        continue;
      }
      const double a = std::max(get(f.m, "gimbal_p"), get(f.m, "gimbal_y"));
      const double r = std::max(get(f.m, "rate_p"), get(f.m, "rate_y"));
      pa = std::max(pa, get(f.m, "gimbal_p"));
      ya = std::max(ya, get(f.m, "gimbal_y"));
      pr = std::max(pr, get(f.m, "rate_p"));
      yr = std::max(yr, get(f.m, "rate_y"));
      if (a > ua) ua = a, fa = &f;
      if (r > ur) ur = r, fr = &f;
      for (int k = 0; k < 4; ++k) {
        const double g = get(f.m, (std::string("seg_gimbal_") + segs[k]).c_str());
        const double q = get(f.m, (std::string("seg_rate_") + segs[k]).c_str());
        if (g > sg[k]) sg[k] = g, sgw[k] = f.label;
        if (q > sr[k]) sr[k] = q, srw[k] = f.label;
      }
    }
    const double da = round_up(rules::kGimbalMargin * ua, rules::kGimbalAngleStepDeg);
    const double dr = round_up(rules::kGimbalMargin * ur, rules::kGimbalRateStepDps);
    say("Rocket %s (%d flights%s): use %.4f deg (pitch %.4f, yaw %.4f) from %s at t %.2f s (%s); rate %.4f deg/s "
        "(pitch %.4f, yaw %.4f) from %s at t %.2f s (%s)",
        rk.c_str(), n, missing ? (", " + std::to_string(missing) + " WITHOUT A FINITE RESULT").c_str() : "", ua, pa, ya,
        fa ? fa->label.c_str() : "-", fa ? get(fa->m, "t_gimbal_max") : 0.0,
        fa ? where_label(static_cast<int>(get(fa->m, "where_gimbal"))).c_str() : "-", ur, pr, yr,
        fr ? fr->label.c_str() : "-", fr ? get(fr->m, "t_gimbal_rate_max") : 0.0,
        fr ? where_label(static_cast<int>(get(fr->m, "where_rate"))).c_str() : "-");
    for (int k = 0; k < 4; ++k)
      say("    window %-15s largest angle %.4f deg (%s), largest rate %.4f deg/s (%s)", seg_names[k], sg[k],
          sgw[k].c_str(), sr[k], srw[k].c_str());
    const Decided& d = decided(rk);
    say("Rocket %s: decided gimbal limits %.1f deg, %.1f deg/s (constants %.4g deg, %.4g deg/s)", rk.c_str(), da, dr,
        d.gimbal_deg, d.gimbal_rate_dps);
    dec.row({ua, ur, da, dr, d.gimbal_deg, d.gimbal_rate_dps}, rk);
    ok = ok && missing == 0 && std::fabs(d.gimbal_deg - da) < 1e-9 && std::fabs(d.gimbal_rate_dps - dr) < 1e-9;
  }
  say("U %s (constants equal the decided limits)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ R: thruster torques
namespace {
struct SearchItem {
  std::string rocket, label;
  std::vector<std::string> settings;  // fixed settings of this item
  std::string key;                    // searched setting
  double pass_end = 0, fail_end = 0;  // bracket: passes at pass_end, fails at fail_end
  bool pass_tested = false, fail_tested = false;
  bool bracket_ok = true;
  std::string note;
  MetricMap pass_m, fail_m;  // metrics at the final bracket ends
};

std::vector<std::string> item_settings(const SearchItem& s, double x) {
  std::vector<std::string> v = s.settings;
  v.push_back(s.key + "=" + fmt("%.9g", x));
  return v;
}

const char* kSearchHeader =
    "rocket,case,key,iteration,value,pass,err_out_deg,t_err_out_s,err_win_deg,t_err_win_s,sat_max_s,t_sat_max_s,"
    "alpha_maxq_deg,gimbal_max_deg,gimbal_rate_max_dps,rcs_sat_s,finite,events_ok,p3_ok,p3_min";

void search_row(Csv& csv, const SearchItem& s, int it, double x, const MetricMap& m) {
  csv.row({static_cast<double>(it), x, get(m, "pass"), get(m, "err_out"), get(m, "t_err_out"), get(m, "err_win"),
           get(m, "t_err_win"), get(m, "sat_max"), get(m, "t_sat_max"), get(m, "alpha_maxq"), get(m, "gimbal_max"),
           get(m, "gimbal_rate_max"), get(m, "rcs_sat"), get(m, "finite"), get(m, "events_ok"), get(m, "p3_ok"),
           get(m, "p3_min")},
          s.rocket + ",\"" + s.label + "\"," + s.key);
}

// Geometric bisection of every item in parallel, then confirmation of any bracket end that
// was never computed (SPEC 9.6: both ends must be computed; an end that contradicts makes the
// item fail loudly). Returns the passing end of each item.
std::vector<double> bisect(std::vector<SearchItem>& items, int iters, Csv& csv) {
  auto update = [](SearchItem& s, double x, const MetricMap& m) {
    if (passed(m)) {
      s.pass_end = x;
      s.pass_tested = true;
      s.pass_m = m;
    } else {
      s.fail_end = x;
      s.fail_tested = true;
      s.fail_m = m;
    }
  };
  for (int it = 0; it < iters; ++it) {
    std::vector<Job> jobs;
    std::vector<double> mids;
    for (const SearchItem& s : items) {
      const double mid = std::sqrt(s.pass_end * s.fail_end);
      mids.push_back(mid);
      jobs.push_back({s.rocket, item_settings(s, mid), ""});
    }
    const auto res = run_parallel(jobs);
    for (std::size_t i = 0; i < items.size(); ++i) {
      update(items[i], mids[i], res[i]);
      search_row(csv, items[i], it, mids[i], res[i]);
    }
    say("  iteration %d/%d done (%zu flights)", it + 1, iters, jobs.size());
  }
  std::vector<Job> jobs;
  std::vector<std::pair<std::size_t, bool>> which;  // item, true = passing end
  for (std::size_t i = 0; i < items.size(); ++i) {
    if (!items[i].pass_tested) {
      jobs.push_back({items[i].rocket, item_settings(items[i], items[i].pass_end), ""});
      which.push_back({i, true});
    }
    if (!items[i].fail_tested) {
      jobs.push_back({items[i].rocket, item_settings(items[i], items[i].fail_end), ""});
      which.push_back({i, false});
    }
  }
  if (!jobs.empty()) {
    const auto res = run_parallel(jobs);
    for (std::size_t k = 0; k < jobs.size(); ++k) {
      SearchItem& s = items[which[k].first];
      const double x = which[k].second ? s.pass_end : s.fail_end;
      const bool pass = passed(res[k]);
      search_row(csv, s, iters, x, res[k]);
      if (which[k].second) {
        s.pass_tested = true;
        s.pass_m = res[k];
        if (!pass) s.bracket_ok = false, s.note += "passing end " + fmt("%.6g", x) + " fails: " + why_fail(res[k]) + ". ";
      } else {
        s.fail_tested = true;
        s.fail_m = res[k];
        if (pass) s.bracket_ok = false, s.note += "failing end " + fmt("%.6g", x) + " passes (limit lies beyond the bracket). ";
      }
    }
    say("  confirmed %zu untested bracket ends", jobs.size());
  }
  std::vector<double> out;
  for (const SearchItem& s : items) out.push_back(s.pass_end);
  return out;
}

void print_items(const std::vector<SearchItem>& items, const std::vector<double>& v, const char* unit) {
  for (std::size_t i = 0; i < items.size(); ++i) {
    const SearchItem& s = items[i];
    say("  %s %-44s %.4g %s | pass at %.4g: %s | fail at %.4g: %s%s%s", s.rocket.c_str(), s.label.c_str(), v[i], unit,
        s.pass_end, brief(s.pass_m).c_str(), s.fail_end, why_fail(s.fail_m).c_str(),
        s.bracket_ok ? "" : " | BRACKET NOT CONFIRMED: ", s.note.c_str());
  }
}

bool brackets_ok(const std::vector<SearchItem>& items) {
  bool ok = true;
  for (const SearchItem& s : items) ok = ok && s.bracket_ok;
  if (!ok) say("  SEARCH FAILED: at least one bracket end contradicts (see BRACKET NOT CONFIRMED above)");
  return ok;
}

std::vector<std::string> rcs_unlimited() {
  return {"rcs_py0=1e9", "rcs_py1=1e9", "rcs_py2=1e9", "rcs_roll0=1e9", "rcs_roll1=1e9", "rcs_roll2=1e9"};
}
}  // namespace

bool step_rcs(const std::filesystem::path& dir) {
  say("== R: thruster torques per stage and axis [가정] (SPEC 9.6): smallest value passing every case x design "
      "combination with the decided gimbal limits, x %g; the other thrusters unlimited during each search ==",
      rules::kThrusterMargin);
  say("Pitch/yaw thrusters act only while no engine burns. Roll is sized with a separate case [가정]: roll rate %g "
      "deg/s at lift-off and after every separation (reference case, reference disturbances, angle combination).",
      rules::kRollSizingRateDps);
  Csv csv(dir / "r_rcs_search.csv", kSearchHeader);
  std::vector<SearchItem> items;
  for (const std::string rk : kRockets) {
    const Decided& d = decided(rk);
    const int n = rocket_by_name(rk).n_stages();
    for (int k = 1; k < n; ++k)
      for (const GustCombo& g : d.combos())
        for (const CaseDef& c : flight_cases()) {
          SearchItem s;
          s.rocket = rk;
          s.label = c.name + "@" + combo_label(g) + "/stage" + std::to_string(k + 1);
          s.settings = disturbance_settings();
          add(s.settings, combo_settings(g));
          add(s.settings, c.settings);
          add(s.settings, rcs_unlimited());
          s.key = "rcs_py" + std::to_string(k);
          s.pass_end = rules::kRcsPitchYawBracket[0];
          s.fail_end = rules::kRcsPitchYawBracket[1];
          items.push_back(s);
        }
    for (int k = 0; k < n; ++k) {
      SearchItem s;
      s.rocket = rk;
      s.label = "roll_sizing@" + combo_label(d.angle_combo) + "/stage" + std::to_string(k + 1);
      s.settings = disturbance_settings();
      add(s.settings, combo_settings(d.angle_combo));
      s.settings.push_back("roll0=" + fmt("%g", rules::kRollSizingRateDps));
      s.settings.push_back("sep_roll=" + fmt("%g", rules::kRollSizingRateDps));
      add(s.settings, rcs_unlimited());
      s.key = "rcs_roll" + std::to_string(k);
      s.pass_end = rules::kRcsRollBracket[0];
      s.fail_end = rules::kRcsRollBracket[1];
      items.push_back(s);
    }
  }
  const auto v = bisect(items, rules::kSearchIterations, csv);
  print_items(items, v, "N m");
  bool ok = brackets_ok(items);
  for (const std::string rk : kRockets) {
    const int n = rocket_by_name(rk).n_stages();
    for (int k = 0; k < n; ++k)
      for (const std::string axis : {"py", "roll"}) {
        if (axis == "py" && k == 0) continue;
        double worst = 0;
        std::string which;
        for (std::size_t i = 0; i < items.size(); ++i) {
          if (items[i].rocket != rk || items[i].key != "rcs_" + axis + std::to_string(k)) continue;
          if (v[i] > worst) worst = v[i], which = items[i].label;
        }
        const double used = axis == "py" ? decided(rk).rcs_py[k] : decided(rk).rcs_roll[k];
        const double dec = rules::kThrusterMargin * worst;
        say("Rocket %s stage %d %s: limiting %s, %.1f N m -> decided %.1f N m (constant used: %.1f N m)", rk.c_str(),
            k + 1, axis == "py" ? "pitch/yaw" : "roll", which.c_str(), worst, dec, used);
        ok = ok && close(used, dec, 0.002);
      }
  }
  say("R %s (brackets confirmed; constants equal margin x the search results within 0.2%%)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ F: final check
bool step_flights(const std::filesystem::path& dir) {
  say("== F1/F2: final check (SPEC 9.7): decided gimbal limits and thruster torques, all cases x 4 gust directions x "
      "(shape, base altitude) of the design combinations, misalignment azimuth = the worst one in W2 for that gust "
      "direction; judged on the flight criteria of SPEC 9.2 ==");
  say("Criteria: finite state and all planned events (separations, ignitions, fairing, restart test); design pole p3 > "
      "0; attitude error <= %g deg, <= %g deg for %g s after each separation / re-ignition; alpha <= %g deg where q >= "
      "%g q_max [가정]; no gimbal saturation (either axis at the stop or rate-limited, gaps < %g s bridged [가정]) "
      "longer than %g s. Thruster saturation is reported, not judged [가정].",
      rules::kMaxAttitudeErrorDeg, rules::kWindowAttitudeErrorDeg, rules::kWindowS, rules::kMaxAlphaDeg,
      rules::kMaxQRegionFraction, rules::kSaturationGapBridgeS, rules::kMaxSaturationS);
  std::vector<Job> jobs;
  std::vector<std::string> labels;
  std::vector<bool> refcase;
  for (const std::string rk : kRockets) {
    const Decided& d = decided(rk);
    for (const GustSite& site : d.sites)
      for (std::size_t gi = 0; gi < rules::kGustDirectionsDeg.size(); ++gi)
        for (const CaseDef& c : flight_cases()) {
          const GustCombo g{site.shape, site.base_km, rules::kGustDirectionsDeg[gi], site.worst_mis[gi]};
          Job j{rk, disturbance_settings(), ""};
          add(j.settings, combo_settings(g));
          add(j.settings, c.settings);
          if (c.reference() && site.shape == d.angle_combo.shape && site.base_km == d.angle_combo.base_km &&
              g.gust_az_deg == d.angle_combo.gust_az_deg) {
            j.settings.push_back("log_dt=0.1");
            j.log_file = (dir / (std::string(rk == "A" ? "f1" : "f2") + "_reference_" + rk + ".csv")).string();
          }
          jobs.push_back(j);
          labels.push_back(rk + "," + c.name + ",\"" + combo_label(g) + "\"");
          refcase.push_back(c.reference());
        }
  }
  const std::size_t n_spec = jobs.size();
  // Added to SPEC 9.7 (review M1): the design combinations exactly as decided (the rate
  // combination keeps its own misalignment azimuth), all cases, and the roll-sizing case with every
  // decided value. Judged like the rest.
  for (const std::string rk : kRockets) {
    const Decided& d = decided(rk);
    for (const GustCombo& g : d.combos()) {
      const GustSite* site = nullptr;
      for (const GustSite& s : d.sites)
        if (s.shape == g.shape && s.base_km == g.base_km) site = &s;
      std::size_t gi = 0;
      while (gi < rules::kGustDirectionsDeg.size() && rules::kGustDirectionsDeg[gi] != g.gust_az_deg) ++gi;
      if (site && gi < rules::kGustDirectionsDeg.size() && site->worst_mis[gi] == g.mis_az_deg) continue;  // flown
      for (const CaseDef& c : flight_cases()) {
        Job j{rk, disturbance_settings(), ""};
        add(j.settings, combo_settings(g));
        add(j.settings, c.settings);
        jobs.push_back(j);
        labels.push_back(rk + "," + c.name + ",\"" + combo_label(g) + " (design combination)\"");
        refcase.push_back(c.reference());
      }
    }
    Job j{rk, disturbance_settings(), ""};
    add(j.settings, combo_settings(d.angle_combo));
    j.settings.push_back("roll0=" + fmt("%g", rules::kRollSizingRateDps));
    j.settings.push_back("sep_roll=" + fmt("%g", rules::kRollSizingRateDps));
    jobs.push_back(j);
    labels.push_back(rk + ",roll_sizing,\"" + combo_label(d.angle_combo) + " (roll 2 deg/s, all decided values)\"");
    refcase.push_back(true);
  }
  say("Flights: %zu by SPEC 9.7 + %zu added (design combinations as decided, roll-sizing case with all decided values)",
      n_spec, jobs.size() - n_spec);
  const auto res = run_parallel(jobs);
  Csv csv(dir / "f_flights.csv",
          "rocket,case,combination,pass,pass_attitude,pass_alpha,pass_saturation,finite,events_ok,p3_ok,p3_min,"
          "err_out_deg,t_err_out_s,err_win_deg,t_err_win_s,err_stage1,gw_err,err_ignition,err_upper,alpha_maxq_deg,"
          "alpha_atm_deg,q_max_pa,t_q_max_s,sat_max_s,t_sat_max_s,sat_total_s,gimbal_max_deg,gimbal_rate_max_dps,"
          "rcs_sat_s,pm_min_deg,gr_min_db,gi_min_db,unstable_updates,margins_ok,coriolis_ratio,added_mass_ratio,"
          "added_inertia_ratio,q_fairing_pa,apogee_km,perigee_km,final_alt_km,cpu_s");
  bool ok = true;
  int fails = 0, margin_fails = 0;
  double sat_sum = 0, sat_max = 0;
  say("| rocket, case, combination | err outside (t) | err in windows (t) | alpha max-q | longest sat (start), total | "
      "gimbal max | rate max | thruster sat | margins | verdict |");
  say("|---|---|---|---|---|---|---|---|---|---|");
  for (std::size_t i = 0; i < jobs.size(); ++i) {
    const auto& m = res[i];
    const bool pass = passed(m);
    const bool mg = margins_ok(m, refcase[i]);
    if (!pass) ok = false, ++fails;
    if (!mg) ++margin_fails;
    sat_sum += get(m, "sat_total");
    sat_max = std::max(sat_max, get(m, "sat_max"));
    say("| %s | %.3f (%.1f) | %.3f (%.1f) | %.2f | %.3f (%.1f), %.3f | %.2f | %.1f | %.2f | %s | %s%s%s |",
        labels[i].c_str(), get(m, "err_out"), get(m, "t_err_out"), get(m, "err_win"), get(m, "t_err_win"),
        get(m, "alpha_maxq"), get(m, "sat_max"), get(m, "t_sat_max"), get(m, "sat_total"), get(m, "gimbal_max"),
        get(m, "gimbal_rate_max"), get(m, "rcs_sat"), mg ? "ok" : "below", pass ? "PASS" : "FAIL", pass ? "" : ": ",
        why_fail(m).c_str());
    csv.row({pass ? 1.0 : 0.0, get(m, "pass_att"), get(m, "pass_alpha"), get(m, "pass_sat"), get(m, "finite"),
             get(m, "events_ok"), get(m, "p3_ok"), get(m, "p3_min"), get(m, "err_out"), get(m, "t_err_out"),
             get(m, "err_win"), get(m, "t_err_win"), get(m, "err_stage1"), get(m, "gw_err"), get(m, "err_ignition"),
             get(m, "err_upper"), get(m, "alpha_maxq"), get(m, "alpha_atm"), get(m, "q_max"), get(m, "t_q_max"),
             get(m, "sat_max"), get(m, "t_sat_max"), get(m, "sat_total"), get(m, "gimbal_max"),
             get(m, "gimbal_rate_max"), get(m, "rcs_sat"), get(m, "pm_min"), get(m, "gr_min"), get(m, "gi_min"),
             get(m, "unstable_updates"), mg ? 1.0 : 0.0, get(m, "coriolis"), get(m, "added_mass"),
             get(m, "added_inertia"), get(m, "q_fairing"), get(m, "apogee") / 1e3, get(m, "perigee") / 1e3,
             get(m, "final_alt") / 1e3, get(m, "cpu")},
            labels[i]);
  }
  say("Saturation: longest episode %.3f s, sum of saturated time over all %zu flights %.3f s (reported; SPEC 9.7: "
      "may be non-zero because of the command step at ignition, 14.2)",
      sat_max, jobs.size(), sat_sum);
  {
    int n_sat = 0;
    say("| flights with gimbal saturation | longest episode [s] (start [s]) | total [s] | gimbal max [deg] | rate max "
        "[deg/s] |");
    say("|---|---|---|---|---|");
    for (std::size_t i = 0; i < jobs.size(); ++i) {
      const auto& m = res[i];
      if (!(get(m, "sat_total") > 0)) continue;
      ++n_sat;
      say("| %s | %.3f (%.3f) | %.3f | %.3f | %.3f |", labels[i].c_str(), get(m, "sat_max"), get(m, "t_sat_max"),
          get(m, "sat_total"), get(m, "gimbal_max"), get(m, "gimbal_rate_max"));
    }
    say("%d of %zu flights touch a gimbal limit", n_sat, jobs.size());
  }
  for (std::size_t i = 0; i < jobs.size(); ++i) {
    if (jobs[i].log_file.empty()) continue;
    const auto& m = res[i];
    say("%s: mass-flow Coriolis force / thrust max %.2e; added air mass / rocket mass max %.2e; added air pitch "
        "inertia / It max %.2e; q at fairing separation %.3f Pa",
        labels[i].c_str(), get(m, "coriolis"), get(m, "added_mass"), get(m, "added_inertia"), get(m, "q_fairing"));
  }
  // aero vs variable-mass ("jet") pitch damping along the reference flights (SPEC 9.8)
  for (const std::string rk : kRockets) {
    const std::string file = (dir / (std::string(rk == "A" ? "f1" : "f2") + "_reference_" + rk + ".csv")).string();
    const auto rows = read_csv_rows(file);
    say("%s pitch damping [N m s/rad]: aero = -dM/dq of the plant model (q terms only), jet = mdot (l_e^2 + R_e^2/4), "
        "Idot = Idot_t (negative), net variable-mass = jet + Idot",
        rk.c_str());
    say("| t [s] | q [kPa] | aero | jet | Idot | net variable-mass | It [kg m2] |");
    say("|---|---|---|---|---|---|---|");
    double t_first = -1, t_back = -1, max_ratio_atm = 0;
    bool had_ratio = false;
    double prev_ratio = 0;
    const std::vector<double> marks = {1, 10, 30, decided(rk).t_max_q, 100, 130, 145};
    std::size_t mi = 0;
    for (const auto& v : rows) {
      if (v.size() < 21) continue;
      const double t = v[0], qp = v[3], ca = v[18], cj = v[19], id = v[20], it = v[16];
      const double ratio = ca > 0 ? (cj + id) / ca : 1e9;
      if (had_ratio && t_first < 0 && prev_ratio >= 1 && ratio < 1) t_first = t;
      if (had_ratio && t >= decided(rk).t_max_q && t_back < 0 && prev_ratio < 1 && ratio >= 1) t_back = t;
      if (qp >= 1000.0 && ca > 0) max_ratio_atm = std::max(max_ratio_atm, ca / (cj + id));
      had_ratio = ca > 0;
      prev_ratio = ratio;
      if (mi < marks.size() && t >= marks[mi] - 1e-6) {
        say("| %.1f | %.2f | %.4g | %.4g | %.4g | %.4g | %.4g |", t, qp / 1e3, ca, cj, id, cj + id, it);
        ++mi;
      }
    }
    say("%s: aero damping exceeds the net variable-mass damping from t = %.1f s to t = %.1f s; largest ratio aero / "
        "net variable-mass where q >= 1 kPa: %.2f",
        rk.c_str(), t_first, t_back, max_ratio_atm);
  }
  say("Margins (reported in F, judged in D): %d of %zu flights below the criterion of their case", margin_fails,
      jobs.size());
  say("F1/F2 %s (%d of %zu flights fail)", verdict(ok), fails, jobs.size());
  say("");
  return ok;
}

// ------------------------------------------------------------------ V: reported variants, path deviation
bool step_variants(const std::filesystem::path& dir) {
  say("== V: variants reported but not judged (SPEC 8), decided values, reference case, both design combinations ==");
  struct Var {
    std::string name;
    std::vector<std::string> s;
  };
  std::vector<Job> jobs;
  std::vector<std::string> labels;
  for (const std::string rk : kRockets) {
    const Decided& d = decided(rk);
    std::vector<Var> vars = {
        {"reference (no variant)", {}},
        {"command sees the gust", {"cmd_gust=1"}},
        {"CNa +35%", {"cna=1.35"}},
        {"cp forward 1 D and CNa +20%", {"cp=-1", "cna=1.2"}},
        {"misalignment 0.25 deg", {"misalign=" + fmt("%g", rules::kMisalignVariantDeg)}},
        {"separation rate 4.4 deg/s", {"sep_py=" + fmt("%g", rules::kSepRateVariantDps)}},
        {"separation rate -2 deg/s (sign)", {"sep_py=" + fmt("%g", -rules::kSepRatePitchYawDps)}},
        {"separation rate pitch +2, yaw -2 deg/s", {"sep_p=" + fmt("%g", rules::kSepRatePitchYawDps),
                                                    "sep_y=" + fmt("%g", -rules::kSepRatePitchYawDps)}},
        {"separation rate pitch -2, yaw +2 deg/s", {"sep_p=" + fmt("%g", -rules::kSepRatePitchYawDps),
                                                    "sep_y=" + fmt("%g", rules::kSepRatePitchYawDps)}},
        {"coast 5 s", {"coast=" + fmt("%g", rules::kCoastVariantS)}},
        {"command acceleration 0.5 deg/s2", {"cmd_accel=" + fmt("%g", rules::kCmdAccelVariantsDps2[0])}},
        {"command acceleration 2 deg/s2", {"cmd_accel=" + fmt("%g", rules::kCmdAccelVariantsDps2[1])}},
        {"actuator fast 0.03 s", {"tau=" + fmt("%g", rules::kActuatorFastTauS)}},
        // effects of choices made in this experiment ([가정] list of RESULTS.md)
        {"gain update 100 Hz", {"schedule_dt=0.01"}},
        {"all variable-mass terms off", {"jet=0", "idot=0"}},
        {"theta_k -10%", {"kick=" + fmt("%.9g", 0.9 * d.kick_deg)}},
        {"theta_k +10%", {"kick=" + fmt("%.9g", 1.1 * d.kick_deg)}},
        {"command follower gain 1/s", {"cmd_gain=1"}},
        {"control period 2 ms", {"control_dt=0.002"}},
        {"integrator kept across coasts", {"keep_integ=1"}}};
    for (const GustCombo& g : d.combos())
      for (const Var& v : vars) {
        Job j{rk, disturbance_settings(), ""};
        add(j.settings, combo_settings(g));
        add(j.settings, v.s);
        jobs.push_back(j);
        labels.push_back(rk + "," + v.name + ",\"" + combo_label(g) + "\"");
      }
    // first-result gust: 1 - cos in time, 20 m/s, 3 s, from the max-q time, four directions
    for (double gaz : rules::kGustDirectionsDeg) {
      Job j{rk, disturbance_settings(), ""};
      j.settings.push_back("misalign_az=" + fmt("%g", d.angle_combo.mis_az_deg));
      j.settings.push_back("gust_model=3");
      j.settings.push_back("gust_t0=" + fmt("%.9g", d.t_max_q));
      j.settings.push_back("gust_peak=" + fmt("%g", rules::kTimeGustPeakMps));
      j.settings.push_back("gust_dur=" + fmt("%g", rules::kTimeGustDurationS));
      j.settings.push_back("gust_az=" + fmt("%g", gaz));
      jobs.push_back(j);
      labels.push_back(rk + ",first-result time gust 20 m/s 3 s,\"g" + fmt("%g", gaz) + "/m" +
                       fmt("%g", d.angle_combo.mis_az_deg) + "\"");
    }
  }
  const auto res = run_parallel(jobs);
  Csv csv(dir / "v_variants.csv",
          "rocket,variant,combination,pass,err_out_deg,t_err_out_s,err_win_deg,err_stage1_deg,alpha_maxq_deg,"
          "sat_max_s,sat_total_s,gimbal_max_deg,gimbal_rate_max_dps,gw_gimbal_deg,gw_rate_dps,rcs_sat_s,pm_min_deg,"
          "gr_min_db,gi_min_db,unstable_updates,margins_sens_ok");
  say("| rocket, variant, combination | err outside (t) | stage-1 err | alpha max-q | sat longest | gimbal max / rate "
      "| gust window gimbal / rate | margins phase / gain red. / gain inc. | verdict |");
  say("|---|---|---|---|---|---|---|---|---|");
  for (std::size_t i = 0; i < jobs.size(); ++i) {
    const auto& m = res[i];
    const bool pass = passed(m);
    say("| %s | %.3f (%.1f) | %.3f | %.2f | %.3f | %.3f / %.2f | %.3f / %.2f | %.1f / %s / %.1f | %s%s%s |",
        labels[i].c_str(), get(m, "err_out"), get(m, "t_err_out"), get(m, "err_stage1"), get(m, "alpha_maxq"),
        get(m, "sat_max"), get(m, "gimbal_max"), get(m, "gimbal_rate_max"), get(m, "gw_gimbal"), get(m, "gw_rate"),
        get(m, "pm_min"), db(get(m, "gr_min")).c_str(), get(m, "gi_min"), pass ? "PASS" : "FAIL", pass ? "" : ": ",
        why_fail(m).c_str());
    csv.row({pass ? 1.0 : 0.0, get(m, "err_out"), get(m, "t_err_out"), get(m, "err_win"), get(m, "err_stage1"),
             get(m, "alpha_maxq"), get(m, "sat_max"), get(m, "sat_total"), get(m, "gimbal_max"),
             get(m, "gimbal_rate_max"), get(m, "gw_gimbal"), get(m, "gw_rate"), get(m, "rcs_sat"), get(m, "pm_min"),
             get(m, "gr_min"), get(m, "gi_min"), get(m, "unstable_updates"), margins_ok(m, false) ? 1.0 : 0.0},
            labels[i]);
  }
  // SPEC 9.8: path deviation at stage-1 separation, design-combination flights vs the flight without
  // disturbances (decided kappa, gimbal and thrusters unlimited, as in D); also gust only.
  say("Path deviation at stage-1 separation (SPEC 9.8): design-combination flights (reference case, unlimited, as in "
      "D) and gust-only flights (no misalignment, no separation rate) minus the flight without disturbances");
  std::vector<Job> pj;
  std::vector<std::string> pl;
  for (const std::string rk : kRockets) {
    const Decided& d = decided(rk);
    pj.push_back({rk, nominal_settings(rk), ""});
    pl.push_back(rk + " nominal");
    for (const GustCombo& g : d.combos()) {
      pj.push_back({rk, design_settings(rk, d.kappa, flight_cases()[0], g), ""});
      pl.push_back(rk + " " + combo_label(g) + " (all disturbances)");
      std::vector<std::string> s = nominal_settings(rk);
      add(s, combo_settings(g));
      pj.push_back({rk, s, ""});
      pl.push_back(rk + " " + combo_label(g) + " (gust only)");
    }
  }
  const auto pr = run_parallel(pj);
  Csv pcsv(dir / "v_path_deviation.csv", "flight,dr_m,dv_mps,dr_horizontal_m,t_sep1_s");
  say("| flight | position difference [m] | velocity difference [m/s] | t_sep1 [s] |");
  say("|---|---|---|---|");
  std::size_t nom = 0;
  for (std::size_t i = 0; i < pj.size(); ++i) {
    if (pl[i].find("nominal") != std::string::npos) {
      nom = i;
      continue;
    }
    const auto& a = pr[i];
    const auto& b = pr[nom];
    const Vec3 dr{get(a, "rs1x") - get(b, "rs1x"), get(a, "rs1y") - get(b, "rs1y"), get(a, "rs1z") - get(b, "rs1z")};
    const Vec3 dv{get(a, "vs1x") - get(b, "vs1x"), get(a, "vs1y") - get(b, "vs1y"), get(a, "vs1z") - get(b, "vs1z")};
    const Vec3 rn{get(b, "rs1x"), get(b, "rs1y"), get(b, "rs1z")};
    const Vec3 up = rn / norm(rn);
    const Vec3 drh = dr - dot(dr, up) * up;
    say("| %s | %.1f (horizontal %.1f) | %.3f | %.2f |", pl[i].c_str(), norm(dr), norm(drh), norm(dv), get(a, "t_sep1"));
    pcsv.row({norm(dr), norm(dv), norm(drh), get(a, "t_sep1")}, "\"" + pl[i] + "\"");
  }
  say("V reported (not judged)");
  say("");
  return true;
}

// ------------------------------------------------------------------ C1
namespace {
// Roots of a monic quartic by Durand-Kerner.
std::vector<std::complex<double>> quartic_roots(const double c[5]) {
  using C = std::complex<double>;
  const double a3 = c[1] / c[0], a2 = c[2] / c[0], a1 = c[3] / c[0], a0 = c[4] / c[0];
  auto p = [&](C z) { return (((z + a3) * z + a2) * z + a1) * z + a0; };
  std::vector<C> z = {C(0.4, 0.9), C(0.4, 0.9) * C(0.4, 0.9), std::pow(C(0.4, 0.9), 3), std::pow(C(0.4, 0.9), 4)};
  const double scale = 1.0 + std::max({std::fabs(a3), std::fabs(a2), std::fabs(a1), std::fabs(a0)});
  for (auto& x : z) x *= scale;
  for (int it = 0; it < 2000; ++it) {
    double change = 0;
    for (int i = 0; i < 4; ++i) {
      C den = 1.0;
      for (int j = 0; j < 4; ++j)
        if (j != i) den *= (z[i] - z[j]);
      const C d = p(z[i]) / den;
      z[i] -= d;
      change = std::max(change, std::abs(d));
    }
    if (change < 1e-14 * scale) break;
  }
  return z;
}

struct Pair {
  double wn = 0, zeta = 0;
};
Pair dominant_pair(const std::vector<std::complex<double>>& r) {
  Pair p;
  double best = 1e300;
  for (const auto& z : r)
    if (std::fabs(z.imag()) > 1e-9 && std::abs(z) < best) {
      best = std::abs(z);
      p.wn = std::abs(z);
      p.zeta = -z.real() / std::abs(z);
    }
  return p;
}

// Closed loop of the pitch-plane model: theta'' = at theta + aq theta' + b delta,
// tau delta' = delta_c - delta, delta_c = -kp theta - kd theta' + u, u' = -ki theta.
void char_poly(double at, double aq, double b, const PitchGains& g, double tau, double c[5]) {
  c[0] = tau;
  c[1] = 1 - tau * aq;
  c[2] = -aq - tau * at + b * g.kd;
  c[3] = -at + b * g.kp;
  c[4] = b * g.ki;
}

std::vector<double> linear_response(double at, double aq, double b, const PitchGains& g, double tau, double w0,
                                    double dt, int n) {
  double x[4] = {0, w0, 0, 0};  // theta, theta', delta, u
  std::vector<double> out;
  auto f = [&](const double* s, double* d) {
    const double dc = -g.kp * s[0] - g.kd * s[1] + s[3];
    d[0] = s[1];
    d[1] = at * s[0] + aq * s[1] + b * s[2];
    d[2] = (dc - s[2]) / tau;
    d[3] = -g.ki * s[0];
  };
  for (int i = 0; i < n; ++i) {
    out.push_back(x[0]);
    const int sub = 10;
    const double h = dt / sub;
    for (int k = 0; k < sub; ++k) {
      double k1[4], k2[4], k3[4], k4[4], t[4];
      f(x, k1);
      for (int j = 0; j < 4; ++j) t[j] = x[j] + h / 2 * k1[j];
      f(t, k2);
      for (int j = 0; j < 4; ++j) t[j] = x[j] + h / 2 * k2[j];
      f(t, k3);
      for (int j = 0; j < 4; ++j) t[j] = x[j] + h * k3[j];
      f(t, k4);
      for (int j = 0; j < 4; ++j) x[j] += h / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
    }
  }
  return out;
}
}  // namespace

bool test_c1(const std::filesystem::path& dir) {
  say("== C1: closed-loop poles (design vs numerical linearisation of the 6DOF plant) and response ==");
  say("At points of the nominal flight (no disturbances, decided values) the plant derivative is differentiated "
      "numerically in pitch: d(q')/d(theta) (attitude rotated, velocity fixed), d(q')/dq, d(q')/d(delta). With the "
      "scheduled gains this gives the actual 4th-order loop (theta, q, delta, u_i); its complex pair is compared with "
      "the design (wn, zeta). Then a copy of the flight gets +0.1 deg/s pitch rate and the difference of the pitch "
      "error from the unperturbed copy is compared with the linear responses over 6 s, with the command held in both "
      "copies (attitude loop alone) and running. Criteria set before the run: wn within 5 %, zeta within 0.05 "
      "(poles); the response differences are reported. Margins of the linearised loop (SPEC 9.3 form) are reported.");
  Csv csv(dir / "c1_poles.csv",
          "rocket,t_s,q_pa,wn_design,zeta_design,p3_design,pi_design,wn_lin,zeta_lin,a_theta_design,a_theta_lin,"
          "a_q_design,a_q_lin,b_design,b_lin,resp_err_vs_design,resp_err_vs_lin,resp_err_cmd_running,peak_deg,"
          "phase_margin_deg,gain_reduction_db,gain_increase_db,step_m_phase_deg,step_m_gain_reduction_db,"
          "step_m_gain_increase_db");
  Csv rsp(dir / "c1_response.csv",
          "rocket,t_point_s,tau_s,sim_command_held_deg,sim_command_running_deg,design_model_deg,linearised_model_deg");
  bool ok = true;
  const double w0 = 0.1 * kDeg;
  for (const std::string rk : kRockets) {
    FlightConfig c = job_config({rk, nominal_settings(rk), ""});
    c.log_dt = -1;
    Flight f(c, shared_world());
    const std::vector<double> points = rk == "A" ? std::vector<double>{20.0, decided(rk).t_max_q, 100.0, 250.0}
                                                 : std::vector<double>{20.0, decided(rk).t_max_q, 100.0, 250.0, 450.0};
    for (double tp : points) {
      while (f.state().t < tp - 1e-9) f.step_frame();
      f.force_schedule_update();
      f.step_frame();  // schedule at this point
      const PlantCoefficients pc = f.plant_coefficients();
      const PitchGains g = f.gains();
      const double tau_d = c.ctl.design_tau, tau = c.gimbal.tau;
      const double h = 1e-5;
      auto wdot_y = [&](const State& s) { return f.derivative(s).w.y; };
      State s0 = f.state();
      Flight::Diag dg;
      (void)f.derivative(s0, &dg);
      const double qinf = dg.q_inf;
      State sp = s0, sm = s0;
      sp.q = normalized(s0.q * from_axis_angle({0, 1, 0}, h));
      sm.q = normalized(s0.q * from_axis_angle({0, 1, 0}, -h));
      const double at = (wdot_y(sp) - wdot_y(sm)) / (2 * h);
      sp = sm = s0;
      sp.w.y += h;
      sm.w.y -= h;
      const double aq = (wdot_y(sp) - wdot_y(sm)) / (2 * h);
      sp = sm = s0;
      sp.gp += h;
      sm.gp -= h;
      const double b = (wdot_y(sp) - wdot_y(sm)) / (2 * h);
      const double atd = pc.m_alpha / pc.it, aqd = -pc.c_damp / pc.it, bd = pc.m_delta / pc.it;
      double cd[5], cl[5];
      char_poly(atd, aqd, bd, g, tau_d, cd);
      char_poly(at, aq, b, g, tau, cl);
      const Pair pd = dominant_pair(quartic_roots(cd)), pl = dominant_pair(quartic_roots(cl));
      const int n = 600;
      const double dt = 0.01;
      auto response = [&](bool hold) {
        Flight f0 = f, f1 = f;
        f0.freeze_command(hold);
        f1.freeze_command(hold);
        f1.mutable_state().w.y += w0;
        std::vector<double> out;
        for (int i = 0; i < n; ++i) {
          out.push_back(-(f1.attitude_error_vector().y - f0.attitude_error_vector().y));  // theta = -e
          for (int k = 0; k < 10; ++k) {
            f0.step_frame();
            f1.step_frame();
          }
        }
        return out;
      };
      const std::vector<double> sim = response(true), simc = response(false);
      const auto rd = linear_response(atd, aqd, bd, g, tau_d, w0, dt, n);
      const auto rl = linear_response(at, aq, b, g, tau, w0, dt, n);
      double peak = 0, ed = 0, el = 0, ec = 0;
      for (int i = 0; i < n; ++i) {
        peak = max_keep_nan(peak, std::fabs(sim[i]));
        ed = max_keep_nan(ed, std::fabs(sim[i] - rd[i]));
        el = max_keep_nan(el, std::fabs(sim[i] - rl[i]));
        ec = max_keep_nan(ec, std::fabs(simc[i] - rd[i]));
        if (i % 5 == 0) rsp.row({tp, i * dt, sim[i] / kDeg, simc[i] / kDeg, rd[i] / kDeg, rl[i] / kDeg}, rk);
      }
      const bool pass = std::fabs(pl.wn / pd.wn - 1) <= 0.05 && std::fabs(pl.zeta - pd.zeta) <= 0.05;
      // margins of the linearised loop in the SPEC 9.3 form (It = 1 scaling)
      PlantCoefficients lin{1.0, b, at, -aq};
      const LoopMargins ml = pitch_loop_margins(lin, tau, g, 0.5 * c.control_dt);
      const LoopMargins& mm = f.margins();
      ok = ok && pass;
      say("  %s t %6.1f s (q %6.0f Pa): design wn %.3f zeta %.3f (p3 %.2f, p_i %.3f) | linearised wn %.3f zeta %.3f | "
          "a_theta %.4f/%.4f, a_q %.4f/%.4f, b %.4f/%.4f (design/linearised) | response peak %.4f deg, max diff vs "
          "design model %.1f %%, vs linearised %.1f %% (command running: %.1f %%) | %s",
          rk.c_str(), tp, qinf, g.wn, g.zeta, g.p3, g.pi, pl.wn, pl.zeta, atd, at, aqd, aq, bd, b, peak / kDeg,
          100 * ed / peak, 100 * el / peak, 100 * ec / peak, verdict(pass));
      say("    margins of the linearised loop: phase %.1f deg, gain reduction %s dB, gain increase %.1f dB%s; step M "
          "at this update: phase %.1f deg, gain reduction %s dB, gain increase %.1f dB",
          ml.phase_deg, db(ml.gain_reduction_db).c_str(), ml.gain_increase_db, ml.stable ? "" : " (UNSTABLE)",
          mm.phase_deg, db(mm.gain_reduction_db).c_str(), mm.gain_increase_db);
      csv.row({tp, qinf, g.wn, g.zeta, g.p3, g.pi, pl.wn, pl.zeta, atd, at, aqd, aq, bd, b, ed / peak, el / peak,
               ec / peak, peak / kDeg, ml.phase_deg, ml.gain_reduction_db, ml.gain_increase_db, mm.phase_deg,
               mm.gain_reduction_db, mm.gain_increase_db},
              rk);
      if (!(std::fabs(pd.wn / g.wn - 1) <= 1e-6) || !(std::fabs(pd.zeta - g.zeta) <= 1e-6)) {  // NaN fails
        say("    design polynomial pair %.6f/%.6f differs from the design (algebra error)", pd.wn, pd.zeta);
        ok = false;
      }
    }
  }
  say("C1 %s", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ N1
bool test_n1(const std::filesystem::path& dir) {
  say("== N1: integration step 1 ms vs 0.5 ms (control period 1 ms in both; reference case, angle combination, "
      "decided values) ==");
  bool ok = true;
  std::vector<Job> jobs;
  for (const std::string rk : kRockets)
    for (const char* dt : {"0.001", "0.0005"}) {
      Job j{rk, disturbance_settings(), ""};
      add(j.settings, combo_settings(decided(rk).angle_combo));
      j.settings.push_back(std::string("dt=") + dt);
      j.settings.push_back("log_dt=0.01");
      j.log_file = (dir / ("n1_" + rk + "_dt" + dt + ".csv")).string();
      jobs.push_back(j);
    }
  const auto res = run_parallel(jobs);
  Csv csv(dir / "n1_step.csv",
          "rocket,max_diff_err_deg,max_diff_alpha_deg,max_diff_gimbal_deg,final_pos_diff_m,final_vel_diff_mps,"
          "max_err_1ms,max_err_05ms,alpha_1ms,alpha_05ms,sat_1ms,sat_05ms,cpu_1ms,cpu_05ms");
  for (int r = 0; r < 2; ++r) {
    const std::string rk = r == 0 ? "A" : "B";
    const auto& a = res[2 * r];
    const auto& b = res[2 * r + 1];
    const auto la = read_csv_rows(jobs[2 * r].log_file), lb = read_csv_rows(jobs[2 * r + 1].log_file);
    double de = 0, da = 0, dg = 0;
    const std::size_t n = std::min(la.size(), lb.size());
    std::size_t compared = 0;
    for (std::size_t i = 0; i < n; ++i) {
      if (std::fabs(la[i][0] - lb[i][0]) > 1e-6) continue;  // same sample times only
      ++compared;
      de = max_keep_nan(de, std::fabs(la[i][6] - lb[i][6]));
      da = max_keep_nan(da, std::fabs(la[i][5] - lb[i][5]));
      dg = max_keep_nan({dg, std::fabs(la[i][10] - lb[i][10]), std::fabs(la[i][11] - lb[i][11])});
    }
    const double dr = std::sqrt(std::pow(get(a, "rx") - get(b, "rx"), 2) + std::pow(get(a, "ry") - get(b, "ry"), 2) +
                                std::pow(get(a, "rz") - get(b, "rz"), 2));
    const double dv = std::sqrt(std::pow(get(a, "vx") - get(b, "vx"), 2) + std::pow(get(a, "vy") - get(b, "vy"), 2) +
                                std::pow(get(a, "vz") - get(b, "vz"), 2));
    const bool same = get(a, "pass") == get(b, "pass") && get(a, "pass_att") == get(b, "pass_att") &&
                      get(a, "pass_alpha") == get(b, "pass_alpha") && get(a, "pass_sat") == get(b, "pass_sat");
    // every row of the shorter log must have a partner at the same time (and there must be many)
    const bool pass = de <= rules::kN1MaxErrorDiffDeg && same && compared == n && compared > 1000;
    ok = ok && pass;
    say("Rocket %s: max |difference| attitude error %.2e deg, alpha %.2e deg, gimbal %.2e deg (%zu of %zu samples at "
        "10 ms compared at equal times); end of flight position %.3e m, velocity %.3e m/s; max error %.4f / %.4f deg, alpha %.3f / %.3f deg, "
        "longest saturation %.3f / %.3f s, verdicts %s / %s (attitude %g/%g, alpha %g/%g, saturation %g/%g); CPU "
        "%.1f / %.1f s -> %s",
        rk.c_str(), de, da, dg, compared, n, dr, dv, get(a, "err_out"), get(b, "err_out"), get(a, "alpha_maxq"),
        get(b, "alpha_maxq"), get(a, "sat_max"), get(b, "sat_max"), passed(a) ? "PASS" : "FAIL",
        passed(b) ? "PASS" : "FAIL", get(a, "pass_att"), get(b, "pass_att"), get(a, "pass_alpha"),
        get(b, "pass_alpha"), get(a, "pass_sat"), get(b, "pass_sat"), get(a, "cpu"), get(b, "cpu"), verdict(pass));
    csv.row({de, da, dg, dr, dv, get(a, "err_out"), get(b, "err_out"), get(a, "alpha_maxq"), get(b, "alpha_maxq"),
             get(a, "sat_max"), get(b, "sat_max"), get(a, "cpu"), get(b, "cpu")},
            rk);
    std::filesystem::remove(jobs[2 * r].log_file);
    std::filesystem::remove(jobs[2 * r + 1].log_file);
  }
  say("N1 %s (criterion: same-time attitude error difference <= %g deg and identical verdicts: overall, attitude, "
      "alpha, saturation)",
      verdict(ok), rules::kN1MaxErrorDiffDeg);
  say("");
  return ok;
}

// ------------------------------------------------------------------ S1: gains from the reference model
bool test_s1(const std::filesystem::path& dir) {
  say("== S1: sensitivity split (SPEC 8, 9.3): the case changes only the real vehicle; the controller designs its gains "
      "from the reference model ==");
  say("Method: the reference flight of each rocket (reference disturbances, angle combination) is flown to a point; "
      "its state is copied into a fresh flight of every case, and one control frame is computed. The scheduled plant "
      "coefficients and gains (what the controller uses) must be bit-identical to the reference flight's; the "
      "case-side coefficients used by the margins must differ where the case changes the vehicle at that state. Points: "
      "max q, and 20 s before stage-1 burnout. Two more checks that can fail: (1) the margins the flight computed equal "
      "a recomputation with the case's actual actuator tau and differ from one with the design tau whenever the two "
      "differ; (2) the controller's aero model is the reference object (same cached model as the reference flight, "
      "loads bit-identical at four off-nominal flows, alpha 15-50 deg), and the plant's model differs from it at one "
      "of those flows for every aerodynamic case (Cdn, cp, CNa).");
  Csv csv(dir / "s1_gain_source.csv",
          "rocket,case,t_s,ctl_m_alpha,ctl_c,ctl_kp,ctl_kd,ctl_ki,ctl_p3,case_m_alpha,case_c,case_tau,ref_m_alpha,ref_c,"
          "gains_identical,case_differs,phase_margin_deg,gain_reduction_db,phase_margin_design_tau_deg,tau_check,"
          "controller_model_is_reference,plant_model_differs");
  bool ok = true;
  int lead_side = 0;  // phase-margin crossovers with arg L > 0 (lead side nearer, [가정 E10])
  for (const std::string rk : kRockets) {
    std::vector<std::string> base = disturbance_settings();
    add(base, combo_settings(decided(rk).angle_combo));
    FlightConfig rc = job_config({rk, base, ""});
    rc.log_dt = -1;
    Flight ref(rc, shared_world());
    const double t_sep = rk == "A" ? 155.12 : 147.10;
    for (double tp : {decided(rk).t_max_q, t_sep - 20.0}) {
      while (ref.state().t < tp - 1e-9) ref.step_frame();
      Flight r1 = ref;
      r1.force_schedule_update();
      r1.step_frame();
      const PlantCoefficients pr = r1.plant_coefficients();
      const PitchGains gr = r1.gains();
      for (const CaseDef& c : flight_cases()) {
        std::vector<std::string> st = base;
        add(st, c.settings);
        FlightConfig cc = job_config({rk, st, ""});
        cc.log_dt = -1;
        Flight f(cc, shared_world());
        f.mutable_state() = ref.state();
        f.force_schedule_update();
        f.step_frame();
        const PlantCoefficients p = f.plant_coefficients(), q = f.case_plant();
        const PitchGains g = f.gains();
        const bool same = p.m_alpha == pr.m_alpha && p.c_damp == pr.c_damp && p.it == pr.it &&
                          p.m_delta == pr.m_delta && g.kp == gr.kp && g.kd == gr.kd && g.ki == gr.ki && g.p3 == gr.p3;
        const bool differs = q.m_alpha != pr.m_alpha || q.c_damp != pr.c_damp || cc.gimbal.tau != rc.gimbal.tau;
        // expected: the reference case's plant equals the controller's; aero-coefficient cases at alpha ~ 0 change
        // M_alpha (potential term) or the damping; the crossflow (Cdn) cases act only through sin^2(alpha) terms
        // and may leave both unchanged at this state
        const bool cdn_case = c.name.rfind("cdn_", 0) == 0;
        const bool expect_diff = !c.reference() && !cdn_case;
        const bool pass = same && (c.reference() ? !differs : (expect_diff ? differs : true));
        const LoopMargins& lm = f.margins();
        // (1) margins use the case's actual actuator
        const LoopMargins m_act = pitch_loop_margins(q, cc.gimbal.tau, g, 0.5 * cc.control_dt);
        const LoopMargins m_des = pitch_loop_margins(q, cc.ctl.design_tau, g, 0.5 * cc.control_dt);
        const bool tau_ok = m_act.phase_deg == lm.phase_deg && m_act.gain_reduction_db == lm.gain_reduction_db &&
                            m_act.gain_increase_db == lm.gain_increase_db &&
                            (cc.gimbal.tau == cc.ctl.design_tau ? m_des.phase_deg == lm.phase_deg
                                                                : m_des.phase_deg != lm.phase_deg);
        // (2) the controller's aero model is the reference one; the plant's carries the case
        bool ctl_same = f.controller_aero() == r1.controller_aero() && f.controller_aero() != nullptr;
        bool plant_differs = false;
        {
          Flight::Diag dg;
          (void)f.derivative(f.state(), &dg);
          struct Fl { double mach, alpha_deg, rho, temp; };
          for (const Fl& fl : {Fl{1.0, 30, 0.4, 230}, Fl{0.8, 35, 1.2, 288}, Fl{2.0, 15, 0.1, 220},
                               Fl{0.6, 50, 1.0, 280}}) {
            FlowState fs;
            fs.sound_speed = std::sqrt(1.4 * 287.05 * fl.temp);
            const double V = fl.mach * fs.sound_speed, al = fl.alpha_deg * kDeg;
            fs.v_rel = {V * std::cos(al), 0, V * std::sin(al)};
            fs.density = fl.rho;
            fs.temperature = fl.temp;
            fs.s_cg = dg.mp.s_cg;
            fs.engine_on = true;
            AeroTerms tt;
            tt.added_mass = false;
            const AeroLoads lc = f.controller_aero()->loads(fs, {}, tt);
            const AeroLoads lr = r1.controller_aero()->loads(fs, {}, tt);
            const AeroLoads lp = f.plant_aero()->loads(fs, cc.aero_var, tt);
            if (!(lc.moment.y == lr.moment.y && lc.force.z == lr.force.z)) ctl_same = false;
            if (lp.moment.y != lc.moment.y || lp.force.z != lc.force.z) plant_differs = true;
          }
        }
        const bool aero_case = cdn_case || c.name.rfind("cp_", 0) == 0 || c.name.rfind("cna_", 0) == 0;
        const bool model_ok = ctl_same && (aero_case ? plant_differs : !plant_differs);
        const bool pass_all = pass && tau_ok && model_ok;
        ok = ok && pass_all;
        const double arg = pitch_loop_phase_deg(q, cc.gimbal.tau, g, 0.5 * cc.control_dt, lm.w_phase);
        if (arg > 0) ++lead_side;
        say("  %s t %.2f %-18s controller M_alpha %.6g c %.6g kp %.6g kd %.6g (%s) | case M_alpha %.6g c %.6g tau %.3f "
            "(%s) | margins %.1f deg (arg L %.1f deg at %.2f rad/s), %s dB; with the design tau %.1f deg (%s) | "
            "controller aero model %s, plant model %s -> %s",
            rk.c_str(), tp, c.name.c_str(), p.m_alpha, p.c_damp, g.kp, g.kd, same ? "= reference" : "DIFFERS",
            q.m_alpha, q.c_damp, cc.gimbal.tau, differs ? "differs" : "same as reference", lm.phase_deg, arg,
            lm.w_phase, db(lm.gain_reduction_db).c_str(), m_des.phase_deg, tau_ok ? "tau check ok" : "TAU CHECK FAILED",
            ctl_same ? "= reference" : "NOT THE REFERENCE", plant_differs ? "differs at an off-nominal flow" : "same",
            verdict(pass_all));
        csv.row({tp, p.m_alpha, p.c_damp, g.kp, g.kd, g.ki, g.p3, q.m_alpha, q.c_damp, cc.gimbal.tau, pr.m_alpha,
                 pr.c_damp, same ? 1.0 : 0.0, differs ? 1.0 : 0.0, lm.phase_deg, lm.gain_reduction_db, m_des.phase_deg,
                 tau_ok ? 1.0 : 0.0, ctl_same ? 1.0 : 0.0, plant_differs ? 1.0 : 0.0},
                rk + "," + c.name);
      }
    }
  }
  say("  phase-margin crossovers with arg L > 0 (where the either-sign rule could differ from the usual lag margin): %d "
      "of %d",
      lead_side, 4 * static_cast<int>(flight_cases().size()));
  say("S1 %s (controller coefficients and gains bit-identical to the reference in every case; the case side differs "
      "wherever the case changes the vehicle at that state; margins use the actual actuator; the controller's aero "
      "model is the reference one, the plant's differs for every aerodynamic case)",
      verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ BX: bracket-check self-test
bool test_bracket_check(const std::filesystem::path& dir) {
  say("== BX: bisection bracket confirmation (one iteration; a correct and a deliberately wrong bracket) ==");
  Csv csv(dir / "bx_bracket_check.csv", kSearchHeader);
  std::vector<std::string> base = disturbance_settings();
  add(base, combo_settings(decided("A").angle_combo));
  add(base, {"gimbal_rate=1e9"});
  add(base, rcs_unlimited());
  SearchItem good, bad;
  good.rocket = bad.rocket = "A";
  good.settings = bad.settings = base;
  good.key = bad.key = "gimbal_deg";
  good.label = "correct bracket [15 pass, 0.1 fail]";
  good.pass_end = 15.0;
  good.fail_end = 0.1;
  bad.label = "wrong bracket [0.3 'pass', 0.1 fail]";
  bad.pass_end = 0.3;
  bad.fail_end = 0.1;
  std::vector<SearchItem> items = {good, bad};
  const auto v = bisect(items, 1, csv);
  print_items(items, v, "deg");
  const bool ok = items[0].bracket_ok && !items[1].bracket_ok;
  say("BX %s (the correct bracket is confirmed, the wrong one is reported as not confirmed)", verdict(ok));
  say("");
  return ok;
}

}  // namespace fts::d3
