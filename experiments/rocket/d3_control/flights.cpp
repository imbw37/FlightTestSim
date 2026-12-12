#include "flights.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <fstream>
#include <numbers>
#include <sstream>

#include "report.hpp"

namespace fts::d3 {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;

double get(const MetricMap& m, const char* k) {
  auto it = m.find(k);
  return it == m.end() ? std::nan("") : it->second;
}

std::string fmt(const char* f, double x) {
  char b[64];
  std::snprintf(b, sizeof b, f, x);
  return b;
}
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
          {"aero_damping_x2", {"rot=2"}}};
}

// ------------------------------------------------------------------ K: pitch-over angle
bool step_kick(const std::filesystem::path& dir) {
  say("== K: pitch-over angle theta_k (SPEC 6, 9) ==");
  say("Rule: the pure gravity turn of SPEC 6 (no disturbances, every stage burned to depletion, no "
      "restart test) ends at the target altitude (A 500 km, B 400 km). Parallel section search on "
      "theta_k (final altitude falls as theta_k grows), then linear interpolation.");
  Csv csv(dir / "k_kick_search.csv", "rocket,kick_deg,final_alt_km,final_speed_mps,apogee_km,perigee_km");
  bool ok = true;
  for (const std::string rk : {"A", "B"}) {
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
        jobs.push_back({rk, {"kick=" + fmt("%.9g", k), "restart=0"}, ""});
      }
      const auto res = run_parallel(jobs);
      for (std::size_t j = 0; j < jobs.size(); ++j) {
        pts.push_back({ks[j], get(res[j], "final_alt")});
        csv.row({ks[j], get(res[j], "final_alt") / 1e3, get(res[j], "final_speed"), get(res[j], "apogee") / 1e3,
                 get(res[j], "perigee") / 1e3},
                rk);
      }
      std::sort(pts.begin(), pts.end());
      // bracket: last point above the target and the next one below
      for (std::size_t j = 0; j + 1 < pts.size(); ++j) {
        if (pts[j].second >= target && pts[j + 1].second < target) {
          lo = pts[j].first;
          hi = pts[j + 1].first;
        }
      }
    }
    double flo = 0, fhi = 0;
    for (const auto& p : pts) {
      if (p.first == lo) flo = p.second;
      if (p.first == hi) fhi = p.second;
    }
    const double k = lo + (hi - lo) * (flo - target) / (flo - fhi);
    const auto chk = run_parallel({{rk, {"kick=" + fmt("%.9g", k), "restart=0"}, ""}})[0];
    csv.row({k, get(chk, "final_alt") / 1e3, get(chk, "final_speed"), get(chk, "apogee") / 1e3,
             get(chk, "perigee") / 1e3},
            rk + std::string("_result"));
    const double used = decided(rk).kick_deg;
    const auto chu = run_parallel({{rk, {"restart=0"}, ""}})[0];  // the constant in base_config
    csv.row({used, get(chu, "final_alt") / 1e3, get(chu, "final_speed"), get(chu, "apogee") / 1e3,
             get(chu, "perigee") / 1e3},
            rk + std::string("_constant"));
    say("Rocket %s: theta_k = %.4f deg (bracket %.4f-%.4f deg); check run: final altitude %.2f km, speed "
        "%.0f m/s, apogee %.0f km, perigee %.0f km. Constant used by base_config: %.4f deg -> final altitude "
        "%.2f km, speed %.0f m/s, apogee %.0f km, perigee %.0f km.",
        rk.c_str(), k, lo, hi, get(chk, "final_alt") / 1e3, get(chk, "final_speed"), get(chk, "apogee") / 1e3,
        get(chk, "perigee") / 1e3, used, get(chu, "final_alt") / 1e3, get(chu, "final_speed"),
        get(chu, "apogee") / 1e3, get(chu, "perigee") / 1e3);
    ok = ok && std::fabs(used - k) < 0.01;
  }
  say("K %s (decided constant within 0.01 deg of the search result)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ Q: nominal flights
bool step_nominal(const std::filesystem::path& dir) {
  say("== Q: nominal flights without disturbances (max-q time = gust start) ==");
  bool ok = true;
  for (const std::string rk : {"A", "B"}) {
    Job j{rk, {}, (dir / ("q_nominal_" + rk + ".csv")).string()};
    const auto m = run_parallel({j})[0];
    const double used = decided(rk).gust_start;
    say("Rocket %s: q_max %.2f kPa at t %.2f s (gust start used: %.2f s); max attitude error %.3f deg "
        "(t %.1f s), alpha at max q %.3f deg, gimbal max %.3f deg; stage-1 separation at %.2f s",
        rk.c_str(), get(m, "q_max") / 1e3, get(m, "t_q_max"), used, get(m, "err_out"), get(m, "t_err_out"),
        get(m, "alpha_maxq"), get(m, "gimbal_max"), get(m, "t_sep1"));
    ok = ok && std::fabs(used - get(m, "t_q_max")) < 0.05;
  }
  say("Q %s (gust start equals the nominal max-q time within 0.05 s)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ shared search helper
namespace {
std::vector<std::string> base_settings(const std::string& rk) {
  return {"ref_dist=" + fmt("%.6g", decided(rk).gust_start)};
}

struct SearchItem {
  std::string rocket, label;          // label: case name (and stage)
  std::vector<std::string> settings;  // fixed settings of this item
  std::string key;                    // the searched setting
  double lo, hi;                      // bracket; pass_above: fails at lo, passes at hi
  bool pass_above;                    // true: passes for x >= threshold; false: for x <= threshold
  bool lo_tested = false, hi_tested = false;
};

// Per-item geometric bisection, all items in parallel per iteration. Returns the passing
// end of each final bracket (smallest passing value for pass_above, largest otherwise).
std::vector<double> bisect(std::vector<SearchItem>& items, int iters, Csv& csv) {
  for (int it = 0; it < iters; ++it) {
    std::vector<Job> jobs;
    std::vector<double> mids;
    for (const SearchItem& s : items) {
      const double mid = std::sqrt(s.lo * s.hi);
      mids.push_back(mid);
      Job j{s.rocket, s.settings, ""};
      j.settings.push_back(s.key + "=" + fmt("%.9g", mid));
      jobs.push_back(j);
    }
    const auto res = run_parallel(jobs);
    for (std::size_t i = 0; i < items.size(); ++i) {
      SearchItem& s = items[i];
      const bool pass = get(res[i], "pass") == 1.0;
      if (pass == s.pass_above) {
        s.hi = mids[i];
        s.hi_tested = true;
      } else {
        s.lo = mids[i];
        s.lo_tested = true;
      }
      csv.row({static_cast<double>(it), mids[i], pass ? 1.0 : 0.0, get(res[i], "err_out"), get(res[i], "t_err_out"),
               get(res[i], "err_win"), get(res[i], "t_err_win"), get(res[i], "sat_max"), get(res[i], "t_sat_max"),
               get(res[i], "alpha_maxq"), get(res[i], "gimbal_max"), get(res[i], "gimbal_rate_max"),
               get(res[i], "rcs_sat")},
              s.rocket + "," + s.label + "," + s.key);
    }
    say("  iteration %d/%d done (%zu flights)", it + 1, iters, jobs.size());
  }
  std::vector<double> out;
  for (const SearchItem& s : items) out.push_back(s.pass_above ? s.hi : s.lo);
  return out;
}

const char* kSearchHeader =
    "rocket,case,key,iteration,value,pass,err_out_deg,t_err_out_s,err_win_deg,t_err_win_s,sat_max_s,t_sat_max_s,"
    "alpha_maxq_deg,gimbal_max_deg,gimbal_rate_max_dps,rcs_sat_s";
// Values not yet decided at a step are held "unlimited", reproducing the decision order
// K, Q, D, T (tau), G (angle), H (rate), R (thrusters).
const std::vector<std::string> kRcsUnlimited = {"rcs_py0=1e9", "rcs_py1=1e9", "rcs_py2=1e9",
                                                "rcs_roll0=1e9", "rcs_roll1=1e9", "rcs_roll2=1e9"};
}  // namespace

// ------------------------------------------------------------------ D: design scan
bool step_design(const std::filesystem::path& dir) {
  say("== D: gain-rule scan (reference disturbances, reference aero, unlimited actuators, tau as decided) ==");
  struct Variant {
    const char* name;
    std::vector<std::string> s;
  };
  const std::vector<Variant> vars = {{"decided (kappa 3, wn_min 2, p_i wn/4, zeta 0.7)", {}},
                                     {"kappa 2", {"kappa=2"}},
                                     {"kappa 4", {"kappa=4"}},
                                     {"wn_min 1.5", {"wn_min=1.5"}},
                                     {"wn_min 2.5", {"wn_min=2.5"}},
                                     {"PD (no integral)", {"iratio=0"}},
                                     {"zeta 0.5", {"zeta=0.5"}},
                                     {"zeta 1.0", {"zeta=1.0"}}};
  std::vector<Job> jobs;
  for (const std::string rk : {"A", "B"})
    for (const Variant& v : vars) {
      Job j{rk, base_settings(rk), ""};
      j.settings.push_back("gimbal_deg=1e9");
      j.settings.push_back("gimbal_rate=1e9");
      j.settings.insert(j.settings.end(), kRcsUnlimited.begin(), kRcsUnlimited.end());
      j.settings.insert(j.settings.end(), v.s.begin(), v.s.end());
      jobs.push_back(j);
    }
  const auto res = run_parallel(jobs);
  Csv csv(dir / "d_design_scan.csv",
          "rocket,variant,err_out_deg,t_err_out,err_win_deg,err_stage1,err_gust,err_ignition,err_upper,alpha_maxq,"
          "gimbal_max_deg,gimbal_rate_max_dps,pass");
  say("| rocket | variant | max err outside windows (t) | gust | after ignitions | upper stages | in windows | gimbal max | gimbal rate max | pass |");
  say("|---|---|---|---|---|---|---|---|---|---|");
  std::size_t i = 0;
  for (const std::string rk : {"A", "B"})
    for (const Variant& v : vars) {
      const auto& m = res[i++];
      say("| %s | %s | %.3f (%.1f s) | %.3f | %.3f | %.3f | %.3f | %.2f | %.1f | %s |", rk.c_str(), v.name,
          get(m, "err_out"), get(m, "t_err_out"), get(m, "err_gust"), get(m, "err_ignition"), get(m, "err_upper"),
          get(m, "err_win"), get(m, "gimbal_max"), get(m, "gimbal_rate_max"), get(m, "pass") == 1 ? "PASS" : "FAIL");
      csv.row({get(m, "err_out"), get(m, "t_err_out"), get(m, "err_win"), get(m, "err_stage1"), get(m, "err_gust"),
               get(m, "err_ignition"), get(m, "err_upper"), get(m, "alpha_maxq"), get(m, "gimbal_max"),
               get(m, "gimbal_rate_max"), get(m, "pass")},
              rk + ",\"" + v.name + "\"");
    }
  say("");
  return true;
}

// ------------------------------------------------------------------ T: actuator time constant
bool step_tau(const std::filesystem::path& dir) {
  say("== T: gimbal actuator time constant (largest tau passing every case, unlimited limits, then / 1.5) ==");
  Csv csv(dir / "t_tau_search.csv", kSearchHeader);
  std::vector<SearchItem> items;
  for (const std::string rk : {"A", "B"})
    for (const CaseDef& c : flight_cases()) {
      SearchItem s{rk, c.name, base_settings(rk), "tau", 0.01, 0.4, false};
      s.settings.insert(s.settings.end(), c.settings.begin(), c.settings.end());
      s.settings.push_back("gimbal_deg=1e9");
      s.settings.push_back("gimbal_rate=1e9");
      s.settings.insert(s.settings.end(), kRcsUnlimited.begin(), kRcsUnlimited.end());
      items.push_back(s);
    }
  const auto v = bisect(items, 7, csv);
  bool ok = true;
  for (const std::string rk : {"A", "B"}) {
    double worst = 1e9;
    std::string which;
    for (std::size_t i = 0; i < items.size(); ++i)
      if (items[i].rocket == rk) {
        say("  %s %-18s largest passing tau %.4f s (bracket %.4f-%.4f)", rk.c_str(), items[i].label.c_str(), v[i],
            items[i].lo, items[i].hi);
        if (v[i] < worst) worst = v[i], which = items[i].label;
      }
    say("Rocket %s: limiting case %s, tau_max %.4f s -> decided tau = tau_max / 1.5 = %.4f s (constant used: %.4f s)",
        rk.c_str(), which.c_str(), worst, worst / 1.5, decided(rk).tau);
    ok = ok && std::fabs(decided(rk).tau - worst / 1.5) <= 0.002;
  }
  say("T %s (decided constant within 2 ms of the search result)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ G: gimbal limits
bool step_gimbal(const std::filesystem::path& dir) {
  say("== G: gimbal angle limit (SPEC 9: smallest value passing every case with the rate unlimited, then x 1.5) ==");
  Csv csv(dir / "g_gimbal_angle_search.csv", kSearchHeader);
  bool ok = true;
  // angle (rate unlimited)
  std::vector<SearchItem> items;
  for (const std::string rk : {"A", "B"})
    for (const CaseDef& c : flight_cases()) {
      SearchItem s{rk, c.name, base_settings(rk), "gimbal_deg", 0.1, 10.0, true};
      s.settings.insert(s.settings.end(), c.settings.begin(), c.settings.end());
      s.settings.push_back("gimbal_rate=1e9");
      s.settings.insert(s.settings.end(), kRcsUnlimited.begin(), kRcsUnlimited.end());
      items.push_back(s);
    }
  say("Angle limit (rate unlimited, thrusters unlimited):");
  const auto va = bisect(items, 7, csv);
  double ang[2] = {0, 0};
  for (int r = 0; r < 2; ++r) {
    const std::string rk = r == 0 ? "A" : "B";
    std::string which;
    for (std::size_t i = 0; i < items.size(); ++i)
      if (items[i].rocket == rk) {
        say("  %s %-18s smallest passing angle %.3f deg", rk.c_str(), items[i].label.c_str(), va[i]);
        if (va[i] > ang[r]) ang[r] = va[i], which = items[i].label;
      }
    say("Rocket %s: limiting case %s, %.3f deg -> decided angle limit %.3f deg (constant used: %.3f deg)",
        rk.c_str(), which.c_str(), ang[r], 1.5 * ang[r], decided(rk).gimbal_deg);
    ok = ok && std::fabs(decided(rk).gimbal_deg - 1.5 * ang[r]) <= 0.02;
  }
  say("G %s (decided angle constants equal 1.5 x the search results)", verdict(ok));
  say("");
  return ok;
}

bool step_gimbal_rate(const std::filesystem::path& dir) {
  say("== H: gimbal rate limit (smallest value passing every case with the decided angle limit, then x 1.5) ==");
  Csv csv(dir / "h_gimbal_rate_search.csv", kSearchHeader);
  bool ok = true;
  std::vector<SearchItem> items;
  for (const std::string rk : {"A", "B"})
    for (const CaseDef& c : flight_cases()) {
      SearchItem s{rk, c.name, base_settings(rk), "gimbal_rate", 0.5, 100.0, true};
      s.settings.insert(s.settings.end(), c.settings.begin(), c.settings.end());
      s.settings.insert(s.settings.end(), kRcsUnlimited.begin(), kRcsUnlimited.end());
      items.push_back(s);
    }
  say("Rate limit (angle limit at the decided value, thrusters unlimited):");
  const auto vr = bisect(items, 7, csv);
  for (int r = 0; r < 2; ++r) {
    const std::string rk = r == 0 ? "A" : "B";
    std::string which;
    double rate = 0;
    for (std::size_t i = 0; i < items.size(); ++i)
      if (items[i].rocket == rk) {
        say("  %s %-18s smallest passing rate %.3f deg/s", rk.c_str(), items[i].label.c_str(), vr[i]);
        if (vr[i] > rate) rate = vr[i], which = items[i].label;
      }
    say("Rocket %s: limiting case %s, %.3f deg/s -> decided rate limit %.3f deg/s (constant used: %.3f deg/s)",
        rk.c_str(), which.c_str(), rate, 1.5 * rate, decided(rk).gimbal_rate_dps);
    ok = ok && std::fabs(decided(rk).gimbal_rate_dps - 1.5 * rate) <= 0.1;
  }
  say("H %s (decided rate constants equal 1.5 x the search results)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ R: thruster torques
bool step_rcs(const std::filesystem::path& dir) {
  say("== R: thruster torques per stage (smallest value passing, then x 1.5) ==");
  say("Pitch/yaw thrusters act only while no engine burns: the 2 s staging coasts and the 60 s restart "
      "coast (90 deg maneuver). Roll has no disturbance in the SPEC 7 set; it is sized with a separate case "
      "[가정]: roll rate 2 deg/s at lift-off and after every separation (reference disturbances otherwise).");
  Csv csv(dir / "r_rcs_search.csv", kSearchHeader);
  std::vector<SearchItem> items;
  for (const std::string rk : {"A", "B"}) {
    const int n = rocket_by_name(rk).n_stages();
    for (int k = 1; k < n; ++k)
      for (const CaseDef& c : flight_cases()) {
        SearchItem s{rk, c.name + "/stage" + std::to_string(k + 1), base_settings(rk),
                     "rcs_py" + std::to_string(k), 10.0, 1e5, true};
        s.settings.insert(s.settings.end(), c.settings.begin(), c.settings.end());
        items.push_back(s);
      }
    for (int k = 0; k < n; ++k) {
      SearchItem s{rk, "roll_sizing/stage" + std::to_string(k + 1), base_settings(rk),
                   "rcs_roll" + std::to_string(k), 1.0, 1e5, true};
      s.settings.push_back("roll0=2");
      s.settings.push_back("sep_roll=2");
      items.push_back(s);
    }
  }
  const auto v = bisect(items, 8, csv);
  bool ok = true;
  for (std::size_t i = 0; i < items.size(); ++i)
    say("  %s %-28s smallest passing %.1f N m", items[i].rocket.c_str(), items[i].label.c_str(), v[i]);
  for (const std::string rk : {"A", "B"}) {
    const int n = rocket_by_name(rk).n_stages();
    for (int k = 0; k < n; ++k)
      for (const std::string axis : {"py", "roll"}) {
        if (axis == "py" && k == 0) continue;
        double worst = 0;
        std::string which;
        const std::string tag = "/stage" + std::to_string(k + 1);
        for (std::size_t i = 0; i < items.size(); ++i) {
          if (items[i].rocket != rk || items[i].key != "rcs_" + axis + std::to_string(k)) continue;
          if (v[i] > worst) worst = v[i], which = items[i].label;
        }
        const double used = axis == "py" ? decided(rk).rcs_py[k] : decided(rk).rcs_roll[k];
        say("Rocket %s stage %d %s: limiting case %s, %.1f N m -> decided %.1f N m (constant used: %.1f N m)",
            rk.c_str(), k + 1, axis == "py" ? "pitch/yaw" : "roll", which.c_str(), worst, 1.5 * worst, used);
        ok = ok && std::fabs(used - 1.5 * worst) <= 0.02 * 1.5 * worst + 0.1;
      }
  }
  say("R %s (decided constants equal 1.5 x the search results within 2%%)", verdict(ok));
  say("");
  return ok;
}
// ------------------------------------------------------------------ F: reference flights
bool step_flights(const std::filesystem::path& dir) {
  say("== F1/F2: reference flights and sensitivity cases with the decided values (SPEC 9 criteria) ==");
  say("Criteria: attitude error <= 1 deg, <= 3 deg for 3 s after each separation / re-ignition; alpha <= 5 deg "
      "where q >= 0.8 q_max [가정: max-q region]; no gimbal saturation (angle or rate) longer than 1 s.");
  std::vector<Job> jobs;
  std::vector<std::string> labels;
  for (const std::string rk : {"A", "B"})
    for (const CaseDef& c : flight_cases()) {
      Job j{rk, base_settings(rk), ""};
      j.settings.insert(j.settings.end(), c.settings.begin(), c.settings.end());
      if (c.name == "reference") {
        j.settings.push_back("log_dt=0.1");
        j.log_file = (dir / (std::string(rk == "A" ? "f1" : "f2") + "_reference_" + rk + ".csv")).string();
      }
      jobs.push_back(j);
      labels.push_back(rk + "," + c.name);
    }
  // assumption-effect variants (reference disturbances otherwise)
  struct Var {
    const char* name;
    std::vector<std::string> s;
  };
  const std::vector<Var> vars = {{"gust_headwind", {"gust_az=0"}},
                                 {"gust_tailwind", {"gust_az=180"}},
                                 {"misalign_az0", {"misalign_az=0"}},
                                 {"misalign_az90", {"misalign_az=90"}},
                                 {"sep_rate_negative", {"sep_py=-2"}},
                                 {"no_disturbance", {"gust=0", "misalign=0", "sep_py=0"}},
                                 {"roll_sizing_case", {"roll0=2", "sep_roll=2"}},
                                 {"control_period_2ms", {"control_dt=0.002"}},
                                 {"gain_schedule_every_1ms", {"schedule_dt=0.001"}},
                                 {"all_variable_mass_terms_off", {"jet=0", "idot=0"}},
                                 // disturbance range (one disturbance scaled, the others at the reference)
                                 {"gust_30mps", {"gust=30"}},
                                 {"gust_40mps", {"gust=40"}},
                                 {"misalign_0.5deg", {"misalign=0.5"}},
                                 {"misalign_1.0deg", {"misalign=1.0"}},
                                 {"sep_rate_4dps", {"sep_py=4"}},
                                 {"sep_rate_6dps", {"sep_py=6"}}};
  for (const std::string rk : {"A", "B"}) {
    const double k = decided(rk).kick_deg;
    std::vector<Var> extra = vars;
    extra.push_back({"kick_minus10pct", {"kick=" + fmt("%.6g", 0.9 * k)}});
    extra.push_back({"kick_plus10pct", {"kick=" + fmt("%.6g", 1.1 * k)}});
    extra.push_back({"kick_rate_0.5", {"kick_rate=0.5"}});
    extra.push_back({"kick_rate_2", {"kick_rate=2"}});
    for (const Var& v : extra) {
      Job j{rk, base_settings(rk), ""};
      j.settings.insert(j.settings.end(), v.s.begin(), v.s.end());
      jobs.push_back(j);
      labels.push_back(rk + ",variant:" + v.name);
    }
  }
  const auto res = run_parallel(jobs);
  Csv csv(dir / "f_flights.csv",
          "rocket,case,pass,pass_attitude,pass_alpha,pass_saturation,err_out_deg,t_err_out_s,err_win_deg,"
          "t_err_win_s,err_stage1,err_gust,err_ignition,err_upper,alpha_maxq_deg,alpha_atm_deg,q_max_pa,t_q_max_s,"
          "sat_max_s,sat_total_s,gimbal_max_deg,gimbal_rate_max_dps,rcs_sat_s,coriolis_ratio,added_mass_ratio,"
          "added_inertia_ratio,q_fairing_pa,apogee_km,perigee_km,final_alt_km,cpu_s,end_pos_diff_vs_reference_m");
  bool ok = true;
  // end-of-flight position difference from the same rocket's reference flight: shows that a
  // case option changed the flight even where the judged numbers hardly move
  auto pos_diff = [&](std::size_t i) {
    const std::string rk = labels[i].substr(0, 1);
    for (std::size_t r = 0; r < jobs.size(); ++r)
      if (labels[r] == rk + ",reference")
        return std::sqrt(std::pow(get(res[i], "rx") - get(res[r], "rx"), 2) +
                         std::pow(get(res[i], "ry") - get(res[r], "ry"), 2) +
                         std::pow(get(res[i], "rz") - get(res[r], "rz"), 2));
    return std::nan("");
  };
  say("| rocket | case | err outside (t) | err in windows (t) | alpha max-q | longest sat | gimbal max | gimbal rate max | end position vs reference [m] | verdict |");
  say("|---|---|---|---|---|---|---|---|---|---|");
  for (std::size_t i = 0; i < jobs.size(); ++i) {
    const auto& m = res[i];
    const bool pass = get(m, "pass") == 1.0;
    const bool is_case = labels[i].find("variant:") == std::string::npos;
    if (is_case) ok = ok && pass;
    say("| %s | %.3f (%.1f) | %.3f (%.1f) | %.2f | %.3f | %.2f | %.1f | %.4g | %s |", labels[i].c_str(),
        get(m, "err_out"), get(m, "t_err_out"), get(m, "err_win"), get(m, "t_err_win"), get(m, "alpha_maxq"),
        get(m, "sat_max"), get(m, "gimbal_max"), get(m, "gimbal_rate_max"), pos_diff(i), pass ? "PASS" : "FAIL");
    csv.row({pass ? 1.0 : 0.0, get(m, "pass_att"), get(m, "pass_alpha"), get(m, "pass_sat"), get(m, "err_out"),
             get(m, "t_err_out"), get(m, "err_win"), get(m, "t_err_win"), get(m, "err_stage1"), get(m, "err_gust"),
             get(m, "err_ignition"), get(m, "err_upper"), get(m, "alpha_maxq"), get(m, "alpha_atm"), get(m, "q_max"),
             get(m, "t_q_max"), get(m, "sat_max"), get(m, "sat_total"), get(m, "gimbal_max"), get(m, "gimbal_rate_max"),
             get(m, "rcs_sat"), get(m, "coriolis"), get(m, "added_mass"), get(m, "added_inertia"), get(m, "q_fairing"),
             get(m, "apogee") / 1e3, get(m, "perigee") / 1e3, get(m, "final_alt") / 1e3, get(m, "cpu"),
             pos_diff(i)},
            labels[i]);
  }
  for (std::size_t i = 0; i < jobs.size(); ++i)
    if (labels[i] == "A,reference" || labels[i] == "B,reference")
      say("%s: mass-flow Coriolis force / thrust max %.2e; added air mass / rocket mass max %.2e; added air "
          "pitch inertia / It max %.2e; q at fairing separation %.3f Pa; one ascent %.1f s CPU (one core, "
          "parallel load)",
          labels[i].c_str(), get(res[i], "coriolis"), get(res[i], "added_mass"), get(res[i], "added_inertia"),
          get(res[i], "q_fairing"), get(res[i], "cpu"));
  // aero vs variable-mass ("jet") pitch damping along the reference flights
  for (const std::string rk : {"A", "B"}) {
    const std::string file = (dir / (std::string(rk == "A" ? "f1" : "f2") + "_reference_" + rk + ".csv")).string();
    std::ifstream in(file);
    std::string line;
    std::getline(in, line);
    say("%s pitch damping [N m s/rad]: aero = -dM/dq of the plant model (q terms only), jet = mdot (l_e^2 + "
        "R_e^2/4), Idot = Idot_t (negative), net variable-mass = jet + Idot", rk.c_str());
    say("| t [s] | q [kPa] | aero | jet | Idot | net variable-mass | It [kg m2] |");
    say("|---|---|---|---|---|---|---|");
    double t_first = -1, t_back = -1, max_ratio_atm = 0;
    bool had_ratio = false;
    double prev_ratio = 0;
    const std::vector<double> marks = {1, 10, 30, decided(rk).gust_start, 100, 130, 145};
    std::size_t mi = 0;
    while (std::getline(in, line)) {
      std::vector<double> v;
      std::stringstream ss(line);
      std::string x;
      while (std::getline(ss, x, ',')) v.push_back(std::strtod(x.c_str(), nullptr));
      const double t = v[0], qp = v[3], ca = v[18], cj = v[19], id = v[20], it = v[16];
      const double ratio = ca > 0 ? (cj + id) / ca : 1e9;
      if (had_ratio && t_first < 0 && prev_ratio >= 1 && ratio < 1) t_first = t;  // aero takes over
      if (had_ratio && t >= decided(rk).gust_start && t_back < 0 && prev_ratio < 1 && ratio >= 1)
        t_back = t;  // variable-mass terms take over again after max q
      if (qp >= 1000.0 && ca > 0) max_ratio_atm = std::max(max_ratio_atm, ca / (cj + id));
      had_ratio = ca > 0;
      prev_ratio = ratio;
      if (mi < marks.size() && t >= marks[mi] - 1e-6) {
        say("| %.1f | %.2f | %.4g | %.4g | %.4g | %.4g | %.4g |", t, qp / 1e3, ca, cj, id, cj + id, it);
        ++mi;
      }
    }
    say("%s: aero damping exceeds the net variable-mass damping from t = %.1f s to t = %.1f s; largest ratio "
        "aero / net variable-mass where q >= 1 kPa: %.2f",
        rk.c_str(), t_first, t_back, max_ratio_atm);
  }
  say("F1/F2 %s (all 12 cases per rocket; variants are reported, not judged)", verdict(ok));
  say("");
  return ok;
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
  // complex pair with the smallest modulus (if any), else the two slowest real roots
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
// Characteristic: tau s^4 + (1 - tau aq) s^3 + (-aq - tau at + b kd) s^2 + (-at + b kp) s + b ki.
void char_poly(double at, double aq, double b, const PitchGains& g, double tau, double c[5]) {
  c[0] = tau;
  c[1] = 1 - tau * aq;
  c[2] = -aq - tau * at + b * g.kd;
  c[3] = -at + b * g.kp;
  c[4] = b * g.ki;
}

// theta(t) of the same model after an initial rate w0 (RK4, fine step)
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
// Loop margins of L(s) = b (kd s^2 + kp s + ki) / (s (tau s + 1)(s^2 - aq s - at)) e^{-s Td}:
// phase margin and delay margin at the highest gain crossover, and the gain factors at the
// phase crossovers (< 1: the loop goes unstable if the gain drops below it, the plant being
// open-loop unstable; > 1: if it rises above it).
struct Margins {
  double wc = 0, pm_deg = 0, delay_margin = 0, gm_low = 0, gm_high = 0;
};
Margins loop_margins(double at, double aq, double b, const PitchGains& g, double tau, double td) {
  using C = std::complex<double>;
  Margins m;
  m.gm_high = 1e300;
  const int n = 40000;
  double prev_mag = 0, prev_ph = 0, prev_w = 0;
  bool first = true;
  double unwrap = 0;
  for (int i = 0; i <= n; ++i) {
    const double w = std::pow(10.0, -3.0 + 6.0 * i / n);
    const C s(0.0, w);
    const C L = b * (g.kd * s * s + g.kp * s + g.ki) / (s * (tau * s + 1.0) * (s * s - aq * s - at)) *
                std::exp(-s * td);
    const double mag = std::abs(L);
    double ph = std::arg(L) + unwrap;
    if (!first) {
      while (ph - prev_ph > std::numbers::pi) ph -= 2 * std::numbers::pi, unwrap -= 2 * std::numbers::pi;
      while (ph - prev_ph < -std::numbers::pi) ph += 2 * std::numbers::pi, unwrap += 2 * std::numbers::pi;
      if ((prev_mag - 1) * (mag - 1) <= 0) {  // gain crossover (keep the highest)
        double pm = std::remainder(ph + std::numbers::pi, 2 * std::numbers::pi);
        m.wc = w;
        m.pm_deg = pm / kDeg;
        m.delay_margin = pm > 0 ? pm / w : 0.0;
      }
      const double a0 = std::remainder(prev_ph + std::numbers::pi, 2 * std::numbers::pi);
      const double a1 = std::remainder(ph + std::numbers::pi, 2 * std::numbers::pi);
      if (a0 * a1 <= 0 && std::fabs(a0 - a1) < 1.0) {  // phase crossover at -180 deg
        const double gm = 1.0 / mag;
        if (gm < 1) m.gm_low = std::max(m.gm_low, gm);
        else m.gm_high = std::min(m.gm_high, gm);
      }
    }
    first = false;
    prev_mag = mag;
    prev_ph = ph;
    prev_w = w;
  }
  (void)prev_w;
  return m;
}
}  // namespace

bool test_c1(const std::filesystem::path& dir) {
  say("== C1: closed-loop poles (design vs numerical linearisation of the 6DOF plant) and response ==");
  say("At points of the nominal flight (no disturbances, decided values) the plant derivative is "
      "differentiated numerically in pitch: d(q')/d(theta) (attitude rotated, velocity fixed), d(q')/dq, "
      "d(q')/d(delta). With the scheduled gains this gives the actual 4th-order loop (theta, q, delta, u_i); "
      "its complex pair is compared with the design (wn, zeta). Then a copy of the flight gets +0.1 deg/s "
      "pitch rate and the difference of the pitch error from the unperturbed copy is compared with the "
      "linear responses over 6 s, with the command held in both copies (attitude loop alone) and running "
      "(the velocity-following command moves with the vehicle). Criteria set before the run: wn within 5 %, "
      "zeta within 0.05 (poles); the response differences are reported.");
  Csv csv(dir / "c1_poles.csv",
          "rocket,t_s,q_pa,wn_design,zeta_design,p3_design,pi_design,wn_lin,zeta_lin,a_theta_design,a_theta_lin,"
          "a_q_design,a_q_lin,b_design,b_lin,resp_err_vs_design,resp_err_vs_lin,resp_err_cmd_running,peak_deg,"
          "crossover_rad_s,phase_margin_deg,delay_margin_s,gain_margin_low,gain_margin_high");
  Csv rsp(dir / "c1_response.csv",
          "rocket,t_point_s,tau_s,sim_command_held_deg,sim_command_running_deg,design_model_deg,"
          "linearised_model_deg");
  bool ok = true;
  const double w0 = 0.1 * kDeg;
  for (const std::string rk : {"A", "B"}) {
    FlightConfig c = job_config({rk, {}, ""});
    c.log_dt = -1;
    Flight f(c, shared_world());
    const std::vector<double> points = rk == "A" ? std::vector<double>{20.0, decided(rk).gust_start, 100.0, 250.0}
                                                 : std::vector<double>{20.0, decided(rk).gust_start, 100.0, 250.0, 450.0};
    for (double tp : points) {
      while (f.state().t < tp - 1e-9) f.step_frame();
      f.force_schedule_update();
      f.step_frame();  // schedule at this point
      const PlantCoefficients pc = f.plant_coefficients();
      const PitchGains g = f.gains();
      const double tau = c.gimbal.tau;
      // numerical linearisation (pitch)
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
      char_poly(atd, aqd, bd, g, tau, cd);
      char_poly(at, aq, b, g, tau, cl);
      const Pair pd = dominant_pair(quartic_roots(cd)), pl = dominant_pair(quartic_roots(cl));
      // nonlinear response, command held (attitude loop alone) and command running (coupled)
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
      const auto rd = linear_response(atd, aqd, bd, g, tau, w0, dt, n);
      const auto rl = linear_response(at, aq, b, g, tau, w0, dt, n);
      double peak = 0, ed = 0, el = 0, ec = 0;
      for (int i = 0; i < n; ++i) {
        peak = std::max(peak, std::fabs(sim[i]));
        ed = std::max(ed, std::fabs(sim[i] - rd[i]));
        el = std::max(el, std::fabs(sim[i] - rl[i]));
        ec = std::max(ec, std::fabs(simc[i] - rd[i]));
        if (i % 5 == 0) rsp.row({tp, i * dt, sim[i] / kDeg, simc[i] / kDeg, rd[i] / kDeg, rl[i] / kDeg}, rk);
      }
      const bool pass = std::fabs(pl.wn / pd.wn - 1) <= 0.05 && std::fabs(pl.zeta - pd.zeta) <= 0.05;
      const Margins mg = loop_margins(at, aq, b, g, tau, 0.5 * c.control_dt);
      ok = ok && pass;
      say("  %s t %6.1f s (q %6.0f Pa): design wn %.3f zeta %.3f (p3 %.2f, p_i %.3f) | linearised wn %.3f zeta "
          "%.3f | a_theta %.4f/%.4f, a_q %.4f/%.4f, b %.4f/%.4f (design/linearised) | response peak %.4f deg, "
          "max diff vs design model %.1f %%, vs linearised %.1f %% (command running: %.1f %%) | %s",
          rk.c_str(), tp, qinf, g.wn, g.zeta, g.p3, g.pi, pl.wn, pl.zeta,
          atd, at, aqd, aq, bd, b, peak / kDeg, 100 * ed / peak, 100 * el / peak, 100 * ec / peak, verdict(pass));
      say("    loop margins (linearised plant, 0.5 ms sample-hold delay): crossover %.2f rad/s, phase margin %.1f deg, "
          "delay margin %.3f s, gain may fall to %.2f x / rise to %.3g x",
          mg.wc, mg.pm_deg, mg.delay_margin, mg.gm_low, mg.gm_high);
      csv.row({tp, qinf, g.wn, g.zeta, g.p3, g.pi, pl.wn, pl.zeta, atd, at, aqd, aq, bd, b, ed / peak, el / peak,
               ec / peak, peak / kDeg, mg.wc, mg.pm_deg, mg.delay_margin, mg.gm_low, mg.gm_high},
              rk);
      // design-model consistency: its complex pair must be the design pair
      if (std::fabs(pd.wn / g.wn - 1) > 1e-6 || std::fabs(pd.zeta - g.zeta) > 1e-6) {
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
  say("== N1: integration step 1 ms vs 0.5 ms (control period 1 ms in both) ==");
  std::vector<Job> jobs;
  for (const std::string rk : {"A", "B"})
    for (const char* dt : {"0.001", "0.0005"}) {
      Job j{rk, base_settings(rk), ""};
      j.settings.push_back(std::string("dt=") + dt);
      j.settings.push_back("log_dt=0.01");
      j.log_file = (dir / ("n1_" + rk + "_dt" + dt + ".csv")).string();
      jobs.push_back(j);
    }
  const auto res = run_parallel(jobs);
  Csv csv(dir / "n1_step.csv",
          "rocket,max_diff_err_deg,max_diff_alpha_deg,max_diff_gimbal_deg,final_pos_diff_m,final_vel_diff_mps,"
          "max_err_1ms,max_err_05ms,cpu_1ms,cpu_05ms");
  for (int r = 0; r < 2; ++r) {
    const std::string rk = r == 0 ? "A" : "B";
    const auto& a = res[2 * r];
    const auto& b = res[2 * r + 1];
    auto rows = [&](const std::string& file) {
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
    };
    const auto la = rows(jobs[2 * r].log_file), lb = rows(jobs[2 * r + 1].log_file);
    double de = 0, da = 0, dg = 0;
    const std::size_t n = std::min(la.size(), lb.size());
    for (std::size_t i = 0; i < n; ++i) {
      if (std::fabs(la[i][0] - lb[i][0]) > 1e-6) continue;  // same sample times only
      de = std::max(de, std::fabs(la[i][6] - lb[i][6]));
      da = std::max(da, std::fabs(la[i][5] - lb[i][5]));
      dg = std::max({dg, std::fabs(la[i][10] - lb[i][10]), std::fabs(la[i][11] - lb[i][11])});
    }
    const double dr = std::sqrt(std::pow(get(a, "rx") - get(b, "rx"), 2) + std::pow(get(a, "ry") - get(b, "ry"), 2) +
                                std::pow(get(a, "rz") - get(b, "rz"), 2));
    const double dv = std::sqrt(std::pow(get(a, "vx") - get(b, "vx"), 2) + std::pow(get(a, "vy") - get(b, "vy"), 2) +
                                std::pow(get(a, "vz") - get(b, "vz"), 2));
    say("Rocket %s: max |difference| attitude error %.2e deg, alpha %.2e deg, gimbal %.2e deg (%zu common samples "
        "at 10 ms); end of flight position %.3e m, velocity %.3e m/s; max error %.4f / %.4f deg; CPU %.1f / %.1f s",
        rk.c_str(), de, da, dg, n, dr, dv, get(a, "err_out"), get(b, "err_out"), get(a, "cpu"), get(b, "cpu"));
    csv.row({de, da, dg, dr, dv, get(a, "err_out"), get(b, "err_out"), get(a, "cpu"), get(b, "cpu")}, rk);
    std::filesystem::remove(jobs[2 * r].log_file);
    std::filesystem::remove(jobs[2 * r + 1].log_file);
  }
  say("N1 reported (differences above)");
  say("");
  return true;
}

}  // namespace fts::d3
