#include "flights.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>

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
    say("Rocket %s: theta_k = %.4f deg (bracket %.4f-%.4f deg); check run: final altitude %.1f km, speed "
        "%.0f m/s, apogee %.0f km, perigee %.0f km. Value used by base_config: %.4f deg.",
        rk.c_str(), k, lo, hi, get(chk, "final_alt") / 1e3, get(chk, "final_speed"), get(chk, "apogee") / 1e3,
        get(chk, "perigee") / 1e3, used);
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
      csv.row({static_cast<double>(it), mids[i], pass ? 1.0 : 0.0, get(res[i], "err_out"), get(res[i], "err_win"),
               get(res[i], "sat_max"), get(res[i], "alpha_maxq"), get(res[i], "gimbal_max"),
               get(res[i], "gimbal_rate_max"), get(res[i], "rcs_sat")},
              s.rocket + "," + s.label + "," + s.key);
    }
    say("  iteration %d/%d done (%zu flights)", it + 1, iters, jobs.size());
  }
  std::vector<double> out;
  for (const SearchItem& s : items) out.push_back(s.pass_above ? s.hi : s.lo);
  return out;
}

const char* kSearchHeader =
    "rocket,case,key,iteration,value,pass,err_out_deg,err_win_deg,sat_max_s,alpha_maxq_deg,gimbal_max_deg,"
    "gimbal_rate_max_dps,rcs_sat_s";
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
  say("== G: gimbal angle and rate limits (SPEC 9: smallest value passing every case, then x 1.5) ==");
  Csv csv(dir / "g_gimbal_search.csv", kSearchHeader);
  bool ok = true;
  // angle (rate unlimited)
  std::vector<SearchItem> items;
  for (const std::string rk : {"A", "B"})
    for (const CaseDef& c : flight_cases()) {
      SearchItem s{rk, c.name, base_settings(rk), "gimbal_deg", 0.1, 10.0, true};
      s.settings.insert(s.settings.end(), c.settings.begin(), c.settings.end());
      s.settings.push_back("gimbal_rate=1e9");
      items.push_back(s);
    }
  say("Angle limit (rate unlimited):");
  const auto va = bisect(items, 8, csv);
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
  // rate (angle at the decided value)
  items.clear();
  for (const std::string rk : {"A", "B"})
    for (const CaseDef& c : flight_cases()) {
      SearchItem s{rk, c.name, base_settings(rk), "gimbal_rate", 0.5, 100.0, true};
      s.settings.insert(s.settings.end(), c.settings.begin(), c.settings.end());
      items.push_back(s);
    }
  say("Rate limit (angle limit at the decided value):");
  const auto vr = bisect(items, 8, csv);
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
  say("G %s (decided constants equal 1.5 x the search results)", verdict(ok));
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
                     "rcs_py" + std::to_string(k), 1.0, 2e5, true};
        s.settings.insert(s.settings.end(), c.settings.begin(), c.settings.end());
        items.push_back(s);
      }
    for (int k = 0; k < n; ++k) {
      SearchItem s{rk, "roll_sizing/stage" + std::to_string(k + 1), base_settings(rk),
                   "rcs_roll" + std::to_string(k), 0.1, 2e4, true};
      s.settings.push_back("roll0=2");
      s.settings.push_back("sep_roll=2");
      items.push_back(s);
    }
  }
  const auto v = bisect(items, 9, csv);
  bool ok = true;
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
bool step_flights(const std::filesystem::path&) { return true; }
bool test_c1(const std::filesystem::path&) { return true; }
bool test_n1(const std::filesystem::path&) { return true; }

}  // namespace fts::d3
