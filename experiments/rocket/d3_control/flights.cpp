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

// ------------------------------------------------------------------ shared search helpers
namespace {
std::vector<std::string> base_settings(const std::string& rk) {
  return {"ref_dist=" + fmt("%.6g", decided(rk).gust_start)};
}
const std::vector<std::string> kRcsUnlimited = {"rcs_py0=1e9", "rcs_py1=1e9", "rcs_py2=1e9",
                                                "rcs_roll0=1e9", "rcs_roll1=1e9", "rcs_roll2=1e9"};
const std::vector<std::string> kGimbalUnlimited = {"gimbal_deg=1e9", "gimbal_rate=1e9"};

void add(std::vector<std::string>& v, const std::vector<std::string>& w) { v.insert(v.end(), w.begin(), w.end()); }

// Which criterion a flight failed (empty when it passed).
std::string why_fail(const MetricMap& m) {
  std::string s;
  auto app = [&](const std::string& x) { s += (s.empty() ? "" : "; ") + x; };
  if (get(m, "finite") != 1.0) app("state not finite");
  if (get(m, "events_ok") != 1.0) app("events incomplete");
  if (get(m, "p3_ok") != 1.0) app("design pole p3 <= 0 (min " + fmt("%.3g", get(m, "p3_min")) + ")");
  if (!(get(m, "err_out") <= rules::kMaxAttitudeErrorDeg)) app("err " + fmt("%.3f", get(m, "err_out")) + " deg at " + fmt("%.1f", get(m, "t_err_out")) + " s");
  if (!(get(m, "err_win") <= rules::kWindowAttitudeErrorDeg)) app("window err " + fmt("%.3f", get(m, "err_win")) + " deg at " + fmt("%.1f", get(m, "t_err_win")) + " s");
  if (!(get(m, "alpha_maxq") <= rules::kMaxAlphaDeg)) app("alpha " + fmt("%.2f", get(m, "alpha_maxq")) + " deg");
  if (!(get(m, "sat_max") <= rules::kMaxSaturationS)) app("saturation " + fmt("%.3f", get(m, "sat_max")) + " s from " + fmt("%.1f", get(m, "t_sat_max")) + " s");
  return s;
}

std::string brief(const MetricMap& m) {
  return "err " + fmt("%.3f", get(m, "err_out")) + "@" + fmt("%.1f", get(m, "t_err_out")) + " s, win " +
         fmt("%.3f", get(m, "err_win")) + ", alpha " + fmt("%.2f", get(m, "alpha_maxq")) + ", sat " +
         fmt("%.3f", get(m, "sat_max")) + "@" + fmt("%.1f", get(m, "t_sat_max")) + " s";
}

struct SearchItem {
  std::string rocket, label;
  std::vector<std::string> settings;  // fixed settings of this item
  std::string key;                    // searched setting; "gimbal_pair" scales (theta_min, r_min)
  double pass_end = 0, fail_end = 0;  // bracket: passes at pass_end, fails at fail_end
  double theta_min = 0, rate_min = 0;  // gimbal_pair only
  bool pass_tested = false, fail_tested = false;
  bool bracket_ok = true;
  std::string note;
  MetricMap pass_m, fail_m;  // metrics at the final bracket ends
};

std::vector<std::string> item_settings(const SearchItem& s, double x) {
  std::vector<std::string> v = s.settings;
  if (s.key == "gimbal_pair") {
    v.push_back("gimbal_deg=" + fmt("%.9g", x * s.theta_min));
    v.push_back("gimbal_rate=" + fmt("%.9g", x * s.rate_min));
  } else {
    v.push_back(s.key + "=" + fmt("%.9g", x));
  }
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
// was never computed (SPEC 9: both ends must be computed; an end that contradicts makes the
// item fail loudly). Returns the passing end of each item.
std::vector<double> bisect(std::vector<SearchItem>& items, int iters, Csv& csv) {
  auto update = [](SearchItem& s, double x, const MetricMap& m) {
    if (get(m, "pass") == 1.0) {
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
  // confirm ends never computed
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
      const bool pass = get(res[k], "pass") == 1.0;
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
    say("  %s %-34s %.4g %s | pass at %.4g: %s | fail at %.4g: %s%s%s", s.rocket.c_str(), s.label.c_str(), v[i],
        unit, s.pass_end, brief(s.pass_m).c_str(), s.fail_end, why_fail(s.fail_m).c_str(),
        s.bracket_ok ? "" : " | BRACKET NOT CONFIRMED: ", s.note.c_str());
  }
}

bool brackets_ok(const std::vector<SearchItem>& items) {
  bool ok = true;
  for (const SearchItem& s : items) ok = ok && s.bracket_ok;
  if (!ok) say("  SEARCH FAILED: at least one bracket end contradicts (see BRACKET NOT CONFIRMED above)");
  return ok;
}

// Items for every case x every sizing direction of each rocket.
std::vector<SearchItem> case_items(const std::string& key, double pass_end, double fail_end,
                                   const std::vector<std::string>& extra,
                                   std::vector<Direction> (Decided::*dirs)() const) {
  std::vector<SearchItem> items;
  for (const std::string rk : {"A", "B"})
    for (const Direction& d : (decided(rk).*dirs)())
      for (const CaseDef& c : flight_cases()) {
        SearchItem s;
        s.rocket = rk;
        s.label = c.name + "@" + direction_label(d);
        s.settings = base_settings(rk);
        add(s.settings, c.settings);
        add(s.settings, direction_settings(d));
        add(s.settings, extra);
        s.key = key;
        s.pass_end = pass_end;
        s.fail_end = fail_end;
        items.push_back(s);
      }
  return items;
}

bool close(double a, double b, double rel) { return std::fabs(a - b) <= rel * std::fabs(b); }
}  // namespace

// ------------------------------------------------------------------ W: disturbance directions
bool step_directions(const std::filesystem::path& dir) {
  say("== W: disturbance directions (SPEC 7): 4 gust directions x 5 misalignment azimuths, reference aero, "
      "no gimbal or thruster limits ==");
  const auto& gaz = rules::kGustDirectionsDeg;
  const auto& maz = rules::kMisalignAzimuthsDeg;
  std::vector<Job> jobs;
  for (const std::string rk : {"A", "B"})
    for (double g : gaz)
      for (double m : maz) {
        Job j{rk, base_settings(rk), ""};
        add(j.settings, kGimbalUnlimited);
        add(j.settings, kRcsUnlimited);
        add(j.settings, direction_settings({g, m}));
        jobs.push_back(j);
      }
  const auto res = run_parallel(jobs);
  Csv csv(dir / "w_directions.csv",
          "rocket,gust_az_deg,misalign_az_deg,gimbal_max_deg,gimbal_rate_max_dps,err_gust_deg,err_out_deg,t_err_out_s,"
          "alpha_maxq_deg,pass");
  bool ok = true;
  std::size_t i = 0;
  for (const std::string rk : {"A", "B"}) {
    say("Rocket %s (gust direction: 0 = tailwind, 180 = headwind; misalignment azimuth from +pitch):", rk.c_str());
    say("| gust \\ misalignment | 0 | 90 | 180 | 270 | 45 |");
    say("|---|---|---|---|---|---|");
    double best_a = -1, best_r = -1;
    Direction da, dr;
    std::array<double, 4> worst_mis{};
    static_assert(rules::kGustDirectionsDeg.size() == 4, "worst_mis_for_gust has 4 entries");
    for (std::size_t gi = 0; gi < gaz.size(); ++gi) {
      std::string line = "| " + fmt("%g", gaz[gi]) + " |";
      double bg = -1;
      for (std::size_t mi = 0; mi < maz.size(); ++mi, ++i) {
        const auto& m = res[i];
        const double ga = get(m, rules::kAngleDirectionMetric), gr = get(m, rules::kRateDirectionMetric);
        const double gw = get(m, rules::kWorstMisalignMetric);
        line += " " + fmt("%.3f", ga) + "° / " + fmt("%.1f", gr) + "°/s / " + fmt("%.3f", get(m, "err_gust")) + "° / α " +
                fmt("%.2f", get(m, "alpha_maxq")) + "° |";
        csv.row({gaz[gi], maz[mi], ga, gr, get(m, "err_gust"), get(m, "err_out"), get(m, "t_err_out"),
                 get(m, "alpha_maxq"), get(m, "pass")},
                rk);
        if (ga > best_a) best_a = ga, da = {gaz[gi], maz[mi]};
        if (gr > best_r) best_r = gr, dr = {gaz[gi], maz[mi]};
        if (gw > bg) bg = gw, worst_mis[gi] = maz[mi];
      }
      say("%s", line.c_str());
    }
    say("  cell: gimbal max angle / max rate / gust-region attitude error / alpha at max q");
    say("Rocket %s: largest gimbal angle %.3f deg at gust %g / misalignment %g; largest rate %.2f deg/s at gust %g "
        "/ misalignment %g; worst misalignment per gust direction (0, 90, 180, 270): %g, %g, %g, %g",
        rk.c_str(), best_a, da.gust_az_deg, da.mis_az_deg, best_r, dr.gust_az_deg, dr.mis_az_deg, worst_mis[0],
        worst_mis[1], worst_mis[2], worst_mis[3]);
    const Decided& d = decided(rk);
    const bool same = d.dir_angle == da && d.dir_rate == dr && d.worst_mis_for_gust == worst_mis;
    say("  constants: angle %s, rate %s, worst misalignment %g/%g/%g/%g -> %s", direction_label(d.dir_angle).c_str(),
        direction_label(d.dir_rate).c_str(), d.worst_mis_for_gust[0], d.worst_mis_for_gust[1], d.worst_mis_for_gust[2],
        d.worst_mis_for_gust[3], same ? "same" : "DIFFERENT");
    ok = ok && same;
  }
  say("W %s (constants equal the scan)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ D: gain rule
bool step_design(const std::filesystem::path& dir) {
  say("== D: gain-rule scan (gust-blind command, reference aero, sizing directions, no gimbal or thruster "
      "limits, tau as decided) ==");
  struct Variant {
    const char* name;
    std::vector<std::string> s;
    double kappa, wn_min, zeta, iratio;
  };
  const std::vector<Variant> vars = {{"base_config rule", {}, 3, 2, 0.7, 0.25},
                                     {"kappa 2", {"kappa=2"}, 2, 2, 0.7, 0.25},
                                     {"kappa 2.5", {"kappa=2.5"}, 2.5, 2, 0.7, 0.25},
                                     {"kappa 3", {"kappa=3"}, 3, 2, 0.7, 0.25},
                                     {"kappa 4", {"kappa=4"}, 4, 2, 0.7, 0.25},
                                     {"wn_min 1.5", {"wn_min=1.5"}, 3, 1.5, 0.7, 0.25},
                                     {"wn_min 2.5", {"wn_min=2.5"}, 3, 2.5, 0.7, 0.25},
                                     {"zeta 0.5", {"zeta=0.5"}, 3, 2, 0.5, 0.25},
                                     {"zeta 1.0", {"zeta=1.0"}, 3, 2, 1.0, 0.25},
                                     {"integral 0 (PD)", {"iratio=0"}, 3, 2, 0.7, 0.0},
                                     {"integral 0.15", {"iratio=0.15"}, 3, 2, 0.7, 0.15},
                                     {"integral 0.4", {"iratio=0.4"}, 3, 2, 0.7, 0.4}};
  // design plant of A at max q (nominal flight), for the margins of each variant
  FlightConfig ca = job_config({"A", {}, ""});
  ca.log_dt = -1;
  Flight fa(ca, shared_world());
  while (fa.state().t < decided("A").gust_start - 1e-9) fa.step_frame();
  fa.force_schedule_update();
  fa.step_frame();
  const PlantCoefficients pa = fa.plant_coefficients();
  const ControlDesign& base = ca.ctl;
  say("A at max q (t %.2f s): It %.4g kg m2, M_alpha %.4g N m/rad, M_delta %.4g N m/rad, c %.4g N m s/rad, "
      "sqrt(M_alpha/It) %.3f rad/s; base rule kappa %.2g, wn_min %.2g, zeta %.2g, integral %.2g; tau %.4f s",
      fa.state().t, pa.it, pa.m_alpha, pa.m_delta, pa.c_damp, std::sqrt(pa.m_alpha / pa.it), base.wn_aero_ratio,
      base.wn_min, base.zeta, base.integral_ratio, ca.gimbal.tau);
  std::vector<Job> jobs;
  std::vector<std::pair<std::size_t, std::string>> lab;
  for (const std::string rk : {"A", "B"})
    for (std::size_t v = 0; v < vars.size(); ++v)
      for (const Direction& d : decided(rk).sizing()) {
        Job j{rk, base_settings(rk), ""};
        add(j.settings, kGimbalUnlimited);
        add(j.settings, kRcsUnlimited);
        add(j.settings, direction_settings(d));
        add(j.settings, vars[v].s);
        jobs.push_back(j);
        lab.push_back({v, rk});
      }
  const auto res = run_parallel(jobs);
  Csv csv(dir / "d_design_scan.csv",
          "rocket,variant,err_out_deg,t_err_out,err_win_deg,err_gust,err_ignition,alpha_maxq,gimbal_max_deg,"
          "gimbal_rate_max_dps,p3_min,pass,wn_maxq_A,p3_maxq_A,phase_margin_A_deg,delay_margin_A_s,gain_low_A");
  say("| rocket | variant | max err outside windows (t) | gust | after ignitions | alpha max q | gimbal max | "
      "gimbal rate max | min p3 | pass | A max q: wn, p3, phase margin, delay margin, gain may fall to |");
  say("|---|---|---|---|---|---|---|---|---|---|---|");
  for (const std::string rk : {"A", "B"})
    for (std::size_t v = 0; v < vars.size(); ++v) {
      MetricMap worst;
      bool pass = true;
      double t_err = 0;
      for (std::size_t k = 0; k < jobs.size(); ++k) {
        if (lab[k].first != v || lab[k].second != rk) continue;
        const auto& m = res[k];
        pass = pass && get(m, "pass") == 1.0;
        for (const char* key : {"err_out", "err_win", "err_gust", "err_ignition", "alpha_maxq", "gimbal_max",
                                "gimbal_rate_max"}) {
          if (!worst.count(key) || get(m, key) > worst[key]) {
            worst[key] = get(m, key);
            if (std::string(key) == "err_out") t_err = get(m, "t_err_out");
          }
        }
        if (!worst.count("p3_min") || get(m, "p3_min") < worst["p3_min"]) worst["p3_min"] = get(m, "p3_min");
      }
      const Variant& V = vars[v];
      ControlDesign cd = base;
      cd.wn_aero_ratio = V.kappa;
      cd.wn_min = V.wn_min;
      const double wn = design_wn(cd, pa);
      const PitchGains g = design_pitch(pa, wn, V.zeta, ca.gimbal.tau, V.iratio);
      const Margins mg = loop_margins(pa.m_alpha / pa.it, -pa.c_damp / pa.it, pa.m_delta / pa.it, g, ca.gimbal.tau,
                                      0.5 * ca.control_dt);
      say("| %s | %s | %.3f (%.1f s) | %.3f | %.3f | %.2f | %.2f | %.1f | %.2f | %s | %.2f, %.2f, %.1f°, %.3f s, %.2f |",
          rk.c_str(), V.name, worst["err_out"], t_err, worst["err_gust"], worst["err_ignition"], worst["alpha_maxq"],
          worst["gimbal_max"], worst["gimbal_rate_max"], worst["p3_min"], pass ? "PASS" : "FAIL", g.wn, g.p3, mg.pm_deg,
          mg.delay_margin, mg.gm_low);
      csv.row({worst["err_out"], t_err, worst["err_win"], worst["err_gust"], worst["err_ignition"], worst["alpha_maxq"],
               worst["gimbal_max"], worst["gimbal_rate_max"], worst["p3_min"], pass ? 1.0 : 0.0, g.wn, g.p3, mg.pm_deg,
               mg.delay_margin, mg.gm_low},
              rk + ",\"" + V.name + "\"");
    }
  say("");
  return true;
}

// ------------------------------------------------------------------ T: actuator time constant
bool step_tau(const std::filesystem::path& dir) {
  say("== T: gimbal actuator time constant [가정]: largest tau passing every case x sizing direction "
      "(gimbal and thrusters unlimited, p3 rule), then / margin ==");
  Csv csv(dir / "t_tau_search.csv", kSearchHeader);
  std::vector<std::string> extra = kGimbalUnlimited;
  add(extra, kRcsUnlimited);
  std::vector<SearchItem> items =
      case_items("tau", rules::kTauBracket[0], rules::kTauBracket[1], extra, &Decided::sizing);
  const auto v = bisect(items, rules::kSearchIterations, csv);
  print_items(items, v, "s");
  bool ok = brackets_ok(items);
  for (const std::string rk : {"A", "B"}) {
    double worst = 1e9;
    std::string which;
    for (std::size_t i = 0; i < items.size(); ++i)
      if (items[i].rocket == rk && v[i] < worst) worst = v[i], which = items[i].label;
    const double tau = worst / rules::kTauMargin;
    say("Rocket %s: limiting %s, tau_max %.4f s -> tau = tau_max / %.2g = %.4f s (constant used: %.4f s)", rk.c_str(),
        which.c_str(), worst, rules::kTauMargin, tau, decided(rk).tau);
    ok = ok && close(decided(rk).tau, tau, 0.01);
  }
  say("T %s (search brackets confirmed; constant within 1 %% of the result)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ G, H, S: gimbal limits
bool step_gimbal(const std::filesystem::path& dir) {
  say("== G: theta_min = smallest gimbal angle passing every case x sizing direction (rate and thrusters "
      "unlimited) ==");
  Csv csv(dir / "g_gimbal_angle_search.csv", kSearchHeader);
  std::vector<std::string> extra = {"gimbal_rate=1e9"};
  add(extra, kRcsUnlimited);
  std::vector<SearchItem> items =
      case_items("gimbal_deg", rules::kAngleBracketDeg[0], rules::kAngleBracketDeg[1], extra, &Decided::angle_dirs);
  const auto v = bisect(items, rules::kSearchIterations, csv);
  print_items(items, v, "deg");
  bool ok = brackets_ok(items);
  for (const std::string rk : {"A", "B"}) {
    double worst = 0;
    std::string which;
    for (std::size_t i = 0; i < items.size(); ++i)
      if (items[i].rocket == rk && v[i] > worst) worst = v[i], which = items[i].label;
    say("Rocket %s: theta_min %.4f deg (limiting %s); constant used %.4f deg", rk.c_str(), worst, which.c_str(),
        decided(rk).theta_min_deg);
    ok = ok && close(decided(rk).theta_min_deg, worst, 0.002);
  }
  say("G %s", verdict(ok));
  say("");
  return ok;
}

bool step_gimbal_rate(const std::filesystem::path& dir) {
  say("== H: r_min = smallest gimbal rate passing every case x sizing direction (angle and thrusters "
      "unlimited) ==");
  Csv csv(dir / "h_gimbal_rate_search.csv", kSearchHeader);
  std::vector<std::string> extra = {"gimbal_deg=1e9"};
  add(extra, kRcsUnlimited);
  std::vector<SearchItem> items =
      case_items("gimbal_rate", rules::kRateBracketDps[0], rules::kRateBracketDps[1], extra, &Decided::rate_dirs);
  const auto v = bisect(items, rules::kSearchIterations, csv);
  print_items(items, v, "deg/s");
  bool ok = brackets_ok(items);
  for (const std::string rk : {"A", "B"}) {
    double worst = 0;
    std::string which;
    for (std::size_t i = 0; i < items.size(); ++i)
      if (items[i].rocket == rk && v[i] > worst) worst = v[i], which = items[i].label;
    say("Rocket %s: r_min %.4f deg/s (limiting %s); constant used %.4f deg/s", rk.c_str(), worst, which.c_str(),
        decided(rk).rate_min_dps);
    ok = ok && close(decided(rk).rate_min_dps, worst, 0.002);
  }
  say("H %s", verdict(ok));
  say("");
  return ok;
}

bool step_gimbal_pair(const std::filesystem::path& dir) {
  say("== S: joint margin: smallest s >= 1 for which (s theta_min, s r_min) passes every case x sizing "
      "direction (thrusters unlimited); decided = margin x s_min (theta_min, r_min) ==");
  Csv csv(dir / "s_gimbal_pair_search.csv", kSearchHeader);
  std::vector<SearchItem> items = case_items("gimbal_pair", rules::kJointScaleMax, rules::kJointScaleMin,
                                             kRcsUnlimited, &Decided::sizing);
  for (SearchItem& s : items) {
    s.theta_min = decided(s.rocket).theta_min_deg;
    s.rate_min = decided(s.rocket).rate_min_dps;
  }
  // s = 1 first: items passing there have s_min = 1 (s >= 1 by rule)
  std::vector<Job> jobs;
  for (const SearchItem& s : items) jobs.push_back({s.rocket, item_settings(s, rules::kJointScaleMin), ""});
  const auto r1 = run_parallel(jobs);
  std::vector<SearchItem> rest;
  std::vector<std::size_t> rest_idx;
  std::vector<double> v(items.size(), rules::kJointScaleMin);
  for (std::size_t i = 0; i < items.size(); ++i) {
    search_row(csv, items[i], -1, rules::kJointScaleMin, r1[i]);
    if (get(r1[i], "pass") == 1.0) {
      items[i].pass_end = rules::kJointScaleMin;
      items[i].pass_tested = true;
      items[i].pass_m = r1[i];
      items[i].fail_tested = true;  // no failing end below s = 1 is needed
    } else {
      items[i].fail_tested = true;
      items[i].fail_m = r1[i];
      rest.push_back(items[i]);
      rest_idx.push_back(i);
    }
  }
  say("  s = 1: %zu of %zu items pass", items.size() - rest.size(), items.size());
  if (!rest.empty()) {
    const auto vr = bisect(rest, rules::kJointSearchIterations, csv);
    for (std::size_t k = 0; k < rest.size(); ++k) {
      items[rest_idx[k]] = rest[k];
      v[rest_idx[k]] = vr[k];
    }
  }
  print_items(items, v, "");
  bool ok = brackets_ok(items);
  for (const std::string rk : {"A", "B"}) {
    double worst = rules::kJointScaleMin;
    std::string which = "(all pass at the smallest s)";
    for (std::size_t i = 0; i < items.size(); ++i)
      if (items[i].rocket == rk && v[i] > worst) worst = v[i], which = items[i].label;
    const Decided& d = decided(rk);
    say("Rocket %s: s_min %.4f (limiting %s) -> angle %.4f deg, rate %.4f deg/s (constants: s_min %.4f, angle %.4f deg, "
        "rate %.4f deg/s)",
        rk.c_str(), worst, which.c_str(), rules::kGimbalMargin * worst * d.theta_min_deg,
        rules::kGimbalMargin * worst * d.rate_min_dps, d.s_min,
        d.gimbal_deg, d.gimbal_rate_dps);
    ok = ok && close(d.s_min, worst, 0.002);
  }
  say("S %s", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ R: thruster torques
bool step_rcs(const std::filesystem::path& dir) {
  say("== R: thruster torques per stage [가정] (smallest value passing every case x sizing direction with the "
      "decided gimbal values, then x margin) ==");
  say("Pitch/yaw thrusters act only while no engine burns. Roll is sized with a separate case [가정]: roll rate "
      "%g deg/s at lift-off and after every separation (reference disturbances, angle-sizing direction).",
      rules::kRollSizingRateDps);
  Csv csv(dir / "r_rcs_search.csv", kSearchHeader);
  std::vector<SearchItem> items;
  for (const std::string rk : {"A", "B"}) {
    const int n = rocket_by_name(rk).n_stages();
    for (int k = 1; k < n; ++k)
      for (const Direction& d : decided(rk).sizing())
        for (const CaseDef& c : flight_cases()) {
          SearchItem s;
          s.rocket = rk;
          s.label = c.name + "@" + direction_label(d) + "/stage" + std::to_string(k + 1);
          s.settings = base_settings(rk);
          add(s.settings, c.settings);
          add(s.settings, direction_settings(d));
          s.key = "rcs_py" + std::to_string(k);
          s.pass_end = rules::kRcsPitchYawBracket[0];
          s.fail_end = rules::kRcsPitchYawBracket[1];
          items.push_back(s);
        }
    for (int k = 0; k < n; ++k) {
      SearchItem s;
      s.rocket = rk;
      s.label = "roll_sizing@" + direction_label(decided(rk).dir_angle) + "/stage" + std::to_string(k + 1);
      s.settings = base_settings(rk);
      add(s.settings, direction_settings(decided(rk).dir_angle));
      s.settings.push_back("roll0=" + fmt("%g", rules::kRollSizingRateDps));
      s.settings.push_back("sep_roll=" + fmt("%g", rules::kRollSizingRateDps));
      s.key = "rcs_roll" + std::to_string(k);
      s.pass_end = rules::kRcsRollBracket[0];
      s.fail_end = rules::kRcsRollBracket[1];
      items.push_back(s);
    }
  }
  const auto v = bisect(items, rules::kSearchIterations, csv);
  print_items(items, v, "N m");
  bool ok = brackets_ok(items);
  for (const std::string rk : {"A", "B"}) {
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
        ok = ok && close(used, dec, 0.02);
      }
  }
  say("R %s (brackets confirmed; constants equal margin x the search results within 2%%)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ F: final check
bool step_flights(const std::filesystem::path& dir) {
  say("== F1/F2: decided values, 12 cases x 4 gust directions (misalignment azimuth = the worst one found in W "
      "for that gust direction), all judged ==");
  say("Criteria: finite state and all planned events; design pole p3 > 0; attitude error <= %g deg, <= %g deg for "
      "%g s after each separation / re-ignition; alpha <= %g deg where q >= %g q_max [가정]; no gimbal saturation "
      "(either axis at the stop or rate-limited, gaps < %g s bridged [가정]) longer than %g s. Thruster saturation "
      "is reported, not judged [가정].",
      rules::kMaxAttitudeErrorDeg, rules::kWindowAttitudeErrorDeg, rules::kWindowS, rules::kMaxAlphaDeg,
      rules::kMaxQRegionFraction, rules::kSaturationGapBridgeS, rules::kMaxSaturationS);
  const auto& gaz = rules::kGustDirectionsDeg;
  std::vector<Job> jobs;
  std::vector<std::string> labels;
  for (const std::string rk : {"A", "B"}) {
    const Decided& d = decided(rk);
    for (std::size_t gi = 0; gi < gaz.size(); ++gi)
      for (const CaseDef& c : flight_cases()) {
        const Direction dd{gaz[gi], d.worst_mis_for_gust[gi]};
        Job j{rk, base_settings(rk), ""};
        add(j.settings, c.settings);
        add(j.settings, direction_settings(dd));
        if (c.name == "reference" && dd == d.dir_angle) {
          j.settings.push_back("log_dt=0.1");
          j.log_file = (dir / (std::string(rk == "A" ? "f1" : "f2") + "_reference_" + rk + ".csv")).string();
        }
        jobs.push_back(j);
        labels.push_back(rk + "," + c.name + "," + direction_label(dd));
      }
  }
  const std::size_t n_judged = jobs.size();
  struct Var {
    const char* name;
    std::vector<std::string> s;
  };
  const std::vector<Var> vars = {{"command_sees_gust", {"cmd_gust=1"}},
                                 {"cna_plus35", {"cna=1.35"}},
                                 {"cp_forward_1D_and_cna_plus20", {"cp=-1", "cna=1.2"}},
                                 {"sep_rate_negative", {"sep_py=-2"}},
                                 {"no_disturbance", {"gust=0", "misalign=0", "sep_py=0"}},
                                 {"roll_sizing_case", {"roll0=" + fmt("%g", rules::kRollSizingRateDps),
                                                       "sep_roll=" + fmt("%g", rules::kRollSizingRateDps)}},
                                 {"control_period_2ms", {"control_dt=0.002"}},
                                 {"gain_schedule_every_1ms", {"schedule_dt=0.001"}},
                                 {"all_variable_mass_terms_off", {"jet=0", "idot=0"}},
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
      add(j.settings, direction_settings(decided(rk).dir_angle));
      add(j.settings, v.s);
      jobs.push_back(j);
      labels.push_back(rk + ",variant:" + v.name + "," + direction_label(decided(rk).dir_angle));
    }
  }
  const auto res = run_parallel(jobs);
  auto ref_index = [&](const std::string& rk) {
    for (std::size_t r = 0; r < n_judged; ++r)
      if (labels[r] == rk + ",reference," + direction_label(decided(rk).dir_angle)) return r;
    return std::size_t(0);
  };
  auto pos_diff = [&](std::size_t i) {
    const std::size_t r = ref_index(labels[i].substr(0, 1));
    return std::sqrt(std::pow(get(res[i], "rx") - get(res[r], "rx"), 2) +
                     std::pow(get(res[i], "ry") - get(res[r], "ry"), 2) +
                     std::pow(get(res[i], "rz") - get(res[r], "rz"), 2));
  };
  Csv csv(dir / "f_flights.csv",
          "rocket,case,direction,pass,pass_attitude,pass_alpha,pass_saturation,finite,events_ok,p3_ok,p3_min,"
          "err_out_deg,t_err_out_s,err_win_deg,t_err_win_s,err_stage1,err_gust,err_ignition,err_upper,alpha_maxq_deg,"
          "alpha_atm_deg,q_max_pa,t_q_max_s,sat_max_s,t_sat_max_s,sat_total_s,gimbal_max_deg,gimbal_rate_max_dps,"
          "rcs_sat_s,coriolis_ratio,added_mass_ratio,added_inertia_ratio,q_fairing_pa,apogee_km,perigee_km,"
          "final_alt_km,cpu_s,end_pos_diff_vs_reference_m");
  bool ok = true;
  int fails = 0;
  say("| rocket, case, direction | err outside (t) | err in windows (t) | alpha max-q | longest sat (start) | gimbal max | "
      "gimbal rate max | end position vs reference [m] | verdict |");
  say("|---|---|---|---|---|---|---|---|---|");
  for (std::size_t i = 0; i < jobs.size(); ++i) {
    const auto& m = res[i];
    const bool pass = get(m, "pass") == 1.0;
    if (i < n_judged && !pass) ok = false, ++fails;
    say("| %s | %.3f (%.1f) | %.3f (%.1f) | %.2f | %.3f (%.1f) | %.2f | %.1f | %.4g | %s%s%s |", labels[i].c_str(),
        get(m, "err_out"), get(m, "t_err_out"), get(m, "err_win"), get(m, "t_err_win"), get(m, "alpha_maxq"),
        get(m, "sat_max"), get(m, "t_sat_max"), get(m, "gimbal_max"), get(m, "gimbal_rate_max"), pos_diff(i),
        pass ? "PASS" : "FAIL", pass ? "" : ": ", why_fail(m).c_str());
    csv.row({pass ? 1.0 : 0.0, get(m, "pass_att"), get(m, "pass_alpha"), get(m, "pass_sat"), get(m, "finite"),
             get(m, "events_ok"), get(m, "p3_ok"), get(m, "p3_min"), get(m, "err_out"), get(m, "t_err_out"),
             get(m, "err_win"), get(m, "t_err_win"), get(m, "err_stage1"), get(m, "err_gust"), get(m, "err_ignition"),
             get(m, "err_upper"), get(m, "alpha_maxq"), get(m, "alpha_atm"), get(m, "q_max"), get(m, "t_q_max"),
             get(m, "sat_max"), get(m, "t_sat_max"), get(m, "sat_total"), get(m, "gimbal_max"),
             get(m, "gimbal_rate_max"), get(m, "rcs_sat"), get(m, "coriolis"), get(m, "added_mass"),
             get(m, "added_inertia"), get(m, "q_fairing"), get(m, "apogee") / 1e3, get(m, "perigee") / 1e3,
             get(m, "final_alt") / 1e3, get(m, "cpu"), pos_diff(i)},
            labels[i]);
  }
  for (const std::string rk : {"A", "B"}) {
    const std::size_t i = ref_index(rk);
    say("%s reference: mass-flow Coriolis force / thrust max %.2e; added air mass / rocket mass max %.2e; added air "
        "pitch inertia / It max %.2e; q at fairing separation %.3f Pa; one ascent %.1f s CPU (parallel load)",
        rk.c_str(), get(res[i], "coriolis"), get(res[i], "added_mass"), get(res[i], "added_inertia"),
        get(res[i], "q_fairing"), get(res[i], "cpu"));
  }
  // aero vs variable-mass ("jet") pitch damping along the reference flights
  for (const std::string rk : {"A", "B"}) {
    const std::string file = (dir / (std::string(rk == "A" ? "f1" : "f2") + "_reference_" + rk + ".csv")).string();
    std::ifstream in(file);
    std::string line;
    std::getline(in, line);
    say("%s pitch damping [N m s/rad]: aero = -dM/dq of the plant model (q terms only), jet = mdot (l_e^2 + "
        "R_e^2/4), Idot = Idot_t (negative), net variable-mass = jet + Idot",
        rk.c_str());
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
      if (had_ratio && t_first < 0 && prev_ratio >= 1 && ratio < 1) t_first = t;
      if (had_ratio && t >= decided(rk).gust_start && t_back < 0 && prev_ratio < 1 && ratio >= 1) t_back = t;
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
  say("F1/F2 %s (%d of %zu judged flights fail; variants are reported, not judged)", verdict(ok), fails, n_judged);
  say("");
  return ok;
}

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
  say("== N1: integration step 1 ms vs 0.5 ms (control period 1 ms in both; reference case, angle-sizing "
      "direction) ==");
  bool ok = true;
  std::vector<Job> jobs;
  for (const std::string rk : {"A", "B"})
    for (const char* dt : {"0.001", "0.0005"}) {
      Job j{rk, base_settings(rk), ""};
      add(j.settings, direction_settings(decided(rk).dir_angle));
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
    const bool same = get(a, "pass") == get(b, "pass") && get(a, "pass_att") == get(b, "pass_att") &&
                      get(a, "pass_alpha") == get(b, "pass_alpha") && get(a, "pass_sat") == get(b, "pass_sat");
    const bool pass = de <= rules::kN1MaxErrorDiffDeg && same;
    ok = ok && pass;
    say("Rocket %s: max |difference| attitude error %.2e deg, alpha %.2e deg, gimbal %.2e deg (%zu common samples "
        "at 10 ms); end of flight position %.3e m, velocity %.3e m/s; max error %.4f / %.4f deg, alpha %.3f / %.3f "
        "deg, longest saturation %.3f / %.3f s, verdicts %s / %s; CPU %.1f / %.1f s -> %s",
        rk.c_str(), de, da, dg, n, dr, dv, get(a, "err_out"), get(b, "err_out"), get(a, "alpha_maxq"),
        get(b, "alpha_maxq"), get(a, "sat_max"), get(b, "sat_max"), get(a, "pass") == 1 ? "PASS" : "FAIL",
        get(b, "pass") == 1 ? "PASS" : "FAIL", get(a, "cpu"), get(b, "cpu"), verdict(pass));
    csv.row({de, da, dg, dr, dv, get(a, "err_out"), get(b, "err_out"), get(a, "cpu"), get(b, "cpu")}, rk);
    std::filesystem::remove(jobs[2 * r].log_file);
    std::filesystem::remove(jobs[2 * r + 1].log_file);
  }
  say("N1 %s (criterion: same-time attitude error difference <= %g deg and identical verdicts)", verdict(ok),
      rules::kN1MaxErrorDiffDeg);
  say("");
  return ok;
}

}  // namespace fts::d3

namespace fts::d3 {
// ------------------------------------------------------------------ BX: bracket-check self-test
bool test_bracket_check(const std::filesystem::path& dir) {
  say("== BX: bisection bracket confirmation (one iteration; a correct and a deliberately wrong bracket) ==");
  Csv csv(dir / "bx_bracket_check.csv", kSearchHeader);
  std::vector<std::string> base = base_settings("A");
  add(base, direction_settings(decided("A").dir_angle));
  add(base, {"gimbal_rate=1e9"});
  add(base, kRcsUnlimited);
  SearchItem good, bad;
  good.rocket = bad.rocket = "A";
  good.settings = bad.settings = base;
  good.key = bad.key = "gimbal_deg";
  good.label = "correct bracket [15 pass, 0.1 fail]";
  good.pass_end = 15.0;
  good.fail_end = 0.1;
  bad.label = "wrong bracket [0.5 'pass', 0.1 fail]";
  bad.pass_end = 0.5;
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
