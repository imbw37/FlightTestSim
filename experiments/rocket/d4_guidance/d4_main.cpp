// D4 automatic-guidance experiment program (SPEC.md in this folder). Phase 1: guidance code,
// verification tests and the reference flights.
//
//   d4_guidance [results_dir] [--only NAME[,NAME...]] [--jobs N] [--set k=v ...]
//   d4_guidance --run MISSION [--set k=v ...]     one ascent (plan + 6DOF), prints a METRICS line
//   d4_guidance --plan MISSION [--set k=v ...]    planner only
//
// NAME: tests V1 V2 V3 V4 V5 V7 V8 (no 6DOF), R1-R5 (regression tests of the phase-1 review
// findings), R6 (reduction switch on a real mission, planner + 6DOF), V13 V14 V15 (planner +
// 6DOF), REF (reference flights: planner + 6DOF; V5, V6, V8,
// V11, V12 measured on them), V10 (the reference flights again at 0.5 ms). Without --only:
// everything except V10. --set applies to the REF / V10 flights.
// MISSION: A500, A1200, B400, BGTO; R400, RGTO (test rocket); A800x1500; suffix @<payload kg>.
// Exit status: 0 = every verdict PASS, 4 = a verdict FAIL or a step ended with an error,
// 1 = program error, 2 = bad option.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <fstream>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include "missions.hpp"
#include "report.hpp"
#include "tests_d4.hpp"

#ifndef D4_RESULTS_DIR
#define D4_RESULTS_DIR "results"
#endif

namespace fs = std::filesystem;
using namespace fts::d4;
using fts::d3::max_keep_nan;
using fts::d3::say;
using fts::d3::verdict;

namespace {
// V15: 1.1 x the planner capability of A500. Planner remaining 191.003 kg at 300 kg and 10.477 kg at
// 500 kg (phase-1b runs): linear, M_max 511.6 kg -> 510 kg (5 kg units, SPEC 9.9) -> 1.1 x 510 = 561 kg.
constexpr double kDepletionPayload = 561;
std::string g_exe = "d4_guidance";
int g_jobs = 0;

std::string metrics_line(const MetricMap& m) {
  std::string out = "METRICS";
  char b[160];
  for (const auto& [k, v] : m) {
    std::snprintf(b, sizeof b, " %s=%.17g", k.c_str(), v);
    out += b;
  }
  return out;
}
MetricMap parse_metrics(const std::string& l) {
  MetricMap m;
  std::istringstream ss(l.substr(7));
  std::string kv;
  while (ss >> kv) {
    const auto eq = kv.find('=');
    if (eq != std::string::npos) m[kv.substr(0, eq)] = std::strtod(kv.substr(eq + 1).c_str(), nullptr);
  }
  return m;
}

struct Job {
  std::string mission;
  std::vector<std::string> settings;
  std::string log;  // report lines go here
};

// Runs each job as a child process (NRLMSISE-00 is single-threaded). A child without a METRICS
// line or with a non-zero status makes this throw.
std::vector<MetricMap> run_parallel(const std::vector<Job>& jobs) {
  int n = g_jobs > 0 ? g_jobs : static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
  std::vector<MetricMap> out(jobs.size());
  std::atomic<std::size_t> next{0};
  std::mutex mu;
  std::vector<std::string> failed;
  auto worker = [&] {
    for (;;) {
      const std::size_t i = next++;
      if (i >= jobs.size()) return;
      std::string cmd = "\"" + g_exe + "\" --run " + jobs[i].mission;
      for (const auto& s : jobs[i].settings) cmd += " --set " + s;
      FILE* p = popen(cmd.c_str(), "r");
      if (!p) {
        std::lock_guard<std::mutex> lk(mu);
        failed.push_back(cmd + " (could not start)");
        continue;
      }
      char line[65536];
      MetricMap m;
      std::string text;
      while (std::fgets(line, sizeof line, p)) {
        std::string l(line);
        if (l.rfind("METRICS", 0) == 0) {
          while (!l.empty() && (l.back() == '\n' || l.back() == '\r')) l.pop_back();
          m = parse_metrics(l);
        } else {
          text += l;
        }
      }
      const int status = pclose(p);
      out[i] = m;
      if (!jobs[i].log.empty()) std::ofstream(jobs[i].log) << text;
      if (m.empty() || status != 0) {
        std::lock_guard<std::mutex> lk(mu);
        failed.push_back(cmd + " (exit status " + std::to_string(status) + (m.empty() ? ", no METRICS line)" : ")"));
      }
    }
  };
  std::vector<std::thread> th;
  for (int k = 0; k < n; ++k) th.emplace_back(worker);
  for (auto& t : th) t.join();
  if (!failed.empty()) {
    std::string msg = std::to_string(failed.size()) + " flight(s) failed:";
    for (const auto& f : failed) msg += "\n  " + f;
    throw std::runtime_error(msg);
  }
  return out;
}

double get(const MetricMap& m, const char* k) {
  auto it = m.find(k);
  return it == m.end() ? std::nan("") : it->second;
}
double get0(const MetricMap& m, const char* k) {  // 0 if absent (e.g. no second cutoff)
  auto it = m.find(k);
  return it == m.end() ? 0.0 : it->second;
}
// |f - target| from the plan-1 elements at every cutoff of the planner and the 6DOF (V5)
double v5_worst(const MetricMap& m) {
  return max_keep_nan({std::fabs(get0(m, "p_v5_1")), std::fabs(get0(m, "p_v5_2")), std::fabs(get0(m, "f_v5_1")),
                       std::fabs(get0(m, "f_v5_2"))});
}

// SPEC appendix A.2/A.3 numbers (V12): remaining, stage-1 burnout time/alt/speed/fpa, losses,
// first cutoff time.
struct AppA {
  const char* mission;
  double theta, psi, remaining, t_sep1, alt_sep1_km, v_sep1, fpa_sep1, t_cut1, burn2, dv2;
  double ideal, pressure, drag, gravity, steering, bias;
};
const AppA kAppA[] = {
    {"A500", 2.853, 46.99, 191.9, 155.1, 71.9, 3437, 17.6, 409.7, 2.0, 85, 9146, 74, 95, 1386, 16, -3556.6},
    {"B400", 2.304, 47.27, 1368.3, 147.1, 59.6, 2784, 17.6, 553.3, 5.1, 57, 9112, 74, 38, 1411, 43, -5859.3},
    {"BGTO", 2.838, 86.43, 1042.7, 147.1, 64.2, 3098, 17.9, 572.2, 0, 0, 11422, 73, 39, 1451, 144, 0},
};

bool step_ref(const fs::path& dir, const std::vector<std::string>& extra, bool half_step) {
  say(half_step ? "== V10: reference flights at 0.5 ms (planner + 6DOF) =="
                : "== REF: reference flights (planner + 6DOF), baseline settings of SPEC 9.4 ==");
  std::vector<Job> jobs;
  for (const auto& m : reference_missions()) {
    Job j{m, extra, (dir / ((half_step ? "v10_" : "ref_") + m + ".log")).string()};
    if (half_step) j.settings.push_back("dt=0.0005"), j.settings.push_back("hcoast=0.0005");
    jobs.push_back(j);
  }
  const std::vector<MetricMap> r = run_parallel(jobs);
  {
    std::ofstream csv(dir / (half_step ? "v10_flights.csv" : "ref_flights.csv"));
    csv << "mission,key,value\n";
    csv.precision(17);
    for (std::size_t k = 0; k < jobs.size(); ++k)
      for (const auto& [key, v] : r[k]) csv << jobs[k].mission << ',' << key << ',' << v << '\n';
  }
  bool ok = true;
  if (half_step) {
    // compare with the 1 ms results stored by REF
    std::ifstream in(dir / "ref_flights.csv");
    std::map<std::string, MetricMap> base;
    std::string line;
    std::getline(in, line);
    while (std::getline(in, line)) {
      const auto a = line.find(','), b = line.rfind(',');
      if (a == std::string::npos || a == b) continue;
      base[line.substr(0, a)][line.substr(a + 1, b - a - 1)] = std::strtod(line.substr(b + 1).c_str(), nullptr);
    }
    double we = std::nan(""), wi = std::nan("");
    bool have = !base.empty();
    if (have) we = 0, wi = 0;
    for (std::size_t k = 0; k < jobs.size(); ++k) {
      const MetricMap& b0 = base[jobs[k].mission];
      const double de = std::fabs(get(r[k], "f_de") - get(b0, "f_de"));
      const double di = std::fabs(get(r[k], "f_di_deg") - get(b0, "f_di_deg"));
      we = max_keep_nan(we, de);
      wi = max_keep_nan(wi, di);
      say("  %-6s 0.5 ms vs 1 ms: delta-a %+.4f / %+.4f m, delta-e %.3e / %.3e (diff %.2e), delta-i %+.6f / %+.6f deg "
          "(diff %.2e), remaining %.3f / %.3f kg, cpu %.0f s",
          jobs[k].mission.c_str(), get(r[k], "f_da"), get(b0, "f_da"), get(r[k], "f_de"), get(b0, "f_de"), de,
          get(r[k], "f_di_deg"), get(b0, "f_di_deg"), di, get(r[k], "f_remaining"), get(b0, "f_remaining"),
          get(r[k], "f_cpu"));
    }
    ok = we <= 1e-5 && wi <= 1e-4;
    say("  largest difference: e %.2e (criterion 1e-5), i %.2e deg (criterion 1e-4): %s", we, wi, verdict(ok));
    say("");
    return ok;
  }
  // ---------------------------------------------------------------- tables
  auto row = [&](const char* label, const char* fmt, const char* key, double scale = 1.0) {
    std::string s = std::string("  ") + label;
    s.resize(36, ' ');
    for (std::size_t k = 0; k < jobs.size(); ++k) {
      char b[64];
      std::snprintf(b, sizeof b, fmt, get(r[k], key) * scale);
      std::string c(b);
      if (c.size() < 16) c.insert(0, 16 - c.size(), ' ');
      s += c;
    }
    say("%s", s.c_str());
  };
  {
    std::string h = "  ";
    h.resize(36, ' ');
    for (const auto& j : jobs) {
      std::string c = j.mission;
      c.insert(0, 16 - c.size(), ' ');
      h += c;
    }
    say("%s", h.c_str());
  }
  say("  -- planner (3DOF)");
  row("theta_k [deg]", "%.4f", "p_theta_deg");
  row("psi [deg]", "%.4f", "p_psi_deg");
  row("Sigma_I [deg]", "%.4f", "p_sigma_deg");
  row("remaining [kg]", "%.3f", "p_remaining");
  row("apogee bias [m]", "%.1f", "p_bias");
  row("first cutoff [s]", "%.3f", "p_t_cut1");
  row("re-ignition [s]", "%.3f", "p_t_ig");
  row("final cutoff [s]", "%.3f", "p_t_cut2");
  row("second-burn dv [m/s]", "%.3f", "pg_dv2");
  row("second burn [s]", "%.4f", "p_burn2");
  row("delta-a [m]", "%+.4f", "p_da");
  row("delta-e", "%+.3e", "p_de");
  row("delta-i [deg]", "%+.6f", "p_di_deg");
  row("radius error [m]", "%+.3f", "p_dr");
  row("flight-path angle [deg]", "%+.6f", "p_fpa_deg");
  row("PEG calls", "%.0f", "pg_calls");
  row("PEG flags", "%.0f", "pg_flags");
  row("largest rho [m/s]", "%.3g", "pg_max_rho");
  row("pre-iteration passes", "%.0f", "pg_pre_it");
  row("1st converged pred. cut [s]", "%.3f", "pg_tcut_pred_first");
  row("f decreases (armed steps)", "%.0f", "pg_decreases");
  row("|f - target| cut 1 [m]", "%.2e", "p_fres1");
  row("|f - target| cut 2 [m]", "%.2e", "p_fres2");
  row("mass check (rel.)", "%.1e", "p_mass_check_rel");
  row("planner flights", "%.0f", "p_flights");
  row("planning cpu [s]", "%.1f", "p_cpu");
  row("one planner flight cpu [s]", "%.2f", "p_cpu_flight");
  say("  -- 6DOF");
  row("reached", "%.0f", "f_reached");
  row("remaining [kg]", "%.3f", "f_remaining");
  row("first cutoff [s]", "%.3f", "fg_t_cut1");
  row("re-ignition [s]", "%.3f", "fg_t_ig");
  row("final cutoff [s]", "%.3f", "fg_t_cut2");
  row("second-burn dv [m/s]", "%.3f", "fg_dv2");
  row("second burn [s]", "%.4f", "f_burn2");
  row("delta-a [m]", "%+.4f", "f_da");
  row("delta-e", "%+.3e", "f_de");
  row("delta-i [deg]", "%+.6f", "f_di_deg");
  row("radius error [m]", "%+.3f", "f_dr");
  row("flight-path angle [deg]", "%+.6f", "f_fpa_deg");
  row("PEG start q [Pa]", "%.1f", "fg_q_start");
  row("PEG calls", "%.0f", "fg_calls");
  row("PEG flags", "%.0f", "fg_flags");
  row("PEG failures", "%.0f", "fg_failures");
  row("largest rho [m/s]", "%.3g", "fg_max_rho");
  row("pre-iteration passes", "%.0f", "fg_pre_it");
  row("t_go increase [s]", "%.3f", "fg_max_tgo_up");
  row("1st converged pred. cut [s]", "%.3f", "fg_tcut_pred_first");
  row("pred. cutoff min [s]", "%.3f", "fg_tcut_pred_min");
  row("pred. cutoff max [s]", "%.3f", "fg_tcut_pred_max");
  row("f decreases (armed frames)", "%.0f", "fg_decreases");
  row("  last decrease at t [s]", "%.3f", "fg_t_last_decrease");
  row("program -> PEG angle [deg]", "%.3f", "f_ang_prog_peg_deg");
  row("max command rate PEG [deg/s]", "%.3f", "f_max_rate_cmd_dps");
  row("|f - target| cut 1 [m]", "%.2e", "f_fres1");
  row("|f - target| cut 2 [m]", "%.2e", "f_fres2");
  row("err outside windows [deg]", "%.3f", "f_err_out_deg");
  row("  at t [s]", "%.1f", "f_t_err_out");
  row("err in windows [deg]", "%.3f", "f_err_win_deg");
  row("err after ignitions [deg]", "%.3f", "f_err_ign_deg");
  row("alpha q>=0.8qmax [deg]", "%.3f", "f_alpha_maxq_deg");
  row("q_max [kPa]", "%.2f", "f_q_max", 1e-3);
  row("longest saturation [s]", "%.3f", "f_sat_max");
  row("gimbal max [deg]", "%.3f", "f_gimbal_max_deg");
  row("gimbal rate max [deg/s]", "%.3f", "f_gimbal_rate_max_dps");
  row("phase margin min [deg]", "%.1f", "f_pm_min");
  row("gain reduction min [dB]", "%.2f", "f_gr_min");
  row("gain increase min [dB]", "%.2f", "f_gi_min");
  row("orbit a excursion [m]", "%.1f", "f_orbit_da");
  row("orbit e excursion", "%.2e", "f_orbit_de");
  row("mass check (rel.)", "%.1e", "f_mass_check_rel");
  row("6DOF cpu [s]", "%.1f", "f_cpu");
  // ---------------------------------------------------------------- verdicts
  say("  -- verdicts");
  double wacc = 0, wres = 0, wmass = 0;
  bool all_reached = true, d3_ok = true, conv_ok = true, no_red = true;
  for (std::size_t k = 0; k < jobs.size(); ++k) {
    const MetricMap& m = r[k];
    const bool acc = std::fabs(get(m, "f_da")) <= 1000 && std::fabs(get(m, "f_de")) <= 0.001 &&
                     std::fabs(get(m, "f_di_deg")) <= 0.01;
    wacc = max_keep_nan(wacc, std::fabs(get(m, "f_da")));
    const bool reached = get(m, "f_reached") == 1 && get(m, "p_ok") == 1;
    all_reached = all_reached && reached && acc;
    const bool d3 = get(m, "f_pass_att") == 1 && get(m, "f_pass_alpha") == 1 && get(m, "f_pass_sat") == 1 &&
                    get(m, "f_pass_margins") == 1 && get(m, "f_finite") == 1 && get(m, "f_events_ok") == 1 &&
                    get(m, "f_p3_ok") == 1;
    d3_ok = d3_ok && d3;
    const bool conv = get(m, "fg_failed") == 0 && get(m, "pg_failed") == 0 && get(m, "p_ok") == 1;
    conv_ok = conv_ok && conv;
    wres = max_keep_nan(wres, v5_worst(m));
    if (!(get(m, "pg_reductions") == 0 && get(m, "fg_reductions") == 0)) no_red = false;
    wmass = max_keep_nan(wmass, max_keep_nan(std::fabs(get(m, "f_mass_check_rel")), std::fabs(get(m, "p_mass_check_rel"))));
    say("  %-6s accuracy (1 km, 0.001, 0.01 deg): %s; D3 criteria: %s; convergence: %s", jobs[k].mission.c_str(),
        verdict(acc && reached), verdict(d3), verdict(conv));
  }
  const bool v5 = wres <= 0.1, v8 = wmass <= 1e-9;
  say("  V5 (planner and 6DOF, plan-1 elements): largest |f - target| at the cutoffs %.2e m (criterion 0.1 m): %s",
      wres, verdict(v5));
  say("  V8 (planner and 6DOF flights): largest relative mass difference %.2e (criterion 1e-9): %s", wmass, verdict(v8));
  say("  V13 (reference missions): stage reductions planner / 6DOF all zero: %s", verdict(no_red));
  // V6
  say("  V6 (measured; [가정] criterion velocity direction 0.2 deg, speed 0.2 %%):");
  for (std::size_t k = 0; k < jobs.size(); ++k) {
    const MetricMap& m = r[k];
    const bool within = get(m, "v6_dvdir_sep1_deg") <= 0.2 && std::fabs(get(m, "v6_dspeed_sep1_rel")) <= 0.002;
    say("    %-6s stage-1 separation: time %+.4f s, position %.1f m, altitude %+.1f m, velocity direction %.4f deg, "
        "speed %+.4f %%; applied command vs table %.4f deg: %s",
        jobs[k].mission.c_str(), get(m, "v6_dt_sep1"), get(m, "v6_dr_sep1"), get(m, "v6_dalt_sep1"),
        get(m, "v6_dvdir_sep1_deg"), 100 * get(m, "v6_dspeed_sep1_rel"), get(m, "f_table_cmd_diff_deg"),
        within ? "within" : "OUTSIDE");
  }
  // V11
  say("  V11 (measured): planning cpu / one planner flight / 6DOF cpu / PEG calls");
  for (std::size_t k = 0; k < jobs.size(); ++k)
    say("    %-6s %.1f s / %.2f s / %.1f s / %.0f calls (6DOF)", jobs[k].mission.c_str(), get(r[k], "p_cpu"),
        get(r[k], "p_cpu_flight"), get(r[k], "f_cpu"), get(r[k], "fg_calls"));
  // V12
  say("  V12 (appendix A vs this planner): [가정] criterion remaining difference <= 1 %% of the last-stage propellant");
  bool v12 = true;
  for (const AppA& a : kAppA) {
    std::size_t k = 0;
    while (k < jobs.size() && jobs[k].mission != a.mission) ++k;
    if (k == jobs.size()) continue;
    const MetricMap& m = r[k];
    const double d = get(m, "p_remaining") - a.remaining, lim = 0.01 * get(m, "p_last_prop");
    const bool okk = std::fabs(d) <= lim;
    v12 = v12 && okk;
    say("    %-6s theta %.3f / %.3f deg, psi %.2f / %.2f deg, remaining %.1f / %.1f kg (diff %+.1f, limit %.1f): %s",
        a.mission, get(m, "p_theta_deg"), a.theta, get(m, "p_psi_deg"), a.psi, get(m, "p_remaining"), a.remaining, d,
        lim, verdict(okk));
    say("           stage-1 burnout %.1f / %.1f s, %.1f / %.1f km, %.0f / %.0f m/s, fpa %.2f / %.1f deg; first cutoff "
        "%.1f / %.1f s; burn 2 %.2f / %.1f s, %.1f / %.0f m/s; bias %.0f / %.0f m",
        get(m, "p_t_sep1"), a.t_sep1, get(m, "p_alt_sep1") / 1e3, a.alt_sep1_km, get(m, "p_v_sep1"), a.v_sep1,
        get(m, "p_fpa_sep1_deg"), a.fpa_sep1, get(m, "p_t_cut1"), a.t_cut1, get(m, "p_burn2"), a.burn2,
        get(m, "pg_dv2"), a.dv2, get(m, "p_bias"), a.bias);
    say("           losses ideal %.0f / %.0f, pressure %.1f / %.0f, drag %.1f / %.0f, gravity %.1f / %.0f, steering "
        "%.1f / %.0f m/s",
        get(m, "p_loss_ideal"), a.ideal, get(m, "p_loss_pressure"), a.pressure, get(m, "p_loss_drag"), a.drag,
        get(m, "p_loss_gravity"), a.gravity, get(m, "p_loss_steering"), a.steering);
  }
  say("  V12: %s", verdict(v12));
  ok = all_reached && d3_ok && conv_ok && v5 && v8 && v12 && no_red;
  say("  REF: accuracy %s, D3 criteria %s, convergence %s, V5 %s, V8 %s, V12 %s", verdict(all_reached), verdict(d3_ok),
      verdict(conv_ok), verdict(v5), verdict(v8), verdict(v12));
  say("");
  return ok;
}

// ---------------------------------------------------------------- phase 1b steps (SPEC 11 revision 1)
bool accurate(const MetricMap& m, const char* p) {
  const std::string s(p);
  return std::fabs(get(m, (s + "da").c_str())) <= 1000 && std::fabs(get(m, (s + "de").c_str())) <= 0.001 &&
         std::fabs(get(m, (s + "di_deg").c_str())) <= 0.01;
}

void flight_lines(const std::string& label, const MetricMap& m) {
  say("  %s", label.c_str());
  say("    planner: %s, remaining %.3f kg, da %+.4f m, de %+.2e, di %+.6f deg, cut stage %.0f, calls ending reduced "
      "%.0f, t_go at freeze %.4f / %.4f s, late %.0f, failed %.0f, flags %.0f, max rho %.3g",
      get(m, "p_ok") == 1 ? "ok" : "FAILED", get(m, "p_remaining"), get(m, "p_da"), get(m, "p_de"),
      get(m, "p_di_deg"), get(m, "pg_cut_stage1") + 1, get(m, "pg_calls_reduced"), get(m, "pg_tgo_freeze1"),
      get(m, "pg_tgo_freeze2"), get(m, "pg_cut_late"), get(m, "pg_failed"), get(m, "pg_flags"), get(m, "pg_max_rho"));
  if (m.count("f_reached") == 0) {
    say("    6DOF: not flown");
    return;
  }
  say("    6DOF: %s%s, remaining %.3f kg, da %+.4f m, de %+.2e, di %+.6f deg, hp/ha %.1f/%.1f km, cut stage %.0f, calls "
      "ending reduced %.0f, t_go at freeze %.4f / %.4f s, late %.0f, failed %.0f, flags %.0f, max rho %.3g",
      get(m, "f_reached") == 1 ? "reached" : "NOT reached", get(m, "f_depleted") == 1 ? " (propellant depleted)" : "",
      get(m, "f_remaining"), get(m, "f_da"), get(m, "f_de"), get(m, "f_di_deg"), get(m, "f_hp_km"), get(m, "f_ha_km"),
      get(m, "fg_cut_stage1") + 1, get(m, "fg_calls_reduced"), get(m, "fg_tgo_freeze1"), get(m, "fg_tgo_freeze2"),
      get(m, "fg_cut_late"), get(m, "fg_failed"), get(m, "fg_flags"), get(m, "fg_max_rho"));
  say("    V5 %.2e m; D3: attitude %.0f (err %.3f / %.3f deg), alpha %.0f (%.3f deg), saturation %.0f (%.3f s), margins "
      "%.0f (PM %.1f deg, GR %.2f dB); events D3 %.0f / D4 %.0f; cpu plan %.0f s, 6DOF %.0f s",
      v5_worst(m), get(m, "f_pass_att"), get(m, "f_err_out_deg"), get(m, "f_err_win_deg"), get(m, "f_pass_alpha"),
      get(m, "f_alpha_maxq_deg"), get(m, "f_pass_sat"), get(m, "f_sat_max"), get(m, "f_pass_margins"),
      get(m, "f_pm_min"), get(m, "f_gr_min"), get(m, "f_events_ok"), get(m, "f_events_d4"), get(m, "p_cpu"),
      get(m, "f_cpu"));
}

void write_csv(const fs::path& file, const std::vector<std::string>& labels, const std::vector<MetricMap>& r) {
  std::ofstream csv(file);
  csv << "label,key,value\n";
  csv.precision(17);
  for (std::size_t k = 0; k < r.size(); ++k)
    for (const auto& [key, v] : r[k]) csv << labels[k] << ',' << key << ',' << v << '\n';
}

bool step_v13(const fs::path& dir) {
  say("== V13: stage reduction, test rocket (B with stage 3 of 500 kg propellant, 300 kg dry), payload 0.5 t ==");
  std::vector<Job> jobs = {{"R400@500", {}, (dir / "v13_R400.log").string()},
                           {"RGTO@500", {}, (dir / "v13_RGTO.log").string()}};
  const std::vector<MetricMap> r = run_parallel(jobs);
  write_csv(dir / "v13_flights.csv", {"R400@500", "RGTO@500"}, r);
  bool ok = true;
  for (std::size_t k = 0; k < jobs.size(); ++k) {
    const MetricMap& m = r[k];
    flight_lines(jobs[k].mission, m);
    const bool pass = get(m, "p_ok") == 1 && get(m, "f_reached") == 1 && accurate(m, "p_") && accurate(m, "f_") &&
                      get(m, "pg_failed") == 0 && get(m, "fg_failed") == 0 && get(m, "pg_cut_stage1") == 1 &&
                      get(m, "fg_cut_stage1") == 1 && v5_worst(m) <= 0.1 && get(m, "f_events_d4") == 1;
    ok = ok && pass;
    say("    reduction to stage 2, accuracy, no failure, V5, D4 events: %s (D3 criteria reported only)", verdict(pass));
  }
  say("  V13 (test rocket): %s; the reference missions are checked in REF", verdict(ok));
  say("");
  return ok;
}

bool step_v14(const fs::path& dir) {
  say("== V14: freeze timing, T_g 2 s with T_freeze 2 s and 1 s, reference missions ==");
  std::vector<Job> jobs;
  std::vector<std::string> labels;
  for (double tf : {2.0, 1.0})
    for (const auto& mname : reference_missions()) {
      char b[64];
      std::snprintf(b, sizeof b, "%s tg2 tf%.0f", mname.c_str(), tf);
      labels.push_back(b);
      jobs.push_back({mname, {"tg=2", "tfreeze=" + std::to_string(tf)},
                      (dir / ("v14_" + mname + "_tf" + std::to_string(static_cast<int>(tf)) + ".log")).string()});
    }
  const std::vector<MetricMap> r = run_parallel(jobs);
  write_csv(dir / "v14_flights.csv", labels, r);
  bool ok = true;
  for (std::size_t k = 0; k < jobs.size(); ++k) {
    const MetricMap& m = r[k];
    const double tf = k < 4 ? 2.0 : 1.0;
    flight_lines(labels[k], m);
    auto in = [&](const char* key) {
      const double v = get(m, key);
      return v > tf - 0.1 && v <= tf;
    };
    bool pass = in("pg_tgo_freeze1") && in("fg_tgo_freeze1") && get(m, "pg_cut_late") == 0 && get(m, "fg_cut_late") == 0;
    // second burn: frozen at the ignition when t_b2 <= T_freeze (t_go = t_b2), else per frame
    for (const char* p : {"pg_", "fg_"}) {
      const std::string s(p);
      if (get0(m, (s + "t_freeze2").c_str()) > 0 && get(m, (s + "tb2_pred").c_str()) > tf)
        pass = pass && in((s + "tgo_freeze2").c_str());
    }
    const bool acc = accurate(m, "p_") && accurate(m, "f_") && get(m, "pg_failed") == 0 && get(m, "fg_failed") == 0;
    ok = ok && pass;
    say("    freeze window (T_freeze - 0.1, T_freeze], no late cutoff: %s; accuracy and no failure (reported): %s",
        verdict(pass), verdict(acc));
  }
  say("  V14: %s", verdict(ok));
  say("");
  return ok;
}

bool step_v15(const fs::path& dir, double depletion_payload) {
  say("== V15: paths not flown in phase 1 (planner and 6DOF) ==");
  struct C {
    const char* label;
    std::string mission;
    std::vector<std::string> set;
    bool depletion;
  };
  char pay[64];
  std::snprintf(pay, sizeof pay, "A500@%.0f", depletion_payload);
  const std::vector<C> cases = {{"fairing known (B400)", "B400", {"fknown=1"}, false},
                                {"q_PEG 0.01 kPa (B400)", "B400", {"qpeg=10"}, false},
                                {"gravity prediction N (A500)", "A500", {"grav=1"}, false},
                                {"south solution (A500)", "A500", {"south=1"}, false},
                                {"h_coast 50 ms (A1200)", "A1200", {"hcoast=0.05"}, false},
                                // the theta_k window is about 0.3 deg wide (appendix A.8: 0.35 deg), narrower
                                // than the 0.5 deg scan: a finer scan for this path only
                                {"PEG from stage-3 ignition (B400; scan 1.3-2.4 deg, 0.05 deg)", "B400",
                                 {"pegstage=3", "scan_lo=1.3", "scan_hi=2.4", "scan_step=0.05"}, false},
                                {"elliptic 800 x 1500 km (A)", "A800x1500", {}, false},
                                {"propellant depletion (A500, payload 1.1 x capability)", pay, {}, true}};
  std::vector<Job> jobs;
  std::vector<std::string> labels;
  for (std::size_t k = 0; k < cases.size(); ++k) {
    jobs.push_back({cases[k].mission, cases[k].set, (dir / ("v15_" + std::to_string(k) + ".log")).string()});
    labels.push_back(cases[k].label);
  }
  const std::vector<MetricMap> r = run_parallel(jobs);
  write_csv(dir / "v15_flights.csv", labels, r);
  bool ok = true;
  for (std::size_t k = 0; k < jobs.size(); ++k) {
    const MetricMap& m = r[k];
    flight_lines(labels[k], m);
    bool pass;
    if (cases[k].depletion) {
      pass = get(m, "p_remaining") < 0 && get(m, "f_depleted") == 1 && std::isfinite(get(m, "f_t_end")) &&
             get(m, "f_finite") == 1;
      say("    planner predicts a shortage (%.1f kg), the 6DOF runs out and ends with the orbit reached: %s",
          get(m, "p_remaining"), verdict(pass));
    } else {
      pass = get(m, "p_ok") == 1 && get(m, "f_reached") == 1 && accurate(m, "p_") && accurate(m, "f_") &&
             get(m, "pg_failed") == 0 && get(m, "fg_failed") == 0;
      say("    accuracy and no failure: %s", verdict(pass));
    }
    ok = ok && pass;
  }
  say("  V15: %s", verdict(ok));
  say("");
  return ok;
}

// R6: the reduction switch on a real mission (test rocket, GTO, theta_k fixed 2.8 deg), payload
// stepped across the point where the plan changes from cutting stage 3 to cutting stage 2;
// planner and 6DOF: accuracy, flags, failures, continuity of J.
bool step_r6(const fs::path& dir) {
  say("== R6: reduction switch, test rocket RGTO, theta_k 2.8 deg, payload 314-322 kg (planner and 6DOF) ==");
  std::vector<Job> jobs;
  std::vector<std::string> labels;
  for (double p = 314; p <= 322 + 1e-9; p += 0.5) {
    char b[64];
    std::snprintf(b, sizeof b, "RGTO@%.1f", p);
    labels.push_back(b);
    jobs.push_back({b, {"theta=2.8", "orbit=0"}, (dir / (std::string("r6_") + b + ".log")).string()});
  }
  const std::vector<MetricMap> r = run_parallel(jobs);
  write_csv(dir / "r6_flights.csv", labels, r);
  bool ok = true;
  double jp_prev = std::nan(""), jf_prev = std::nan(""), max_dp = 0, max_df = 0;
  for (std::size_t k = 0; k < jobs.size(); ++k) {
    const MetricMap& m = r[k];
    const bool pass = get(m, "p_ok") == 1 && get(m, "f_reached") == 1 && accurate(m, "p_") && accurate(m, "f_") &&
                      get(m, "pg_failed") == 0 && get(m, "fg_failed") == 0;
    ok = ok && pass;
    say("  %s: planner cut stage %.0f, J %.3f kg, da %+.4f m, reduced/held calls %.0f/%.0f, flags %.0f, max rho %.3g, "
        "failed %.0f | 6DOF cut stage %.0f, J %.3f kg, da %+.4f m, de %.2e, di %+.6f, reduced/held %.0f/%.0f, flags "
        "%.0f, failed %.0f: %s",
        labels[k].c_str(), get(m, "pg_cut_stage1") + 1, get(m, "p_remaining"), get(m, "p_da"),
        get(m, "pg_calls_reduced"), get(m, "pg_calls_held"), get(m, "pg_flags"), get(m, "pg_max_rho"),
        get(m, "pg_failed"), get(m, "fg_cut_stage1") + 1, get(m, "f_remaining"), get(m, "f_da"), get(m, "f_de"),
        get(m, "f_di_deg"), get(m, "fg_calls_reduced"), get(m, "fg_calls_held"), get(m, "fg_flags"),
        get(m, "fg_failed"), verdict(pass));
    if (!std::isnan(jp_prev)) {
      max_dp = max_keep_nan(max_dp, std::fabs(get(m, "p_remaining") - jp_prev));
      max_df = max_keep_nan(max_df, std::fabs(get(m, "f_remaining") - jf_prev));
    }
    jp_prev = get(m, "p_remaining");
    jf_prev = get(m, "f_remaining");
  }
  say("  continuity: largest change of J between neighbouring payloads (0.5 kg apart): planner %.3f kg, 6DOF %.3f kg",
      max_dp, max_df);
  say("  R6: %s", verdict(ok));
  say("");
  return ok;
}
}  // namespace

int main(int argc, char** argv) {
  fs::path dir = D4_RESULTS_DIR;
  {
    std::error_code ec;
    const fs::path self = fs::canonical("/proc/self/exe", ec);
    g_exe = ec ? fs::absolute(argv[0]).string() : self.string();
  }
  std::set<std::string> only;
  std::vector<std::string> extra;
  const char* usage =
      "usage: d4_guidance [results_dir] [--only NAME[,NAME...]] [--jobs N] [--set k=v ...]\n"
      "       d4_guidance --run|--plan MISSION [--set k=v ...]\n";
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--mmax" && i + 1 < argc) {
        // planner capability M_max (SPEC 9.9): payload with J = 0 (secant on the payload, each point
        // a full plan with the theta_k search), rounded down to 5 kg (A) / 50 kg (B)
        const Mission m = mission_by_name(argv[++i]);
        RunSettings s;
        s.sixdof = false;
        for (int k = i + 1; k < argc; ++k)
          if (std::string(argv[k]) == "--set" && k + 1 < argc) apply_run_setting(s, argv[++k]);
        const double p_nom = s.payload >= 0 ? s.payload : m.payload, unit = m.rocket == "A" ? 5.0 : 50.0;
        auto J = [&](double p) {
          RunSettings t = s;
          t.payload = p;
          const MetricMap r = run_mission(m, t);
          const double j = r.at("p_ok") == 1 ? r.at("p_remaining") : std::nan("");
          std::printf("  payload %.3f kg: J %.4f kg\n", p, j);
          std::fflush(stdout);
          return j;
        };
        double p0 = p_nom, j0 = J(p0), p1 = p0 + j0 / 0.9, j1 = J(p1);
        int n = 2;
        for (; n < 8 && std::fabs(j1) > 0.2; ++n) {
          const double p2 = p1 - j1 * (p1 - p0) / (j1 - j0);
          p0 = p1, j0 = j1, p1 = p2, j1 = J(p1);
        }
        double mm = std::floor(p1 / unit) * unit, jm = J(mm);
        ++n;
        while (!(jm >= 0) && mm > 0) mm -= unit, jm = J(mm), ++n;
        std::printf("METRICS m_max=%.17g j_at_mmax=%.17g p_zero=%.17g plans=%d\n", mm, jm, p1, n);
        return 0;
      } else if (a == "--batch" && i + 2 < argc) {
        // generic batch: each line "label mission k=v ..." -> parallel ascents, CSV of all metrics
        std::ifstream in(argv[++i]);
        const fs::path out = argv[++i];
        std::vector<Job> jobs;
        std::vector<std::string> labels;
        std::string line;
        while (std::getline(in, line)) {
          std::istringstream ss(line);
          std::string label, mission, kv;
          if (!(ss >> label >> mission) || label[0] == '#') continue;
          Job j{mission, {}, (out.parent_path() / ("log_" + label + ".txt")).string()};
          while (ss >> kv) j.settings.push_back(kv);
          for (const auto& kvs : j.settings) {
            RunSettings probe;
            apply_run_setting(probe, kvs);
          }
          jobs.push_back(j);
          labels.push_back(label);
        }
        for (int k = i + 1; k < argc; ++k)
          if (std::string(argv[k]) == "--jobs" && k + 1 < argc) g_jobs = std::atoi(argv[++k]);
        std::vector<MetricMap> r;
        try {
          r = run_parallel(jobs);
        } catch (const std::exception& e) {
          std::fprintf(stderr, "d4_guidance --batch: %s\n", e.what());
          return 3;
        }
        write_csv(out, labels, r);
        for (std::size_t k = 0; k < jobs.size(); ++k) flight_lines(labels[k] + " (" + jobs[k].mission + ")", r[k]);
        std::ofstream(out.string() + ".txt") << fts::d3::summary_text();
        return 0;
      } else if ((a == "--run" || a == "--plan") && i + 1 < argc) {
        const Mission m = mission_by_name(argv[++i]);
        RunSettings s;
        if (a == "--plan") s.sixdof = false;
        for (int k = i + 1; k < argc; ++k)
          if (std::string(argv[k]) == "--set" && k + 1 < argc) apply_run_setting(s, argv[++k]);
        std::vector<std::string> rep;
        const MetricMap mm = run_mission(m, s, &rep);
        for (const auto& l : rep) std::printf("%s\n", l.c_str());
        std::printf("%s\n", metrics_line(mm).c_str());
        return 0;
      } else if (a == "--jobs" && i + 1 < argc) {
        g_jobs = std::atoi(argv[++i]);
      } else if (a == "--only" && i + 1 < argc) {
        std::stringstream ss(argv[++i]);
        std::string item;
        while (std::getline(ss, item, ',')) only.insert(item);
      } else if (a == "--set" && i + 1 < argc) {
        extra.push_back(argv[++i]);
        RunSettings probe;
        apply_run_setting(probe, extra.back());  // reject unknown keys early
      } else if (a == "-h" || a == "--help") {
        std::fputs(usage, stdout);
        return 0;
      } else if (!a.empty() && a[0] == '-') {
        std::fprintf(stderr, "d4_guidance: unknown option %s\n%s", a.c_str(), usage);
        return 2;
      } else {
        dir = a;
      }
    }
  } catch (const std::invalid_argument& e) {
    std::fprintf(stderr, "d4_guidance: %s\n", e.what());
    return 2;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "d4_guidance: %s\n", e.what());
    return 1;
  }
  auto want = [&](const char* n) { return only.empty() ? std::string(n) != "V10" : only.count(n) > 0; };
  fs::create_directories(dir);
  std::string verdicts;
  bool any_fail = false;
  auto record = [&](const char* n, bool ok) {
    if (!ok) any_fail = true;
    verdicts += std::string(verdicts.empty() ? "" : ", ") + n + " " + verdict(ok);
  };
  auto guarded = [&](const char* n, const std::function<bool()>& f) {
    if (!want(n)) return;
    bool ok = false;
    try {
      ok = f();
    } catch (const std::exception& e) {
      say("%s FAILED WITH AN ERROR: %s", n, e.what());
      say("");
    }
    record(n, ok);
  };
  try {
    say("D4 automatic-guidance experiment (SPEC.md), phase 1");
    say("");
    std::vector<double> resid, mass;
    guarded("V1", [] { return test_v1(); });
    guarded("V2", [] { return test_v2(); });
    // V5 and V8 use the V3/V4 flights
    bool v3 = false, v4 = false;
    const bool need34 = want("V3") || want("V4") || want("V5") || want("V8");
    if (need34) {
      try {
        v3 = test_v3(&resid, &mass);
        v4 = test_v4(&resid, &mass);
      } catch (const std::exception& e) {
        say("V3/V4 FAILED WITH AN ERROR: %s", e.what());
      }
    }
    if (want("V3")) record("V3", v3);
    if (want("V4")) record("V4", v4);
    guarded("V5", [&] { return test_v5(resid); });
    guarded("V7", [] { return test_v7(); });
    guarded("V8", [&] { return test_v8(mass); });
    guarded("R1", [] { return test_r1(); });
    guarded("R2", [] { return test_r2(); });
    guarded("R3", [] { return test_r3(); });
    guarded("R4", [] { return test_r4(); });
    guarded("R5", [] { return test_r5(); });
    guarded("R6", [&] { return step_r6(dir); });
    guarded("V13", [&] { return step_v13(dir); });
    guarded("V14", [&] { return step_v14(dir); });
    guarded("V15", [&] { return step_v15(dir, kDepletionPayload); });
    guarded("REF", [&] { return step_ref(dir, extra, false); });
    guarded("V10", [&] { return step_ref(dir, extra, true); });
    say("== Verdicts ==");
    say("%s", verdicts.c_str());
    std::string name = "summary.txt";
    if (!only.empty()) {
      name = "summary";
      for (const auto& o : only) name += "_" + o;
      name += ".txt";
    }
    std::ofstream(dir / name) << fts::d3::summary_text();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "d4_guidance: %s\n", e.what());
    return 1;
  }
  return any_fail ? 4 : 0;
}
