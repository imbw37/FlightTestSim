#include "experiment.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "report.hpp"
#include "rules.hpp"

#ifndef FTS_DATA_DIR
#define FTS_DATA_DIR "data"
#endif

namespace fts::d3 {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;
}

const World& shared_world() {
  static std::unique_ptr<World> w = [] {
    WorldConfig c;
    c.gravity_file = std::string(FTS_DATA_DIR) + "/gravity/EGM2008_120.gfc";
    return std::make_unique<World>(c);
  }();
  return *w;
}

Disturbances reference_disturbances(double gust_start) {
  Disturbances d;
  d.misalign_angle = rules::kMisalignDeg * kDeg;
  d.misalign_azimuth = rules::kDefaultMisalignAzDeg * kDeg;
  d.sep_rate = {rules::kSepRateRollDps * kDeg, rules::kSepRatePitchYawDps * kDeg, rules::kSepRatePitchYawDps * kDeg};
  d.gust_speed = rules::kGustPeakMps;
  d.gust_duration = rules::kGustDurationS;
  d.gust_start = gust_start;
  d.gust_azimuth = rules::kDefaultGustAzDeg * kDeg;
  return d;
}

namespace {
std::vector<Direction> unique_dirs(std::vector<Direction> first, const std::vector<Direction>& more) {
  for (const Direction& d : more)
    if (std::find(first.begin(), first.end(), d) == first.end()) first.push_back(d);
  return first;
}
}  // namespace

std::vector<Direction> Decided::sizing() const { return unique_dirs({dir_angle, dir_rate}, dir_extra); }
std::vector<Direction> Decided::angle_dirs() const {
  return rules::kAngleSearchAllDirections ? sizing() : unique_dirs({dir_angle}, dir_extra);
}
std::vector<Direction> Decided::rate_dirs() const {
  return rules::kRateSearchAllDirections ? sizing() : unique_dirs({dir_rate}, dir_extra);
}

std::vector<std::string> direction_settings(const Direction& d) {
  char a[64], b[64];
  std::snprintf(a, sizeof a, "gust_az=%g", d.gust_az_deg);
  std::snprintf(b, sizeof b, "misalign_az=%g", d.mis_az_deg);
  return {a, b};
}

std::string direction_label(const Direction& d) {
  char b[64];
  std::snprintf(b, sizeof b, "g%g/m%g", d.gust_az_deg, d.mis_az_deg);
  return b;
}

const Decided& decided(const std::string& rocket) {
  // Decided values (RESULTS.md). The steps W, K, Q, T, G, H, S, R print their results and
  // check these constants against them.
  static const Decided a = [] {
    Decided d;
    d.kick_deg = 1.6892;
    d.gust_start = 61.54;
    d.dir_angle = {90, 90};
    d.dir_rate = {0, 180};
    d.worst_mis_for_gust = {180, 90, 0, 270};
    d.tau = 0.0729;
    d.rcs_py = {0.0, 108.5, 0.0};     // stage-1 pitch/yaw thrusters are never used
    d.rcs_roll = {276.5, 25.5, 0.0};
    d.gimbal_deg = rules::kGimbalMargin * d.s_min * d.theta_min_deg;
    d.gimbal_rate_dps = rules::kGimbalMargin * d.s_min * d.rate_min_dps;
    return d;
  }();
  static const Decided b = [] {
    Decided d;
    d.kick_deg = 1.5160;
    d.gust_start = 65.34;
    d.dir_angle = {0, 180};
    d.dir_rate = {0, 180};
    d.worst_mis_for_gust = {180, 180, 180, 180};
    d.tau = 0.0669;
    d.rcs_py = {0.0, 13465.3, 2073.6};
    d.rcs_roll = {11556.1, 1597.5, 378.8};
    d.gimbal_deg = rules::kGimbalMargin * d.s_min * d.theta_min_deg;
    d.gimbal_rate_dps = rules::kGimbalMargin * d.s_min * d.rate_min_dps;
    return d;
  }();
  return rocket == "A" ? a : b;
}

FlightConfig base_config(const VehicleSpec& v) {
  FlightConfig c;
  c.vehicle = v;
  const Decided& d = decided(v.name);
  // Common design rule (RESULTS.md): zeta 0.7, wn = max(wn_min, kappa sqrt(M_alpha/It)),
  // integral pole wn/4, thruster PD wn 2 rad/s.
  c.ctl.zeta = 0.7;
  c.ctl.wn_min = 2.0;
  c.ctl.wn_aero_ratio = 3.0;
  c.ctl.integral_ratio = 0.25;
  c.ctl.rcs_wn = 2.0;
  c.ctl.rcs_zeta = 0.7;
  c.gimbal = {d.tau, d.gimbal_rate_dps * kDeg, d.gimbal_deg * kDeg};
  c.rcs.pitch_yaw = d.rcs_py;
  c.rcs.roll = d.rcs_roll;
  c.cmd.kick_angle = d.kick_deg * kDeg;
  return c;
}

void apply_setting(FlightConfig& c, const std::string& kv) {
  const auto eq = kv.find('=');
  if (eq == std::string::npos) throw std::invalid_argument("setting needs key=value: " + kv);
  const std::string k = kv.substr(0, eq);
  const double x = std::stod(kv.substr(eq + 1));
  if (k == "kick") c.cmd.kick_angle = x * kDeg;
  else if (k == "kick_rate") c.cmd.kick_rate = x * kDeg;
  else if (k == "wn_min") c.ctl.wn_min = x;
  else if (k == "kappa") c.ctl.wn_aero_ratio = x;
  else if (k == "iratio") c.ctl.integral_ratio = x;
  else if (k == "zeta") c.ctl.zeta = x;
  else if (k == "tau") c.gimbal.tau = x;
  else if (k == "gimbal_deg") c.gimbal.angle_max = x * kDeg;
  else if (k == "gimbal_rate") c.gimbal.rate_max = x * kDeg;
  else if (k == "rcs_wn") c.ctl.rcs_wn = x;
  else if (k == "rcs_py") for (double& t : c.rcs.pitch_yaw) t = x;
  else if (k == "rcs_roll") for (double& t : c.rcs.roll) t = x;
  else if (k == "rcs_py1") c.rcs.pitch_yaw[1] = x;
  else if (k == "rcs_py2") c.rcs.pitch_yaw[2] = x;
  else if (k == "rcs_py0") c.rcs.pitch_yaw[0] = x;
  else if (k == "cmd_rate") c.cmd.rate_limit = x * kDeg;
  else if (k == "dt") c.dt = x;
  else if (k == "jet") c.jet_damping = x != 0;
  else if (k == "cmd_gust") c.cmd_sees_gust = x != 0;
  else if (k == "idot") c.inertia_rate = x != 0;
  else if (k == "schedule_dt") c.schedule_dt = x;
  else if (k == "rot") c.aero_var.rotary_scale = x;
  else if (k == "cna") c.aero_var.potential_scale = x;
  else if (k == "cp") c.aero_var.cp_shift_m = x * c.vehicle.diameter;
  else if (k == "reff") c.aero_options.crossflow_reynolds_effect = x != 0;
  else if (k == "band") c.aero_options.crossflow_band = x < 0 ? fts::d2::CrossflowBand::Lower
                                                     : (x > 0 ? fts::d2::CrossflowBand::Upper
                                                              : fts::d2::CrossflowBand::Centre);
  else if (k == "fade_end") c.aero_options.reynolds_fade_end_mn = x;
  else if (k == "ref_dist") c.dist = reference_disturbances(x);
  else if (k == "gust_start") c.dist.gust_start = x;
  else if (k == "gust") c.dist.gust_speed = x;
  else if (k == "gust_az") c.dist.gust_azimuth = x * kDeg;
  else if (k == "misalign") c.dist.misalign_angle = x * kDeg;
  else if (k == "misalign_az") c.dist.misalign_azimuth = x * kDeg;
  else if (k == "sep_py") c.dist.sep_rate = {c.dist.sep_rate.x, x * kDeg, x * kDeg};
  else if (k == "sep_roll") c.dist.sep_rate.x = x * kDeg;
  else if (k == "roll0") c.dist.liftoff_roll_rate = x * kDeg;
  else if (k == "restart") c.restart_test = x != 0;
  else if (k == "log_dt") c.log_dt = x;
  else if (k == "control_dt") c.control_dt = x;
  else if (k == "rcs_roll0") c.rcs.roll[0] = x;
  else if (k == "rcs_roll1") c.rcs.roll[1] = x;
  else if (k == "rcs_roll2") c.rcs.roll[2] = x;
  else throw std::invalid_argument("unknown setting " + k);
}

std::string describe(const FlightMetrics& m) {
  char b[1024];
  std::snprintf(b, sizeof b,
                "err max %.3f deg (t %.2f) outside windows, %.3f deg (t %.2f) in windows; q_max %.1f kPa "
                "(t %.1f); alpha max %.2f deg (q >= 0.8 q_max), %.2f deg (q >= 1 kPa); gimbal max %.3f deg, "
                "rate %.2f deg/s; longest saturation %.3f s (t %.1f), total %.2f s; RCS sat %.2f s; "
                "apogee %.1f km, perigee %.1f km, final alt %.1f km; t_end %.1f s; cpu %.1f s",
                m.max_err_outside / kDeg, m.t_max_err_outside, m.max_err_window / kDeg, m.t_max_err_window,
                m.q_max / 1e3, m.t_q_max, m.max_alpha_maxq / kDeg, m.max_alpha_atmos / kDeg, m.max_gimbal / kDeg,
                m.max_gimbal_rate / kDeg, m.max_sat_episode, m.t_max_sat_episode, m.total_sat_time,
                m.max_rcs_sat_episode, m.apogee_alt / 1e3, m.perigee_alt / 1e3, m.final_alt / 1e3, m.t_end, m.cpu_s);
  return b;
}

void print_events(const Flight& f) {
  for (const FlightEvent& e : f.events()) say("    t %8.3f s  %s", e.t, e.what.c_str());
}

void write_log_csv(const std::filesystem::path& file, const Flight& f) {
  Csv csv(file,
          "t_s,alt_m,speed_air_mps,q_pa,mach,alpha_deg,err_deg,err_roll_deg,err_pitch_deg,err_yaw_deg,"
          "gimbal_p_deg,gimbal_y_deg,gimbal_p_cmd_deg,gimbal_y_cmd_deg,mass_kg,s_cg_m,it_kgm2,thrust_n,"
          "c_aero_nms,c_jet_nms,idot_t_kgm2s,coriolis_ratio,rcs_x_nm,rcs_y_nm,rcs_z_nm,wn,kp,kd,"
          "m_alpha_nm,m_delta_nm,lambda_aero,gust_mps,phase,wx_dps,wy_dps,wz_dps,heating_wm2");
  for (const LogRow& r : f.log()) {
    csv.row({r.t, r.alt, r.speed_air, r.q_inf, r.mach, r.alpha / kDeg, r.err / kDeg, r.err_r / kDeg,
             r.err_p / kDeg, r.err_y / kDeg, r.gp / kDeg, r.gy / kDeg, r.gp_cmd / kDeg, r.gy_cmd / kDeg, r.mass,
             r.s_cg, r.it, r.thrust, r.c_aero, r.c_jet, r.idot_t, r.coriolis_ratio, r.rcs_x, r.rcs_y, r.rcs_z,
             r.wn, r.kp, r.kd, r.m_alpha, r.m_delta, r.lambda_aero, r.gust, r.phase, r.wx / kDeg, r.wy / kDeg,
             r.wz / kDeg, r.heating});
  }
}

}  // namespace fts::d3

namespace fts::d3 {

namespace {
std::string& exe_path() {
  static std::string p = "d3_control";
  return p;
}
}  // namespace

void set_executable(const std::string& path) { exe_path() = path; }

int default_jobs() {
  const unsigned n = std::thread::hardware_concurrency();
  return n == 0 ? 2 : static_cast<int>(n);
}

VehicleSpec rocket_by_name(const std::string& name) {
  if (name == "A") return rocket_a();
  if (name == "B") return rocket_b();
  throw std::invalid_argument("unknown rocket " + name);
}

FlightConfig job_config(const Job& j) {
  FlightConfig c = base_config(rocket_by_name(j.rocket));
  for (const std::string& kv : j.settings) apply_setting(c, kv);
  return c;
}

MetricMap metrics_map(const Flight& f) {
  const FlightMetrics& m = f.metrics();
  return {{"err_out", m.max_err_outside / kDeg}, {"t_err_out", m.t_max_err_outside},
          {"err_win", m.max_err_window / kDeg},  {"t_err_win", m.t_max_err_window},
          {"q_max", m.q_max},                    {"t_q_max", m.t_q_max},
          {"alpha_maxq", m.max_alpha_maxq / kDeg}, {"alpha_atm", m.max_alpha_atmos / kDeg},
          {"sat_max", m.max_sat_episode},        {"t_sat_max", m.t_max_sat_episode},
          {"sat_total", m.total_sat_time},       {"gimbal_max", m.max_gimbal / kDeg},
          {"gimbal_rate_max", m.max_gimbal_rate / kDeg}, {"rcs_sat", m.max_rcs_sat_episode},
          {"coriolis", m.max_coriolis_ratio},    {"added_mass", m.max_added_mass_ratio},
          {"added_inertia", m.max_added_inertia_ratio}, {"q_fairing", m.q_at_fairing},
          {"apogee", m.apogee_alt},              {"perigee", m.perigee_alt},
          {"final_alt", m.final_alt},            {"final_speed", m.final_speed},
          {"err_stage1", m.err_stage1 / kDeg},   {"err_gust", m.err_gust / kDeg},
          {"err_ignition", m.err_ignition / kDeg}, {"err_upper", m.err_upper / kDeg},
          {"t_sep1", m.t_sep1},                  {"t_end", m.t_end},
          {"cpu", m.cpu_s},                      {"pass", m.pass() ? 1.0 : 0.0},
          {"pass_att", m.pass_attitude() ? 1.0 : 0.0}, {"pass_alpha", m.pass_alpha() ? 1.0 : 0.0},
          {"pass_sat", m.pass_saturation() ? 1.0 : 0.0},
          {"finite", m.finite ? 1.0 : 0.0}, {"events_ok", m.events_ok ? 1.0 : 0.0},
          {"p3_ok", m.p3_ok ? 1.0 : 0.0}, {"p3_min", m.p3_min},
          {"rx", f.state().r.x}, {"ry", f.state().r.y}, {"rz", f.state().r.z},
          {"vx", f.state().v.x}, {"vy", f.state().v.y}, {"vz", f.state().v.z}};
}

std::string metrics_line(const Flight& f) {
  std::string out = "METRICS";
  char b[96];
  for (const auto& [k, v] : metrics_map(f)) {
    std::snprintf(b, sizeof b, " %s=%.17g", k.c_str(), v);
    out += b;
  }
  return out;
}

std::vector<MetricMap> run_parallel(const std::vector<Job>& jobs, int nproc) {
  if (nproc <= 0) nproc = default_jobs();
  std::vector<MetricMap> out(jobs.size());
  std::atomic<std::size_t> next{0};
  auto worker = [&] {
    for (;;) {
      const std::size_t i = next++;
      if (i >= jobs.size()) return;
      std::string cmd = "\"" + exe_path() + "\" --run " + jobs[i].rocket;
      for (const std::string& s : jobs[i].settings) cmd += " --set " + s;
      if (!jobs[i].log_file.empty()) cmd += " --log \"" + jobs[i].log_file + "\"";
#ifdef _WIN32
      FILE* p = _popen(cmd.c_str(), "r");
#else
      FILE* p = popen(cmd.c_str(), "r");
#endif
      if (!p) continue;
      char line[8192];
      MetricMap m;
      while (std::fgets(line, sizeof line, p)) {
        std::string l(line);
        if (l.rfind("METRICS", 0) != 0) continue;
        std::istringstream ss(l.substr(7));
        std::string kv;
        while (ss >> kv) {
          const auto eq = kv.find('=');
          if (eq != std::string::npos) m[kv.substr(0, eq)] = std::strtod(kv.substr(eq + 1).c_str(), nullptr);
        }
      }
#ifdef _WIN32
      _pclose(p);
#else
      pclose(p);
#endif
      out[i] = m;
    }
  };
  std::vector<std::thread> th;
  for (int k = 0; k < nproc; ++k) th.emplace_back(worker);
  for (auto& t : th) t.join();
  return out;
}

}  // namespace fts::d3
