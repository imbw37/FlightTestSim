#include "experiment.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <fstream>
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

std::string fmtg(double x) {
  char b[64];
  std::snprintf(b, sizeof b, "%.9g", x);
  return b;
}
}  // namespace

const World& shared_world() {
  static std::unique_ptr<World> w = [] {
    WorldConfig c;
    c.gravity_file = std::string(FTS_DATA_DIR) + "/gravity/EGM2008_120.gfc";
    return std::make_unique<World>(c);
  }();
  return *w;
}

std::vector<std::string> combo_settings(const GustCombo& c) {
  return {"gust_shape=" + std::to_string(c.shape), "gust_hb_km=" + fmtg(c.base_km), "gust_az=" + fmtg(c.gust_az_deg),
          "misalign_az=" + fmtg(c.mis_az_deg)};
}

std::string site_label(int shape, double base_km) {
  char b[64];
  std::snprintf(b, sizeof b, "%s@%gkm", rules::kGustShapes.at(shape).name, base_km);
  return b;
}

std::string combo_label(const GustCombo& c) {
  char b[96];
  std::snprintf(b, sizeof b, "%s g%g/m%g", site_label(c.shape, c.base_km).c_str(), c.gust_az_deg, c.mis_az_deg);
  return b;
}

std::vector<GustCombo> Decided::combos() const {
  std::vector<GustCombo> v = {angle_combo};
  if (!(rate_combo == angle_combo)) v.push_back(rate_combo);
  for (const GustCombo& c : extra_combos)
    if (std::find(v.begin(), v.end(), c) == v.end()) v.push_back(c);
  return v;
}

std::vector<std::string> disturbance_settings() { return {"dist=1"}; }

std::vector<std::string> unlimited_settings() {
  return {"gimbal_deg=1e9", "gimbal_rate=1e9", "rcs_py0=1e9", "rcs_py1=1e9", "rcs_py2=1e9",
          "rcs_roll0=1e9", "rcs_roll1=1e9", "rcs_roll2=1e9"};
}

const Decided& decided(const std::string& rocket) {
  // Decided values (RESULTS.md). The steps K, Q, W, D, U, R print their results and check
  // these constants against them.
  static const Decided a = [] {
    Decided d;
    d.kick_deg = 1.4736;
    d.t_max_q = 61.55;
    d.kappa = 2;
    d.angle_combo = {4, 8, 90, 90};   // M300 at 8 km, crosswind, misalignment 90 deg
    d.rate_combo = {2, 8, 90, 180};   // C300 at 8 km, crosswind, misalignment 180 deg
    d.sites = {{4, 8, {180, 90, 0, 270}}, {2, 8, {180, 90, 0, 270}}};
    d.gimbal_deg = 4.6;         // 1.5 x 3.0289 deg (U)
    d.gimbal_rate_dps = 9.8;    // 1.5 x 6.4799 deg/s (U)
    d.rcs_py = {0.0, 144.7, 0.0};  // stage-1 pitch/yaw thrusters are never used (R)
    d.rcs_roll = {289.2, 26.7, 0.0};
    return d;
  }();
  static const Decided b = [] {
    Decided d;
    d.kick_deg = 1.4090;
    d.t_max_q = 65.36;
    d.kappa = 2;
    d.angle_combo = {4, 6, 90, 90};   // M300 at 6 km, crosswind, misalignment 90 deg
    d.rate_combo = {0, 4, 90, 0};     // C60 at 4 km, crosswind, misalignment 0 deg (W at kappa 2)
    d.sites = {{4, 6, {180, 90, 0, 270}}, {0, 4, {180, 90, 0, 270}}};
    d.gimbal_deg = 2.2;         // 1.5 x 1.4444 deg (U)
    d.gimbal_rate_dps = 4.1;    // 1.5 x 2.6983 deg/s (U)
    d.rcs_py = {0.0, 15549.5, 1500.0};  // (R)
    d.rcs_roll = {11556.1, 1597.5, 378.8};
    return d;
  }();
  return rocket == "A" ? a : b;
}

FlightConfig base_config(const VehicleSpec& v) {
  FlightConfig c;
  c.vehicle = v;
  const Decided& d = decided(v.name);
  // Common design rule (RESULTS.md): zeta 0.7, wn = max(wn_min, kappa sqrt(M_alpha/It)),
  // integral pole wn/4, design actuator 0.05 s, thruster PD wn 2 rad/s.
  c.ctl.zeta = 0.7;
  c.ctl.wn_min = 2.0;
  c.ctl.wn_aero_ratio = d.kappa;
  c.ctl.integral_ratio = 0.25;
  c.ctl.design_tau = rules::kActuatorTauS;
  c.ctl.rcs_wn = 2.0;
  c.ctl.rcs_zeta = 0.7;
  c.gimbal = {rules::kActuatorTauS, d.gimbal_rate_dps * kDeg, d.gimbal_deg * kDeg};
  c.rcs.pitch_yaw = d.rcs_py;
  c.rcs.roll = d.rcs_roll;
  c.cmd.kick_angle = d.kick_deg * kDeg;
  c.stage_coast = rules::kStageCoastS;
  return c;
}

void apply_setting(FlightConfig& c, const std::string& kv) {
  const auto eq = kv.find('=');
  if (eq == std::string::npos) throw std::invalid_argument("setting needs key=value: " + kv);
  const std::string k = kv.substr(0, eq);
  const double x = std::strtod(kv.substr(eq + 1).c_str(), nullptr);
  GustSpec& g = c.dist.gust;
  if (k == "kick") c.cmd.kick_angle = x * kDeg;
  else if (k == "kick_rate") c.cmd.kick_rate = x * kDeg;
  else if (k == "wn_min") c.ctl.wn_min = x;
  else if (k == "kappa") c.ctl.wn_aero_ratio = x;
  else if (k == "iratio") c.ctl.integral_ratio = x;
  else if (k == "zeta") c.ctl.zeta = x;
  else if (k == "tau") c.gimbal.tau = x;              // actual actuator only
  else if (k == "design_tau") c.ctl.design_tau = x;   // gain design only
  else if (k == "gimbal_deg") c.gimbal.angle_max = x * kDeg;
  else if (k == "gimbal_rate") c.gimbal.rate_max = x * kDeg;
  else if (k == "rcs_wn") c.ctl.rcs_wn = x;
  else if (k == "rcs_py") for (double& t : c.rcs.pitch_yaw) t = x;
  else if (k == "rcs_roll") for (double& t : c.rcs.roll) t = x;
  else if (k == "rcs_py0") c.rcs.pitch_yaw[0] = x;
  else if (k == "rcs_py1") c.rcs.pitch_yaw[1] = x;
  else if (k == "rcs_py2") c.rcs.pitch_yaw[2] = x;
  else if (k == "rcs_roll0") c.rcs.roll[0] = x;
  else if (k == "rcs_roll1") c.rcs.roll[1] = x;
  else if (k == "rcs_roll2") c.rcs.roll[2] = x;
  else if (k == "cmd_rate") c.cmd.follow.rate_limit = x * kDeg;
  else if (k == "cmd_accel") c.cmd.follow.accel_limit = x * kDeg;
  else if (k == "cmd_gain") c.cmd.follow.gain = x;
  else if (k == "coast") c.stage_coast = x;
  else if (k == "dt") c.dt = x;
  else if (k == "control_dt") c.control_dt = x;
  else if (k == "schedule_dt") c.schedule_dt = x;
  else if (k == "log_dt") c.log_dt = x;
  else if (k == "jet") c.jet_damping = x != 0;
  else if (k == "idot") c.inertia_rate = x != 0;
  else if (k == "cmd_gust") c.cmd_sees_gust = x != 0;
  else if (k == "rot") c.aero_var.rotary_scale = x;
  else if (k == "cna") c.aero_var.potential_scale = x;
  else if (k == "cp") c.aero_var.cp_shift_m = x * c.vehicle.diameter;
  else if (k == "reff") c.aero_options.crossflow_reynolds_effect = x != 0;
  else if (k == "band") c.aero_options.crossflow_band = x < 0 ? fts::d2::CrossflowBand::Lower
                                                     : (x > 0 ? fts::d2::CrossflowBand::Upper
                                                              : fts::d2::CrossflowBand::Centre);
  else if (k == "fade_end") c.aero_options.reynolds_fade_end_mn = x;
  else if (k == "dist") {  // reference disturbances of SPEC 7 without the gust
    if (x != 0) {
      c.dist.misalign_angle = rules::kMisalignDeg * kDeg;
      c.dist.sep_rate = {rules::kSepRateRollDps * kDeg, rules::kSepRatePitchYawDps * kDeg,
                         rules::kSepRatePitchYawDps * kDeg};
    } else {
      c.dist.misalign_angle = 0;
      c.dist.sep_rate = {};
    }
  }
  else if (k == "gust_shape") {
    const auto& sh = rules::kGustShapes.at(static_cast<std::size_t>(x));
    g.model = sh.model;
    g.length = sh.length_m;
  }
  else if (k == "gust_model") g.model = static_cast<rules::GustModel>(static_cast<int>(x));
  else if (k == "gust_len") g.length = x;
  else if (k == "gust_hb_km") g.base_alt = x * 1000.0;
  else if (k == "gust_az") g.azimuth = x * kDeg;
  else if (k == "gust_t0") g.t0 = x;
  else if (k == "gust_dur") g.duration = x;
  else if (k == "gust_peak") g.peak = x;
  else if (k == "misalign") c.dist.misalign_angle = x * kDeg;
  else if (k == "misalign_az") c.dist.misalign_azimuth = x * kDeg;
  else if (k == "sep_py") c.dist.sep_rate = {c.dist.sep_rate.x, x * kDeg, x * kDeg};
  else if (k == "sep_p") c.dist.sep_rate.y = x * kDeg;   // pitch only
  else if (k == "sep_y") c.dist.sep_rate.z = x * kDeg;   // yaw only
  else if (k == "keep_integ") c.keep_integrator = x != 0;
  else if (k == "keep_integ_restart") c.keep_integrator_restart = x != 0;  // D4 amendment (same-engine restart only)
  else if (k == "sep_roll") c.dist.sep_rate.x = x * kDeg;
  else if (k == "roll0") c.dist.liftoff_roll_rate = x * kDeg;
  else if (k == "restart") c.restart_test = x != 0;
  else throw std::invalid_argument("unknown setting " + k);
}

std::string config_key(const FlightConfig& c) {
  std::ostringstream o;
  o.precision(17);
  auto arr = [&](const std::array<double, kMaxStages>& a) {
    for (double x : a) o << x << ',';
  };
  const GustSpec& g = c.dist.gust;
  o << "v" << kFlightCodeVersion << '|' << c.vehicle.name << '|' << c.aero_options.crossflow_reynolds_effect << ','
    << c.aero_options.reynolds_fade_start_mn << ',' << c.aero_options.reynolds_fade_end_mn << ','
    << static_cast<int>(c.aero_options.crossflow_band) << '|' << c.aero_var.potential_scale << ','
    << c.aero_var.cp_shift_m << ',' << c.aero_var.rotary_scale << '|' << c.jet_damping << c.inertia_rate
    << c.cmd_sees_gust << c.keep_integrator << '|' << c.cmd.vertical_speed << ',' << c.cmd.kick_angle << ',' << c.cmd.kick_rate << ','
    << c.cmd.q_switch << ',' << c.cmd.follow.rate_limit << ',' << c.cmd.follow.accel_limit << ','
    << c.cmd.follow.gain << ',' << c.cmd.follow.brake_fraction << ',' << c.cmd.follow.jump_factor << ','
    << c.cmd.maneuver_angle << ',' << c.cmd.maneuver_delay << '|' << c.ctl.zeta << ',' << c.ctl.wn_min << ','
    << c.ctl.wn_aero_ratio << ',' << c.ctl.integral_ratio << ',' << c.ctl.design_tau << ',' << c.ctl.rcs_wn << ','
    << c.ctl.rcs_zeta << '|' << c.gimbal.tau << ',' << c.gimbal.rate_max << ',' << c.gimbal.angle_max << '|';
  arr(c.rcs.roll);
  arr(c.rcs.pitch_yaw);
  o << '|' << c.dist.misalign_angle << ',' << c.dist.misalign_azimuth << ',' << c.dist.sep_rate.x << ','
    << c.dist.sep_rate.y << ',' << c.dist.sep_rate.z << ',' << c.dist.liftoff_roll_rate << '|'
    << static_cast<int>(g.model) << ',' << g.length << ',' << g.base_alt << ',' << g.azimuth << ',' << g.t0 << ','
    << g.duration << ',' << g.peak << '|' << c.restart_test << ',' << c.restart_fraction << ',' << c.restart_coast
    << ',' << c.restart_burn << ',' << c.stage_coast << '|' << c.dt << ',' << c.control_dt << ',' << c.schedule_dt
    << ',' << c.log_dt << ',' << c.t_max << ',' << c.window;
  if (c.keep_integrator_restart) o << "|kir";  // only when set: the D3 keys stay as they were
  return o.str();
}

std::string describe(const FlightMetrics& m) {
  char b[1400];
  std::snprintf(b, sizeof b,
                "err max %.3f deg (t %.2f) outside windows, %.3f deg (t %.2f) in windows; stage-1 burn %.3f deg; "
                "q_max %.1f kPa (t %.1f, %.1f km); alpha max %.2f deg (q >= 0.8 q_max); gimbal max %.3f deg "
                "(t %.1f), rate %.2f deg/s (t %.1f); gust window [%.1f, %.1f] s: gimbal %.3f deg, rate %.2f deg/s, "
                "err %.3f deg, alpha %.2f deg; longest saturation %.3f s (t %.1f); margins min: phase %.1f deg "
                "(t %.1f), gain reduction %.2f dB (t %.1f), gain increase %.1f dB (t %.1f), unstable updates %d of "
                "%d; apogee %.1f km, perigee %.1f km; t_end %.1f s; cpu %.1f s",
                m.max_err_outside / kDeg, m.t_max_err_outside, m.max_err_window / kDeg, m.t_max_err_window,
                m.err_stage1 / kDeg, m.q_max / 1e3, m.t_q_max, m.alt_q_max / 1e3, m.max_alpha_maxq / kDeg,
                m.max_gimbal / kDeg, m.t_max_gimbal, m.max_gimbal_rate / kDeg, m.t_max_gimbal_rate, m.t_gust_in,
                m.t_gust_out, m.gw_gimbal / kDeg, m.gw_gimbal_rate / kDeg, m.gw_err / kDeg, m.gw_alpha / kDeg,
                m.max_sat_episode, m.t_max_sat_episode, m.pm_min, m.t_pm_min, m.gr_min, m.t_gr_min, m.gi_min,
                m.t_gi_min, m.unstable_updates, m.margin_updates, m.apogee_alt / 1e3, m.perigee_alt / 1e3, m.t_end,
                m.cpu_s);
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
int& jobs_setting() {
  static int n = 0;
  return n;
}
std::string& cache_path() {
  static std::string p;
  return p;
}
std::mutex& cache_mutex() {
  static std::mutex m;
  return m;
}
std::map<std::string, MetricMap>& cache() {
  static std::map<std::string, MetricMap> c;
  return c;
}
std::atomic<long> g_run{0}, g_cached{0};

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
}  // namespace

void set_executable(const std::string& path) { exe_path() = path; }
void set_jobs(int n) { jobs_setting() = n; }
long flights_run() { return g_run; }
long flights_cached() { return g_cached; }

void set_cache_file(const std::string& path) {
  cache_path() = path;
  std::ifstream in(path);
  std::string line;
  long n = 0;
  while (std::getline(in, line)) {
    const auto tab = line.find('\t');
    if (tab == std::string::npos) continue;
    const std::string rest = line.substr(tab + 1);
    if (rest.rfind("METRICS", 0) != 0) continue;
    cache()[line.substr(0, tab)] = parse_metrics(rest);
    ++n;
  }
  std::fprintf(stderr, "d3_control: %ld cached flights loaded from %s\n", n, path.c_str());
}

int default_jobs() {
  if (jobs_setting() > 0) return jobs_setting();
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
  const double d = 1.0 / kDeg;
  return {{"err_out", m.max_err_outside * d}, {"t_err_out", m.t_max_err_outside},
          {"err_win", m.max_err_window * d},  {"t_err_win", m.t_max_err_window},
          {"q_max", m.q_max},                 {"t_q_max", m.t_q_max}, {"alt_q_max", m.alt_q_max},
          {"alpha_maxq", m.max_alpha_maxq * d}, {"alpha_atm", m.max_alpha_atmos * d},
          {"sat_max", m.max_sat_episode},     {"t_sat_max", m.t_max_sat_episode},
          {"sat_total", m.total_sat_time},    {"gimbal_max", m.max_gimbal * d},
          {"gimbal_rate_max", m.max_gimbal_rate * d}, {"t_gimbal_max", m.t_max_gimbal},
          {"t_gimbal_rate_max", m.t_max_gimbal_rate}, {"where_gimbal", static_cast<double>(m.where_gimbal)},
          {"where_rate", static_cast<double>(m.where_rate)},
          {"gimbal_p", m.max_gimbal_p * d},   {"gimbal_y", m.max_gimbal_y * d},
          {"rate_p", m.max_rate_p * d},       {"rate_y", m.max_rate_y * d},
          {"seg_gimbal_kick", m.seg_gimbal[0] * d}, {"seg_gimbal_gust", m.seg_gimbal[1] * d},
          {"seg_gimbal_ign", m.seg_gimbal[2] * d},  {"seg_gimbal_other", m.seg_gimbal[3] * d},
          {"seg_rate_kick", m.seg_rate[0] * d},     {"seg_rate_gust", m.seg_rate[1] * d},
          {"seg_rate_ign", m.seg_rate[2] * d},      {"seg_rate_other", m.seg_rate[3] * d},
          {"rcs_sat", m.max_rcs_sat_episode},
          {"coriolis", m.max_coriolis_ratio}, {"added_mass", m.max_added_mass_ratio},
          {"added_inertia", m.max_added_inertia_ratio}, {"q_fairing", m.q_at_fairing},
          {"apogee", m.apogee_alt},           {"perigee", m.perigee_alt},
          {"final_alt", m.final_alt},         {"final_speed", m.final_speed},
          {"err_stage1", m.err_stage1 * d},   {"err_ignition", m.err_ignition * d},
          {"err_upper", m.err_upper * d},
          {"t_gust_in", m.t_gust_in},         {"t_gust_out", m.t_gust_out},
          {"gw_gimbal", m.gw_gimbal * d},     {"gw_rate", m.gw_gimbal_rate * d},
          {"t_gw_gimbal", m.t_gw_gimbal},     {"t_gw_rate", m.t_gw_rate},
          {"gw_err", m.gw_err * d},           {"gw_alpha", m.gw_alpha * d},
          {"t_kick", m.t_kick},               {"t_air", m.t_air},
          {"pm_min", m.pm_min},               {"t_pm_min", m.t_pm_min},
          {"gr_min", m.gr_min},               {"t_gr_min", m.t_gr_min},
          {"gi_min", m.gi_min},               {"t_gi_min", m.t_gi_min},
          {"margin_updates", static_cast<double>(m.margin_updates)},
          {"unstable_updates", static_cast<double>(m.unstable_updates)},
          {"t_first_unstable", m.t_first_unstable},
          {"t_sep1", m.t_sep1},               {"t_end", m.t_end},
          {"cpu", m.cpu_s},                   {"pass", m.pass() ? 1.0 : 0.0},
          {"pass_att", m.pass_attitude() ? 1.0 : 0.0}, {"pass_alpha", m.pass_alpha() ? 1.0 : 0.0},
          {"pass_sat", m.pass_saturation() ? 1.0 : 0.0},
          {"finite", m.finite ? 1.0 : 0.0}, {"events_ok", m.events_ok ? 1.0 : 0.0},
          {"p3_ok", m.p3_ok ? 1.0 : 0.0}, {"p3_min", m.p3_min},
          {"rs1x", m.r_sep1.x}, {"rs1y", m.r_sep1.y}, {"rs1z", m.r_sep1.z},
          {"vs1x", m.v_sep1.x}, {"vs1y", m.v_sep1.y}, {"vs1z", m.v_sep1.z},
          {"rx", f.state().r.x}, {"ry", f.state().r.y}, {"rz", f.state().r.z},
          {"vx", f.state().v.x}, {"vy", f.state().v.y}, {"vz", f.state().v.z}};
}

std::string metrics_line(const Flight& f) {
  std::string out = "METRICS";
  char b[128];
  for (const auto& [k, v] : metrics_map(f)) {
    std::snprintf(b, sizeof b, " %s=%.17g", k.c_str(), v);
    out += b;
  }
  return out;
}

std::vector<MetricMap> run_parallel(const std::vector<Job>& jobs, int nproc) {
  if (nproc <= 0) nproc = default_jobs();
  std::vector<MetricMap> out(jobs.size());
  std::vector<std::string> keys(jobs.size());
  std::vector<std::size_t> todo;
  {
    std::lock_guard<std::mutex> lk(cache_mutex());
    for (std::size_t i = 0; i < jobs.size(); ++i) {
      keys[i] = config_key(job_config(jobs[i])) + "|log=" + jobs[i].log_file;
      auto it = cache().find(keys[i]);
      if (it != cache().end() && jobs[i].log_file.empty()) {
        out[i] = it->second;
        ++g_cached;
      } else {
        todo.push_back(i);
      }
    }
  }
  std::atomic<std::size_t> next{0};
  std::vector<std::string> failed;
  auto worker = [&] {
    for (;;) {
      const std::size_t n = next++;
      if (n >= todo.size()) return;
      const std::size_t i = todo[n];
      std::string cmd = "\"" + exe_path() + "\" --run " + jobs[i].rocket;
      for (const std::string& s : jobs[i].settings) cmd += " --set " + s;
      if (!jobs[i].log_file.empty()) cmd += " --log \"" + jobs[i].log_file + "\"";
#ifdef _WIN32
      FILE* p = _popen(cmd.c_str(), "r");
#else
      FILE* p = popen(cmd.c_str(), "r");
#endif
      if (!p) {
        std::lock_guard<std::mutex> lk(cache_mutex());
        failed.push_back(cmd + " (could not start)");
        continue;
      }
      char line[16384];
      MetricMap m;
      std::string raw;
      while (std::fgets(line, sizeof line, p)) {
        std::string l(line);
        if (l.rfind("METRICS", 0) != 0) continue;
        while (!l.empty() && (l.back() == '\n' || l.back() == '\r')) l.pop_back();
        raw = l;
        m = parse_metrics(l);
      }
#ifdef _WIN32
      const int status = _pclose(p);
#else
      const int status = pclose(p);
#endif
      out[i] = m;
      ++g_run;
      if (m.empty() || status != 0) {
        std::lock_guard<std::mutex> lk(cache_mutex());
        failed.push_back(cmd + " (exit status " + std::to_string(status) + (m.empty() ? ", no METRICS line)" : ")"));
        continue;
      }
      if (!m.empty()) {
        std::lock_guard<std::mutex> lk(cache_mutex());
        cache()[keys[i]] = m;
        if (!cache_path().empty()) {
          std::ofstream f(cache_path(), std::ios::app);
          f << keys[i] << '\t' << raw << '\n';
        }
      }
    }
  };
  std::vector<std::thread> th;
  for (int k = 0; k < nproc; ++k) th.emplace_back(worker);
  for (auto& t : th) t.join();
  if (!failed.empty()) {  // a flight without a result is a hard error, never a silent fail or NaN
    std::string msg = std::to_string(failed.size()) + " flight(s) failed:";
    for (const std::string& f : failed) msg += "\n  " + f;
    throw std::runtime_error(msg);
  }
  return out;
}

}  // namespace fts::d3
