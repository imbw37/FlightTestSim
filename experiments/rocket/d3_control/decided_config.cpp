#include "decided_config.hpp"

#include <algorithm>
#include <cstdlib>
#include <numbers>
#include <stdexcept>

#include "rules.hpp"

namespace fts::d3 {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;
}  // namespace

std::vector<GustCombo> Decided::combos() const {
  std::vector<GustCombo> v = {angle_combo};
  if (!(rate_combo == angle_combo)) v.push_back(rate_combo);
  for (const GustCombo& c : extra_combos)
    if (std::find(v.begin(), v.end(), c) == v.end()) v.push_back(c);
  return v;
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


void apply_amendment_0007(FlightConfig& c) {
  c.keep_integrator_restart = true;
  if (c.vehicle.name == "A") c.ctl.wn_min = kAmendedWnMinA;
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

VehicleSpec rocket_by_name(const std::string& name) {
  if (name == "A") return rocket_a();
  if (name == "B") return rocket_b();
  throw std::invalid_argument("unknown rocket " + name);
}

}  // namespace fts::d3
