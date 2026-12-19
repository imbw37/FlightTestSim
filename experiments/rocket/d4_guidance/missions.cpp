#include "missions.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <stdexcept>

#include "decided_config.hpp"
#include "fts/elements.hpp"
#include "guided_flight.hpp"

#ifndef FTS_DATA_DIR
#define FTS_DATA_DIR "data"
#endif

namespace fts::d4 {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;
}

Mission mission_by_name(const std::string& full) {
  Mission m;
  m.name = full;
  const auto at = full.find('@');
  const std::string name = full.substr(0, at);
  if (name == "R400" || name == "RGTO") {
    m.rocket = "B", m.payload = 500, m.test_rocket = true;
    if (name == "R400") {
      m.target.h_c = 400e3, m.target.inc = 51.6 * kDeg;
    } else {
      m.target.elliptic = true;
      m.target.h_p = 250e3, m.target.h_a = 35786e3, m.target.inc = 6.0 * kDeg;
      m.site_lat_deg = 5.0;
    }
  } else if (name == "A800x1500") {
    m.rocket = "A", m.payload = 300;
    m.target.elliptic = true;
    m.target.h_p = 800e3, m.target.h_a = 1500e3, m.target.inc = 51.6 * kDeg;
  } else if (name == "A500") {
    m.rocket = "A", m.payload = 300;
    m.target.h_c = 500e3, m.target.inc = 51.6 * kDeg;
  } else if (name == "A1200") {
    m.rocket = "A", m.payload = 300;
    m.target.h_c = 1200e3, m.target.inc = 97.6 * kDeg;
  } else if (name == "B400") {
    m.rocket = "B", m.payload = 5000;
    m.target.h_c = 400e3, m.target.inc = 51.6 * kDeg;
  } else if (name == "BGTO") {
    m.rocket = "B", m.payload = 1500;
    m.target.elliptic = true;
    m.target.h_p = 250e3, m.target.h_a = 35786e3, m.target.inc = 6.0 * kDeg;
    m.site_lat_deg = 5.0;
  } else if (!name.empty() && (name[0] == 'A' || name[0] == 'B') && name.find('-') != std::string::npos) {
    const auto dash = name.find('-');
    const std::string alt = name.substr(1, dash - 1);
    m.rocket = name.substr(0, 1);
    m.target.inc = std::strtod(name.substr(dash + 1).c_str(), nullptr) * kDeg;
    const auto x = alt.find('x');
    if (x == std::string::npos) {
      m.target.h_c = std::strtod(alt.c_str(), nullptr) * 1e3;
    } else {
      m.target.elliptic = true;
      m.target.h_p = std::strtod(alt.substr(0, x).c_str(), nullptr) * 1e3;
      m.target.h_a = std::strtod(alt.substr(x + 1).c_str(), nullptr) * 1e3;
    }
    m.payload = m.rocket == "A" ? 300 : (m.target.elliptic ? 1500 : 5000);
    if (!(m.target.inc > 0) || !(m.target.h_lo() > 0)) throw std::invalid_argument("bad mission " + name);
  } else {
    throw std::invalid_argument("unknown mission " + name);
  }
  if (at != std::string::npos) m.payload = std::strtod(full.substr(at + 1).c_str(), nullptr);
  return m;
}

std::vector<std::string> reference_missions() { return {"A500", "A1200", "B400", "BGTO"}; }

void apply_run_setting(RunSettings& s, const std::string& kv) {
  const auto eq = kv.find('=');
  if (eq == std::string::npos) throw std::invalid_argument("setting needs key=value: " + kv);
  const std::string k = kv.substr(0, eq);
  const double x = std::strtod(kv.substr(eq + 1).c_str(), nullptr);
  if (k == "hplan") s.h_plan = x;
  else if (k == "south") s.south = x != 0;
  else if (k == "theta") s.theta_fixed_deg = x;
  else if (k == "bias") s.bias_fixed = x;
  else if (k == "qpeg") s.q_peg = x;
  else if (k == "tg") s.t_g = x;
  else if (k == "nit") s.n_it = static_cast<int>(x);
  else if (k == "grav") s.gravity = static_cast<int>(x);
  else if (k == "tfreeze") s.t_freeze = x;
  else if (k == "fknown") s.fairing_known = x != 0;
  else if (k == "pegstage") s.peg_start_stage = static_cast<int>(x);
  else if (k == "lat") s.site_lat_deg = x;
  else if (k == "payload") s.payload = x;
  else if (k == "east") s.inc_due_east = x != 0;
  else if (k == "keepig") s.keep_integrator_restart = x != 0;
  else if (k == "coastalign") s.coast_align = x;
  else if (k.rfind("d3.", 0) == 0) {  // D3 flight configuration (checked when applied)
    fts::d3::FlightConfig probe;
    fts::d3::apply_setting(probe, kv.substr(3));
    s.d3_settings.push_back(kv.substr(3));
  }
  else if (k == "h1") s.h1 = x * 1e3;
  else if (k == "hdir") s.h_dir = x * 1e3;
  else if (k == "sixdof") s.sixdof = x != 0;
  else if (k == "dt") s.dt = x;
  else if (k == "hcoast") s.h_coast = x;
  else if (k == "log_dt") s.log_dt = x;
  else if (k == "orbit") s.orbit_check = x != 0;
  else if (k == "scan_step") s.search.scan_step_deg = x;
  else if (k == "scan_lo") s.search.scan_lo_deg = x;
  else if (k == "scan_hi") s.search.scan_hi_deg = x;
  else if (k == "tol") s.search.tol_deg = x;
  else if (k == "adaptive") s.search.adaptive = x != 0;
  else throw std::invalid_argument("unknown setting " + k);
}

const fts::d3::World& world_for(double lat_deg) {
  static std::map<long, std::unique_ptr<fts::d3::World>> worlds;
  const long key = std::lround(lat_deg * 1e6);
  auto it = worlds.find(key);
  if (it != worlds.end()) return *it->second;
  fts::d3::WorldConfig c;
  c.site.lat = lat_deg * kDeg;
  c.gravity_file = std::string(FTS_DATA_DIR) + "/gravity/EGM2008_120.gfc";
  auto w = std::make_unique<fts::d3::World>(c);
  const fts::d3::World& ref = *w;
  worlds.emplace(key, std::move(w));
  return ref;
}

fts::d3::VehicleSpec mission_vehicle(const Mission& m) {
  if (m.test_rocket) return test_rocket(m.payload);
  fts::d3::VehicleSpec v = fts::d3::rocket_by_name(m.rocket);
  v.payload_mass = m.payload;
  return v;
}

fts::d3::VehicleSpec test_rocket(double payload) {
  fts::d3::VehicleSpec v = fts::d3::rocket_b();
  v.stages[2].prop_mass = 500;
  v.stages[2].dry_mass = 300;
  v.payload_mass = payload;
  return v;
}

namespace {
// The experiment's settings of the ascent as baseline.hpp takes them (every AscentSettings field).
AscentSettings ascent_settings(const RunSettings& s) {
  AscentSettings a;
  a.h_plan = s.h_plan;
  a.south = s.south;
  a.search = s.search;
  a.q_peg = s.q_peg, a.t_g = s.t_g, a.t_freeze = s.t_freeze, a.h1 = s.h1, a.h_dir = s.h_dir;
  a.n_it = s.n_it;
  a.gravity = s.gravity;
  a.fairing_known = s.fairing_known;
  a.peg_start_stage = s.peg_start_stage;
  a.dt = s.dt;
  a.h_coast = s.h_coast;
  a.log_dt = s.log_dt;
  a.coast_align = s.coast_align;
  return a;
}
}  // namespace

PlanConfig plan_config(const Mission& m, const RunSettings& s) {
  return baseline_plan_config(mission_vehicle(m), m.target, ascent_settings(s));
}

namespace {
double fpa(const Vec3& r, const Vec3& v) { return std::asin(dot(r, v) / (norm(r) * norm(v))); }

void put_flight_elements(MetricMap& o, const std::string& p, const Mission& m, const Vec3& r, const Vec3& v) {
  const TwoBody tb = two_body(r, v);
  o[p + "da"] = tb.a - m.target.a_star();
  o[p + "de"] = tb.e - m.target.e_star();
  o[p + "di_deg"] = (tb.i - m.target.inc) / kDeg;
  o[p + "dr"] = norm(r) - (kRref + m.target.h_lo());
  o[p + "fpa_deg"] = fpa(r, v) / kDeg;
  o[p + "hp_km"] = (tb.r_peri - kRref) / 1e3;
  o[p + "ha_km"] = (tb.r_apo - kRref) / 1e3;
}

void put_guidance(MetricMap& o, const std::string& p, const GuidanceStats& g) {
  o[p + "calls"] = g.calls;
  o[p + "flags"] = g.flags;
  o[p + "failures"] = g.failures;
  o[p + "max_rho"] = g.max_rho;
  o[p + "max_rho_flag"] = g.max_rho_flag;
  o[p + "pre_it"] = g.pre_iterations;
  o[p + "pre_conv"] = g.pre_converged;
  o[p + "t_start"] = g.t_start;
  o[p + "q_start"] = g.q_start;
  o[p + "alt_start"] = g.alt_start;
  o[p + "t_freeze1"] = g.t_freeze1;
  o[p + "tcut_pred_first"] = g.t_cut_pred_first;
  o[p + "tcut_pred_min"] = g.t_cut_pred_min;
  o[p + "tcut_pred_max"] = g.t_cut_pred_max;
  o[p + "t_cut1"] = g.t_cut1;
  o[p + "t_cut2"] = g.t_cut2;
  o[p + "max_ldot"] = g.max_cmd_rate;
  o[p + "max_tgo_up"] = g.max_tgo_increase;
  o[p + "t_apo_pred"] = g.t_apo_pred;
  o[p + "dv2"] = g.dv2;
  o[p + "tb2_pred"] = g.tb2;
  o[p + "t_ig"] = g.t_ig;
  o[p + "pre2_it"] = g.pre2_iterations;
  o[p + "pre2_conv"] = g.pre2_converged;
  o[p + "cut_late"] = g.cutoff_late;
  o[p + "monotonic"] = g.monotonic;
  o[p + "failed"] = g.failed();
  o[p + "calls_reduced"] = g.calls_reduced;
  o[p + "calls_held"] = g.calls_held;
  o[p + "cut_stage1"] = g.cut_stage1;
  o[p + "t_armed1"] = g.t_armed1;
  o[p + "tgo_freeze1"] = g.tgo_freeze1;
  o[p + "t_freeze2"] = g.t_freeze2;
  o[p + "tgo_freeze2"] = g.tgo_freeze2;
  o[p + "decreases"] = g.decreases;
  o[p + "t_last_decrease"] = g.t_last_decrease;
  o[p + "f_last_decrease"] = g.f_last_decrease;
  o[p + "reductions"] = g.reductions;
  o[p + "coast_ok"] = g.coast_ok;
  o[p + "r_apo_pred"] = g.r_apo_pred;
}

// a, e excursion over one orbit after t_f (reported only, user decision 4).
void orbit_excursion(const Guidance& g, double t0, Vec3 r, Vec3 v, double* da, double* de) {
  const TwoBody tb0 = two_body(r, v);
  const double period = 2.0 * std::numbers::pi * std::sqrt(tb0.a * tb0.a * tb0.a / kMu);
  double amin = tb0.a, amax = tb0.a, emin = tb0.e, emax = tb0.e, t = t0;
  const double dt = 10.0;
  while (t < t0 + period) {
    const double t1 = std::min(t + dt, t0 + period);
    g.propagate(t, &r, &v, t1);
    t = t1;
    const TwoBody tb = two_body(r, v);
    amin = std::min(amin, tb.a), amax = std::max(amax, tb.a);
    emin = std::min(emin, tb.e), emax = std::max(emax, tb.e);
  }
  *da = amax - amin;
  *de = emax - emin;
}
}  // namespace

MetricMap run_mission(const Mission& m0, const RunSettings& s, std::vector<std::string>* rep) {
  MetricMap o;
  Mission m = m0;
  if (s.site_lat_deg < 1e299) m.site_lat_deg = s.site_lat_deg;
  if (s.payload >= 0) m.payload = s.payload;
  if (s.inc_due_east) {  // geocentric latitude of the pad
    const Vec3 rs = world_for(m.site_lat_deg).site_position(0.0, 0.0);
    m.target.inc = std::fabs(std::asin(rs.z / norm(rs)));
  }
  o["m_payload"] = m.payload;
  o["m_lat"] = m.site_lat_deg;
  o["m_inc_deg"] = m.target.inc / kDeg;
  auto line = [&](const char* fmt, auto... a) {
    if (!rep) return;
    char b[2048];
    std::snprintf(b, sizeof b, fmt, a...);
    rep->push_back(b);
  };
  const fts::d3::World& w = world_for(m.site_lat_deg);
  const WorldEnvironment env(w);
  PlanConfig pc = plan_config(m, s);
  // ---------------------------------------------------------------- planning
  const auto c0 = std::chrono::steady_clock::now();
  PlanResult pr;
  if (s.theta_fixed_deg >= 0) {
    PlanConfig cc = pc;
    cc.theta_k = s.theta_fixed_deg * kDeg;
    if (s.bias_fixed < 1e299) cc.guidance.apogee_bias = s.bias_fixed;
    pr.best = fly_plan(cc, env);
    pr.theta_k = cc.theta_k;
    pr.psi = pr.best.psi;
    pr.apogee_bias = cc.guidance.apogee_bias;
    pr.ok = pr.best.ok;
    pr.fail = pr.best.fail;
    pr.flights = 1;
  } else {
    pr = plan_mission(pc, env, s.search);
  }
  const double cpu_plan = std::chrono::duration<double>(std::chrono::steady_clock::now() - c0).count();
  const PlanFlight& pf = pr.best;
  o["p_ok"] = pr.ok;
  o["p_theta_deg"] = pr.theta_k / kDeg;
  o["p_psi_deg"] = pr.psi / kDeg;
  o["p_sigma_deg"] = pf.sigma_i / kDeg;
  o["p_bias"] = pr.apogee_bias;
  for (std::size_t k = 0; k < pr.bias_steps.size(); ++k) o["p_bias_err" + std::to_string(k)] = pr.bias_steps[k];
  o["p_remaining"] = pf.remaining;
  o["p_remaining_last"] = pf.remaining_last;
  o["p_flights"] = pr.flights;
  o["p_cpu"] = cpu_plan;
  o["p_cpu_flight"] = pf.cpu;
  o["p_steps"] = pf.steps;
  o["p_t_vertical"] = pf.t_vertical;
  o["p_t_hold_end"] = pf.t_hold_end;
  o["p_t_sep1"] = pf.t_sep1;
  o["p_t_ign2"] = pf.t_ign2;
  o["p_t_fairing"] = pf.t_fairing;
  o["p_alt_fairing"] = pf.alt_fairing;
  o["p_t_sep2"] = pf.t_sep2;
  o["p_t_ign3"] = pf.t_ign3;
  o["p_t_cut1"] = pf.t_cut1;
  o["p_t_ig"] = pf.t_ig;
  o["p_t_cut2"] = pf.t_cut2;
  o["p_q_max"] = pf.q_max;
  o["p_t_q_max"] = pf.t_q_max;
  o["p_q_ign2"] = pf.q_ign2;
  o["p_alt_sep1"] = pf.alt_sep1;
  o["p_v_sep1"] = norm(pf.v_sep1);
  o["p_fpa_sep1_deg"] = fpa(pf.r_sep1, pf.v_sep1) / kDeg;
  o["p_fres1"] = pf.f_resid1;
  o["p_fres2"] = pf.f_resid2;
  o["p_mass_check_rel"] = pf.mass_check / std::max(1.0, pf.mass_end);
  o["p_max_rate_cmd_dps"] = pf.max_rate_cmd / kDeg;
  o["p_ang_prog_peg_deg"] = pf.ang_prog_peg / kDeg;
  o["p_loss_ideal"] = pf.losses.ideal;
  o["p_loss_pressure"] = pf.losses.pressure;
  o["p_loss_drag"] = pf.losses.drag;
  o["p_loss_gravity"] = pf.losses.gravity;
  o["p_loss_steering"] = pf.losses.steering;
  if (pf.t_cut1 > 0) {
    const Vec3 vr = pf.v_cut1 - cross(Vec3{0, 0, 7.292115e-5}, pf.r_cut1);
    o["p_vair_cut1"] = norm(vr);
  }
  put_flight_elements(o, "p_", m, pf.r_end, pf.v_end);
  // V5 (revision 1): f - target at the cutoff states with the plan-1 elements
  const bool two = m.target.h_lo() > s.h_dir;
  auto v5 = [&](const Vec3& r, const Vec3& v, bool first) {
    const fts::Elements e = fts::rv_to_elements({r, v}, kMu);
    if (two && first) return e.a * (1.0 + e.e) - (kRref + m.target.h_lo() + pr.apogee_bias);
    return e.a - m.target.a_star();
  };
  if (pf.t_cut1 > 0) o["p_v5_1"] = v5(pf.r_cut1, pf.v_cut1, true);
  if (pf.t_cut2 > 0) o["p_v5_2"] = v5(pf.r_end, pf.v_end, false);
  o["p_two_burn"] = two;
  put_guidance(o, "pg_", pf.gs);
  o["p_burn2"] = pf.t_cut2 > 0 ? pf.t_cut2 - pf.t_ig : 0;
  {
    const fts::d3::VehicleSpec v = mission_vehicle(m);
    o["p_last_prop"] = v.stages.back().prop_mass;
  }
  line("%s plan: %s theta_k %.4f deg, psi %.4f deg (Sigma_I %.4f), remaining %.3f kg, bias %.1f m, %d flights, %.1f s",
       m.name.c_str(), pr.ok ? "ok" : ("FAILED: " + pr.fail).c_str(), pr.theta_k / kDeg, pr.psi / kDeg,
       pf.sigma_i / kDeg, pf.remaining, pr.apogee_bias, pr.flights, cpu_plan);
  for (const auto& sp : pr.scan)
    line("    scan theta %.3f: %s %.3f kg %s", sp.theta_deg, sp.ok ? "ok" : "fail", sp.remaining, sp.fail.c_str());
  for (const auto& sp : pr.search)
    line("    search theta %.5f: %s %.4f kg %s", sp.theta_deg, sp.ok ? "ok" : "fail", sp.remaining, sp.fail.c_str());
  for (const std::string& n : pf.gs.notes) line("    note: %s", n.c_str());
  if (!pr.ok || !s.sixdof) return o;
  // ---------------------------------------------------------------- 6DOF
  const fts::d3::VehicleSpec v = mission_vehicle(m);
  fts::d3::FlightConfig fc = baseline_flight_config(v, pr, ascent_settings(s));
  for (const std::string& kv : s.d3_settings) fts::d3::apply_setting(fc, kv);
  fc.keep_integrator_restart = s.keep_integrator_restart;
  GuidedFlight gf(flight_guidance_config(pc, pr), v, env, pf.table, s.h_coast);
  fts::d3::Flight fl(fc, w);
  connect_guidance(fl, gf, pr);
  const auto c1 = std::chrono::steady_clock::now();
  fl.run();
  gf.finish(fl);
  const double cpu6 = std::chrono::duration<double>(std::chrono::steady_clock::now() - c1).count();
  const fts::d3::FlightMetrics& fm = fl.metrics();
  const fts::d3::State& y = fl.state();
  const GuidanceStats& gs = gf.guidance().stats();
  const GuidedStats& st = gf.stats();
  o["f_cpu"] = cpu6;
  o["f_frames"] = fm.frames;
  o["f_frames_coast"] = st.frames_coast;
  // reached: guidance done, no depletion and no guidance failure (same meaning as the planner's ok)
  const bool reached = gf.guidance().phase() == GuidePhase::Done && !st.depleted && !gs.failed();
  o["f_reached"] = reached;
  o["f_depleted"] = st.depleted;
  o["f_remaining_last"] = y.prop[v.n_stages() - 1];
  {  // objective J (cut stage + later stages); D3 zeroes a separated stage's propellant
    const int last = v.n_stages() - 1;
    double j = y.prop[last];
    if (st.cut_stage1 >= 0 && st.cut_stage1 < last) {
      j = std::max(0.0, st.cut_prop1);
      for (int k = st.cut_stage1 + 1; k <= last; ++k) j += y.prop[k];
    }
    o["f_remaining"] = j;
  }
  // SPEC 1.3: the state at the last engine cutoff (after a guidance cut of a lower stage the
  // stage separates and the CG of the remaining stack moves; the cutoff state is the one judged)
  if (gs.t_cut2 > 0) put_flight_elements(o, "f_", m, st.r_cut2, st.v_cut2);
  else if (gs.t_cut1 > 0) put_flight_elements(o, "f_", m, st.r_cut1, st.v_cut1);
  else put_flight_elements(o, "f_", m, y.r, y.v);
  put_guidance(o, "fg_", gs);
  o["f_t_end"] = y.t;
  if (st.t_reign > 0) {
    o["f_t_reign"] = st.t_reign;
    o["f_rx_ig"] = st.r_reign.x, o["f_ry_ig"] = st.r_reign.y, o["f_rz_ig"] = st.r_reign.z;
    o["f_vx_ig"] = st.v_reign.x, o["f_vy_ig"] = st.v_reign.y, o["f_vz_ig"] = st.v_reign.z;
    o["f_qw_ig"] = st.q_reign.w, o["f_qx_ig"] = st.q_reign.x, o["f_qy_ig"] = st.q_reign.y,
    o["f_qz_ig"] = st.q_reign.z;
  }
  o["f_err_coast_deg"] = st.max_err_coast / kDeg;
  if (gs.t_cut1 > 0) o["f_v5_1"] = v5(st.r_cut1, st.v_cut1, true);
  if (gs.t_cut2 > 0) o["f_v5_2"] = v5(st.r_cut2, st.v_cut2, false);
  {  // planned D4 events: the guidance cutoffs (1 or 2), a second ignition for two burns, finite state
    int cuts = 0, reign = 0;
    bool fin = true;
    for (const auto& e : fl.events()) {
      if (e.what.find("guidance cutoff") == 0) ++cuts;
      if (e.what == "last stage re-ignition" || e.what.find("(second burn)") != std::string::npos) ++reign;
      if (e.what.find("not finite") != std::string::npos) fin = false;
    }
    o["f_events_d4"] = fin && cuts == (two ? 2 : 1) && reign == (two ? 1 : 0);
  }
  o["f_fres1"] = st.f_resid1;
  o["f_fres2"] = st.f_resid2;
  o["f_cutlen1"] = st.cut_len1;
  o["f_cutlen2"] = st.cut_len2;
  o["f_burn2"] = gs.t_cut2 > 0 ? gs.t_cut2 - gs.t_ig : 0;
  o["f_table_cmd_diff_deg"] = st.max_table_cmd_diff / kDeg;
  o["f_ang_prog_peg_deg"] = st.ang_prog_peg / kDeg;
  o["f_max_rate_cmd_dps"] = st.max_cmd_rate_peg / kDeg;
  {
    const fts::d3::MassModel mm(v);
    const double m_end = mm.properties(fl.configuration(), y.prop).mass;
    o["f_mass_check_rel"] = (m_end - (st.m0 - st.burned - st.dropped)) / m_end;
    o["f_mass_sum_vs_model_rel"] = (gf.mass(fl.configuration(), y.prop) - m_end) / m_end;
  }
  // D3 criteria (decision 0006 2.9)
  o["f_err_out_deg"] = fm.max_err_outside / kDeg;
  o["f_t_err_out"] = fm.t_max_err_outside;
  o["f_err_win_deg"] = fm.max_err_window / kDeg;
  o["f_t_err_win"] = fm.t_max_err_window;
  o["f_err_ign_deg"] = fm.err_ignition / kDeg;
  o["f_err_stage1_deg"] = fm.err_stage1 / kDeg;
  o["f_err_upper_deg"] = fm.err_upper / kDeg;
  o["f_alpha_maxq_deg"] = fm.max_alpha_maxq / kDeg;
  o["f_alpha_atm_deg"] = fm.max_alpha_atmos / kDeg;
  o["f_q_max"] = fm.q_max;
  o["f_t_q_max"] = fm.t_q_max;
  o["f_sat_max"] = fm.max_sat_episode;
  o["f_gimbal_max_deg"] = fm.max_gimbal / kDeg;
  o["f_gimbal_rate_max_dps"] = fm.max_gimbal_rate / kDeg;
  o["f_pm_min"] = fm.pm_min;
  o["f_gr_min"] = fm.gr_min;
  o["f_gi_min"] = fm.gi_min;
  o["f_unstable"] = fm.unstable_updates;
  o["f_pass_att"] = fm.pass_attitude();
  o["f_pass_alpha"] = fm.pass_alpha();
  o["f_pass_sat"] = fm.pass_saturation();
  o["f_pass_margins"] = fm.pass_margins(true);
  o["f_finite"] = fm.finite;
  o["f_events_ok"] = fm.events_ok;
  o["f_p3_ok"] = fm.p3_ok;
  o["f_rcs_sat"] = fm.max_rcs_sat_episode;
  o["f_q_fairing"] = fm.q_at_fairing;
  // V6: stage-1 separation, planner vs 6DOF
  o["f_t_sep1"] = fm.t_sep1;
  o["v6_dt_sep1"] = fm.t_sep1 - pf.t_sep1;
  o["v6_dr_sep1"] = norm(fm.r_sep1 - pf.r_sep1);
  o["v6_dvdir_sep1_deg"] =
      std::acos(std::clamp(dot(normalized(fm.v_sep1), normalized(pf.v_sep1)), -1.0, 1.0)) / kDeg;
  o["v6_dspeed_sep1_rel"] = (norm(fm.v_sep1) - norm(pf.v_sep1)) / norm(pf.v_sep1);
  o["v6_dalt_sep1"] = w.geodetic(fm.t_sep1, fm.r_sep1).h - pf.alt_sep1;
  for (const auto& e : fl.events()) {
    if (e.what == "fairing separation") o["f_t_fairing"] = e.t;
    if (e.what == "stage 2 ignition") o["f_t_ign2"] = e.t;
  }
  if (s.orbit_check) {
    double da = 0, de = 0;
    orbit_excursion(gf.guidance(), y.t, y.r, y.v, &da, &de);
    o["f_orbit_da"] = da;
    o["f_orbit_de"] = de;
  }
  line("%s 6DOF: %s da %.3f m, de %.3e, di %.6f deg, remaining %.3f kg, cpu %.1f s", m.name.c_str(),
       reached ? "reached" : "NOT reached", o["f_da"], o["f_de"], o["f_di_deg"], o["f_remaining"], cpu6);
  for (const auto& e : fl.events()) line("    t %10.3f  %s", e.t, e.what.c_str());
  for (const std::string& n : gs.notes) line("    note: %s", n.c_str());
  return o;
}

}  // namespace fts::d4
