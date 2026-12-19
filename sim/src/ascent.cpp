#include "fts/sim/ascent.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>

#include "baseline.hpp"
#include "environment.hpp"
#include "fts/constants.hpp"
#include "fts/sim/altitude_ref.hpp"
#include "guided_flight.hpp"
#include "planner.hpp"

namespace fts::sim {

namespace {
// as the D4 experiment (missions.cpp): the same rounding of the inclination
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kRad2Deg = 180.0 / std::numbers::pi;
constexpr double kPlaybackLogStep = 0.1;     // s, 10 Hz playback samples
constexpr long kFramesPerCheck = 1000;       // control frames between cancel / progress checks
constexpr double kGroundCheckAfter = 10.0;   // s after lift-off
constexpr int kPlanFlightsAfterScan = 15;    // progress estimate: Brent search + bias + final flight

using Clock = std::chrono::steady_clock;
double seconds_since(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

// AscentSample::alpha_deg where the flight computes no aerodynamic force
constexpr float kNoAngle = std::numeric_limits<float>::quiet_NaN();

int scan_points(const d4::SearchSettings& s) {
  int n = 0;
  for (double th = s.scan_lo_deg; th <= s.scan_hi_deg + 1e-9; th += s.scan_step_deg) ++n;
  return n;
}

// Playback samples: the 10 Hz log, with the stage and the bottom stage's propellant derived
// from the separation events and the mass model's composition (payload, fairing while
// attached, dry masses of the attached stages, full propellant of the stages above the
// bottom one), then the final state with the cutoff position and velocity (replacing a log
// row at the same time). The angle of attack is given while the flight computes the
// aerodynamic force (aero_force_computed: with the fairing attached), for the final state by
// the flight's configuration at its end.
std::vector<AscentSample> ascent_samples(const d3::Flight& f, const d3::World& world, const Vec3& r_end,
                                         const Vec3& v_end) {
  const d3::VehicleSpec& v = f.config().vehicle;
  std::vector<double> sep_times;
  double t_fairing = std::numeric_limits<double>::infinity();
  for (const d3::FlightEvent& e : f.events()) {
    if (e.what.rfind("stage ", 0) == 0 && e.what.find("separation") != std::string::npos) sep_times.push_back(e.t);
    if (e.what == "fairing separation") t_fairing = e.t;
  }
  std::vector<AscentSample> out;
  out.reserve(f.log().size() + 1);
  for (const d3::LogRow& L : f.log()) {
    const int bottom = static_cast<int>(
        std::count_if(sep_times.begin(), sep_times.end(), [&](double ts) { return ts <= L.t; }));
    double fixed = v.payload_mass + (L.t < t_fairing ? v.fairing_mass : 0.0);
    for (int k = bottom; k < v.n_stages(); ++k) fixed += v.stages[k].dry_mass + (k > bottom ? v.stages[k].prop_mass : 0.0);
    AscentSample a;
    a.t = L.t;
    a.r = L.r_eci;
    a.v = L.v_eci;
    a.q = L.q_body_to_eci;
    a.alt_km = static_cast<float>(L.alt / 1e3);
    a.speed = static_cast<float>(norm(L.v_eci));
    a.mach = static_cast<float>(L.mach);
    a.q_kpa = static_cast<float>(L.q_inf / 1e3);
    a.accel_g = static_cast<float>(L.thrust / L.mass / c::G0);
    const bool aero = aero_force_computed(L.t, v.fairing_length > 0, t_fairing);
    a.alpha_deg = aero ? static_cast<float>(L.alpha * kRad2Deg) : kNoAngle;
    a.gimbal_deg = static_cast<float>(std::hypot(L.gp, L.gy) * kRad2Deg);
    a.prop_kg = static_cast<float>(std::max(0.0, L.mass - fixed));
    a.stage = std::min(bottom, v.n_stages() - 1);
    out.push_back(a);
  }
  // the final state (not a log row unless the times coincide); none after a non-finite state
  // (the log rows before it are finite: each is the state at a frame start)
  const d3::State& s = f.state();
  if (!std::isfinite(norm(r_end) + norm(v_end) + s.t)) return out;
  if (!out.empty() && !(s.t > out.back().t + 1e-9)) out.pop_back();
  const AtmosphereState atm = world.atmosphere(s.t, r_end);
  const Vec3 v_air = v_end - cross(d3::World::earth_rate(), r_end);
  const Vec3 vb = d3::rotate_inv(s.q, v_air);
  const int bottom = f.configuration().bottom;
  AscentSample a;
  a.t = s.t;
  a.r = r_end;
  a.v = v_end;
  a.q = s.q;
  a.alt_km = static_cast<float>(current_altitude_m(eci_to_ecef(r_end, world.earth_angle(s.t))) / 1e3);
  a.speed = static_cast<float>(norm(v_end));
  a.mach = static_cast<float>(atm.sound_speed > 0 ? norm(v_air) / atm.sound_speed : 0.0);
  a.q_kpa = static_cast<float>(0.5 * atm.rho * dot(v_air, v_air) / 1e3);
  a.accel_g = 0.0f;  // the engine is off
  a.alpha_deg = f.configuration().fairing
                    ? static_cast<float>(std::atan2(std::hypot(vb.y, vb.z), vb.x) * kRad2Deg)
                    : kNoAngle;
  a.gimbal_deg = static_cast<float>(std::hypot(s.gp, s.gy) * kRad2Deg);
  a.prop_kg = static_cast<float>(std::max(0.0, s.prop[bottom]));
  a.stage = bottom;
  out.push_back(a);
  return out;
}

std::string guidance_failure_ko(const d4::GuidanceStats& g) {
  std::string s;
  auto add = [&s](const char* t) { s += (s.empty() ? "" : ", ") + std::string(t); };
  if (g.failures > 0) add("PEG 수렴 실패");
  if (!g.monotonic) add("엔진 정지 조건 값이 줄어듦");
  if (g.cutoff_late) add("엔진 정지 늦음");
  if (!g.coast_ok) add("원지점 예측 실패");
  return s;
}
}  // namespace

d3::Disturbances flight_disturbances(const DisturbanceInputs& d) {
  d3::Disturbances f;  // none; the misalignment azimuth keeps d3's default while the angle is 0
  if (d.misalign_on) {
    f.misalign_angle = d.misalign_deg * kDeg;
    f.misalign_azimuth = d.misalign_az_deg * kDeg;
  }
  if (d.sep_rate_on) f.sep_rate = {0.0, d.sep_pitch_dps * kDeg, d.sep_yaw_dps * kDeg};
  if (d.gust != GustModel::None) {
    f.gust.model = d.gust == GustModel::Classical ? d3::rules::GustModel::Classical : d3::rules::GustModel::Model1997;
    f.gust.length = d.gust_size_m;
    f.gust.base_alt = d.gust_base_km * 1000.0;
    f.gust.azimuth = d.gust_dir_deg * kDeg;
  }
  return f;
}

d4::Target guidance_target(const MissionInputs& in) {
  // The guidance measures target altitudes from d4::kRref; the inputs are orbit altitudes.
  auto h = [](double km) { return orbit_radius_m(km * 1e3) - d4::kRref; };
  d4::Target t;
  if (in.kind == TargetKind::Circular) {
    t.h_c = h(in.alt_km);
  } else {
    t.elliptic = true;
    t.h_p = h(in.perigee_km);
    t.h_a = h(in.apogee_km);
  }
  t.inc = in.incl_deg * kDeg;
  return t;
}

AscentRun run_ascent(const MissionInputs& in, const d3::World& world, const AscentCallbacks& cb,
                     const std::atomic<bool>* cancel) {
  AscentRun out;
  const d4::WorldEnvironment env(world);
  d4::AscentSettings s = d4::product_settings();
  s.south = in.launch == LaunchSolution::South;
  s.log_dt = kPlaybackLogStep;
  const fts::d3::VehicleSpec v = d4::example_vehicle(in.rocket == RocketId::A ? "A" : "B", in.payload_kg);
  const d4::PlanConfig pc = d4::baseline_plan_config(v, guidance_target(in), s);

  // ---- pre-launch planning
  const int expected = scan_points(s.search) + kPlanFlightsAfterScan;
  const auto t_plan = Clock::now();
  const d4::PlanProgress on_plan = [&](int done) {
    if (cb.planning) cb.planning(done, expected);
  };
  const d4::PlanResult pr = d4::plan_mission(pc, env, s.search, on_plan, cancel);
  PlanSummary& p = out.plan;
  p.seconds = seconds_since(t_plan);
  p.flights = pr.flights;
  if (pr.cancelled) {
    out.cancelled = true;
    return out;
  }
  p.ok = pr.ok;
  p.kick_deg = pr.theta_k / kDeg;  // as the experiment prints them (missions.cpp)
  p.azimuth_deg = pr.psi / kDeg;
  p.remaining_kg = pr.best.remaining;
  p.end_time = pr.best.t_end;
  p.shortage = pr.ok && pr.best.remaining < 0;
  if (!pr.ok) {
    p.fail = pr.fail;
    if (pr.best.fail.empty() && !pr.scan.empty()) p.fail += " (first scan failure: " + pr.scan.front().fail + ")";
    return out;
  }

  // ---- 6DOF guided flight (the experiment's run_mission without the experiment's switches)
  const d4::PlanFlight& pf = pr.best;
  d4::GuidedFlight gf(d4::flight_guidance_config(pc, pr), v, env, pf.table, s.h_coast);
  d3::FlightConfig fc = d4::baseline_flight_config(v, pr, s);
  fc.dist = flight_disturbances(in.dist);  // after the baseline, as the experiment's d3.* keys
  d3::Flight fl(fc, world);
  d4::connect_guidance(fl, gf, pr);
  out.flown = true;
  const auto t_flight = Clock::now();
  if (cb.flying) cb.flying(0.0, pf.t_end);
  // Flight::run() with progress and the ground check: stepping is the same, the checks only read.
  for (long n = 0; !fl.done(); ++n) {
    if (n % kFramesPerCheck == 0 && n > 0) {
      const double t = fl.state().t;
      if (cb.flying) cb.flying(t, pf.t_end);
      // Ground contact (d3 has none): a vehicle that cannot climb ends here.
      if (t > kGroundCheckAfter && current_altitude_m(eci_to_ecef(fl.state().r, world.earth_angle(t))) < 0) {
        out.ground_contact = true;
        break;
      }
    }
    if (n % kFramesPerCheck == 0 && cancel && cancel->load(std::memory_order_relaxed)) {
      out.cancelled = true;
      break;
    }
    fl.step_frame();
  }
  fl.finish();
  gf.finish(fl);
  out.flight_seconds = seconds_since(t_flight);

  const d4::GuidanceStats& gs = gf.guidance().stats();
  const d4::GuidedStats& st = gf.stats();
  const d3::State& y = fl.state();
  const bool done = gf.guidance().phase() == d4::GuidePhase::Done;
  if (out.cancelled) out.outcome = GuidanceOutcome::Cancelled;
  else if (!fl.metrics().finite) out.outcome = GuidanceOutcome::NotFinite;
  else if (out.ground_contact) out.outcome = GuidanceOutcome::GroundContact;
  else if (st.depleted) out.outcome = GuidanceOutcome::PropellantDepleted;
  else if (gs.failed()) out.outcome = GuidanceOutcome::GuidanceFailed;
  else if (done) out.outcome = GuidanceOutcome::Reached;
  else out.outcome = GuidanceOutcome::Unfinished;
  out.n_stages = v.n_stages();
  {  // "stage N ignition" of the last stage (stage 1 burns from lift-off)
    const std::string last_ign = "stage " + std::to_string(v.n_stages()) + " ignition";
    out.last_stage_ignited = v.n_stages() == 1 || std::any_of(fl.events().begin(), fl.events().end(), [&](const d3::FlightEvent& e) {
                               return e.what.rfind(last_ign, 0) == 0;
                             });
  }
  if (out.outcome == GuidanceOutcome::GuidanceFailed) out.failure_ko = guidance_failure_ko(gs);

  // State at the last engine cutoff (D4 SPEC 1.3, as missions.cpp): after the guidance's final
  // cutoff its cutoff state (a cut lower stage separates and moves the CG of the rest); else
  // (depletion, an unfinished flight) the final state.
  out.t_cut = y.t;
  out.r_cut = y.r;
  out.v_cut = y.v;
  if (done && !st.depleted) {
    if (gs.t_cut2 > 0) out.r_cut = st.r_cut2, out.v_cut = st.v_cut2;
    else if (gs.t_cut1 > 0) out.r_cut = st.r_cut1, out.v_cut = st.v_cut1;
  }
  {  // remaining propellant as the experiment's objective J (missions.cpp f_remaining)
    const int last = v.n_stages() - 1;
    double j = y.prop[last];
    if (st.cut_stage1 >= 0 && st.cut_stage1 < last) {
      j = std::max(0.0, st.cut_prop1);
      for (int k = st.cut_stage1 + 1; k <= last; ++k) j += y.prop[k];
    }
    out.remaining_kg = j;
    out.remaining_last_kg = y.prop[last];
  }
  out.samples = ascent_samples(fl, world, out.r_cut, out.v_cut);
  out.events = fl.events();
  out.q_max = fl.metrics().q_max;
  out.t_q_max = fl.metrics().t_q_max;
  return out;
}

}  // namespace fts::sim
