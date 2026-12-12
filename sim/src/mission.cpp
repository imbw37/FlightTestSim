#include "fts/sim/mission.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <optional>
#include <system_error>

#include "flight.hpp"
#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "fts/ephemeris.hpp"
#include "fts/gravity.hpp"
#include "fts/sim/app_logic.hpp"  // path_utf8
#include "fts/sim/provisional.hpp"
#include "fts/sim/temp_guidance.hpp"
#include "fts/time_frames.hpp"

namespace fts::sim {

namespace {
constexpr double kEquatorialRadius = 6378137.0;  // m (Global Constraints)
constexpr double kReentryAltitude = 120e3;       // m (overall design 5.5, OrbitScenario default)
constexpr double kCoastAllowance = 200.0;        // s, progress estimate of a circular-target coast
constexpr double kSunStepAscent = 10.0;          // s
constexpr double kSunStepOrbit = 3600.0;         // s
constexpr long kFramesPerCheck = 1000;           // control frames between cancel / progress checks
constexpr double kGroundCheckAfter = 10.0;       // s after lift-off
constexpr const char* kSeparationLabel = "위성 분리";
constexpr const char* kFailedEndLabel = "비행 종료(궤도 미달)";

using Clock = std::chrono::steady_clock;
double seconds_since(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

bool finite_all(std::initializer_list<double> xs) {
  return std::all_of(xs.begin(), xs.end(), [](double x) { return std::isfinite(x); });
}

// Expected ascent duration for the progress fraction [s].
double ascent_time_estimate(const d3::FlightConfig& cfg, TargetKind kind) {
  double t = 0;
  for (const d3::StageSpec& s : cfg.vehicle.stages) t += s.prop_mass * s.isp_vac * c::G0 / s.thrust_vac;
  t += (cfg.vehicle.n_stages() - 1) * cfg.stage_coast;
  if (kind == TargetKind::Circular) t += kCoastAllowance;
  return t;
}

std::string label_ko(const std::string& what) {
  if (what == "lift-off") return "이륙";
  if (what == "fairing separation") return "페어링 분리";
  if (what == "engine shutdown") return "엔진 정지";
  if (what == "engine shutdown (propellant depleted)") return "엔진 정지 (연료 소진)";
  if (what == "re-ignition") return "재점화";
  if (what == "payload separation") return kSeparationLabel;
  if (what.rfind("stage ", 0) == 0) {  // "stage N burnout and separation", "stage N ignition"
    const long n = std::strtol(what.c_str() + 6, nullptr, 10);
    if (what.find("separation") != std::string::npos) return std::to_string(n) + "단 정지·분리";
    if (what.find("ignition") != std::string::npos) return std::to_string(n) + "단 점화";
  }
  return what;  // not produced with the external guidance
}

std::vector<MissionEvent> mission_events(const d3::Flight& f) {
  std::vector<MissionEvent> out;
  const auto& ev = f.events();
  for (size_t i = 0; i < ev.size(); ++i) {
    out.push_back({ev[i].t, label_ko(ev[i].what)});
    // A shutdown the flight continues after starts a coast.
    if (ev[i].what == "engine shutdown" && !(i + 1 < ev.size() && ev[i + 1].what == "payload separation"))
      out.push_back({ev[i].t, "관성 비행"});
  }
  if (f.metrics().q_max > 0) out.push_back({f.metrics().t_q_max, "최대 동압"});
  std::stable_sort(out.begin(), out.end(), [](const MissionEvent& a, const MissionEvent& b) { return a.t < b.t; });
  return out;
}

// Playback samples: the 10 Hz log, with the stage and the bottom stage's propellant derived
// from the separation events and the mass model's composition (payload, fairing while
// attached, dry masses of the attached stages, full propellant of the stages above the
// bottom one), then the state at separation.
std::vector<AscentSample> ascent_samples(const d3::Flight& f, const d3::World& world) {
  const d3::VehicleSpec& v = f.config().vehicle;
  std::vector<double> sep_times;
  double t_fairing = std::numeric_limits<double>::infinity();
  for (const d3::FlightEvent& e : f.events()) {
    if (e.what.rfind("stage ", 0) == 0 && e.what.find("separation") != std::string::npos) sep_times.push_back(e.t);
    if (e.what == "fairing separation") t_fairing = e.t;
  }
  constexpr double kRad2Deg = 180.0 / c::PI;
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
    a.alpha_deg = static_cast<float>(L.alpha * kRad2Deg);
    a.gimbal_deg = static_cast<float>(std::hypot(L.gp, L.gy) * kRad2Deg);
    a.prop_kg = static_cast<float>(std::max(0.0, L.mass - fixed));
    a.stage = std::min(bottom, v.n_stages() - 1);
    out.push_back(a);
  }
  // state at separation (not a log row)
  const d3::State& s = f.state();
  if (out.empty() || s.t > out.back().t + 1e-9) {
    const AtmosphereState atm = world.atmosphere(s.t, s.r);
    const Vec3 v_air = s.v - cross(d3::World::earth_rate(), s.r);
    const Vec3 vb = d3::rotate_inv(s.q, v_air);
    const int bottom = f.configuration().bottom;
    AscentSample a;
    a.t = s.t;
    a.r = s.r;
    a.v = s.v;
    a.q = s.q;
    a.alt_km = static_cast<float>(world.geodetic(s.t, s.r).h / 1e3);
    a.speed = static_cast<float>(norm(s.v));
    a.mach = static_cast<float>(atm.sound_speed > 0 ? norm(v_air) / atm.sound_speed : 0.0);
    a.q_kpa = static_cast<float>(0.5 * atm.rho * dot(v_air, v_air) / 1e3);
    a.accel_g = 0.0f;  // the engine is off at separation
    a.alpha_deg = static_cast<float>(std::atan2(std::hypot(vb.y, vb.z), vb.x) * kRad2Deg);
    a.gimbal_deg = static_cast<float>(std::hypot(s.gp, s.gy) * kRad2Deg);
    a.prop_kg = static_cast<float>(std::max(0.0, s.prop[bottom]));
    a.stage = bottom;
    out.push_back(a);
  }
  return out;
}

InsertionSummary insertion_summary(const MissionInputs& in, const Vec3& r, const Vec3& v, double t_sep) {
  InsertionSummary s;
  s.sep_time = t_sep;
  const double mu = c::GM_EARTH;
  const double energy = 0.5 * dot(v, v) - mu / norm(r);
  if (energy < 0) {
    const Elements el = rv_to_elements({r, v}, mu);
    s.a_km = el.a / 1e3;
    s.e = el.e;
    s.incl_deg = el.i / c::DEG;
    s.perigee_km = (el.a * (1 - el.e) - kEquatorialRadius) / 1e3;
    s.apogee_km = (el.a * (1 + el.e) - kEquatorialRadius) / 1e3;
  } else {  // escape: perigee from the conic, no apogee
    const Vec3 h = cross(r, v);
    const double hh = dot(h, h);
    s.e = std::sqrt(1.0 + 2.0 * energy * hh / (mu * mu));
    s.a_km = -mu / (2.0 * energy) / 1e3;
    s.incl_deg = std::acos(std::clamp(h.z / std::sqrt(hh), -1.0, 1.0)) / c::DEG;
    s.perigee_km = (hh / (mu * (1.0 + s.e)) - kEquatorialRadius) / 1e3;
    s.apogee_km = std::numeric_limits<double>::infinity();
  }
  s.reached_orbit = energy < 0 && s.perigee_km * 1e3 >= kReentryAltitude;
  if (s.reached_orbit) {
    if (in.kind == TargetKind::Circular)
      s.target_met = std::fabs(s.perigee_km - in.alt_km) <= 50 && std::fabs(s.apogee_km - in.alt_km) <= 50;
    else
      s.target_met = std::fabs(s.apogee_km - in.apogee_km) <= 100;
  }
  return s;
}

void add_sun_directions(MissionResult& res, const Ephemeris& eph, double t_sep, double t_end) {
  auto push = [&](double t) { res.sun_dir.push_back({t, normalized(eph.sun_position(t))}); };
  for (long k = 0; k * kSunStepAscent < t_sep; ++k) push(k * kSunStepAscent);
  for (long k = 0; t_sep + k * kSunStepOrbit < t_end; ++k) push(t_sep + k * kSunStepOrbit);
  push(t_end);
}

}  // namespace

std::string check_mission_inputs(const MissionInputs& in) {
  if (!finite_all({in.payload_kg, in.site_lat_deg, in.site_lon_deg, in.local_solar_hour, in.alt_km, in.perigee_km,
                   in.apogee_km, in.incl_deg, in.drag_bc, in.srp_bc, in.orbit_days, in.solar.f_min,
                   in.solar.f_max, in.solar.phase0, in.solar.ap}))
    return "입력값에 숫자가 아닌 값이 있습니다.";
  if (!(in.payload_kg > 0)) return "탑재 질량은 0보다 커야 합니다.";
  if (!(std::fabs(in.site_lat_deg) < 90)) return "발사장 위도는 -90°와 90° 사이여야 합니다.";
  const double lat = std::fabs(in.site_lat_deg);
  if (in.incl_deg < lat || in.incl_deg > 180 - lat) {
    char buf[256];
    std::snprintf(buf, sizeof buf, "경사각 %g°는 위도 %g°에서 갈 수 없습니다 (갈 수 있는 범위: %s).", in.incl_deg,
                  in.site_lat_deg, inclination_range_text(in.site_lat_deg).c_str());
    return buf;
  }
  try {
    (void)day_of_year(in.month, in.day);
  } catch (const std::exception&) {
    return "날짜가 올바르지 않습니다.";
  }
  if (!(in.local_solar_hour >= 0 && in.local_solar_hour < 24)) return "지방 태양시는 0시 이상 24시 미만이어야 합니다.";
  if (in.kind == TargetKind::Circular) {
    if (!(in.alt_km > 0)) return "목표 고도는 0보다 커야 합니다.";
  } else {
    if (!(in.perigee_km > 0)) return "목표 근지점 고도는 0보다 커야 합니다.";
    if (!(in.apogee_km >= in.perigee_km)) return "목표 원지점 고도는 근지점 고도보다 낮을 수 없습니다.";
  }
  if (!(in.drag_bc >= 0) || !(in.srp_bc >= 0)) return "위성의 항력·복사압 값은 0 이상이어야 합니다.";
  if (!(in.orbit_days > 0 && in.orbit_days <= 7305)) return "계산 기간은 0일보다 길고 7,305일 이하여야 합니다.";
  if (!(in.solar.f_min > 0 && in.solar.f_max >= in.solar.f_min && in.solar.ap >= 0))
    return "태양활동 값이 올바르지 않습니다 (F10.7 최저 > 0, 최고 ≥ 최저, Ap ≥ 0).";
  return {};
}

namespace {

void run(const MissionInputs& in, const std::filesystem::path& data_dir, MissionProgress& prog,
         const std::atomic<bool>& cancel, MissionResult& res) {
  res.error_ko = check_mission_inputs(in);
  if (!res.error_ko.empty()) return;
  const std::filesystem::path gravity_file = data_dir / "gravity" / "EGM2008_120.gfc";
  std::error_code ec;
  if (!std::filesystem::is_regular_file(gravity_file, ec)) {
    res.error_ko = "중력장 자료 파일을 찾지 못했습니다: " + path_utf8(gravity_file);
    return;
  }
  // The orbit's field is read here, before any computing, so that a damaged file is
  // reported with advice (the ascent's World reads the same file for its own field).
  std::optional<GravityField> gravity;
  try {
    gravity = GravityField::load_gfc(gravity_file, OrbitScenario{}.gravity_degree);
  } catch (const std::exception&) {
    res.error_ko = "중력장 자료 파일을 읽지 못했습니다. 파일이 손상되었을 수 있으니 내려받은 zip을 다시 풀어 보십시오: " +
                   path_utf8(gravity_file);
    return;
  }

  // ---- ascent
  prog.stage = 1;
  const auto t_ascent = Clock::now();
  const d3::World world(world_config(in, gravity_file));
  res.theta0 = world.earth_angle(0.0);
  d3::FlightConfig cfg = provisional_flight_config(in, world);
  cfg.upper_guidance = make_temp_guidance(in, cfg.vehicle);
  const double t_est = ascent_time_estimate(cfg, in.kind);
  d3::Flight flight(cfg, world);
  // Flight::run() equivalent with progress: cancel and progress every 1,000 frames.
  while (!flight.done()) {
    if (cancel.load(std::memory_order_relaxed)) {
      res.cancelled = true;
      break;
    }
    for (long n = 0; n < kFramesPerCheck && !flight.done(); ++n) flight.step_frame();
    const double t = flight.state().t;
    prog.sim_time = t;
    prog.fraction = std::clamp(t / t_est, 0.0, 1.0);
    prog.f107 = in.solar.f107(t);
    // Ground contact (d3 has none): a vehicle that cannot climb ends here; the orbit run
    // then ends at once as a reentry.
    if (t > kGroundCheckAfter && world.geodetic(t, flight.state().r).h < 0) break;
  }
  flight.finish();
  res.ascent_cpu_s = seconds_since(t_ascent);
  res.ascent = ascent_samples(flight, world);
  res.events = mission_events(flight);
  const d3::State& sep = flight.state();
  const double t_sep = sep.t;
  if (res.cancelled) {
    add_sun_directions(res, world.ephemeris(), t_sep, t_sep);
    return;
  }
  prog.fraction = 1.0;
  res.insertion = insertion_summary(in, sep.r, sep.v, t_sep);
  // The orbit run starts from the final state: the payload separation (the guidance always
  // finishes), or ground contact before the last stage (or Flight's t_max as a safety net),
  // which have no separation event. The end of the flight is labelled "위성 분리" when the
  // orbit is reached and "비행 종료(궤도 미달)" otherwise.
  {
    const std::string label = res.insertion.reached_orbit ? kSeparationLabel : kFailedEndLabel;
    auto it = std::find_if(res.events.begin(), res.events.end(),
                           [](const MissionEvent& e) { return e.label_ko == kSeparationLabel; });
    if (it != res.events.end()) it->label_ko = label;
    else res.events.push_back({t_sep, label});
  }

  // ---- orbit
  OrbitScenario sc;
  sc.initial = {sep.r, sep.v};
  sc.t0 = t_sep;
  sc.epoch = world.ephemeris().epoch();
  sc.sat = {in.drag_bc, in.srp_bc};
  sc.solar = in.solar;
  sc.max_days = in.orbit_days;
  prog.sim_time = t_sep;
  prog.fraction = 0.0;
  // the reference of the daily means (run_orbit's geodetic altitude), until the first one
  prog.mean_alt_km = ecef_to_geodetic(eci_to_ecef(sep.r, world.ephemeris().earth_rotation_angle(t_sep))).h / 1e3;
  prog.f107 = in.solar.f107(t_sep);
  prog.ascent_end_time = t_sep;
  prog.stage = 2;
  const auto t_orbit = Clock::now();
  const Progress on_progress = [&](double fraction, double t) {
    prog.sim_time = t;
    prog.fraction = std::clamp(fraction, 0.0, 1.0);
  };
  const auto on_day = [&](const DailyMean& d) {
    prog.mean_alt_km = d.mean_alt_km;
    prog.f107 = d.f107;
  };
  res.orbit = run_orbit(sc, *gravity, on_progress, &cancel, on_day);
  res.orbit_cpu_s = seconds_since(t_orbit);
  if (res.orbit.cancelled) res.cancelled = true;
  else prog.fraction = 1.0;
  if (res.orbit.reentered) res.events.push_back({res.orbit.end_time, "재진입"});
  add_sun_directions(res, world.ephemeris(), t_sep, res.orbit.end_time);
}
}  // namespace

MissionResult run_mission(const MissionInputs& in, const std::filesystem::path& data_dir,
                          MissionProgress& progress, const std::atomic<bool>& cancel) {
  MissionResult res;
  progress.stage = 0;
  progress.fraction = 0.0;
  progress.sim_time = 0.0;
  progress.mean_alt_km = 0.0;
  progress.f107 = 0.0;
  progress.ascent_end_time = 0.0;
  try {
    run(in, data_dir, progress, cancel, res);
  } catch (const std::exception& e) {
    res.error_ko = std::string("계산 중 오류가 났습니다: ") + e.what();
  } catch (...) {
    res.error_ko = "계산 중 알 수 없는 오류가 났습니다.";
  }
  progress.stage = 3;
  return res;
}

}  // namespace fts::sim
