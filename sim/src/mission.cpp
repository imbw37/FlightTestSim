#include "fts/sim/mission.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <limits>
#include <optional>
#include <system_error>

#include "fts/constants.hpp"
#include "fts/ephemeris.hpp"
#include "fts/gravity.hpp"
#include "fts/sim/altitude_ref.hpp"
#include "fts/sim/app_logic.hpp"  // path_utf8
#include "fts/sim/world_config.hpp"
#include "fts/time_frames.hpp"
#include "orbit.hpp"  // d4::two_body

namespace fts::sim {

namespace {
constexpr double kSunStepAscent = 10.0;  // s
constexpr double kSunStepOrbit = 3600.0;  // s
constexpr double kPlanFractionMax = 0.99;  // the planning bar never shows "done" before the plan is
// The project's accuracy criteria (D4 SPEC 0.1, 1.3)
constexpr double kCriterionA = 1000.0;     // m
constexpr double kCriterionE = 0.001;
constexpr double kCriterionIDeg = 0.01;    // deg
constexpr const char* kSeparationLabel = "위성 분리";
constexpr const char* kFailedEndLabel = "비행 종료(목표 미달)";

using Clock = std::chrono::steady_clock;
double seconds_since(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

bool starts_with(const std::string& s, const char* p) { return s.rfind(p, 0) == 0; }

// Korean labels of the guided flight's events (d3 flight.cpp: Flight::event calls). A
// "final shutdown" at the time of a guidance cutoff only ends the flight and is not listed;
// without a cutoff it is the last stage's depletion.
std::vector<MissionEvent> mission_events(const AscentRun& a) {
  std::vector<MissionEvent> out;
  const auto& ev = a.events;
  for (size_t i = 0; i < ev.size(); ++i) {
    const std::string& w = ev[i].what;
    const double t = ev[i].t;
    const bool ends_now = i + 1 < ev.size() && ev[i + 1].what == "final shutdown" && ev[i + 1].t == t;
    if (w == "lift-off") {
      out.push_back({t, "이륙"});
    } else if (w == "fairing separation") {
      out.push_back({t, "페어링 분리"});
    } else if (starts_with(w, "guidance cutoff")) {
      out.push_back({t, "엔진 정지"});
      if (!ends_now) out.push_back({t, "관성 비행"});  // a coast to the re-ignition follows
    } else if (w == "final shutdown") {
      const bool after_cut = i > 0 && starts_with(ev[i - 1].what, "guidance cutoff") && ev[i - 1].t == t;
      if (!after_cut) out.push_back({t, "엔진 정지 (연료 소진)"});
    } else if (w == "last stage re-ignition") {
      out.push_back({t, "재점화"});
    } else if (starts_with(w, "stage ")) {  // "stage N burnout and separation", "stage N ignition[ (second burn)]"
      const long n = std::strtol(w.c_str() + 6, nullptr, 10);
      if (w.find("separation") != std::string::npos) out.push_back({t, std::to_string(n) + "단 정지·분리"});
      else if (w.find("(second burn)") != std::string::npos) out.push_back({t, std::to_string(n) + "단 점화 (둘째 연소)"});
      else if (w.find("ignition") != std::string::npos) out.push_back({t, std::to_string(n) + "단 점화"});
      else out.push_back({t, w});
    } else if (starts_with(w, "state not finite")) {
      out.push_back({t, "계산 중단 (상태값 이상)"});
    } else {
      out.push_back({t, w});  // not produced by the guided flight
    }
  }
  if (a.q_max > 0) out.push_back({a.t_q_max, "최대 동압"});
  std::stable_sort(out.begin(), out.end(), [](const MissionEvent& x, const MissionEvent& y) { return x.t < y.t; });
  return out;
}

InsertionSummary insertion_summary(const MissionInputs& in, const AscentRun& a) {
  InsertionSummary s;
  s.sep_time = a.t_cut;
  s.r = a.r_cut;
  s.v = a.v_cut;
  s.outcome = a.outcome;
  s.failure_ko = a.failure_ko;
  s.reached_orbit = a.outcome == GuidanceOutcome::Reached;
  s.remaining_kg = a.remaining_kg;
  s.remaining_last_kg = a.remaining_last_kg;
  const d4::TwoBody tb = d4::two_body(a.r_cut, a.v_cut);
  const d4::Target target = guidance_target(in);
  s.a_km = tb.a / 1e3;
  s.e = tb.e;
  s.incl_deg = tb.i / c::DEG;
  s.perigee_km = orbit_altitude_m(tb.r_peri) / 1e3;
  s.apogee_km = tb.energy < 0 ? orbit_altitude_m(tb.r_apo) / 1e3 : std::numeric_limits<double>::infinity();
  s.da_m = tb.a - target.a_star();
  s.de = tb.e - target.e_star();
  s.di_deg = (tb.i - target.inc) / c::DEG;
  s.target_met = tb.energy < 0 && std::fabs(s.da_m) <= kCriterionA && std::fabs(s.de) <= kCriterionE &&
                 std::fabs(s.di_deg) <= kCriterionIDeg;
  return s;
}

// Korean text of a failed plan (the planner's reasons are English, planner.cpp).
std::string plan_failure_ko(const PlanSummary& p) {
  struct Known {
    const char* en;
    const char* ko;
  };
  static const Known kKnown[] = {
      {"no successful theta_k in the scan", "기울이기 각을 바꿔 본 비행이 모두 실패했습니다"},
      {"ground", "지면에 닿았습니다"},
      {"PEG convergence failure", "PEG가 수렴하지 않았습니다"},
      {"guidance failure (cutoff condition)", "엔진 정지 조건을 판정하지 못했습니다"},
      {"apogee not found", "원지점을 예측하지 못했습니다"},
      {"cutoff condition decreased while armed", "엔진 정지 조건 값이 줄었습니다"},
      {"cutoff late", "엔진 정지가 늦었습니다"},
      {"planned events missing", "계획한 사건이 일어나지 않았습니다"},
      {"state not finite", "계산 값이 발산했습니다"},
      {"mass below half", "질량이 비정상입니다"},
      {"t_max", "계산 시간 한도를 넘었습니다"},
      {"last stage propellant depleted", "마지막 단의 연료가 떨어졌습니다"},
  };
  std::string ko;
  for (const Known& k : kKnown)
    if (p.fail.find(k.en) != std::string::npos) ko += (ko.empty() ? "" : ", ") + std::string(k.ko);
  if (ko.empty()) ko = "원인 미상";
  return "발사 전 계획이 실패해 비행하지 않았습니다: " + ko + " (" + p.fail + ")";
}

void add_sun_directions(MissionResult& res, const Ephemeris& eph, double t_sep, double t_end) {
  auto push = [&](double t) { res.sun_dir.push_back({t, normalized(eph.sun_position(t))}); };
  for (long k = 0; k * kSunStepAscent < t_sep; ++k) push(k * kSunStepAscent);
  for (long k = 0; t_sep + k * kSunStepOrbit < t_end; ++k) push(t_sep + k * kSunStepOrbit);
  push(t_end);
}

void run(const MissionInputs& in, const std::filesystem::path& data_dir, MissionProgress& prog,
         const std::atomic<bool>& cancel, MissionResult& res) {
  res.error_ko = validate_inputs(in);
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

  // ---- pre-launch planning and the guided flight, in the mission's one world
  const auto t_ascent = Clock::now();
  const d3::World world(world_config(in, gravity_file));
  res.theta0 = world.earth_angle(0.0);
  prog.stage = kStagePlanning;
  AscentCallbacks cb;
  cb.planning = [&](int done, int expected) {
    prog.plan_flights = done;
    prog.fraction = std::min(kPlanFractionMax, static_cast<double>(done) / expected);
  };
  cb.flying = [&](double t, double t_expected) {
    if (prog.stage.load() != kStageAscent) {
      prog.fraction = 0.0;
      prog.stage = kStageAscent;
    }
    prog.sim_time = t;
    prog.fraction = t_expected > 0 ? std::clamp(t / t_expected, 0.0, 1.0) : 0.0;
    prog.f107 = in.solar.f107(t);
  };
  const AscentRun a = run_ascent(in, world, cb, &cancel);
  res.ascent_cpu_s = seconds_since(t_ascent);
  res.flight_cpu_s = a.flight_seconds;
  res.plan = a.plan;
  if (a.cancelled && !a.flown) {  // cancelled while planning
    res.cancelled = true;
    return;
  }
  if (!a.flown) {
    res.error_ko = plan_failure_ko(a.plan);
    return;
  }
  res.ascent = a.samples;
  res.events = mission_events(a);
  const double t_sep = a.t_cut;
  if (a.cancelled) {
    res.cancelled = true;
    add_sun_directions(res, world.ephemeris(), t_sep, t_sep);
    return;
  }
  prog.fraction = 1.0;
  res.insertion = insertion_summary(in, a);
  res.events.push_back({t_sep, res.insertion.reached_orbit ? kSeparationLabel : kFailedEndLabel});

  // ---- orbit, from the state at the last engine cutoff
  OrbitScenario sc;
  sc.initial = {a.r_cut, a.v_cut};
  sc.t0 = t_sep;
  sc.epoch = world.ephemeris().epoch();
  sc.sat = {in.drag_bc, in.srp_bc};
  sc.solar = in.solar;
  sc.max_days = in.orbit_days;
  prog.sim_time = t_sep;
  prog.fraction = 0.0;
  // the reference of the daily means (run_orbit's geodetic altitude), until the first one
  prog.mean_alt_km = current_altitude_m(eci_to_ecef(a.r_cut, world.earth_angle(t_sep))) / 1e3;
  prog.f107 = in.solar.f107(t_sep);
  prog.ascent_end_time = t_sep;
  prog.stage = kStageOrbit;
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
  progress.stage = kStageWaiting;
  progress.plan_flights = 0;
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
  progress.stage = kStageDone;
  return res;
}

}  // namespace fts::sim
