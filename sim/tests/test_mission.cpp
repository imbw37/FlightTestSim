#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "fts/constants.hpp"
#include "fts/ephemeris.hpp"
#include "fts/forces.hpp"
#include "fts/gravity.hpp"
#include "fts/scenario_json.hpp"
#include "fts/orbit_mission.hpp"
#include "fts/sim/playback.hpp"
#include "fts/sim/ascent.hpp"
#include "fts/sim/input_check.hpp"
#include "fts/sim/mission.hpp"
#include "fts/sim/world_config.hpp"
#include "fts/time_frames.hpp"
#include "baseline.hpp"  // d4::kProductCoastFrame
#include "orbit.hpp"     // d4::two_body, kRref

using namespace fts;
using namespace fts::sim;

namespace {
const std::string kData = FTS_DATA_DIR;
constexpr double kDeg = 3.14159265358979323846 / 180.0;

bool has_event(const MissionResult& r, const std::string& label) {
  return std::any_of(r.events.begin(), r.events.end(), [&](const MissionEvent& e) { return e.label_ko == label; });
}

std::string g17(double x) {
  char b[64];
  std::snprintf(b, sizeof b, "%.17g", x);
  return b;
}

bool same_bits(const Vec3& a, const Vec3& b) { return std::memcmp(&a, &b, sizeof(Vec3)) == 0; }

// The D4 experiment's missions (missions.cpp mission_by_name) with the experiment world's
// defaults: 35 N (BGTO 5 N), longitude 0, 21 March 12:00 local solar time, default solar cycle.
MissionInputs experiment_inputs(const std::string& name) {
  MissionInputs in;
  in.site_lon_deg = 0.0;
  in.orbit_days = 0.1;
  if (name == "A500") {
    in.rocket = RocketId::A, in.payload_kg = 300, in.alt_km = 500, in.incl_deg = 51.6;
  } else if (name == "A500S") {  // the descending (south) launch solution
    in.rocket = RocketId::A, in.payload_kg = 300, in.alt_km = 500, in.incl_deg = 51.6;
    in.launch = LaunchSolution::South;
  } else if (name == "B400") {
    in.rocket = RocketId::B, in.payload_kg = 5000, in.alt_km = 400, in.incl_deg = 51.6;
  } else if (name == "BGTO") {
    in.rocket = RocketId::B, in.payload_kg = 1500, in.kind = TargetKind::Elliptical;
    in.perigee_km = 250, in.apogee_km = 35786, in.incl_deg = 6.0, in.site_lat_deg = 5.0;
  } else if (name == "A1200") {
    in.rocket = RocketId::A, in.payload_kg = 300, in.alt_km = 1200, in.incl_deg = 97.6;
  } else if (name == "A500_gust") {  // F3_A500_gust: d3.gust_shape=4 (M300) gust_hb_km=8 gust_az=90 misalign=0.4 misalign_az=90
    in.rocket = RocketId::A, in.payload_kg = 300, in.alt_km = 500, in.incl_deg = 51.6;
    in.dist.gust = GustModel::Model1997, in.dist.gust_size_m = 300, in.dist.gust_base_km = 8, in.dist.gust_dir_deg = 90;
    in.dist.misalign_on = true, in.dist.misalign_deg = 0.4, in.dist.misalign_az_deg = 90;
  } else if (name == "A500_sep") {  // F3_A500_sep: d3.sep_p=2 sep_y=-2
    in.rocket = RocketId::A, in.payload_kg = 300, in.alt_km = 500, in.incl_deg = 51.6;
    in.dist.sep_rate_on = true, in.dist.sep_pitch_dps = 2, in.dist.sep_yaw_dps = -2;
  }
  return in;
}

MissionResult run(const MissionInputs& in) {
  MissionProgress p;
  std::atomic<bool> cancel{false};
  return run_mission(in, kData, p, cancel);
}

// One run per experiment mission in this process (the A 500 km run is shared by two cases).
const MissionResult& experiment_run(const char* name) {  // const char*: no temporary (-Wdangling-reference)
  static std::map<std::string, MissionResult> runs;
  auto it = runs.find(name);
  if (it == runs.end()) it = runs.emplace(name, run(experiment_inputs(name))).first;
  return it->second;
}

// The experiment's metrics of the state at the last cutoff (missions.cpp put_flight_elements),
// printed as `d4_guidance --run` prints them (%.17g).
std::map<std::string, std::string> cutoff_metrics(const MissionInputs& in, const MissionResult& r) {
  const d4::Target tg = guidance_target(in);
  const Vec3 rr = r.insertion.r, vv = r.insertion.v;
  const d4::TwoBody tb = d4::two_body(rr, vv);
  std::map<std::string, std::string> o;
  o["f_da"] = g17(tb.a - tg.a_star());
  o["f_de"] = g17(tb.e - tg.e_star());
  o["f_di_deg"] = g17((tb.i - tg.inc) / kDeg);
  o["f_dr"] = g17(norm(rr) - (d4::kRref + tg.h_lo()));
  o["f_fpa_deg"] = g17(std::asin(dot(rr, vv) / (norm(rr) * norm(vv))) / kDeg);
  o["f_hp_km"] = g17((tb.r_peri - d4::kRref) / 1e3);
  o["f_ha_km"] = g17((tb.r_apo - d4::kRref) / 1e3);
  o["f_t_end"] = g17(r.insertion.sep_time);
  o["f_remaining"] = g17(r.insertion.remaining_kg);
  o["f_remaining_last"] = g17(r.insertion.remaining_last_kg);
  o["p_theta_deg"] = g17(r.plan.kick_deg);
  o["p_psi_deg"] = g17(r.plan.azimuth_deg);
  o["p_remaining"] = g17(r.plan.remaining_kg);
  o["p_flights"] = g17(r.plan.flights);
  return o;
}

// Common checks of a mission that reached its target (orbit run of in.orbit_days).
void check_reached(const MissionInputs& in, const MissionResult& r) {
  REQUIRE(r.error_ko.empty());
  CHECK_FALSE(r.cancelled);
  const InsertionSummary& ins = r.insertion;
  MESSAGE((in.rocket == RocketId::A ? "A " : "B ") << in.payload_kg << " kg: da " << ins.da_m << " m, de " << ins.de
                                                   << ", di " << ins.di_deg << " deg, remaining " << ins.remaining_kg
                                                   << " kg; plan " << r.plan.flights << " flights "
                                                   << r.plan.seconds << " s, flight " << r.flight_cpu_s
                                                   << " s, orbit " << r.orbit_cpu_s << " s");
  CHECK(r.plan.ok);
  CHECK_FALSE(r.plan.shortage);
  CHECK(ins.outcome == GuidanceOutcome::Reached);
  CHECK(ins.reached_orbit);
  CHECK(ins.target_met);
  CHECK(std::fabs(ins.da_m) <= 1000);
  CHECK(std::fabs(ins.de) <= 0.001);
  CHECK(std::fabs(ins.di_deg) <= 0.01);
  CHECK(ins.remaining_kg > 0);

  // ascent samples at 10 Hz, then the cutoff state. The d3 log takes the first frame start at
  // or after the previous row + 0.1 s; frames shortened to an event put the later rows off the
  // frame grid, so a spacing can exceed 0.1 s by up to one frame (a guided-coast frame of
  // h_coast is the longest).
  REQUIRE(r.ascent.size() > 100);
  for (size_t i = 1; i + 1 < r.ascent.size(); ++i) {
    const double dt = r.ascent[i].t - r.ascent[i - 1].t;
    if (dt < 0.1 - 1e-9 || dt > 0.1 + d4::kProductCoastFrame + 1e-9) {
      FAIL_CHECK("sample spacing " << dt << " at t = " << r.ascent[i].t);
      break;
    }
  }
  CHECK(r.ascent.front().t == 0.0);
  CHECK(r.ascent.back().t == ins.sep_time);
  CHECK(r.ascent.front().stage == 0);
  CHECK(r.ascent.back().stage == (in.rocket == RocketId::A ? 1 : 2));

  // events
  for (const char* e : {"이륙", "최대 동압", "1단 정지·분리", "페어링 분리", "2단 점화", "엔진 정지", "위성 분리"}) {
    CAPTURE(std::string(e));
    CHECK(has_event(r, e));
  }
  if (in.kind == TargetKind::Circular) {  // two burns (above H_dir 250 km)
    CHECK(has_event(r, "관성 비행"));
    CHECK(has_event(r, "재점화"));
  }
  CHECK(std::is_sorted(r.events.begin(), r.events.end(),
                       [](const MissionEvent& a, const MissionEvent& b) { return a.t < b.t; }));
  CHECK_FALSE(has_event(r, "비행 종료(목표 미달)"));
  CHECK_FALSE(has_event(r, "엔진 정지 (연료 소진)"));
  CHECK_FALSE(has_event(r, "재진입"));

  // angle of attack: a value while the flight computes the aerodynamic force, i.e. up to the
  // fairing separation (d3::Flight::update_aero_models), none after it (the screen shows a
  // dash and ascent.csv an empty cell: above the atmosphere the angle between the nose and
  // the velocity relative to the rotating atmosphere says nothing about the attitude)
  {
    const auto fairing = std::find_if(r.events.begin(), r.events.end(),
                                      [](const MissionEvent& e) { return e.label_ko == "페어링 분리"; });
    REQUIRE(fairing != r.events.end());
    int n_with = 0, n_without = 0, n_wrong = 0;
    double first_wrong = -1;
    for (const AscentSample& s : r.ascent) {
      const bool with = s.t < fairing->t;
      ++(with ? n_with : n_without);
      const bool ok = with ? (s.alpha_deg >= 0 && s.alpha_deg <= 180) : std::isnan(s.alpha_deg);
      if (!ok && n_wrong++ == 0) first_wrong = s.t;
    }
    CAPTURE(fairing->t);
    CAPTURE(first_wrong);
    CHECK(n_wrong == 0);
    CHECK(n_with > 1000);
    CHECK(n_without > 1000);
    CHECK(std::isnan(r.ascent.back().alpha_deg));  // the hand-over state
  }

  // coast attitude (decision 0007 section 2.6 as amended): from 30 s after the first cutoff
  // until the turn to the second burn's direction (kProductCoastAlign before the re-ignition)
  // the nose follows the inertial velocity and the same side (body +z) faces the Earth, i.e.
  // the nadir's part across the velocity (on a transfer to a high orbit the nose climbs with
  // the velocity, so +z itself leaves the nadir by the flight-path angle); after the turn (a
  // few degrees at 2 deg/s, settled within 15 s) the nose holds the direction it has at the
  // re-ignition
  const auto coast = std::find_if(r.events.begin(), r.events.end(),
                                  [](const MissionEvent& e) { return e.label_ko == "관성 비행"; });
  if (coast != r.events.end()) {
    const auto reign = std::find_if(coast, r.events.end(), [](const MissionEvent& e) {
      return e.label_ko == "재점화" || e.label_ko.find("둘째 연소") != std::string::npos;
    });
    REQUIRE(reign != r.events.end());
    const auto angle = [](const Vec3& a, const Vec3& b) {
      return std::acos(std::clamp(dot(a, b) / (norm(a) * norm(b)), -1.0, 1.0));
    };
    const double t_turn = reign->t - d4::kProductCoastAlign;
    const AscentSample* at_ig = nullptr;      // the last sample before the re-ignition
    const AscentSample* before_turn = nullptr;  // the last sample 1 s or more before the turn
    for (const AscentSample& s : r.ascent) {
      if (s.t <= t_turn - 1) before_turn = &s;
      if (s.t <= reign->t) at_ig = &s;
    }
    REQUIRE(at_ig != nullptr);
    REQUIRE(before_turn != nullptr);
    const Vec3 nose_ig = d3::rotate(at_ig->q, {1, 0, 0});
    double worst = 0, worst_side = 0, worst_hold = 0;
    int n = 0, n_hold = 0;
    for (const AscentSample& s : r.ascent) {
      const Vec3 nose = d3::rotate(s.q, {1, 0, 0});
      if (s.t >= coast->t + 30 && s.t <= t_turn - 1) {
        worst = std::max(worst, angle(nose, s.v));
        const Vec3 vh = s.v / norm(s.v);
        worst_side = std::max(worst_side, angle(d3::rotate(s.q, {0, 0, 1}), -1.0 * s.r + dot(s.r, vh) * vh));
        ++n;
      }
      if (s.t >= t_turn + 15 && s.t <= reign->t) {
        worst_hold = std::max(worst_hold, angle(nose, nose_ig));
        ++n_hold;
      }
    }
    MESSAGE("coast: nose within " << worst / kDeg << " deg of the velocity and body +z within "
                                  << worst_side / kDeg << " deg of the Earth side over " << n << " samples; turn of "
                                  << angle(d3::rotate(before_turn->q, {1, 0, 0}), nose_ig) / kDeg
                                  << " deg; held within " << worst_hold / kDeg << " deg over " << n_hold
                                  << " samples");
    CHECK(n > 1000);
    CHECK(worst <= 0.1 * kDeg);
    CHECK(worst_side <= 5 * kDeg);
    CHECK(n_hold > 400);
    CHECK(worst_hold <= 0.01 * kDeg);
  }

  // the orbit run starts at the separation from the cutoff state
  REQUIRE_FALSE(r.orbit.snapshots.empty());
  CHECK(r.orbit.snapshots.front().t == ins.sep_time);
  CHECK(same_bits(r.orbit.snapshots.front().s.r, ins.r));
  CHECK(same_bits(r.orbit.snapshots.front().s.v, ins.v));
  CHECK(r.orbit.end_time == doctest::Approx(ins.sep_time + in.orbit_days * c::DAY));
  CHECK_FALSE(r.orbit.reentered);
}

// The 17-digit comparison with the experiment (`d4_guidance --run NAME`, experiment build).
void check_experiment(const std::string& name, const std::map<std::string, std::string>& expected) {
  const MissionInputs in = experiment_inputs(name);
  const MissionResult& r = experiment_run(name.c_str());
  CAPTURE(name);
  check_reached(in, r);
  const std::map<std::string, std::string> got = cutoff_metrics(in, r);
  for (const auto& [k, v] : expected) {
    CAPTURE(k);
    REQUIRE(got.count(k) == 1);
    CHECK(got.at(k) == v);
  }
}

void wait_until(const std::atomic<bool>& done, const std::function<bool()>& cond) {
  const auto t0 = std::chrono::steady_clock::now();
  while (!done && !cond() && std::chrono::steady_clock::now() - t0 < std::chrono::minutes(10))
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
}

// Runs a mission on a thread, sets the cancel flag once cond() holds and returns the seconds
// from the cancel to the return.
double cancel_when(const MissionInputs& in, MissionProgress& p, MissionResult& r, const std::function<bool()>& cond) {
  std::atomic<bool> cancel{false};
  std::atomic<bool> done{false};
  std::thread worker([&] {
    r = run_mission(in, kData, p, cancel);
    done = true;
  });
  wait_until(done, cond);
  cancel = true;
  const auto t0 = std::chrono::steady_clock::now();
  worker.join();
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

TEST_CASE("missing data dir reports error") {
  MissionProgress p;
  std::atomic<bool> cancel{false};
  MissionResult r;
  CHECK_NOTHROW(r = run_mission(MissionInputs{}, "/nonexistent/fts-data", p, cancel));
  CHECK_FALSE(r.error_ko.empty());
  CHECK(r.ascent.empty());
  CHECK(p.stage.load() == kStageDone);
}

TEST_CASE("damaged gravity file reports error with advice") {
  // a file cut off below the degree the run needs, in a folder with a Hangul name
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / fs::path(u8"fts 손상 시험");
  fs::create_directories(dir / "gravity");
  {
    std::ifstream src(fs::path(kData) / "gravity" / "EGM2008_120.gfc");
    std::ofstream dst(dir / "gravity" / "EGM2008_120.gfc");
    REQUIRE(src.good());
    std::string line;
    for (int n = 0; n < 60 && std::getline(src, line); ++n) dst << line << '\n';
  }
  MissionProgress p;
  std::atomic<bool> cancel{false};
  MissionResult r;
  CHECK_NOTHROW(r = run_mission(MissionInputs{}, dir, p, cancel));
  CHECK(r.error_ko.find("읽지 못했습니다") != std::string::npos);
  CHECK(r.error_ko.find("다시 풀어") != std::string::npos);
  CHECK(r.ascent.empty());
  CHECK(p.stage.load() == kStageDone);
  std::error_code ec;
  fs::remove_all(dir, ec);
}

TEST_CASE("invalid inputs report error") {
  MissionProgress p;
  std::atomic<bool> cancel{false};
  MissionInputs in;
  in.incl_deg = 20;  // below the site latitude 35 deg
  MissionResult r;
  CHECK_NOTHROW(r = run_mission(in, kData, p, cancel));
  CHECK_FALSE(r.error_ko.empty());

  MissionInputs bad_payload;
  bad_payload.payload_kg = 0;
  CHECK_FALSE(run_mission(bad_payload, kData, p, cancel).error_ko.empty());

  MissionInputs bad_date;
  bad_date.month = 2;
  bad_date.day = 30;
  CHECK_FALSE(run_mission(bad_date, kData, p, cancel).error_ko.empty());

  MissionInputs bad_days;
  bad_days.orbit_days = 0;
  CHECK_FALSE(run_mission(bad_days, kData, p, cancel).error_ko.empty());

  MissionInputs low;
  low.alt_km = kTargetAltitudeMinKm - 1;
  const MissionResult rl = run_mission(low, kData, p, cancel);
  CHECK(rl.error_ko.find("입력 범위") != std::string::npos);
  CHECK(rl.plan.flights == 0);  // checked before the planning
}

TEST_CASE("input check: the altitude limits of decision 0007") {
  MissionInputs in;
  CHECK(validate_inputs(in).empty());
  in.alt_km = kTargetAltitudeMinKm;
  CHECK(validate_inputs(in).empty());
  CHECK(kTargetAltitudeMinKm == 200.0);
  in.alt_km = kTargetAltitudeMinKm - 0.5;
  CHECK(validate_inputs(in) == "목표 고도 199.5 km는 입력 범위(200 ~ 40,000 km) 밖입니다.");
  in.alt_km = kTargetAltitudeMaxKm;  // the limits themselves are inside the range
  CHECK(validate_inputs(in).empty());
  in.alt_km = kTargetAltitudeMaxKm + 1;
  CHECK_FALSE(validate_inputs(in).empty());
  in.alt_km = 30000;  // far beyond rocket A's reach: the planner decides that, not the check
  in.payload_kg = 5000;
  CHECK(validate_inputs(in).empty());

  MissionInputs el;
  el.kind = TargetKind::Elliptical;
  CHECK(validate_inputs(el).empty());  // 250 x 35,786 km
  el.perigee_km = 199.5;  // between the provisional 160 km and decision 0007's 200 km
  CHECK(validate_inputs(el).find("근지점") != std::string::npos);
  el.perigee_km = kTargetAltitudeMinKm;
  el.apogee_km = kTargetAltitudeMaxKm;
  CHECK(validate_inputs(el).empty());
  el.perigee_km = 250;
  el.apogee_km = 40001;
  CHECK(validate_inputs(el).find("원지점") != std::string::npos);
  el.apogee_km = 200;  // below the perigee
  CHECK(validate_inputs(el) == "목표 원지점 고도는 근지점 고도보다 낮을 수 없습니다.");
  CHECK(target_range_text().find("200 ~ 40,000 km") != std::string::npos);
  CHECK(target_range_text().find("잠정") == std::string::npos);
}

TEST_CASE("product settings: decision 0006 as amended by decision 0007 (section 2.10)") {
  const d4::PlanResult pr;  // baseline_flight_config reads only the launch azimuth from it
  for (const double payload : {1.0, 300.0, 5000.0}) {
    CAPTURE(payload);
    const d3::FlightConfig a =
        d4::baseline_flight_config(d4::example_vehicle("A", payload), pr, d4::product_settings());
    CHECK(a.keep_integrator_restart);
    CHECK(a.ctl.wn_min == 2.5);
    const d3::FlightConfig b =
        d4::baseline_flight_config(d4::example_vehicle("B", payload), pr, d4::product_settings());
    CHECK(b.keep_integrator_restart);
    CHECK(b.ctl.wn_min == 2.0);
  }
  // coast attitude: the product follows the velocity, the experiment's baseline does not
  const d4::Target tgt;
  CHECK(d4::baseline_plan_config(d4::example_vehicle("A", 300.0), tgt, d4::product_settings()).guidance.coast_align ==
        d4::kProductCoastAlign);
  CHECK(d4::baseline_plan_config(d4::example_vehicle("A", 300.0), tgt, d4::AscentSettings{}).guidance.coast_align < 0);
  CHECK(d4::kProductCoastAlign == 60.0);
  // the experiment's baseline stays decision 0006 as first decided (D3 results, D4 test V9)
  for (const char* rocket : {"A", "B"}) {
    CAPTURE(std::string(rocket));
    const d3::FlightConfig c =
        d4::baseline_flight_config(d4::example_vehicle(rocket, 300.0), pr, d4::AscentSettings{});
    CHECK_FALSE(c.keep_integrator_restart);
    CHECK(c.ctl.wn_min == 2.0);
  }
}

TEST_CASE("angle of attack is recorded while the flight computes the aerodynamic force") {
  // AscentSample::alpha_deg has a value where this is true, NaN elsewhere (ascent.cpp)
  const double inf = std::numeric_limits<double>::infinity();
  CHECK(aero_force_computed(0.0, true, inf));  // the fairing is attached
  CHECK(aero_force_computed(199.3, true, 199.338));
  CHECK(aero_force_computed(std::nextafter(199.338, 0.0), true, 199.338));
  // the row at the event's time: the separation was made at the end of the frame before
  CHECK_FALSE(aero_force_computed(199.338, true, 199.338));
  CHECK_FALSE(aero_force_computed(199.4, true, 199.338));
  CHECK_FALSE(aero_force_computed(1e9, true, 199.338));
  // a vehicle without a fairing: d3::Flight never computes the aerodynamic force
  CHECK_FALSE(aero_force_computed(0.0, false, inf));
  CHECK_FALSE(aero_force_computed(10.0, false, 199.338));
}

TEST_CASE("disturbance inputs map to the flight's disturbances (decision 0006 section 2.8)") {
  DisturbanceInputs d;  // all off
  d3::Disturbances f = flight_disturbances(d);
  CHECK(f.misalign_angle == 0.0);
  CHECK(f.sep_rate.x == 0.0);
  CHECK(f.sep_rate.y == 0.0);
  CHECK(f.sep_rate.z == 0.0);
  CHECK_FALSE(f.gust.active());

  d.misalign_on = true, d.misalign_deg = 0.4, d.misalign_az_deg = 270;
  d.sep_rate_on = true, d.sep_pitch_dps = 2, d.sep_yaw_dps = -1.5;
  d.gust = GustModel::Model1997, d.gust_size_m = 150, d.gust_base_km = 6, d.gust_dir_deg = 180;
  f = flight_disturbances(d);
  CHECK(f.misalign_angle == 0.4 * kDeg);  // the experiment's key conversion x * pi / 180
  CHECK(f.misalign_azimuth == 270 * kDeg);
  CHECK(f.sep_rate.x == 0.0);  // roll: none
  CHECK(f.sep_rate.y == 2 * kDeg);
  CHECK(f.sep_rate.z == -1.5 * kDeg);
  CHECK(f.gust.model == d3::rules::GustModel::Model1997);
  CHECK(f.gust.length == 150.0);
  CHECK(f.gust.base_alt == 6000.0);
  CHECK(f.gust.azimuth == 180 * kDeg);
  d.gust = GustModel::Classical, d.gust_size_m = 60;
  CHECK(flight_disturbances(d).gust.model == d3::rules::GustModel::Classical);
  CHECK(flight_disturbances(d).gust.length == 60.0);

  // switched off: the values are kept for the screen but not flown
  d.misalign_on = false, d.sep_rate_on = false, d.gust = GustModel::None;
  f = flight_disturbances(d);
  CHECK(f.misalign_angle == 0.0);
  CHECK(f.sep_rate.y == 0.0);
  CHECK_FALSE(f.gust.active());
}

TEST_CASE("disturbance input ranges (decision 0006 section 2.8)") {
  DisturbanceInputs d;
  CHECK(check_disturbances(d).empty());
  d.misalign_deg = 5, d.sep_pitch_dps = 9, d.gust_base_km = 30;  // switched off: not checked
  CHECK(check_disturbances(d).empty());

  DisturbanceInputs m;
  m.misalign_on = true;
  m.misalign_deg = 0.40;
  CHECK(check_disturbances(m).empty());
  m.misalign_deg = 0.41;
  CHECK(check_disturbances(m) == "추력 비정렬 0.41°는 확인한 범위(0 ~ 0.40°) 밖입니다.");
  m.misalign_deg = -0.1;
  CHECK_FALSE(check_disturbances(m).empty());
  m.misalign_deg = 0.2, m.misalign_az_deg = std::numeric_limits<double>::quiet_NaN();
  CHECK_FALSE(check_disturbances(m).empty());

  DisturbanceInputs s;
  s.sep_rate_on = true, s.sep_pitch_dps = -2, s.sep_yaw_dps = 2;
  CHECK(check_disturbances(s).empty());
  s.sep_yaw_dps = 2.01;
  CHECK(check_disturbances(s) == "분리 각속도(요) 2.01°/s는 확인한 범위(-2 ~ 2°/s) 밖입니다.");

  DisturbanceInputs g;
  g.gust = GustModel::Model1997;
  for (double size : {150.0, 300.0}) {
    g.gust_size_m = size;
    CHECK(check_disturbances(g).empty());
  }
  g.gust_size_m = 200;
  CHECK(check_disturbances(g) == "1997 모형 돌풍의 반폭은 150 m나 300 m여야 합니다.");
  g.gust = GustModel::Classical;
  CHECK(check_disturbances(g).empty());  // 200 m: a classical thickness in 60 ~ 300 m
  g.gust_size_m = 59;
  CHECK(check_disturbances(g) == "고전 돌풍의 두께 59 m는 확인한 범위(60 ~ 300 m) 밖입니다.");
  g.gust_size_m = 300, g.gust_base_km = 14;
  CHECK(check_disturbances(g).empty());
  g.gust_base_km = 1.9;
  CHECK(check_disturbances(g) == "돌풍 바닥 고도 1.9 km는 확인한 범위(2 ~ 14 km) 밖입니다.");

  // the mission refuses to start with a disturbance out of range, before the planning
  MissionInputs in;
  in.dist = m;
  in.dist.misalign_az_deg = 90, in.dist.misalign_deg = 0.5;
  CHECK(validate_inputs(in) == "추력 비정렬 0.5°는 확인한 범위(0 ~ 0.40°) 밖입니다.");
}

// Satellite-only mode (design 4.1): the orbit run of fts_orbit's "satellite_only" scenario.
MissionInputs satellite_inputs() {
  MissionInputs in;
  in.mode = MissionMode::SatelliteOnly;
  in.sat = {450.0, 820.5, 97.4, 33.25, 271.0, 12.5};
  in.month = 7, in.day = 4, in.local_solar_hour = 6.5;  // Greenwich local solar time
  in.drag_bc = 0.031, in.srp_bc = 0.017;
  in.solar = {75.0, 190.0, 0.25, 12.0};
  in.orbit_days = 1.0;
  in.payload_kg = 0, in.incl_deg = 1.0;  // launch-only inputs: not used, not checked
  in.dist.misalign_on = true, in.dist.misalign_deg = 9;
  return in;
}

TEST_CASE("satellite-only mission equals the orbit tool's scenario") {
  const MissionInputs in = satellite_inputs();
  const MissionResult r = run(in);
  REQUIRE(r.error_ko.empty());
  CHECK(r.mode == MissionMode::SatelliteOnly);
  CHECK(r.ascent.empty());
  CHECK(r.plan.flights == 0);

  // the same scenario written by hand, as fts_orbit reads it (fts_orbit --example)
  const nlohmann::json j = nlohmann::json::parse(R"({"mode":"satellite_only",
    "start":{"month":7,"day":4,"local_solar_hour":6.5},
    "orbit":{"perigee_alt_km":450,"apogee_alt_km":820.5,"inclination_deg":97.4,"raan_deg":33.25,"argp_deg":271,
             "mean_anomaly_deg":12.5},
    "satellite":{"drag_bc_m2_per_kg":0.031,"srp_bc_m2_per_kg":0.017},
    "environment":{"f107_min":75,"f107_max":190,"solar_phase0":0.25,"ap":12},
    "numerics":{"gravity_degree":36,"rtol":1e-13,"max_days":1}})");
  const OrbitScenario sc = scenario_from_json(j);
  const GravityField g = GravityField::load_gfc(kData + "/gravity/EGM2008_120.gfc", sc.gravity_degree);
  const OrbitResult o = run_orbit(sc, g);
  REQUIRE(r.orbit.snapshots.size() == o.snapshots.size());
  REQUIRE(o.snapshots.size() > 100);
  for (size_t k = 0; k < o.snapshots.size(); ++k) {
    CAPTURE(k);
    CHECK(r.orbit.snapshots[k].t == o.snapshots[k].t);
    CHECK(same_bits(r.orbit.snapshots[k].s.r, o.snapshots[k].s.r));
    CHECK(same_bits(r.orbit.snapshots[k].s.v, o.snapshots[k].s.v));
  }
  REQUIRE(r.orbit.daily.size() == o.daily.size());
  CHECK(r.orbit.daily.back().mean_alt_km == o.daily.back().mean_alt_km);
  CHECK(r.orbit.end_time == o.end_time);

  // the screen: the Earth's angle and the Sun of the scenario's epoch, no ascent in the timeline
  const Ephemeris eph(sc.epoch);
  CHECK(r.theta0 == eph.earth_rotation_angle(0.0));
  REQUIRE_FALSE(r.sun_dir.empty());
  CHECK(r.sun_dir.front().first == 0.0);
  CHECK(r.sun_dir.back().first == r.orbit.end_time);
  const Timeline tl = make_timeline(r);
  CHECK(tl.t_launch == 0.0);
  CHECK(tl.t_sep == 0.0);
  CHECK(tl.t_end == r.orbit.end_time);
  CHECK(phase_at(tl, 0.0) == Phase::Orbit);
  REQUIRE_FALSE(r.events.empty());
  CHECK(r.events.front().label_ko == "궤도 계산 시작");
  CHECK(r.events.front().t == 0.0);
}

TEST_CASE("satellite-only inputs are checked") {
  MissionInputs in = satellite_inputs();
  CHECK(validate_inputs(in).empty());  // launch-only inputs and disturbances are not checked
  in.sat.perigee_km = 119.9;
  CHECK(validate_inputs(in) == "근지점 고도는 120 km 이상이어야 합니다.");
  in.sat.perigee_km = 500, in.sat.apogee_km = 499;
  CHECK(validate_inputs(in) == "원지점 고도는 근지점 고도보다 낮을 수 없습니다.");
  in.sat.apogee_km = 500, in.sat.incl_deg = 180.5;
  CHECK(validate_inputs(in) == "경사각은 0° 이상 180° 이하여야 합니다.");
  in.sat.incl_deg = 0, in.sat.raan_deg = std::numeric_limits<double>::infinity();
  CHECK(validate_inputs(in) == "입력값에 숫자가 아닌 값이 있습니다.");
  in.sat.raan_deg = -400;  // any angle
  CHECK(validate_inputs(in).empty());
  in.month = 2, in.day = 30;  // the common checks still apply
  CHECK(validate_inputs(in) == "날짜가 올바르지 않습니다.");
  in.month = 3, in.orbit_days = 0;
  CHECK_FALSE(validate_inputs(in).empty());
}

TEST_CASE("guidance target uses both ellipse altitudes") {
  MissionInputs in = experiment_inputs("BGTO");
  const d4::Target t = guidance_target(in);
  CHECK(t.elliptic);
  CHECK(t.h_p == 250e3);
  CHECK(t.h_a == 35786e3);
  CHECK(t.inc == 6.0 * kDeg);
  in.kind = TargetKind::Circular;
  in.alt_km = 500;
  const d4::Target c = guidance_target(in);
  CHECK_FALSE(c.elliptic);
  CHECK(c.h_c == 500e3);
}

TEST_CASE("plan that cannot fly reports error without a flight") {
  MissionInputs in;
  in.payload_kg = 10000;  // A: lift-off thrust-to-weight below 1, every planner flight fails
  in.orbit_days = 1;
  MissionProgress p;
  std::atomic<bool> cancel{false};
  MissionResult r;
  CHECK_NOTHROW(r = run_mission(in, kData, p, cancel));
  MESSAGE("error: " << r.error_ko);
  CHECK(r.error_ko.find("발사 전 계획이 실패해 비행하지 않았습니다") != std::string::npos);
  CHECK(r.error_ko.find("지면에 닿았습니다") != std::string::npos);
  CHECK_FALSE(r.plan.ok);
  CHECK(r.plan.flights > 0);
  CHECK(r.ascent.empty());
  CHECK(r.orbit.snapshots.empty());
  CHECK_FALSE(r.cancelled);
  CHECK(p.stage.load() == kStageDone);
}

TEST_CASE("mission cancel during planning stops quickly") {
  const MissionInputs in;  // A 500 km
  MissionProgress p;
  MissionResult r;
  const double waited = cancel_when(in, p, r, [&] { return p.plan_flights.load() >= 1; });
  MESSAGE("returned " << waited << " s after the cancel (one planner flight at most)");
  CHECK(waited < 5.0);
  CHECK(r.cancelled);
  CHECK(r.error_ko.empty());
  CHECK(r.plan.flights >= 1);
  CHECK(r.ascent.empty());
  CHECK(r.orbit.snapshots.empty());
  CHECK(p.stage.load() == kStageDone);
  CHECK(p.ascent_end_time.load() == 0.0);
}

TEST_SUITE("slow") {
  // Reference values: the experiment's flights with the product's configuration (decision 0007:
  // the calculation-time settings, the amended control rules and the coast attitude, baseline.hpp
  // product_settings),
  //   d4_guidance --run <NAME> --set hplan=0.05 --set hcoast=0.05 --set keepig=1 --set coastalign=60
  //               [--set d3.wn_min=2.5]
  // (the last setting for rocket A only), METRICS line (%.17g), as recorded in the experiment's
  // results: results/coast_attitude/ca60.csv (F1_A500-51.6_N, F1_A500-51.6_S, F1_B400_N,
  // F1_BGTO_N). The three north flights are digit for digit the values flown before the coast
  // attitude rule (results/t_timing_quiet_c3acbe9.csv; results/amended/all.csv has the same
  // values except p_flights: it was flown before the adaptive scan and so has more planner
  // flights). The south flight differs from results/amended/all.csv in the last digits of f_de
  // and f_fpa_deg (and in p_flights, for the reason above). The product sets the same fields
  // through d3::apply_amendment_0007 and product_settings instead of the experiment's --set
  // keys and flies in the same world, so every printed digit agrees.
  TEST_CASE("A 500 km equals the experiment") {
    check_experiment("A500", {
                                 {"f_da", "-0.00038997549563646317"},
                                 {"f_de", "9.1943600084132223e-07"},
                                 {"f_di_deg", "-7.8451733777376275e-05"},
                                 {"f_dr", "0.9061485193669796"},
                                 {"f_fpa_deg", "5.2135737810633703e-05"},
                                 {"f_hp_km", "499.99367560324816"},
                                 {"f_ha_km", "500.00632361680084"},
                                 {"f_t_end", "3135.7462765576124"},
                                 {"f_remaining", "190.99459302279408"},
                                 {"f_remaining_last", "190.99459302279408"},
                                 {"p_theta_deg", "2.7112668103569257"},
                                 {"p_psi_deg", "47.282793025716444"},
                                 {"p_remaining", "190.97728533931362"},
                                 {"p_flights", "17"},
                             });
  }

  // `d4_guidance --run A500-51.6 --set south=1` with the same settings
  // (results/coast_attitude/ca60.csv, F1_A500-51.6_S)
  TEST_CASE("A 500 km, south solution, equals the experiment") {
    check_experiment("A500S", {
                                  {"f_da", "-0.00038938689976930618"},
                                  {"f_de", "1.577586055008507e-06"},
                                  {"f_di_deg", "7.7770490712903616e-05"},
                                  {"f_dr", "-0.99161496944725513"},
                                  {"f_fpa_deg", "-9.0011092381905134e-05"},
                                  {"f_hp_km", "499.98914875759834"},
                                  {"f_ha_km", "500.01085046362783"},
                                  {"f_t_end", "3178.4250111610568"},
                                  {"f_remaining", "192.14160794345096"},
                                  {"f_remaining_last", "192.14160794345096"},
                                  {"p_theta_deg", "2.7434367119459777"},
                                  {"p_psi_deg", "132.71720697428358"},
                                  {"p_remaining", "192.1244209449128"},
                                  {"p_flights", "18"},
                              });
  }

  // Disturbances (decision 0006 section 2.8) set from the screen's inputs: the experiment's
  // F3_A500_gust and F3_A500_sep with the product's settings (results/coast_attitude/ca60.csv)
  TEST_CASE("A 500 km with a gust and a thrust misalignment equals the experiment") {
    check_experiment("A500_gust", {
                                      {"f_da", "-0.00039047375321388245"},
                                      {"f_de", "8.7579084753712592e-07"},
                                      {"f_di_deg", "3.5816414550436693e-05"},
                                      {"f_dr", "0.80849533528089523"},
                                      {"f_fpa_deg", "4.9724658800303007e-05"},
                                      {"f_hp_km", "499.99397580009418"},
                                      {"f_ha_km", "500.00602341895922"},
                                      {"f_t_end", "3135.7470193508316"},
                                      {"f_remaining", "190.98615100436615"},
                                      {"f_remaining_last", "190.98615100436615"},
                                      {"p_theta_deg", "2.7112668103569257"},
                                      {"p_psi_deg", "47.282793025716444"},
                                      {"p_remaining", "190.97728533931362"},
                                      {"p_flights", "17"},
                                  });
  }

  TEST_CASE("A 500 km with separation rates equals the experiment") {
    check_experiment("A500_sep", {
                                     {"f_da", "-0.00038997363299131393"},
                                     {"f_de", "9.1943952483718127e-07"},
                                     {"f_di_deg", "-7.84517208134354e-05"},
                                     {"f_dr", "0.90632705017924309"},
                                     {"f_fpa_deg", "5.2135726398235353e-05"},
                                     {"f_hp_km", "499.99367557901144"},
                                     {"f_ha_km", "500.00632364104035"},
                                     {"f_t_end", "3135.7462756614959"},
                                     {"f_remaining", "190.99460499393686"},
                                     {"f_remaining_last", "190.99460499393686"},
                                     {"p_theta_deg", "2.7112668103569257"},
                                     {"p_psi_deg", "47.282793025716444"},
                                     {"p_remaining", "190.97728533931362"},
                                     {"p_flights", "17"},
                                 });
  }

  TEST_CASE("B 400 km equals the experiment") {
    check_experiment("B400", {
                                 {"f_da", "-2.6608817279338837e-05"},
                                 {"f_de", "4.5477408301931682e-06"},
                                 {"f_di_deg", "-0.00017660758686570324"},
                                 {"f_dr", "0.02402764093130827"},
                                 {"f_fpa_deg", "0.00026056627655617005"},
                                 {"f_hp_km", "399.96917476300428"},
                                 {"f_ha_km", "400.03082518377806"},
                                 {"f_t_end", "3244.9090165103421"},
                                 {"f_remaining", "1364.9731736816427"},
                                 {"f_remaining_last", "1364.9731736816427"},
                                 {"p_theta_deg", "2.0999389659228336"},
                                 {"p_psi_deg", "47.275757705931809"},
                                 {"p_remaining", "1364.9275697056237"},
                                 {"p_flights", "18"},
                             });
  }

  // One burn and rocket B: the amendments change nothing here (no restart, B keeps 2.0 rad/s).
  TEST_CASE("B GTO equals the experiment") {
    check_experiment("BGTO", {
                                 {"f_da", "-0.0054364204406738281"},
                                 {"f_de", "8.795656536442209e-09"},
                                 {"f_di_deg", "-1.4333449607740488e-05"},
                                 {"f_dr", "-0.21558273863047361"},
                                 {"f_fpa_deg", "-0.00044496415368027559"},
                                 {"f_hp_km", "249.99978394294902"},
                                 {"f_ha_km", "35786.000205184209"},
                                 {"f_t_end", "572.38824965781714"},
                                 {"f_remaining", "1038.3834562051004"},
                                 {"f_remaining_last", "1038.3834562051004"},
                                 {"p_theta_deg", "2.6909830056250525"},
                                 {"p_psi_deg", "86.469107874378835"},
                                 {"p_remaining", "1038.3742292031923"},
                                 {"p_flights", "12"},
                             });
  }

  TEST_CASE("hand-over: orbit starts from the ascent's last state, same gravity") {
    const MissionInputs in = experiment_inputs("A500");
    const MissionResult& r = experiment_run("A500");
    REQUIRE(r.error_ko.empty());
    REQUIRE_FALSE(r.orbit.snapshots.empty());
    const AscentSample& last = r.ascent.back();
    const Snapshot& first = r.orbit.snapshots.front();
    CHECK(first.t == last.t);
    CHECK(same_bits(first.s.r, last.r));
    CHECK(same_bits(first.s.v, last.v));
    CHECK(r.insertion.sep_time == last.t);
    CHECK(r.events.back().label_ko == "위성 분리");
    CHECK(r.events.back().t == last.t);
    // Gravity at that state: the ascent world (EGM2008 36x36 + Sun + Moon with the indirect
    // term) vs the orbit force model with its drag and radiation pressure off (gravity field of
    // the orbit's degree 36 + the same third bodies), both from the mission's epoch.
    const std::filesystem::path file = std::filesystem::path(kData) / "gravity" / "EGM2008_120.gfc";
    const d3::World world(world_config(in, file));
    const GravityField field = GravityField::load_gfc(file, OrbitScenario{}.gravity_degree);
    const Ephemeris eph(world.ephemeris().epoch());
    const OrbitForceModel orbit{&field, OrbitScenario{}.gravity_degree, &eph, nullptr, {0.0, 0.0}, true, false, false};
    const Vec3 a_world = world.gravity(first.t, first.s.r);
    const Vec3 a_orbit = orbit.accel(first.t, first.s);
    const double diff = norm(a_world - a_orbit), rel = diff / norm(a_world);
    MESSAGE("|a_world| " << g17(norm(a_world)) << " m/s^2, |a_world - a_orbit| " << g17(diff) << " m/s^2 (relative "
                         << g17(rel) << ")");
    CHECK(rel <= 1e-15);
  }

  TEST_CASE("same inputs give the same result") {
    const MissionInputs in = experiment_inputs("A500");
    const MissionResult& a = experiment_run("A500");
    const MissionResult b = run(in);
    REQUIRE(a.error_ko.empty());
    REQUIRE(b.error_ko.empty());
    CHECK(same_bits(a.insertion.r, b.insertion.r));
    CHECK(same_bits(a.insertion.v, b.insertion.v));
    CHECK(a.insertion.sep_time == b.insertion.sep_time);
    CHECK(a.plan.flights == b.plan.flights);
    CHECK(a.plan.kick_deg == b.plan.kick_deg);
    REQUIRE(a.ascent.size() == b.ascent.size());
    CHECK(std::memcmp(&a.ascent.back(), &b.ascent.back(), sizeof(AscentSample)) == 0);
    REQUIRE(a.events.size() == b.events.size());
    for (size_t i = 0; i < a.events.size(); ++i) {
      CHECK(a.events[i].t == b.events[i].t);
      CHECK(a.events[i].label_ko == b.events[i].label_ko);
    }
    REQUIRE(a.orbit.snapshots.size() == b.orbit.snapshots.size());
    CHECK(same_bits(a.orbit.snapshots.back().s.r, b.orbit.snapshots.back().s.r));
  }

  TEST_CASE("propellant shortage: flown to depletion, orbit run from there") {
    MissionInputs in = experiment_inputs("A1200");
    // 1.1 x the planner capability M_max 345 kg of A 1,200 km 97.6 deg (D4 experiment, stage X
    // case "1.1 M_max"); the plan must report the shortage itself (checked below)
    in.payload_kg = 379.5;
    in.orbit_days = 1;
    MissionProgress p;
    std::atomic<bool> cancel{false};
    const MissionResult r = run_mission(in, kData, p, cancel);
    const InsertionSummary& ins = r.insertion;
    MESSAGE("A 1,200 km " << in.payload_kg << " kg: plan remaining " << r.plan.remaining_kg << " kg; perigee "
                          << ins.perigee_km << " km, apogee " << ins.apogee_km << " km, da " << ins.da_m
                          << " m, end t " << ins.sep_time << " s, reentered " << r.orbit.reentered);
    REQUIRE(r.error_ko.empty());
    CHECK(r.plan.ok);
    CHECK(r.plan.shortage);
    CHECK(r.plan.remaining_kg < 0);
    CHECK(ins.outcome == GuidanceOutcome::PropellantDepleted);
    CHECK_FALSE(ins.reached_orbit);
    CHECK_FALSE(ins.target_met);
    CHECK(std::fabs(ins.remaining_last_kg) < 1e-9);  // used up (rounding of the burnout step)
    CHECK(has_event(r, "엔진 정지 (연료 소진)"));
    CHECK(has_event(r, "비행 종료(목표 미달)"));
    CHECK_FALSE(has_event(r, "위성 분리"));
    REQUIRE_FALSE(r.orbit.snapshots.empty());
    CHECK(same_bits(r.orbit.snapshots.front().s.r, r.ascent.back().r));
    CHECK(r.orbit.snapshots.front().t == ins.sep_time);
    CHECK(p.stage.load() == kStageDone);
  }

  TEST_CASE("other date, longitude and solar maximum: A 500 km within the criteria") {
    MissionInputs in;  // A, 300 kg, 500 km, 51.6 deg, 35 N
    in.site_lon_deg = 127.0;
    in.month = 7;
    in.day = 15;
    in.local_solar_hour = 6.5;
    in.solar.phase0 = 0.36;  // solar maximum at launch (setup screen: 0.36 = 극대)
    in.orbit_days = 0.1;
    const MissionResult r = run(in);
    MESSAGE("F10.7 at launch " << in.solar.f107(0.0));
    check_reached(in, r);
    // the world of the inputs: Earth angle at launch and the Sun directions
    const Ephemeris eph(make_world_epoch({in.month, in.day, in.local_solar_hour, in.site_lon_deg * c::DEG}));
    CHECK(r.theta0 == doctest::Approx(eph.earth_rotation_angle(0)));
    REQUIRE(r.sun_dir.size() > 2);
    CHECK(r.sun_dir.front().first == 0.0);
    CHECK(r.sun_dir.back().first == doctest::Approx(r.orbit.end_time));
    const auto& mid = r.sun_dir[r.sun_dir.size() / 2];
    CHECK(dot(mid.second, normalized(eph.sun_position(mid.first))) == doctest::Approx(1.0));
  }

  // 160 km is below the product's input limit since decision 0007 (200 km), so the ascent is
  // run directly (run_ascent has no input check): the path of a target reached by a lower
  // stage stays tested with a real flight.
  TEST_CASE("target reached by a lower stage: events and the last-stage line (review F1)") {
    MissionInputs in;  // the review's case: B, 1 kg, 160 km, inclination 0 from the equator
    in.rocket = RocketId::B, in.payload_kg = 1, in.alt_km = 160, in.incl_deg = 0, in.site_lat_deg = 0;
    CHECK(validate_inputs(in).find("입력 범위") != std::string::npos);
    const d3::World world(world_config(in, std::filesystem::path(kData) / "gravity" / "EGM2008_120.gfc"));
    const AscentRun a = run_ascent(in, world, {}, nullptr);
    REQUIRE(a.plan.ok);
    REQUIRE(a.flown);
    MissionResult r;
    r.events = mission_events(a);
    r.insertion = insertion_summary(in, a);
    CHECK(r.insertion.outcome == GuidanceOutcome::Reached);
    CHECK_FALSE(r.insertion.last_stage_ignited);
    std::vector<std::string> at_sep;
    for (const MissionEvent& e : r.events)
      if (e.t == r.insertion.sep_time) at_sep.push_back(e.label_ko);
    CHECK(at_sep == std::vector<std::string>{"엔진 정지", "위성 분리"});
    CHECK_FALSE(has_event(r, "관성 비행"));
    CHECK_FALSE(has_event(r, "엔진 정지 (연료 소진)"));
  }

  TEST_CASE("south launch solution, direct insertion and an elliptical two-burn target") {
    MissionInputs south;  // A 500 km, the descending solution
    south.launch = LaunchSolution::South;
    south.orbit_days = 0.1;
    const MissionResult rs = run(south);
    check_reached(south, rs);
    CHECK(rs.plan.azimuth_deg > 90.0);  // north-east (47 deg) for the north solution

    MissionInputs direct;  // A 200 km: one burn (below H_dir 250 km)
    direct.alt_km = 200;
    direct.orbit_days = 0.1;
    const MissionResult rd = run(direct);
    REQUIRE(rd.error_ko.empty());
    CHECK(rd.insertion.reached_orbit);
    CHECK(rd.insertion.target_met);
    CHECK_FALSE(has_event(rd, "관성 비행"));
    CHECK_FALSE(has_event(rd, "재점화"));

    MissionInputs ell;  // A 300 x 1,000 km: two burns, both altitudes targeted
    ell.kind = TargetKind::Elliptical, ell.perigee_km = 300, ell.apogee_km = 1000;
    ell.orbit_days = 0.1;
    const MissionResult re = run(ell);
    check_reached(ell, re);
    CHECK(has_event(re, "재점화"));
    CHECK(std::fabs(re.insertion.perigee_km - 300) < 1.0);
    CHECK(std::fabs(re.insertion.apogee_km - 1000) < 1.0);
  }

  TEST_CASE("mission cancel during the flight stops quickly") {
    const MissionInputs in;
    MissionProgress p;
    MissionResult r;
    const double waited =
        cancel_when(in, p, r, [&] { return p.stage.load() == kStageAscent && p.sim_time.load() > 5.0; });
    MESSAGE("returned " << waited << " s after the cancel");
    CHECK(waited < 1.5);
    CHECK(r.cancelled);
    CHECK(r.error_ko.empty());
    CHECK(r.plan.ok);
    CHECK_FALSE(r.ascent.empty());
    CHECK(r.orbit.snapshots.empty());
    CHECK(p.stage.load() == kStageDone);
    CHECK(p.ascent_end_time.load() == 0.0);  // the orbit stage never started
  }

  TEST_CASE("mission cancel during orbit keeps the ascent") {
    const MissionInputs in;  // 1 year: long enough to cancel during the orbit run
    MissionProgress p;
    MissionResult r;
    cancel_when(in, p, r, [&] { return p.stage.load() == kStageOrbit && p.fraction.load() > 0; });
    CHECK(r.cancelled);
    CHECK(r.error_ko.empty());
    CHECK(r.insertion.reached_orbit);
    CHECK(r.orbit.cancelled);
    REQUIRE_FALSE(r.orbit.snapshots.empty());
    CHECK(r.orbit.end_time < r.insertion.sep_time + 365 * c::DAY);
    // the partial day at the cancel is reported to the progress too
    REQUIRE_FALSE(r.orbit.daily.empty());
    CHECK(p.mean_alt_km.load() == r.orbit.daily.back().mean_alt_km);
    CHECK(has_event(r, "위성 분리"));
    REQUIRE_FALSE(r.sun_dir.empty());
    CHECK(r.sun_dir.back().first == doctest::Approx(r.orbit.end_time));
  }
}
