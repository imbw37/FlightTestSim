#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>
#include <thread>

#include "fts/constants.hpp"
#include "fts/ephemeris.hpp"
#include "fts/sim/mission.hpp"
#include "fts/time_frames.hpp"

using namespace fts;
using namespace fts::sim;

namespace {
const std::string kData = FTS_DATA_DIR;

bool has_event(const MissionResult& r, const std::string& label) {
  return std::any_of(r.events.begin(), r.events.end(), [&](const MissionEvent& e) { return e.label_ko == label; });
}

// Checks shared by the default A and B missions (orbit_days 1).
void check_default_mission(const MissionInputs& in, const MissionResult& r, const MissionProgress& p) {
  REQUIRE(r.error_ko.empty());
  CHECK_FALSE(r.cancelled);
  const InsertionSummary& ins = r.insertion;
  MESSAGE((in.rocket == RocketId::A ? "A " : "B ") << in.payload_kg << " kg, target " << in.alt_km
                                                   << " km: perigee " << ins.perigee_km << " km, apogee "
                                                   << ins.apogee_km << " km, inclination " << ins.incl_deg
                                                   << " deg, separation t " << ins.sep_time << " s, propellant left "
                                                   << r.ascent.back().prop_kg << " kg, ascent " << r.ascent_cpu_s
                                                   << " s, orbit " << r.orbit_cpu_s << " s");
  CHECK(ins.reached_orbit);
  CHECK(ins.perigee_km > 120);
  CHECK(ins.target_met);
  CHECK(std::fabs(ins.incl_deg - in.incl_deg) <= 0.3);  // plane corrected in the last stage's burns

  // ascent samples at 10 Hz, then one sample at separation. The d3 log takes the first frame
  // start at or after the previous row + 0.1 s; frames shortened to an event put the later
  // rows off the 1 ms grid, so a spacing can exceed 0.1 s by up to one frame.
  REQUIRE(r.ascent.size() > 100);
  for (size_t i = 1; i + 1 < r.ascent.size(); ++i) {
    const double dt = r.ascent[i].t - r.ascent[i - 1].t;
    if (dt < 0.1 - 1e-9 || dt > 0.1 + 1e-3 + 1e-9) {
      FAIL_CHECK("sample spacing " << dt << " at t = " << r.ascent[i].t);
      break;
    }
  }
  CHECK(r.ascent.front().t == 0.0);
  CHECK(r.ascent.back().t == doctest::Approx(ins.sep_time));
  CHECK(static_cast<double>(r.ascent.size()) == doctest::Approx(ins.sep_time * 10).epsilon(0.01));
  CHECK(r.ascent.front().stage == 0);
  CHECK(r.ascent.back().stage == (in.rocket == RocketId::A ? 1 : 2));
  CHECK(r.ascent.front().prop_kg > 1000);
  CHECK(r.ascent.back().prop_kg >= 0);

  // events
  for (const char* e : {"이륙", "최대 동압", "1단 정지·분리", "페어링 분리", "2단 점화", "엔진 정지", "관성 비행",
                        "재점화", "위성 분리"}) {
    CAPTURE(std::string(e));
    CHECK(has_event(r, e));
  }
  CHECK(std::is_sorted(r.events.begin(), r.events.end(),
                       [](const MissionEvent& a, const MissionEvent& b) { return a.t < b.t; }));
  CHECK_FALSE(has_event(r, "재진입"));

  // orbit starts at separation, one day
  REQUIRE_FALSE(r.orbit.snapshots.empty());
  CHECK(r.orbit.snapshots.front().t == ins.sep_time);
  CHECK(r.orbit.end_time == doctest::Approx(ins.sep_time + c::DAY));
  CHECK_FALSE(r.orbit.reentered);

  // Sun directions and the Earth angle
  REQUIRE(r.sun_dir.size() > 2);
  CHECK(r.sun_dir.front().first == 0.0);
  CHECK(r.sun_dir[1].first == doctest::Approx(10.0));
  CHECK(r.sun_dir.back().first == doctest::Approx(r.orbit.end_time));
  for (size_t i = 0; i < r.sun_dir.size(); ++i) {
    if (i > 0 && !(r.sun_dir[i].first > r.sun_dir[i - 1].first)) {
      FAIL_CHECK("sun_dir times not increasing at " << i);
      break;
    }
  }
  const Ephemeris eph(make_world_epoch({in.month, in.day, in.local_solar_hour, in.site_lon_deg * c::DEG}));
  CHECK(r.theta0 == doctest::Approx(eph.earth_rotation_angle(0)));
  const auto& mid = r.sun_dir[r.sun_dir.size() / 2];
  CHECK(norm(mid.second) == doctest::Approx(1.0));
  CHECK(dot(mid.second, normalized(eph.sun_position(mid.first))) == doctest::Approx(1.0));

  CHECK(p.stage.load() == 3);
  CHECK(p.fraction.load() == doctest::Approx(1.0));
  CHECK(p.ascent_end_time.load() == ins.sep_time);
  // live progress: the last daily mean
  REQUIRE_FALSE(r.orbit.daily.empty());
  CHECK(p.mean_alt_km.load() == r.orbit.daily.back().mean_alt_km);
  CHECK(p.f107.load() == r.orbit.daily.back().f107);
  CHECK_FALSE(has_event(r, "비행 종료(궤도 미달)"));
}
}  // namespace

TEST_CASE("missing data dir reports error") {
  MissionProgress p;
  std::atomic<bool> cancel{false};
  MissionResult r;
  CHECK_NOTHROW(r = run_mission(MissionInputs{}, "/nonexistent/fts-data", p, cancel));
  CHECK_FALSE(r.error_ko.empty());
  CHECK(r.ascent.empty());
  CHECK(p.stage.load() == 3);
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
  CHECK(p.stage.load() == 3);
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
}

TEST_CASE("vehicle that cannot lift off ends at ground contact") {
  MissionInputs in;
  in.payload_kg = 10000;  // A: lift-off thrust-to-weight below 1
  in.orbit_days = 1;
  MissionProgress p;
  std::atomic<bool> cancel{false};
  MissionResult r;
  CHECK_NOTHROW(r = run_mission(in, kData, p, cancel));
  CHECK(r.error_ko.empty());
  CHECK_FALSE(r.insertion.reached_orbit);
  CHECK(r.insertion.sep_time < 15.0);
  CHECK(r.orbit.reentered);
  CHECK(r.orbit.snapshots.size() == 1);
  CHECK(has_event(r, "이륙"));
  CHECK(has_event(r, "비행 종료(궤도 미달)"));
  CHECK(has_event(r, "재진입"));
  CHECK_FALSE(has_event(r, "위성 분리"));
  CHECK(p.stage.load() == 3);
  CHECK(p.ascent_end_time.load() == r.insertion.sep_time);
  // No daily mean (reentry at once): the progress keeps its first orbit value, the separation
  // state's geodetic altitude (the reference of the daily means).
  CHECK(r.orbit.daily.empty());
  const Ephemeris eph(make_world_epoch({in.month, in.day, in.local_solar_hour, in.site_lon_deg * c::DEG}));
  const Vec3 r_sep = r.orbit.snapshots.front().s.r;
  const double h_sep_km = ecef_to_geodetic(eci_to_ecef(r_sep, eph.earth_rotation_angle(r.insertion.sep_time))).h / 1e3;
  CHECK(p.mean_alt_km.load() == doctest::Approx(h_sep_km).epsilon(1e-12));
  CHECK(p.mean_alt_km.load() != 0.0);
}

TEST_SUITE("slow") {
  TEST_CASE("mission A default reaches orbit") {
    MissionInputs in;  // A, 300 kg, circular 500 km, 51.6 deg
    in.orbit_days = 1;
    MissionProgress p;
    std::atomic<bool> cancel{false};
    const MissionResult r = run_mission(in, kData, p, cancel);
    check_default_mission(in, r, p);
    CHECK(r.ascent.back().prop_kg > 80);  // margin after the plane correction (101.7 kg)
  }

  TEST_CASE("mission B default reaches orbit") {
    MissionInputs in;
    in.rocket = RocketId::B;
    in.payload_kg = 5000;
    in.alt_km = 400;
    in.orbit_days = 1;
    MissionProgress p;
    std::atomic<bool> cancel{false};
    const MissionResult r = run_mission(in, kData, p, cancel);
    check_default_mission(in, r, p);
    CHECK(r.ascent.back().prop_kg > 600);  // launch azimuth removes most of the plane error (803 kg)
    CHECK(has_event(r, "2단 정지·분리"));
    CHECK(has_event(r, "3단 점화"));
  }

  TEST_CASE("mission cancel during ascent stops quickly") {
    MissionInputs in;
    MissionProgress p;
    std::atomic<bool> cancel{false};
    std::atomic<bool> done{false};
    MissionResult r;
    std::thread worker([&] {
      r = run_mission(in, kData, p, cancel);
      done = true;
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    cancel = true;
    const auto t0 = std::chrono::steady_clock::now();
    while (!done && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(60))
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    worker.join();
    MESSAGE("returned " << waited << " s after the cancel");
    CHECK(waited < 1.5);
    CHECK(r.cancelled);
    CHECK(r.error_ko.empty());
    CHECK(r.orbit.snapshots.empty());
    CHECK(p.stage.load() == 3);
    CHECK(p.ascent_end_time.load() == 0.0);  // the orbit stage never started
  }

  TEST_CASE("mission cancel during orbit keeps the ascent") {
    MissionInputs in;  // 1 year: long enough to cancel during the orbit run
    MissionProgress p;
    std::atomic<bool> cancel{false};
    std::atomic<bool> done{false};
    MissionResult r;
    std::thread worker([&] {
      r = run_mission(in, kData, p, cancel);
      done = true;
    });
    while (!done && !(p.stage.load() == 2 && p.fraction.load() > 0))
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    cancel = true;
    worker.join();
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

  TEST_CASE("failed ascent yields playable result") {
    MissionInputs in;
    in.payload_kg = 3000;  // A cannot reach orbit with it
    in.orbit_days = 1;
    MissionProgress p;
    std::atomic<bool> cancel{false};
    MissionResult r;
    CHECK_NOTHROW(r = run_mission(in, kData, p, cancel));
    MESSAGE("A 3,000 kg: perigee " << r.insertion.perigee_km << " km, apogee " << r.insertion.apogee_km
                                    << " km, separation t " << r.insertion.sep_time << " s");
    CHECK(r.error_ko.empty());
    CHECK_FALSE(r.cancelled);
    CHECK_FALSE(r.insertion.reached_orbit);
    CHECK_FALSE(r.insertion.target_met);
    CHECK(r.orbit.snapshots.size() >= 1);
    CHECK(r.orbit.reentered);
    CHECK(has_event(r, "비행 종료(궤도 미달)"));  // the separation, labelled as a failed flight
    CHECK_FALSE(has_event(r, "위성 분리"));
    CHECK(has_event(r, "재진입"));
    CHECK_FALSE(r.ascent.empty());
  }
}
